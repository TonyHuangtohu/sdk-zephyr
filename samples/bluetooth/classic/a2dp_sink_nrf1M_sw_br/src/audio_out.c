/*
 * TLV320DAC3100 codec + nRF52840 I2S0 / nRF54L15 I2S20 playback.
 *
 * Clocking: PLLCLK = MCK * R * J.D / P. Per SLAS671C section 6.3.11.1, fractional
 * mode (D != 0) requires R = 1 and 80 MHz <= PLLCLK <= 110 MHz.
 *   nRF54L15 (16 MHz MCK):
 *     48 kHz  : P=1 R=1 J=5  D=3760 -> 86.016 MHz,  NDAC=7 MDAC=2 DOSR=128 -> 48000 Hz
 *     44.1 kHz: P=1 R=1 J=5  D=6448 -> 90.3168 MHz, NDAC=8 MDAC=2 DOSR=128 -> 44100 Hz
 *   nRF52840 (4 MHz MCK, max 32MDIV8):
 *     48 kHz  : P=1 R=1 J=21 D=5040 -> 86.016 MHz,  NDAC=7 MDAC=2 DOSR=128 -> 48000 Hz
 *     44.1 kHz: P=1 R=1 J=22 D=5792 -> 90.3168 MHz, NDAC=8 MDAC=2 DOSR=128 -> 44100 Hz
 */
#include <errno.h>
#include <stdlib.h>
#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/drivers/pinctrl.h>
#include <zephyr/drivers/clock_control/nrf_clock_control.h>
#include <nrfx_i2s.h>
#include "audio_out.h"

#define I2S_NL DT_ALIAS(i2s_node0)
#define I2C_NODE DT_NODELABEL(tlv320)

#define BLOCK_FRAMES 240U             /* 5 ms at 48 kHz */
#define RING_FRAMES 9600U             /* 200 ms at 48 kHz */
#define PRIME_FRAMES 4800U            /* ~100 ms, the margin against loss bursts */

#define VOLUME_MAX 0
#define VOLUME_MIN -100
#define VOLUME_DEFAULT -60

PINCTRL_DT_DEFINE(I2S_NL);

static const struct gpio_dt_spec rst = GPIO_DT_SPEC_GET(DT_ALIAS(led3), gpios);
static const struct i2c_dt_spec dev_i2c = I2C_DT_SPEC_GET(I2C_NODE);
static K_MUTEX_DEFINE(codec_lock);

/*
 * Both SoCs keep R = 1 in fractional PLL mode (D != 0) per TLV320DAC3100 SLAS671C.
 * nRF54L15 runs 16 MHz MCK (J=5, 1600 Hz/D LSB); nRF52840 is limited to 4 MHz MCK
 * (J=21/22, 400 Hz/D LSB). D_TRIM_MAX keeps d_base + off safely within [0, 9999].
 */
#define CODEC_PLL_R 1
#if defined(NRF54L15_XXAA)
#define I2S_REG           NRF_I2S20
#define I2S_MCK_SETUP     NRF_I2S_MCK_32MDIV2 /* 16 MHz */
#define CODEC_PLL_J_48K   5U
#define CODEC_PLL_D_48K   3760U /* 0x0EB0 */
#define CODEC_PLL_J_44K1  5U
#define CODEC_PLL_D_44K1  6448U /* 0x1930 */
#define D_TRIM_MAX        1200
#else
#define I2S_REG           NRF_I2S0
#define I2S_MCK_SETUP     NRF_I2S_MCK_32MDIV8 /* 4 MHz */
#define CODEC_PLL_J_48K   21U
#define CODEC_PLL_D_48K   5040U /* 0x13B0 */
#define CODEC_PLL_J_44K1  22U
#define CODEC_PLL_D_44K1  5792U /* 0x16A0 */
#define D_TRIM_MAX        4000
#endif

static nrfx_i2s_t i2s_inst = NRFX_I2S_INSTANCE(I2S_REG);
static nrfx_i2s_config_t i2s_cfg = {
	/* Pins are configured by pinctrl. */
	.skip_gpio_cfg = true,
	.skip_psel_cfg = true,
	.irq_priority = DT_IRQ(I2S_NL, priority),
	.mode = NRF_I2S_MODE_SLAVE,
	.format = NRF_I2S_FORMAT_I2S,
	.alignment = NRF_I2S_ALIGN_LEFT,
	.prescalers = {
		.ratio = NRF_I2S_RATIO_64X,
		.mck_setup = I2S_MCK_SETUP, /* the codec PLL input */
	},
	.sample_width = NRF_I2S_SWIDTH_16BIT,
	.channels = NRF_I2S_CHANNELS_STEREO,
};

static uint32_t tx_buf[2][BLOCK_FRAMES] __aligned(4);
static uint32_t ring[RING_FRAMES];
static volatile uint32_t ring_wr, ring_rd; /* free running frame counters */
static volatile bool primed;
static volatile bool active;
static volatile uint32_t blocks, underruns;
static volatile uint32_t beep_left;
static uint32_t beep_phase;
static uint8_t next_idx;

static int8_t volume = VOLUME_DEFAULT;
static uint32_t cur_fs;
static uint8_t j_nominal;
static uint16_t d_base;      /* nominal D plus the boot-time calibration */
static uint16_t d_nominal;
static bool servo_valid;
static int trim_off;         /* drift control offset in D LSB */
static volatile uint32_t blk_cyc; /* k_cycle_get_32() at the last I2S block */

static const int16_t sine48[48] = {
	0, 1305, 2588, 3827, 5000, 6088, 7071, 7934, 8660, 9239, 9659, 9914,
	10000, 9914, 9659, 9239, 8660, 7934, 7071, 6088, 5000, 3827, 2588, 1305,
	0, -1305, -2588, -3827, -5000, -6088, -7071, -7934, -8660, -9239, -9659, -9914,
	-10000, -9914, -9659, -9239, -8660, -7934, -7071, -6088, -5000, -3827, -2588, -1305,
};

static inline uint32_t pack(int16_t l, int16_t r)
{
	return (uint16_t)l | ((uint32_t)(uint16_t)r << 16);
}

/* ---- I2S ---- */

static void fill_block(uint32_t *dst)
{
	if (beep_left > 0) {
		for (uint32_t i = 0; i < BLOCK_FRAMES; i++) {
			int16_t s = 0;

			if (beep_left > 0) {
				s = sine48[beep_phase++ % 48U];
				beep_left--;
			}
			dst[i] = pack(s, s);
		}
		return;
	}

	uint32_t fill = ring_wr - ring_rd;

	if (!primed && fill >= PRIME_FRAMES) {
		primed = true;
	}
	if (primed && fill < BLOCK_FRAMES) {
		primed = false;
		if (active) {
			underruns++;
		}
	}
	if (!primed) {
		memset(dst, 0, BLOCK_FRAMES * sizeof(uint32_t));
		return;
	}

	uint32_t rd = ring_rd;
	uint32_t idx = rd % RING_FRAMES;
	uint32_t first = MIN(BLOCK_FRAMES, RING_FRAMES - idx);

	memcpy(dst, &ring[idx], first * sizeof(uint32_t));
	if (first < BLOCK_FRAMES) {
		memcpy(dst + first, ring, (BLOCK_FRAMES - first) * sizeof(uint32_t));
	}
	ring_rd = rd + BLOCK_FRAMES;
}

static void i2s_handler(nrfx_i2s_buffers_t const *released, uint32_t status)
{
	ARG_UNUSED(released);

	if (status & NRFX_I2S_STATUS_NEXT_BUFFERS_NEEDED) {
		nrfx_i2s_buffers_t b = {
			.p_tx_buffer = tx_buf[next_idx],
			.p_rx_buffer = NULL,
			.buffer_size = BLOCK_FRAMES,
		};

		fill_block(tx_buf[next_idx]);
		(void)nrfx_i2s_next_buffers_set(&i2s_inst, &b);
		next_idx ^= 1U;
		blk_cyc = k_cycle_get_32();
		blocks++;
	}
}

static int hf_clock_start(void)
{
	struct onoff_manager *mgr = z_nrf_clock_control_get_onoff(CLOCK_CONTROL_NRF_SUBSYS_HF);
	struct onoff_client cli;
	int res, err;

	if (mgr == NULL) {
		return -ENXIO;
	}
	sys_notify_init_spinwait(&cli.notify);
	err = onoff_request(mgr, &cli);
	if (err < 0) {
		return err;
	}
	do {
		err = sys_notify_fetch_result(&cli.notify, &res);
	} while (err == -EAGAIN);
	return err ? err : res;
}

static int i2s_begin(void)
{
	int ret = pinctrl_apply_state(PINCTRL_DT_DEV_CONFIG_GET(I2S_NL), PINCTRL_STATE_DEFAULT);

	if (ret != 0) {
		printk("i2s pinctrl failed %d\n", ret);
		return ret;
	}
	IRQ_CONNECT(DT_IRQN(I2S_NL), DT_IRQ(I2S_NL, priority), nrfx_i2s_irq_handler, &i2s_inst, 0);
	irq_enable(DT_IRQN(I2S_NL));

	ret = nrfx_i2s_init(&i2s_inst, &i2s_cfg, i2s_handler);
	if (ret != 0) {
		printk("nrfx_i2s_init failed 0x%x\n", ret);
		return -EIO;
	}

	nrfx_i2s_buffers_t b = {
		.p_tx_buffer = tx_buf[0],
		.p_rx_buffer = NULL,
		.buffer_size = BLOCK_FRAMES,
	};

	memset(tx_buf, 0, sizeof(tx_buf));
	ret = nrfx_i2s_start(&i2s_inst, &b, 0);
	if (ret != 0) {
		printk("nrfx_i2s_start failed 0x%x\n", ret);
		return -EIO;
	}
	b.p_tx_buffer = tx_buf[1];
	(void)nrfx_i2s_next_buffers_set(&i2s_inst, &b);
	next_idx = 0;
	return 0;
}

/* ---- codec ---- */

static int cw(uint8_t reg, uint8_t val)
{
	uint8_t d[2] = {reg, val};
	int ret = i2c_write_dt(&dev_i2c, d, sizeof(d));

	if (ret != 0) {
		printk("codec write %02x=%02x failed (%d)\n", reg, val, ret);
	}
	return ret;
}

/* Write D = d_base + off (page 0 must be selected). */
static void set_d(int off)
{
	uint16_t d = d_base + off;

	k_mutex_lock(&codec_lock, K_FOREVER);
	trim_off = off;
	(void)cw(0x07, d >> 8);
	(void)cw(0x08, d & 0xFF);
	k_mutex_unlock(&codec_lock);
}

static int codec_setup(uint32_t fs)
{
	uint8_t ndac = (fs == 44100U) ? 8 : 7;
	uint8_t j = (fs == 44100U) ? CODEC_PLL_J_44K1 : CODEC_PLL_J_48K;
	uint16_t d = (fs == 44100U) ? CODEC_PLL_D_44K1 : CODEC_PLL_D_48K;
	int err = 0;

	k_mutex_lock(&codec_lock, K_FOREVER);
	j_nominal = j;
	d_nominal = d;
	d_base = d;
	trim_off = 0;
	servo_valid = false; /* the PLL relocks with a new random offset */

	err |= cw(0x00, 0x00);
	err |= cw(0x01, 0x01); /* soft reset */
	k_sleep(K_MSEC(10));

	err |= cw(0x04, 0x03);             /* PLL clkin = MCLK, codec clkin = PLL */
	err |= cw(0x05, (1 << 4) | CODEC_PLL_R); /* P=1, R=1, PLL off */
	err |= cw(0x06, j);                /* J */
	err |= cw(0x07, d >> 8);           /* D */
	err |= cw(0x08, d & 0xFF);
	err |= cw(0x05, 0x80 | (1 << 4) | CODEC_PLL_R); /* PLL on */
	k_sleep(K_MSEC(15));

	err |= cw(0x0B, 0x80 | ndac);      /* NDAC */
	err |= cw(0x0C, 0x82);             /* MDAC = 2 */
	err |= cw(0x0D, 0x00);             /* DOSR = 128 */
	err |= cw(0x0E, 0x80);

	err |= cw(0x1B, 0x0C);             /* I2S, 16 bit, BCLK/WCLK outputs (master) */
	err |= cw(0x1E, 0x84);             /* BCLK_N = 4 */
	err |= cw(0x1D, 0x01);
	err |= cw(0x3C, 0x01);
	err |= cw(0x74, 0x00);

	err |= cw(0x00, 0x01);
	err |= cw(0x1F, 0x00);
	err |= cw(0x21, 0x3E);
	err |= cw(0x23, 0x44);
	err |= cw(0x24, 0x80);
	err |= cw(0x25, 0x80);
	err |= cw(0x28, 0x06);
	err |= cw(0x29, 0x06);
	err |= cw(0x1F, 0xC0);
	k_sleep(K_MSEC(300));

	err |= cw(0x00, 0x00);
	err |= cw(0x3F, 0xD4);
	err |= cw(0x41, (uint8_t)volume);
	err |= cw(0x42, (uint8_t)volume);
	err |= cw(0x40, 0x00);
	k_mutex_unlock(&codec_lock);

	cur_fs = fs;
	return err ? -EIO : 0;
}

/* ---- public API ---- */

int audio_out_init(void)
{
	int err;

	err = hf_clock_start();
	if (err != 0) {
		printk("HF clock start failed %d\n", err);
		return err;
	}

	if (!gpio_is_ready_dt(&rst) || !device_is_ready(dev_i2c.bus)) {
		printk("codec GPIO/I2C not ready\n");
		return -ENODEV;
	}
	gpio_pin_configure_dt(&rst, GPIO_OUTPUT);
	/* The reset line is active low on the 52840 DK (led3 alias); drive the raw level. */
	gpio_pin_set_raw(rst.port, rst.pin, 0);
	k_sleep(K_MSEC(100));
	gpio_pin_set_raw(rst.port, rst.pin, 1);
	k_sleep(K_MSEC(20));

	/* MCK must run before the codec PLL is configured. */
	err = i2s_begin();
	if (err != 0) {
		return err;
	}
	err = codec_setup(48000);
	if (err != 0) {
		printk("codec setup failed\n");
		return err;
	}

	/* Boot self-test: two 150 ms beeps. */
	for (int i = 0; i < 2; i++) {
		beep_left = 48000 * 150 / 1000;
		k_sleep(K_MSEC(300));
	}

	/* The codec PLL runs from a 4 MHz MCLK (outside the recommended 10-20 MHz) and its
	 * rate comes out up to ~1 % off, differently after every lock. audio_out_servo()
	 * trims D against the 32 kHz crystal; let it converge now.
	 */
	for (int i = 0; i < 6; i++) {
		k_sleep(K_MSEC(1000));
		int32_t e = audio_out_servo(0);

		printk("audio: codec rate error %d ppm (D trim %d)\n", e, trim_off);
	}
	return 0;
}

int audio_out_set_rate(uint32_t fs)
{
	if (fs != 44100U && fs != 48000U) {
		return -EINVAL;
	}
	if (fs == cur_fs) {
		return 0;
	}
	return codec_setup(fs);
}

uint32_t audio_out_write(const int16_t *lr, uint32_t frames)
{
	uint32_t wr = ring_wr;
	uint32_t space = RING_FRAMES - (wr - ring_rd);

	frames = MIN(frames, space);
	for (uint32_t i = 0; i < frames; i++) {
		ring[(wr + i) % RING_FRAMES] = pack(lr[2 * i], lr[2 * i + 1]);
	}
	ring_wr = wr + frames;
	return frames;
}

uint32_t audio_out_write_silence(uint32_t frames)
{
	uint32_t wr = ring_wr;
	uint32_t space = RING_FRAMES - (wr - ring_rd);

	frames = MIN(frames, space);
	for (uint32_t i = 0; i < frames; i++) {
		ring[(wr + i) % RING_FRAMES] = 0;
	}
	ring_wr = wr + frames;
	return frames;
}

void audio_out_flush(void)
{
	unsigned int key = irq_lock();

	ring_rd = ring_wr;
	primed = false;
	irq_unlock(key);
}

uint32_t audio_out_fill(void)
{
	return ring_wr - ring_rd;
}

uint32_t audio_out_capacity(void)
{
	return RING_FRAMES;
}

uint32_t audio_out_blocks(void)
{
	return blocks;
}

uint32_t audio_out_underruns(void)
{
	return underruns;
}

void audio_out_set_active(bool a)
{
	active = a;
}

void audio_out_volume_step(int delta)
{
	int v = CLAMP(volume + delta, VOLUME_MIN, VOLUME_MAX);

	volume = v;
	k_mutex_lock(&codec_lock, K_FOREVER);
	(void)cw(0x41, (uint8_t)volume);
	(void)cw(0x42, (uint8_t)volume);
	k_mutex_unlock(&codec_lock);
	printk("volume %d\n", volume);
}

int32_t audio_out_servo(int32_t bias_ppm)
{
	static uint32_t pn, pc;
	unsigned int key = irq_lock();
	uint32_t n = blocks, c = blk_cyc;

	irq_unlock(key);
	if (!servo_valid) {
		/* first sample after a codec (re)configuration only sets the reference */
		pn = n;
		pc = c;
		servo_valid = true;
		return 0;
	}
	if (c - pc < sys_clock_hw_cycles_per_sec() / 2) {
		return 0;
	}

	uint64_t exp_cyc = (uint64_t)(n - pn) * BLOCK_FRAMES * sys_clock_hw_cycles_per_sec() /
			   (cur_fs ? cur_fs : 48000U);
	int32_t err = (int32_t)(((int64_t)exp_cyc - (int64_t)(c - pc)) * 1000000 /
				(int64_t)(c - pc));
	/* err > 0: codec too fast. One D LSB moves the rate by 1/(J*10000 + D). */
	int64_t jd_scale = (int64_t)(j_nominal ? j_nominal : CODEC_PLL_J_48K) * 10000 + d_nominal;
	int32_t corr = (int32_t)((int64_t)(err - bias_ppm) * jd_scale * 7 / 10000000);

	if (corr == 0 && abs(err - bias_ppm) > 30) {
		corr = (err > bias_ppm) ? 1 : -1;
	}
	pn = n;
	pc = c;
	if (corr != 0) {
		set_d(CLAMP(trim_off - corr, -D_TRIM_MAX, D_TRIM_MAX));
	}
	return err;
}
