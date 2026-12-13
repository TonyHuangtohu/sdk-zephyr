/*
 * nRF52840 software BR/EDR A2DP sink application.
 * SBC audio is decoded in software and played through a TLV320 codec over I2S.
 */
#include <zephyr/types.h>
#include <stddef.h>
#include <string.h>
#include <errno.h>
#include <zephyr/sys/printk.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/kernel.h>

#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/l2cap.h>
#include <zephyr/bluetooth/classic/a2dp_codec_sbc.h>
#include <zephyr/bluetooth/classic/a2dp.h>
#include <zephyr/bluetooth/classic/sdp.h>
#include <zephyr/bluetooth/sbc.h>
#include <dk_buttons_and_leds.h>
#include "br_ll.h"
#include "audio_out.h"
#include "br_sec.h"
#if defined(CONFIG_BR_SW_3SLOT_RX_CAPABLE)
#include "br_media.h"
#endif

#if defined(CONFIG_BR_SW_3SLOT_RX_EXP)
#define APP_SBC_MAX_BITPOOL CONFIG_BR_SW_SBC_MAX_BITPOOL
#else
#define APP_SBC_MAX_BITPOOL 14U
#endif
BUILD_ASSERT(IS_ENABLED(CONFIG_BR_SW_3SLOT_RX_EXP) || APP_SBC_MAX_BITPOOL == 14U,
	     "Non-experimental builds must lock SBC max bitpool to 14");
BUILD_ASSERT(IS_ENABLED(CONFIG_BR_SW_3SLOT_RX_CAPABLE) || APP_SBC_MAX_BITPOOL == 14U,
	     "nRF52840 must lock SBC max bitpool to 14");

struct bt_a2dp *default_a2dp;
BT_A2DP_SBC_SINK_EP(sbc_sink_ep, A2DP_SBC_SAMP_FREQ_44100 | A2DP_SBC_SAMP_FREQ_48000,
		    A2DP_SBC_CH_MODE_MONO | A2DP_SBC_CH_MODE_STEREO | A2DP_SBC_CH_MODE_JOINT,
		    A2DP_SBC_BLK_LEN_16, A2DP_SBC_SUBBAND_8, A2DP_SBC_ALLOC_MTHD_LOUDNESS, 2U,
		    APP_SBC_MAX_BITPOOL, true);
static struct bt_a2dp_stream sbc_stream;
BT_A2DP_SBC_EP_CFG_DEFAULT(sbc_cfg, A2DP_SBC_SAMP_FREQ_44100);

#define A2DP_VERSION 0x0104

#include "../sdp_attrs.inc"

/* ---- software audio sink: counts what a codec would consume ---- */
#if defined(CONFIG_BR_SW_3SLOT_RX_CAPABLE)
struct sink_stats {
	struct br_media_stats media;
	int64_t t_start;
	bool playing;
};
#else
struct sink_stats {
	uint32_t pkts, bytes, frames, lost;
	uint16_t last_seq;
	bool have_seq;
	int64_t t_start;
	bool playing;
};
#endif
static struct sink_stats sink;

/* ---- SBC receive -> decode thread -> I2S ring ---- */
#if defined(CONFIG_BR_SW_3SLOT_RX_CAPABLE)
/* Derive callback ceiling from L2CAP RX MTU (1021 - 4 = 1017) minus 12 B AVDTP
 * basic media header => 1005 B. Holds bitpool-32 13-frame SBC packets (1002 B).
 */
BUILD_ASSERT(BT_L2CAP_RX_MTU > BR_AVDTP_BASIC_MEDIA_HDR_LEN, "L2CAP RX MTU too small");
#define PKT_MAX BR_MEDIA_SBC_CAP_FROM_MTU(BT_L2CAP_RX_MTU)
BUILD_ASSERT(PKT_MAX == (CONFIG_BT_BUF_ACL_RX_SIZE - BT_L2CAP_HDR_SIZE - BR_AVDTP_BASIC_MEDIA_HDR_LEN),
	     "54L15 PKT_MAX must derive from L2CAP RX MTU minus 12 B AVDTP media header");
BUILD_ASSERT(PKT_MAX >= 1002U, "54L15 PKT_MAX must hold bitpool-32 13-frame SBC packet");
#else
#define PKT_MAX 1000
#endif
#define DECODE_THREAD_PRIORITY 9
BUILD_ASSERT(DECODE_THREAD_PRIORITY + 1 < CONFIG_NUM_PREEMPT_PRIORITIES);
struct pkt {
	uint16_t len;
	uint16_t seq;
	uint32_t ts;
	uint8_t data[PKT_MAX];
};
K_MSGQ_DEFINE(pkt_q, sizeof(struct pkt), 6, 4);
static volatile uint32_t cfg_fs = 44100;
static volatile uint8_t cfg_ch = 2;
static volatile bool want_reset;
static volatile int32_t rate_err;
static volatile uint32_t pkt_drop, pcm_drop, dec_err, dec_max_us;

static struct sbc_decoder decoder;
static int16_t pcm[2 * 16 * 8];
static int16_t stereo[2 * 16 * 8];

static void decode_pkt(const struct pkt *m, bool *have_ts, uint32_t *exp_ts)
{
	uint8_t nframes = m->data[0] & 0x0f;
	const void *in = m->data + 1;
	uint32_t left = m->len - 1;
	uint32_t ch = cfg_ch;
	uint32_t samples = 0;
	uint32_t t0 = k_cycle_get_32();

	if (*have_ts && (int32_t)(m->ts - *exp_ts) > 0) {
		uint32_t gap = m->ts - *exp_ts;

		if (gap < cfg_fs) {
			uint32_t fill = audio_out_fill();
			uint32_t cap = audio_out_capacity();
			uint32_t keep = (uint32_t)nframes * 128U;

			if (fill + keep < cap) {
				audio_out_write_silence(MIN(gap, cap - fill - keep));
			}
		}
	}
	for (uint8_t i = 0; i < nframes; i++) {
		uint32_t out = sizeof(pcm);

		if (sbc_decode(&decoder, &in, &left, pcm, &out) != 0) {
			dec_err++;
			break;
		}
		uint32_t frames = out / 2 / ch;
		const int16_t *src = pcm;

		if (ch == 1) {
			for (uint32_t k = 0; k < frames; k++) {
				stereo[2 * k] = pcm[k];
				stereo[2 * k + 1] = pcm[k];
			}
			src = stereo;
		}
		if (audio_out_write(src, frames) < frames) {
			pcm_drop++;
		}
		samples += frames;
	}
	*exp_ts = m->ts + samples;
	*have_ts = true;

	uint32_t us = k_cyc_to_us_floor32(k_cycle_get_32() - t0);

	if (us > dec_max_us) {
		dec_max_us = us;
	}
}

static void decode_thread(void *a, void *b, void *c)
{
	static struct pkt m;
	bool have_ts = false;
	uint32_t exp_ts = 0;
	int64_t t_trim = 0;
	int servo_div = 0;
	int32_t bias_ppm = 0;
	int32_t fill_avg = 0;

	sbc_setup_decoder(&decoder);
	for (;;) {
		if (want_reset) {
			want_reset = false;
			sbc_setup_decoder(&decoder);
			audio_out_set_rate(cfg_fs);
			audio_out_flush();
			have_ts = false;
			bias_ppm = 0;
			fill_avg = audio_out_capacity() / 2;
			k_msgq_purge(&pkt_q);
		}
		if (k_msgq_get(&pkt_q, &m, K_MSEC(100)) == 0) {
			decode_pkt(&m, &have_ts, &exp_ts);
		}

		/* Frequency servo against the 32 kHz crystal, once per second. The bias follows the
		 * ring fill so that the sink rate tracks the source clock.
		 */
		if (k_uptime_get() - t_trim >= 200) {
			uint32_t fill = audio_out_fill();
			uint32_t cap = audio_out_capacity();
			int32_t target_bias = 0;

			t_trim = k_uptime_get();
			/* the source sends in bursts, so judge the filtered fill (~1.6 s) */
			fill_avg += ((int32_t)fill - fill_avg) / 8;
			if (sink.playing) {
				int32_t center = (int32_t)(cap / 2);
				int32_t deadband = (int32_t)(cap / 16);
				int32_t span = center - deadband;
				int32_t dev = fill_avg - center;

				if (dev > deadband) {
					target_bias = MIN((dev - deadband) * 1500 / span, 1500);
				} else if (dev < -deadband) {
					target_bias = MAX((dev + deadband) * 1500 / span, -1500);
				}
			}
			if (bias_ppm < target_bias) {
				bias_ppm = MIN(bias_ppm + 30, target_bias);
			} else if (bias_ppm > target_bias) {
				bias_ppm = MAX(bias_ppm - 30, target_bias);
			}
			if (++servo_div >= 5) {
				servo_div = 0;
				rate_err = audio_out_servo(bias_ppm);
			}
		}
	}
}
K_THREAD_DEFINE(decode_tid, 3072, decode_thread, NULL, NULL, NULL, DECODE_THREAD_PRIORITY, 0, 0);

static void button_handler(uint32_t state, uint32_t changed)
{
	if ((changed & state & DK_BTN1_MSK) != 0) {
		audio_out_volume_step(5);
	}
	if ((changed & state & DK_BTN2_MSK) != 0) {
		audio_out_volume_step(-5);
	}
}

static void sink_reset(void)
{
#if defined(CONFIG_BR_SW_3SLOT_RX_CAPABLE)
	br_media_reset_stream(&sink.media);
	sink.t_start = k_uptime_get();
	sink.playing = false;
#else
	memset(&sink, 0, sizeof(sink));
	sink.t_start = k_uptime_get();
#endif
}

void sbc_stream_configured(struct bt_a2dp_stream *stream)
{
	struct bt_a2dp_codec_sbc_params *p =
		(struct bt_a2dp_codec_sbc_params *)&sbc_cfg.codec_config->codec_ie[0];

	cfg_fs = bt_a2dp_sbc_get_sampling_frequency(p);
	cfg_ch = bt_a2dp_sbc_get_channel_num(p);
	printk("stream configured: %u Hz, %u ch\n", cfg_fs, cfg_ch);
}

void sbc_stream_established(struct bt_a2dp_stream *stream)
{
	printk("stream established\n");
}

void sbc_stream_released(struct bt_a2dp_stream *stream)
{
	printk("stream released\n");
	sink.playing = false;
	audio_out_set_active(false);
}

void sbc_stream_started(struct bt_a2dp_stream *stream)
{
	printk("stream started\n");
	sink_reset();
	if (IS_ENABLED(CONFIG_BR_SW_DIAG)) {
		printk("A2DPSTART t=%u ms\n", (uint32_t)sink.t_start);
	}
	sink.playing = true;
	want_reset = true;
	audio_out_set_active(true);
}

void sbc_stream_suspended(struct bt_a2dp_stream *stream)
{
	printk("stream suspended\n");
	sink.playing = false;
	audio_out_set_active(false);
}

#if defined(CONFIG_BR_SW_3SLOT_RX_CAPABLE)
static bool sbc_pkt_enqueue(const uint8_t *data, uint16_t len, uint16_t seq_num, uint32_t ts,
			    void *ctx)
{
	static struct pkt m;

	ARG_UNUSED(ctx);
	m.len = len;
	m.seq = seq_num;
	m.ts = ts;
	memcpy(m.data, data, len);
	if (k_msgq_put(&pkt_q, &m, K_NO_WAIT) != 0) {
		if (IS_ENABLED(CONFIG_BR_SW_DIAG)) {
			br_ll_trace_mark(BR_LL_TRACE_HOST_QDROP, 1, k_uptime_get_32());
		}
		pkt_drop++;
		return false;
	}
	return true;
}
#endif

void sbc_stream_recv(struct bt_a2dp_stream *stream, struct net_buf *buf, uint16_t seq_num,
		     uint32_t ts)
{
#if defined(CONFIG_BR_SW_3SLOT_RX_CAPABLE)
	struct br_media_ingest_out res;

	ARG_UNUSED(stream);
	br_media_ingest(&sink.media, buf->data, buf->len, seq_num, ts, PKT_MAX, sbc_pkt_enqueue,
			NULL, &res);
	if (IS_ENABLED(CONFIG_BR_SW_DIAG) && res.rtp_gap) {
		br_ll_trace_mark(BR_LL_TRACE_RTP_GAP, res.rtp_gap_cnt, k_uptime_get_32());
	}
#else
	static struct pkt m;
	uint8_t nframes = buf->data[0] & 0x0f; /* SBC payload header */

	if (buf->len >= 2 && buf->len <= PKT_MAX) {
		m.len = buf->len;
		m.seq = seq_num;
		m.ts = ts;
		memcpy(m.data, buf->data, buf->len);
		if (k_msgq_put(&pkt_q, &m, K_NO_WAIT) != 0) {
			if (IS_ENABLED(CONFIG_BR_SW_DIAG)) {
				br_ll_trace_mark(BR_LL_TRACE_HOST_QDROP, 1, k_uptime_get_32());
			}
			pkt_drop++;
		}
	}
	net_buf_pull_u8(buf);

	sink.pkts++;
	sink.bytes += buf->len;
	sink.frames += nframes;
	uint16_t seq_delta = (uint16_t)(seq_num - sink.last_seq);
	if (sink.have_seq && seq_delta != 1) {
		sink.lost += seq_delta - 1;
		if (IS_ENABLED(CONFIG_BR_SW_DIAG) && seq_delta > 1 && seq_delta < 0x8000) {
			br_ll_trace_mark(BR_LL_TRACE_RTP_GAP, seq_delta - 1, k_uptime_get_32());
		}
	}
	sink.last_seq = seq_num;
	sink.have_seq = true;
#endif
}

static struct bt_a2dp_stream_ops stream_ops = {
	.configured = sbc_stream_configured,
	.established = sbc_stream_established,
	.released = sbc_stream_released,
	.started = sbc_stream_started,
	.suspended = sbc_stream_suspended,
	.recv = sbc_stream_recv,
};

void app_a2dp_connected(struct bt_a2dp *a2dp, int err)
{
	if (err == 0) {
		default_a2dp = a2dp;
		printk("a2dp connected success\n");
	} else {
		printk("a2dp connected fail\n");
	}
}

void app_a2dp_disconnected(struct bt_a2dp *a2dp)
{
	default_a2dp = NULL;
	sink.playing = false;
	audio_out_set_active(false);
	printk("a2dp disconnected\n");
}

int app_a2dp_config_req(struct bt_a2dp *a2dp, struct bt_a2dp_ep *ep,
			struct bt_a2dp_codec_cfg *codec_cfg, struct bt_a2dp_stream **stream,
			uint8_t *rsp_err_code)
{
	*sbc_cfg.codec_config = *codec_cfg->codec_config;
	bt_a2dp_stream_cb_register(&sbc_stream, &stream_ops);
	*stream = &sbc_stream;
	*rsp_err_code = 0;
	printk("config request accepted: sbc %02x %02x bitpool %u-%u\n",
	       codec_cfg->codec_config->codec_ie[0], codec_cfg->codec_config->codec_ie[1],
	       codec_cfg->codec_config->codec_ie[2], codec_cfg->codec_config->codec_ie[3]);
	return 0;
}

static struct bt_a2dp_cb a2dp_cb = {
	.connected = app_a2dp_connected,
	.disconnected = app_a2dp_disconnected,
	.config_req = app_a2dp_config_req,
};

static void connected(struct bt_conn *conn, uint8_t err)
{
	printk("ACL connected (err %u)\n", err);
}

static void disconnected(struct bt_conn *conn, uint8_t reason)
{
	printk("ACL disconnected (reason 0x%02x)\n", reason);
}

BT_CONN_CB_DEFINE(conn_cbs) = {
	.connected = connected,
	.disconnected = disconnected,
};

static void bt_ready(int err)
{
	if (err != 0) {
		printk("Bluetooth init failed (err %d)\n", err);
		return;
	}
	printk("Bluetooth initialized\n");

	bt_sdp_register_service(&a2dp_sink_rec);
	bt_a2dp_register_ep(&sbc_sink_ep, BT_AVDTP_AUDIO, BT_AVDTP_SINK);
	bt_a2dp_register_cb(&a2dp_cb);

	err = bt_br_set_connectable(true, NULL);
	if (err != 0) {
		printk("BR/EDR set/rest connectable failed (err %d)\n", err);
		return;
	}
	err = bt_br_set_discoverable(true, false);
	if (err != 0) {
		printk("BR/EDR set discoverable failed (err %d)\n", err);
		return;
	}
	printk("BR/EDR set connectable and discoverable done\n");
}

int main(void)
{
	int err;

	printk("\n%s A2DP sink (software BR)\n", CONFIG_BOARD_TARGET);
#if defined(CONFIG_SOC_SERIES_NRF54L)
	/* the values the MDK errata checks use: id 0x1c = nRF54L15, rev 0x01 = QFAA-B00 */
	printk("54L id=%02x rev=%02x\n", *(volatile uint32_t *)0x00FFC340,
	       *(volatile uint32_t *)0x00FFC344);
#endif
#if defined(CONFIG_BR_SW_3SLOT_RX_CAPABLE)
	br_media_init(&sink.media);
	printk("SBC ep: max_bitpool=%u pkt_max=%u (l2cap_mtu=%u)\n", (unsigned int)APP_SBC_MAX_BITPOOL,
	       (unsigned int)PKT_MAX, (unsigned int)BT_L2CAP_RX_MTU);
#endif
	{
		int nf = br_sec_selftest();

		printk("SECSELFTEST failures=%d\n", nf);
	}
	if (audio_out_init() != 0) {
		printk("audio output init failed\n");
	}
	dk_buttons_init(button_handler);

	err = bt_enable(bt_ready);
	if (err != 0) {
		printk("Bluetooth init failed (err %d)\n", err);
		return 0;
	}

	int chan_div = 0;
#if defined(CONFIG_BR_SW_3SLOT_RX_CAPABLE)
	int idle_stat_div = 0;
#endif

	/* Slow UART statistics must not preempt the controller, host RX or decoder. */
	k_thread_priority_set(k_current_get(), K_PRIO_PREEMPT(DECODE_THREAD_PRIORITY + 1));
	printk("stats: thread priority %d\n", k_thread_priority_get(k_current_get()));

	for (;;) {
		k_sleep(K_SECONDS(2));
		struct sink_stats snapshot;
		uint32_t fill;
		unsigned int key = irq_lock();

		snapshot = sink;
		fill = audio_out_fill();
		irq_unlock(key);
		if (snapshot.playing) {
			int64_t ms = k_uptime_get() - snapshot.t_start;

#if defined(CONFIG_BR_SW_3SLOT_RX_CAPABLE)
			printk("A2DP: %u pkts %u frames %u bytes lost %u over %d ms (%u kbps)\n",
			       snapshot.media.pkts, snapshot.media.frames, snapshot.media.bytes,
			       snapshot.media.lost, (int)ms,
			       (uint32_t)((uint64_t)snapshot.media.bytes * 8 / (ms ? ms : 1)));
			printk("audio: fill %u/%u underruns %u blocks %u qdrop %u oversize %u "
			       "pcmdrop %u decerr %u dec_max %u us rate err %d ppm\n",
			       fill, audio_out_capacity(), audio_out_underruns(),
			       audio_out_blocks(), snapshot.media.qdrop, snapshot.media.oversize,
			       pcm_drop, dec_err, dec_max_us, rate_err);
			printk("SBC: bp %u-%u last %u flen %u mode %u pktmax %u/%u short %u dropmax %u\n",
			       snapshot.media.sbc_bp_min, snapshot.media.sbc_bp_max,
			       snapshot.media.sbc_bp_last, snapshot.media.sbc_flen_last,
			       snapshot.media.sbc_ch_mode, snapshot.media.max_pkt_len,
			       (unsigned int)PKT_MAX, snapshot.media.short_drop,
			       snapshot.media.max_drop_len);
#else
			printk("A2DP: %u pkts %u frames %u bytes lost %u over %d ms (%u kbps)\n",
			       snapshot.pkts, snapshot.frames, snapshot.bytes, snapshot.lost, (int)ms,
			       (uint32_t)((uint64_t)snapshot.bytes * 8 / (ms ? ms : 1)));
			printk("audio: fill %u/%u underruns %u blocks %u qdrop %u pcmdrop %u "
			       "decerr %u dec_max %u us rate err %d ppm\n",
			       fill, audio_out_capacity(), audio_out_underruns(),
			       audio_out_blocks(), pkt_drop, pcm_drop, dec_err, dec_max_us,
			       rate_err);
#endif
			br_ll_stats();
			if (++chan_div >= 5) {
				chan_div = 0;
				br_ll_chan_stats();
			}
		} else {
			printk("audio idle: t=%u ms blocks=%u rate error %d ppm\n",
			       (uint32_t)k_uptime_get(), audio_out_blocks(), rate_err);
#if defined(CONFIG_BR_SW_3SLOT_RX_CAPABLE)
			if (br_ll_is_connected() && ++idle_stat_div >= 5) {
				idle_stat_div = 0;
				br_ll_stats();
			}
#endif
		}
		br_ll_trace_service();
	}
	return 0;
}
