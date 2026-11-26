/*
 * Software BR link controller for the nRF52840 / nRF54L15 RADIO in Nrf_1Mbit mode.
 *
 * Slave only: inquiry scan, page scan, page response, connection state with
 * DM1/DH1/NULL/POLL packets and ARQ.
 *
 * All time critical work runs from the RADIO and TIMER interrupts (same
 * priority, never preempting each other). TXEN/RXEN are fired from TIMER
 * compare events through (D)PPI so the interrupt latency does not matter.
 * The TIMER instance (TIMER4 / TIMER10) and other SoC specifics: br_hw.h.
 */
#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/irq.h>
#include <zephyr/random/random.h>
#include <zephyr/drivers/clock_control/nrf_clock_control.h>
#include <nrfx.h>
#include <helpers/nrfx_gppi.h>
#include <hal/nrf_clock.h>
#include <hal/nrf_radio.h>
#include <hal/nrf_timer.h>
#if defined(CONFIG_SOC_SERIES_NRF54L)
#include <nrfx_power.h>
#endif
#include "br_bb.h"
#include "br_hw.h"
#include "br_ll.h"
#include "br_sec.h"

/* SoC specifics (timer instance, IRQ numbers, END/PHYEND, calibration) live in
 * br_hw.h so this file stays a single code path.
 */
#define TMR BR_TMR

#define RXBUF_LEN 48
#define RX_STATLEN 48 /* bytes after the 40 bit hardware address (DM1/DH1 + MIC) */

#define SCAN_SLICE_US 10000

/* timer compare channels */
#define CC_ADDR 0 /* captured on RADIO ADDRESS (PPI) */
#define CC_TXEN 1 /* compare -> RADIO TXEN (PPI) */
#define CC_NOW  2
#define CC_SCHED 3 /* compare -> IRQ */
#define CC_RXEN 4 /* compare -> RADIO RXEN (PPI) */

/* ------------------------------------------------------------------ */
enum ll_state {
	LL_IDLE,
	LL_SCAN,
	LL_PG_ID_TX,
	LL_PG_FHS_RX,
	LL_PG_ACK_TX,
	LL_CONN_RX,
	LL_CONN_TX,
};

struct logent {
	uint16_t code;
	uint32_t a, b;
};
#define LOGN 128
static struct logent logbuf[LOGN];
static volatile uint32_t log_w, log_r;

struct ll_stats {
	uint32_t rx_ok, rx_bad, miss, late, tx, pay_bad, mic_bad;
	uint32_t t_resp_max, t_resp_sum, t_resp_n;
	uint32_t types[16];
};
static struct ll_stats stat;

struct rx_diag_stats {
	uint32_t payloads, len_bad, crc_bad, llid_bad, queue_full, duplicates;
};
static struct rx_diag_stats rx_diag;
/* per hop channel: slots with a master packet vs. slots where nothing arrived */
static uint16_t ch_ok[79], ch_miss[79];

#if defined(CONFIG_ASSERT)
#define LL_TRACE_N 128U
#define LL_TRACE_PRE 32U
#define LL_TRACE_POST 64U
#define LL_TRACE_DM1_STREAK 64U
#define LL_TRACE_MASK (LL_TRACE_N - 1U)
BUILD_ASSERT((LL_TRACE_N & LL_TRACE_MASK) == 0);
BUILD_ASSERT(LL_TRACE_PRE + LL_TRACE_POST + 1U <= LL_TRACE_N);

enum {
	LL_TRACE_RX = 1,
	LL_TRACE_MISS,
	LL_TRACE_BADHDR,
	LL_TRACE_BADAM,
	LL_TRACE_BCAST,
	LL_TRACE_SKIP,
};

enum {
	LL_TRACE_FLOW = BIT(0),
	LL_TRACE_ARQN = BIT(1),
	LL_TRACE_SEQN = BIT(2),
	LL_TRACE_PAYLOAD = BIT(3),
	LL_TRACE_PAYLOAD_OK = BIT(4),
	LL_TRACE_DUP = BIT(5),
	LL_TRACE_CRC_BAD = BIT(6),
	LL_TRACE_LEN_BAD = BIT(7),
};

enum {
	LL_TRACE_MIC_BAD = BIT(0),
	LL_TRACE_QUEUE_FULL = BIT(1),
	LL_TRACE_LLID_BAD = BIT(2),
	LL_TRACE_TX_PENDING = BIT(3),
	LL_TRACE_TX_ACKED = BIT(4),
};

struct ll_trace_entry {
	uint32_t t_us;
	uint32_t clk;
	uint16_t response_us;
	uint8_t channel;
	uint8_t event;
	uint8_t rx_type;
	uint8_t rx_flags;
	uint8_t rx_aux;
	uint8_t rx_len;
	uint8_t rx_llid;
	uint8_t rx_seqn;
	uint8_t pending_type;
	uint8_t pending_seqn;
	uint8_t tx_status;
	uint8_t tx_type;
	uint8_t tx_flags;
	uint8_t tx_len;
	uint8_t tx_llid;
	uint8_t tx_seqn;
};

static struct ll_trace_entry ll_trace[LL_TRACE_N];
static volatile uint32_t ll_trace_write;
static volatile uint32_t ll_trace_start, ll_trace_trigger, ll_trace_end;
static volatile uint32_t ll_trace_trigger_us, ll_trace_app_ms;
static volatile uint16_t ll_trace_count, ll_trace_mark_count;
static volatile uint8_t ll_trace_reason;
static volatile uint8_t ll_trace_state;
static atomic_t ll_trace_mark_pending;
static uint32_t ll_trace_seen_mask;
static uint8_t ll_trace_dm1_streak;
static bool ll_trace_dm1_marked;

static inline void ll_trace_push(const struct ll_trace_entry *entry)
{
	if (ll_trace_state >= 2) {
		return;
	}

	uint32_t seq = ll_trace_write;

	ll_trace[seq & LL_TRACE_MASK] = *entry;
	ll_trace_write = seq + 1;

	if (ll_trace_state == 0 && atomic_get(&ll_trace_mark_pending)) {
		ll_trace_start = seq > LL_TRACE_PRE ? seq - LL_TRACE_PRE : 0;
		ll_trace_trigger = seq;
		ll_trace_end = seq + LL_TRACE_POST;
		ll_trace_trigger_us = entry->t_us;
		ll_trace_count = (uint16_t)(ll_trace_end - ll_trace_start + 1);
		ll_trace_state = 1;
		atomic_set(&ll_trace_mark_pending, 0);
	}
	if (ll_trace_state == 1 && seq >= ll_trace_end) {
		ll_trace_state = 2;
	}
}

static inline uint8_t ll_trace_rx_flags(uint8_t flow, uint8_t arqn, uint8_t seqn)
{
	return (flow ? LL_TRACE_FLOW : 0) | (arqn ? LL_TRACE_ARQN : 0) |
	       (seqn ? LL_TRACE_SEQN : 0);
}
#endif

/* Random numbers for the ISRs. sys_rand32_get() is NOT interrupt safe on every SoC:
 * on nRF54L the entropy source is the PSA/CRACEN driver, which takes a k_mutex, and
 * calling it from the RADIO ISR corrupted the kernel timeout list (MPU fault in
 * sys_clock_announce). The inquiry response back-off only needs a cheap uniform value,
 * so use xorshift32, seeded once from thread context in br_ll_init().
 */
static uint32_t isr_rng = 0x2545F491u;

static inline uint32_t isr_rand32(void)
{
	uint32_t x = isr_rng;

	x ^= x << 13;
	x ^= x >> 17;
	x ^= x << 5;
	isr_rng = x;
	return x;
}

static inline void llog(uint16_t code, uint32_t a, uint32_t b)
{
	if (code == 11) {
		stat.miss++;
		return;
	}
	if (code == 8 || code == 9 || code == 10 || code == 12) {
		return;
	}
	uint32_t w = log_w;

	logbuf[w % LOGN] = (struct logent){code, a, b};
	log_w = w + 1;
}

enum {
	L_ID_INQ = 1, L_FHS_TX, L_PAGE_ID, L_FHS_RX, L_FHS_BAD, L_CONN_UP, L_CONN_LOST,
	L_RX_PKT, L_TX_PKT, L_RX_BAD, L_MISS, L_LATE, L_RESYNC, L_DBG,
};

static struct {
	struct br_ll_cfg cfg;
	enum ll_state state;
	uint8_t scan_mask;
	bool scan_page_phase;
	uint8_t dev_sw[8], giac_sw[8];
	struct br_hop_ctx hop_giac, hop_dev;
	uint32_t n_cnt;
	uint32_t hold_until;
	uint8_t scan_x, scan_ch;
	uint32_t t0;     /* start of the ID that triggered a response */
	uint8_t pg_x;
	uint8_t pg_variant;
	uint8_t ack_variant;
	int32_t trim;
	uint32_t trim_n;
	uint32_t pg_deadline;

	/* connection */
	struct {
		bool active;
		uint8_t peer_sw[8];
		uint32_t lap;
		uint8_t uap;
		uint16_t nap;
		uint8_t am;
		struct br_hop_ctx hop;
		uint32_t clk_ref;   /* master clock (CLK27-0, multiple of 4) */
		uint32_t t_ref;     /* timer value at the start of that slot */
		uint32_t next_clk;  /* clock of the next master slot to listen to */
		uint32_t cur_clk;   /* slot of the packet being received */
		uint32_t miss;
		uint32_t sup_slots; /* supervision timeout */
		uint32_t last_good_clk;
		bool first_rx;
		bool tx_valid;      /* a payload is in flight (sent, not yet acked) */
		uint8_t tx_seqn;    /* SEQN of in-flight/next payload */
		uint8_t rx_seqn_last;
		bool rx_seqn_init;
		uint8_t arqn;
		uint8_t flow_tx;    /* FLOW bit we send */
		uint8_t peer_flow;  /* flow bit received from master */
		uint8_t last_tx_type;
		/* AES-CCM link encryption */
		bool enc_tx, enc_rx;
		struct br_aes128_ctx enc_ctx;
		uint8_t enc_iv[8];
		uint64_t tx_ctr, rx_ctr;
		uint8_t rx_stage; /* 0: wait for the headers, 1: wait for the end of the payload */
		uint8_t tx_ch;    /* hop channel of our answer, computed while the master is sending */
		bool ehdr_ok;     /* packet header already decoded at the BCMATCH stage */
		uint8_t e_am, e_type, e_flow, e_arqn, e_seqn;
		/* CCM work done ahead of the end of the packet being received */
		struct {
			bool valid;
			uint8_t len, llid, type;
			uint64_t ctr;
			struct br_ccm_pre pre;
		} rxcc;
	} c;
} ll;

/* TX queue */
struct txent {
	uint8_t llid, len, acl;
	uint8_t data[BR_ACL_MAX];
	/* AES-CCM result for the payload counter enc_ctr, computed ahead of the slot */
	volatile bool enc_ok;
	uint8_t enc_type, enc_blen;
	uint64_t enc_ctr;
	uint8_t enc_body[BR_ACL_MAX + 4];
};
#define TXQ_N 16
static struct txent txq[TXQ_N];
static volatile uint32_t txq_w, txq_r;

K_MSGQ_DEFINE(ev_q, sizeof(struct br_ll_ev), 24, 4);

static uint8_t rxbuf[RXBUF_LEN + 4];
static uint8_t txbuf[RXBUF_LEN + 8];
static uint8_t fhsbuf[RXBUF_LEN + 4];

/* ------------------------------------------------------------------ */
static inline uint32_t now_us(void)
{
	TMR->TASKS_CAPTURE[CC_NOW] = 1;
	return TMR->CC[CC_NOW];
}

static inline uint32_t clk_diff(uint32_t a, uint32_t b)
{
	/* signed difference of two 28 bit clocks */
	int32_t d = (int32_t)((a - b) << 4) >> 4;

	return (uint32_t)d;
}

static inline uint32_t clk_to_us(uint32_t clk)
{
	return (uint32_t)(((uint64_t)clk * 625) / 2);
}

/* native clock (CLKN), 28 bit */
static inline uint32_t clkn_now(void)
{
	return (uint32_t)(((uint64_t)now_us() * 2) / 625) & 0x0fffffff;
}

uint32_t br_ll_clock(void)
{
	if (!ll.c.active) {
		return clkn_now();
	}
	uint32_t t = now_us();
	int32_t dt = (int32_t)(t - ll.c.t_ref);

	return (ll.c.clk_ref + (uint32_t)(((int64_t)dt * 2) / 625)) & 0x0fffffff;
}

/* The CLOCK peripheral layout differs between nRF52 and nRF54L, so go through the
 * clock_control onoff manager. It is reference counted, which also makes this
 * coexist cleanly with the HFXO request audio_out.c already holds.
 */
static void hfclk_start(void)
{
	struct onoff_manager *mgr = z_nrf_clock_control_get_onoff(CLOCK_CONTROL_NRF_SUBSYS_HF);
	struct onoff_client cli;
	int err, res = 0;

	if (mgr == NULL) {
		printk("br_ll: no HF clock manager\n");
		return;
	}
	sys_notify_init_spinwait(&cli.notify);
	err = onoff_request(mgr, &cli);
	if (err < 0) {
		printk("br_ll: HFXO request failed %d\n", err);
		return;
	}
	do {
		err = sys_notify_fetch_result(&cli.notify, &res);
	} while (err == -EAGAIN);
	if (res) {
		printk("br_ll: HFXO start failed %d\n", res);
		return;
	}

#if NRF_ERRATA_STATIC_CHECK(54L, 20)
	/* [20] CLOCK: RADIO payload is not transmitted. NCS does not apply this
	 * workaround for us, and without it the radio simply does not send.
	 */
	if (NRF_ERRATA_DYNAMIC_CHECK(54L, 20)) {
		(void)nrfx_power_constlat_mode_request();
	}
#endif
#if NRF_ERRATA_STATIC_CHECK(54L, 39)
	/* [39] CLOCK: Device can behave erratically after XOSTART. */
	if (NRF_ERRATA_DYNAMIC_CHECK(54L, 39)) {
		nrf_clock_task_trigger(NRF_CLOCK, NRF_CLOCK_TASK_PLLSTART);
	}
#endif
}

/* ------------------------------------------------------------------ */
/* PPI on nRF52, DPPI on nRF54L -- nrfx_gppi hides the difference. All three
 * connections stay inside one domain (RADIO, TIMER10 and DPPIC10 share the radio
 * power domain on nRF54L), so no PPIB bridging is needed.
 */
static uint32_t gppi_domain;
static uint8_t ch_addr_cap; /* RADIO ADDRESS -> TIMER CAPTURE[CC_ADDR], always on */
static uint8_t ch_txen;     /* TIMER COMPARE[CC_TXEN] -> RADIO TXEN */
static uint8_t ch_rxen;     /* TIMER COMPARE[CC_RXEN] -> RADIO RXEN */

static inline void gppi_on(uint8_t ch)
{
	nrfx_gppi_channels_enable(gppi_domain, BIT(ch));
}

static inline void gppi_off(uint32_t mask)
{
	nrfx_gppi_channels_disable(gppi_domain, mask);
}

/* ------------------------------------------------------------------ */
/* radio helpers */
static void radio_stop(void)
{
	gppi_off(BIT(ch_txen) | BIT(ch_rxen));
	nrf_radio_shorts_set(NRF_RADIO, 0);
	nrf_radio_int_disable(NRF_RADIO, NRF_RADIO_INT_BCMATCH_MASK);
	nrf_radio_event_clear(NRF_RADIO, NRF_RADIO_EVENT_BCMATCH);
	if (nrf_radio_state_get(NRF_RADIO) != NRF_RADIO_STATE_DISABLED) {
		nrf_radio_event_clear(NRF_RADIO, NRF_RADIO_EVENT_DISABLED);
		nrf_radio_task_trigger(NRF_RADIO, NRF_RADIO_TASK_DISABLE);
		while (!nrf_radio_event_check(NRF_RADIO, NRF_RADIO_EVENT_DISABLED)) {
		}
	}
	nrf_radio_event_clear(NRF_RADIO, NRF_RADIO_EVENT_DISABLED);
	nrf_radio_event_clear(NRF_RADIO, BR_RADIO_EVENT_END);
	nrf_radio_event_clear(NRF_RADIO, NRF_RADIO_EVENT_ADDRESS);
	nrf_radio_event_clear(NRF_RADIO, NRF_RADIO_EVENT_READY);
}

static void radio_set_addr(const uint8_t *b)
{
	nrf_radio_base0_set(NRF_RADIO,
			    ((uint32_t)b[3] << 24) | (b[2] << 16) | (b[1] << 8) | b[0]);
	nrf_radio_prefix0_set(NRF_RADIO, b[4]);
}

static inline void radio_pcnf1(unsigned int nbytes)
{
	NRF_RADIO->PCNF1 = (nbytes << RADIO_PCNF1_STATLEN_Pos) | (nbytes << RADIO_PCNF1_MAXLEN_Pos) |
			   (4 << RADIO_PCNF1_BALEN_Pos) |
			   (RADIO_PCNF1_ENDIAN_Little << RADIO_PCNF1_ENDIAN_Pos);
}

/* configure for reception, the actual start is done by the caller */
static void radio_cfg_rx(uint8_t ch, const uint8_t *sw, uint8_t *buf, unsigned int nbytes)
{
	nrf_radio_frequency_set(NRF_RADIO, 2402 + ch);
	radio_set_addr(sw);
	radio_pcnf1(nbytes);
	nrf_radio_packetptr_set(NRF_RADIO, buf);
	nrf_radio_event_clear(NRF_RADIO, BR_RADIO_EVENT_END);
	nrf_radio_event_clear(NRF_RADIO, NRF_RADIO_EVENT_ADDRESS);
	nrf_radio_event_clear(NRF_RADIO, NRF_RADIO_EVENT_READY);
	nrf_radio_event_clear(NRF_RADIO, NRF_RADIO_EVENT_DISABLED);
	nrf_radio_shorts_set(NRF_RADIO,
			     NRF_RADIO_SHORT_READY_START_MASK | BR_RADIO_SHORT_END_DISABLE);
}

static void radio_cfg_tx(uint8_t ch, const uint8_t *sw, uint8_t *buf, unsigned int nbytes)
{
	nrf_radio_frequency_set(NRF_RADIO, 2402 + ch);
	radio_set_addr(sw);
	radio_pcnf1(nbytes);
	nrf_radio_packetptr_set(NRF_RADIO, buf);
	nrf_radio_event_clear(NRF_RADIO, BR_RADIO_EVENT_END);
	nrf_radio_event_clear(NRF_RADIO, NRF_RADIO_EVENT_ADDRESS);
	nrf_radio_event_clear(NRF_RADIO, NRF_RADIO_EVENT_READY);
	nrf_radio_event_clear(NRF_RADIO, NRF_RADIO_EVENT_DISABLED);
	nrf_radio_shorts_set(NRF_RADIO,
			     NRF_RADIO_SHORT_READY_START_MASK | BR_RADIO_SHORT_END_DISABLE);
}

/* arm TXEN at timer value t_txen */
static inline void arm_txen(uint32_t t_txen)
{
	TMR->CC[CC_TXEN] = br_cc_guard(t_txen);
	TMR->EVENTS_COMPARE[CC_TXEN] = 0;
	gppi_on(ch_txen);
}

static inline void arm_rxen(uint32_t t_rxen)
{
	TMR->CC[CC_RXEN] = br_cc_guard(t_rxen);
	TMR->EVENTS_COMPARE[CC_RXEN] = 0;
	gppi_on(ch_rxen);
}

static inline void arm_sched(uint32_t t)
{
	TMR->CC[CC_SCHED] = t;
	TMR->EVENTS_COMPARE[CC_SCHED] = 0;
	TMR->INTENSET = TIMER_INTENSET_COMPARE3_Msk;
}

static inline void disarm_sched(void)
{
	TMR->INTENCLR = TIMER_INTENCLR_COMPARE3_Msk;
	TMR->EVENTS_COMPARE[CC_SCHED] = 0;
}

/* ------------------------------------------------------------------ */
/* packet building */
static uint32_t build_pkt(uint8_t *out, const uint8_t *sw, uint8_t am, uint8_t type, uint8_t flow,
			  uint8_t arqn, uint8_t seqn, const uint8_t *pl, uint32_t pl_bytes,
			  bool fec23, uint8_t uap, uint8_t wh)
{
	uint8_t hb[4] = {0};
	uint8_t tmp[40] = {0};
	uint32_t pos = 0, hp = 0;

	/* bytes 0..2 hold the constant rest of the access code: the radio may already be
	 * reading them while the rest is still being built, so never clear them */
	memset(out + 3, 0, RXBUF_LEN - 3);
	out[0] = sw[5];
	out[1] = sw[6];
	out[2] = sw[7];
	pos = 24;
	br_bits_put(out, &pos, (sw[7] & 0x80) ? 0x5 : 0xA, 4);

	uint32_t h10 = (am & 7) | ((type & 0xf) << 3) | ((flow & 1) << 7) | ((arqn & 1) << 8) |
		       ((seqn & 1) << 9);
	uint8_t hec = br_hec(h10, uap);

	br_bits_put(hb, &hp, h10, 10);
	for (int k = 7; k >= 0; k--) {
		br_bits_put(hb, &hp, (hec >> k) & 1, 1);
	}
	br_whiten(hb, 0, 18, wh, 0);
	br_fec13_put(out, &pos, hb, 0, 18);

	if (pl_bytes) {
		memcpy(tmp, pl, pl_bytes);
		uint16_t crc = br_crc16(tmp, pl_bytes * 8, uap);
		uint32_t cp = pl_bytes * 8;

		for (int k = 15; k >= 0; k--) {
			br_bits_put(tmp, &cp, (crc >> k) & 1, 1);
		}
		uint32_t nb = pl_bytes * 8 + 16;

		br_whiten(tmp, 0, nb, wh, 18);
		if (fec23) {
			br_fec23_put(out, &pos, tmp, nb);
		} else {
			br_bits_copy(out, pos, tmp, 0, nb);
			pos += nb;
		}
	}
	return pos;
}

/* ------------------------------------------------------------------ */
/* header decode */
struct hdr {
	uint8_t am, type, flow, arqn, seqn;
};

static bool hdr_decode(const uint8_t *rx, uint8_t wh, uint8_t uap, struct hdr *h)
{
	uint8_t hb[4] = {0};
	uint32_t v = br_fec13_get(rx, 28, 18), p = 0;

	br_bits_put(hb, &p, v, 18);
	br_whiten(hb, 0, 18, wh, 0);
	uint32_t h10 = br_bits_get(hb, 0, 10);
	uint8_t hec = 0;

	for (int j = 0; j < 8; j++) {
		hec = (hec << 1) | br_bits_get(hb, 10 + j, 1);
	}
	if (br_hec(h10, uap) != hec) {
		return false;
	}
	h->am = h10 & 7;
	h->type = (h10 >> 3) & 0xf;
	h->flow = (h10 >> 7) & 1;
	h->arqn = (h10 >> 8) & 1;
	h->seqn = (h10 >> 9) & 1;
	return true;
}

/* ------------------------------------------------------------------ */
/* scanning */
static void scan_start_rx(void);

static void scan_arm_slice(void)
{
	arm_sched((now_us() / SCAN_SLICE_US + 1) * SCAN_SLICE_US);
}

static void scan_start_rx(void)
{
	uint32_t clkn = clkn_now();
	bool inq = (ll.scan_mask & 1), pg = (ll.scan_mask & 2);
	uint32_t slice = now_us() / SCAN_SLICE_US;

	if (inq && pg) {
		ll.scan_page_phase = slice & 1;
	} else {
		ll.scan_page_phase = pg;
	}
	radio_stop();
	if (!inq && !pg) {
		ll.state = LL_IDLE;
		return;
	}
	if (ll.scan_page_phase) {
		ll.scan_x = (clkn >> 12) & 0x1f;
		ll.scan_ch = br_hop_basic(&ll.hop_dev, ll.scan_x, 0);
		radio_cfg_rx(ll.scan_ch, ll.dev_sw, rxbuf, 3);
	} else {
		ll.scan_x = ((clkn >> 12) + ll.n_cnt) & 0x1f;
		ll.scan_ch = br_hop_basic(&ll.hop_giac, ll.scan_x, 0);
		radio_cfg_rx(ll.scan_ch, ll.giac_sw, rxbuf, 3);
	}
	nrf_radio_shorts_set(NRF_RADIO, NRF_RADIO_SHORT_READY_START_MASK | BR_RADIO_SHORT_END_START);
	nrf_radio_int_enable(NRF_RADIO, BR_RADIO_INT_END_MASK | NRF_RADIO_INT_DISABLED_MASK);
	nrf_radio_task_trigger(NRF_RADIO, NRF_RADIO_TASK_RXEN);
	ll.state = LL_SCAN;
	scan_arm_slice();
}

/* send an ID packet (no header) at timer time t_air on channel ch */
static bool tx_id_at(uint32_t t_air, uint8_t ch, const uint8_t *sw)
{
	radio_stop();
	txbuf[0] = sw[5];
	txbuf[1] = sw[6];
	txbuf[2] = sw[7];
	radio_cfg_tx(ch, sw, txbuf, 3);
	uint32_t n = now_us();

	if ((int32_t)(t_air - TX_RAMP_US - n) < 4) {
		llog(L_LATE, t_air - TX_RAMP_US, n);
		return false;
	}
	arm_txen(t_air - TX_RAMP_US + ll.trim);
	return true;
}

static void conn_start(const struct br_fhs *f, uint32_t t_fhs_start);

static void scan_handle_end(void)
{
	uint32_t t_addr = TMR->CC[CC_ADDR];
	const uint8_t *sw = ll.scan_page_phase ? ll.dev_sw : ll.giac_sw;

	nrf_radio_event_clear(NRF_RADIO, NRF_RADIO_EVENT_ADDRESS);
	if (rxbuf[0] != sw[5] || rxbuf[1] != sw[6] || rxbuf[2] != sw[7]) {
		return;
	}
	uint32_t t0 = t_addr - RX_ADDR_OFS_US;

	if (!ll.scan_page_phase) {
		if ((int32_t)(now_us() - ll.hold_until) < 0) {
			return;
		}
		/* inquiry response: FHS 625 us after the ID */
		struct br_fhs f = {
			.lap = ll.cfg.lap, .uap = ll.cfg.uap, .nap = ll.cfg.nap, .cod = ll.cfg.cod,
			.am_addr = 0, .page_scan_mode = 0, .sr = 0, .sp = 2, .eir = false,
		};
		uint32_t clk_tx = (uint32_t)(((uint64_t)(t0 + 625) * 2) / 625);
		uint8_t x = ll.scan_x;

		f.clk27_2 = (clk_tx >> 2) & 0x3ffffff;
		uint32_t bits = br_build_fhs(fhsbuf, &f, BR_GIAC_LAP, 0x00, br_wh_state_x(x >> 0), 0);
		uint8_t ch = br_hop_basic(&ll.hop_giac, x, 1);

		radio_stop();
		radio_cfg_tx(ch, ll.giac_sw, fhsbuf, (bits + 7) / 8);
		uint32_t t_txen = t0 + 625 - TX_RAMP_US;

		if ((int32_t)(t_txen - now_us()) < 5) {
			llog(L_LATE, t_txen, now_us());
			scan_start_rx();
			return;
		}
		arm_txen(t_txen);
		ll.state = LL_PG_ID_TX; /* reuse: TX done -> back to scan */
		ll.pg_variant = 0xff;   /* marks inquiry response */
		nrf_radio_int_enable(NRF_RADIO, NRF_RADIO_INT_DISABLED_MASK);
		llog(L_ID_INQ, x, ch);
		return;
	}

	/* page ID with our DAC */
	ll.t0 = t0;
	ll.trim = 0;
	ll.pg_x = ll.scan_x;
	ll.pg_variant = 0;
	llog(L_PAGE_ID, ll.scan_x, (uint32_t)ll.trim + 100);
	if (!tx_id_at(t0 + 625, br_hop_basic(&ll.hop_dev, ll.pg_x, 1), ll.dev_sw)) {
		scan_start_rx();
		return;
	}
	ll.state = LL_PG_ID_TX;
	ll.pg_deadline = t0 + 625 + 3000;
	nrf_radio_int_enable(NRF_RADIO, NRF_RADIO_INT_DISABLED_MASK);
	disarm_sched();
	arm_sched(ll.pg_deadline);
}

static void pg_fhs_rx_start(void)
{
	uint8_t x_fhs = (ll.pg_x + 1) & 0x1f;

	radio_stop();
	memset(rxbuf, 0, sizeof(rxbuf));
	radio_cfg_rx(br_hop_basic(&ll.hop_dev, x_fhs, 0), ll.dev_sw, rxbuf, RX_STATLEN);
	nrf_radio_shorts_set(NRF_RADIO, NRF_RADIO_SHORT_READY_START_MASK | BR_RADIO_SHORT_END_DISABLE);
	nrf_radio_int_enable(NRF_RADIO, BR_RADIO_INT_END_MASK | NRF_RADIO_INT_DISABLED_MASK);
	nrf_radio_task_trigger(NRF_RADIO, NRF_RADIO_TASK_RXEN);
	ll.state = LL_PG_FHS_RX;
}

static void pg_fhs_done(void)
{
	uint32_t t_addr = TMR->CC[CC_ADDR];
	uint32_t t_start = t_addr - RX_ADDR_OFS_US;
	uint8_t x_fhs = (ll.pg_x + 1) & 0x1f;
	struct hdr h;

	if (rxbuf[0] != ll.dev_sw[5] || rxbuf[1] != ll.dev_sw[6] || rxbuf[2] != ll.dev_sw[7]) {
		llog(L_FHS_BAD, 1, 0);
		scan_start_rx();
		return;
	}
	if (!hdr_decode(rxbuf, br_wh_state_x(x_fhs), ll.cfg.uap, &h) || h.type != BR_FHS) {
		llog(L_FHS_BAD, 2, 0);
		scan_start_rx();
		return;
	}
	/* The header is valid: acknowledge right away (the ID has to go out 625 us
	 * after the FHS started), validate the payload while it is on its way. */
	uint8_t xa = x_fhs;

	if (!tx_id_at(t_start + 625, br_hop_basic(&ll.hop_dev, xa, 1), ll.dev_sw)) {
		scan_start_rx();
		return;
	}
	ll.state = LL_PG_ACK_TX;
	nrf_radio_int_enable(NRF_RADIO, NRF_RADIO_INT_DISABLED_MASK);
	disarm_sched();

	uint8_t pl[24] = {0};
	uint8_t tmp[24] = {0};

	br_fec23_get(tmp, rxbuf, 28 + 54, 16);
	memcpy(pl, tmp, 20);
	br_whiten(pl, 0, 160, br_wh_state_x(x_fhs), 18);
	uint16_t crc = br_crc16(pl, 144, ll.cfg.uap);
	uint16_t rcv = 0;

	for (int j = 0; j < 16; j++) {
		rcv = (rcv << 1) | br_bits_get(pl, 144 + j, 1);
	}
	if (crc != rcv) {
		llog(L_FHS_BAD, 3, crc);
		gppi_off(BIT(ch_txen));
		scan_start_rx();
		return;
	}
	struct br_fhs f;

	br_parse_fhs(pl, &f);
	llog(L_FHS_RX, f.lap, ll.trim + 100);
	conn_start(&f, t_start);
}

/* ------------------------------------------------------------------ */
/* connection state */
static void conn_arm_rx(void);

static inline uint32_t conn_slot_time(uint32_t clk)
{
	return ll.c.t_ref + (uint32_t)((int32_t)clk_diff(clk, ll.c.clk_ref) * 625 / 2);
}

static void conn_start(const struct br_fhs *f, uint32_t t_fhs_start)
{
	memset(&ll.c, 0, sizeof(ll.c));
	ll.c.lap = f->lap;
	ll.c.uap = f->uap;
	ll.c.nap = f->nap;
	ll.c.am = f->am_addr;
	uint64_t sw = br_syncword(f->lap);

	for (int i = 0; i < 8; i++) {
		ll.c.peer_sw[i] = (sw >> (8 * i)) & 0xff;
	}
	br_hop_init(&ll.c.hop, f->lap, f->uap);
	ll.c.clk_ref = (f->clk27_2 << 2) & 0x0fffffff;
	ll.c.t_ref = t_fhs_start;
	ll.c.next_clk = (ll.c.clk_ref + 4) & 0x0fffffff;
	ll.c.last_good_clk = ll.c.clk_ref;
	ll.c.sup_slots = 12800;
	ll.c.first_rx = true;
	ll.c.arqn = 1;
	ll.c.tx_seqn = 1;
	ll.c.flow_tx = 1;
	ll.c.rx_seqn_init = false;
	ll.c.active = true;

	struct br_ll_ev ev = {.type = BR_EV_CONNECTED, .am_addr = f->am_addr};

	ev.peer[0] = f->lap & 0xff;
	ev.peer[1] = (f->lap >> 8) & 0xff;
	ev.peer[2] = (f->lap >> 16) & 0xff;
	ev.peer[3] = f->uap;
	ev.peer[4] = f->nap & 0xff;
	ev.peer[5] = f->nap >> 8;
	k_msgq_put(&ev_q, &ev, K_NO_WAIT);
}

static void conn_lost(uint8_t reason)
{
	struct br_ll_ev ev = {.type = BR_EV_DISCONNECTED, .reason = reason};

	ll.c.active = false;
#if defined(CONFIG_ASSERT)
	ll_trace_dm1_streak = 0;
#endif
	llog(L_CONN_LOST, reason, 0);
	k_msgq_put(&ev_q, &ev, K_NO_WAIT);
	txq_r = txq_w;
	scan_start_rx();
}

static void conn_advance(uint32_t slots_clk)
{
	ll.c.next_clk = (ll.c.next_clk + slots_clk) & 0x0fffffff;
}

static void conn_arm_rx(void)
{
	uint32_t t, early;
	uint32_t now = now_us();

	for (;;) {
		t = conn_slot_time(ll.c.next_clk);
		/* Keep early + arm_sched well below 1250 us so >20 ms silences do not skip slots. */
		early = RX_RAMP_US + RX_GUARD_US + (ll.c.miss > 4 ? 100 : 0) + (ll.c.miss > 16 ? 200 : 0);
		if ((int32_t)(t - early - now) > 20) {
			break;
		}
#if defined(CONFIG_ASSERT)
		struct ll_trace_entry trace = {
			.t_us = now,
			.clk = ll.c.next_clk,
			.channel = br_hop_conn(&ll.c.hop, ll.c.next_clk) % 79,
			.event = LL_TRACE_SKIP,
			.rx_type = 0xff,
			.pending_type = ll.c.last_tx_type,
			.pending_seqn = ll.c.tx_seqn,
			.rx_aux = ll.c.tx_valid ? LL_TRACE_TX_PENDING : 0,
		};

		ll_trace_push(&trace);
#endif
		conn_advance(4);
		ll.c.miss++;
	}
	uint8_t ch = br_hop_conn(&ll.c.hop, ll.c.next_clk);

	ll.c.tx_ch = br_hop_conn(&ll.c.hop, (ll.c.next_clk + 2) & 0x0fffffff);
	ll.c.ehdr_ok = false;
	radio_stop();
	radio_cfg_rx(ch, ll.c.peer_sw, rxbuf, RX_STATLEN);
	nrf_radio_int_enable(NRF_RADIO, BR_RADIO_INT_END_MASK | NRF_RADIO_INT_DISABLED_MASK);
	if (ll.c.enc_rx) {
		/* fires once the packet header and the payload header have arrived */
		nrf_radio_bcc_set(NRF_RADIO, 28 + 54 + 8 + 8);
		nrf_radio_shorts_enable(NRF_RADIO, NRF_RADIO_SHORT_ADDRESS_BCSTART_MASK);
		nrf_radio_int_enable(NRF_RADIO, NRF_RADIO_INT_BCMATCH_MASK);
	}
	ll.c.rxcc.valid = false;
	ll.c.rx_stage = 0;
	arm_rxen(t - early);
	ll.c.cur_clk = ll.c.next_clk;
	arm_sched(t + 150 + (ll.c.miss > 4 ? 100 : 0) + (ll.c.miss > 16 ? 200 : 0));
	ll.state = LL_CONN_RX;
}

static bool txq_peek(struct txent **e)
{
	if (txq_r == txq_w) {
		return false;
	}
	*e = &txq[txq_r % TXQ_N];
	return true;
}

/* Encrypt an entry for payload counter ctr. Too slow for the response window, so it is
 * done in advance: when the entry reaches the head of the queue (thread) or during the
 * idle part of a slot (ISR). The counter only changes when the entry is acknowledged. */
static void txent_encrypt(struct txent *e, uint64_t ctr)
{
	struct br_ccm_params cp = {
		.iv = {0}, .payload_counter = ctr, .direction = 1,
		.zero_len_cont = false, .llid = e->llid,
	};
	/* the payload header length excludes the MIC, so the type depends on len alone */
	uint8_t body = e->len + 4; /* ciphertext || MIC */
	uint8_t type = e->len <= 17 ? BR_DM1 : BR_DH1;

	memcpy(cp.iv, ll.c.enc_iv, 8);
	cp.pkt_hdr_lsb = (ll.c.am & 7) | (type << 3);
	e->enc_ok = false;
	br_ccm_encrypt_ctx(&ll.c.enc_ctx, &cp, e->data, e->len, e->enc_body);
	e->enc_type = type;
	e->enc_blen = body;
	e->enc_ctr = ctr;
	e->enc_ok = true;
}

static inline bool txent_enc_ready(const struct txent *e)
{
	return e->enc_ok && e->enc_ctr == ll.c.tx_ctr;
}


static void enc_prep_head(void)
{
	struct txent *e;

	if (ll.c.enc_tx && txq_peek(&e) && !txent_enc_ready(e)) {
		txent_encrypt(e, ll.c.tx_ctr);
	}
}

/* Decode the payload of a DM1/DH1 packet. Returns true when the CRC (and the MIC
 * when encryption is on) is valid. On success *llid/*len/pl describe the body. */
static bool rx_payload(const struct hdr *h, uint32_t clk, uint8_t *pl, uint8_t *llid, uint8_t *len)
{
	uint8_t tmp[40] = {0};
	uint8_t maxl = h->type == BR_DM1 ? 17 : 27;
	/* the length field excludes the MIC, which sits between the body and the CRC */
	uint8_t mic = ll.c.enc_rx ? 4 : 0;

	if (h->type == BR_DM1) {
		/* blocks beyond the payload are noise: rely on the CRC only */
		(void)br_fec23_get(tmp, rxbuf, 82, mic ? 20 : 16);
		memcpy(pl, tmp, mic ? 25 : 20);
	} else {
		br_bits_copy(pl, 0, rxbuf, 82, mic ? 272 : 240);
	}
	br_whiten(pl, 0, h->type == BR_DH1 ? (mic ? 272 : 240) : (mic ? 200 : 160), br_wh_state_clk(clk), 18);

	uint8_t phdr = pl[0];
	uint8_t l = phdr >> 3;

	if (l > maxl) {
		if (IS_ENABLED(CONFIG_ASSERT)) {
			rx_diag.len_bad++;
		}
		return false;
	}
	uint16_t crc = br_crc16(pl, 8 * (1 + l + mic), ll.c.uap);
	uint16_t rcv = 0;

	for (int j = 0; j < 16; j++) {
		rcv = (rcv << 1) | br_bits_get(pl, 8 * (1 + l + mic) + j, 1);
	}
	if (crc != rcv) {
		if (IS_ENABLED(CONFIG_ASSERT)) {
			rx_diag.crc_bad++;
		}
		return false;
	}
	*llid = phdr & 3;
	*len = l;
	return true;
}


/* Called when the headers of an encrypted-link packet are in: do the part of the
 * AES-CCM check that does not need the ciphertext while the payload is still on the air. */
static void conn_rx_early(void)
{
	uint32_t clk = ll.c.cur_clk;
	struct hdr h;
	uint8_t p0[4] = {0};

	ll.c.rxcc.valid = false;
	ll.c.rx_stage = 0;
	if (!ll.c.enc_rx || rxbuf[0] != ll.c.peer_sw[5] || rxbuf[1] != ll.c.peer_sw[6] ||
	    rxbuf[2] != ll.c.peer_sw[7] || !hdr_decode(rxbuf, br_wh_state_clk(clk), ll.c.uap, &h)) {
		return;
	}
	ll.c.e_am = h.am;
	ll.c.e_type = h.type;
	ll.c.e_flow = h.flow;
	ll.c.e_arqn = h.arqn;
	ll.c.e_seqn = h.seqn;
	ll.c.ehdr_ok = true;
	if (h.am != ll.c.am || (h.type != BR_DM1 && h.type != BR_DH1) ||
	    (ll.c.rx_seqn_init && h.seqn == ll.c.rx_seqn_last)) {
		return;
	}
	br_bits_copy(p0, 0, rxbuf, 82, 8);
	br_whiten(p0, 0, 8, br_wh_state_clk(clk), 18);

	uint8_t l = p0[0] >> 3, llid = p0[0] & 3;

	if (l > (h.type == BR_DM1 ? 17 : 27) || llid == 0) {
		return;
	}
	struct br_ccm_params cp = {
		.iv = {0}, .payload_counter = ll.c.rx_ctr, .direction = 0,
		.zero_len_cont = (llid == 1 && l == 0),
		.pkt_hdr_lsb = (h.am & 7) | (h.type << 3), .llid = llid,
	};

	memcpy(cp.iv, ll.c.enc_iv, 8);
	br_ccm_dec_prepare(&ll.c.enc_ctx, &cp, l, &ll.c.rxcc.pre);
	ll.c.rxcc.len = l;
	ll.c.rxcc.llid = llid;
	ll.c.rxcc.type = h.type;
	ll.c.rxcc.ctr = ll.c.rx_ctr;
	ll.c.rxcc.valid = true;

	/* the payload length is known now: have the packet handled right where it ends
	 * instead of at the end of the fixed receive window */
	uint32_t pbits = 8 * (1 + l + 4 + 2);
	uint32_t nb = 82 + (h.type == BR_DM1 ? ((pbits + 9) / 10) * 15 : pbits);
	uint32_t bcc = ((nb + 7) / 8) * 8 + 2;

	if (bcc < 8 * RX_STATLEN) {
		nrf_radio_bcc_set(NRF_RADIO, bcc);
		ll.c.rx_stage = 1;
	}
}


static void conn_rx_done(void)
{
	uint32_t t_addr = TMR->CC[CC_ADDR];
	uint32_t t_start = t_addr - RX_ADDR_OFS_US;
	uint32_t clk = ll.c.cur_clk;
	struct hdr h;
	bool addr_ok = rxbuf[0] == ll.c.peer_sw[5] && rxbuf[1] == ll.c.peer_sw[6] &&
		       rxbuf[2] == ll.c.peer_sw[7];

	disarm_sched();
	if (addr_ok && ll.c.ehdr_ok) {
		/* decoded from the same bits while the payload was still arriving */
		h.am = ll.c.e_am;
		h.type = ll.c.e_type;
		h.flow = ll.c.e_flow;
		h.arqn = ll.c.e_arqn;
		h.seqn = ll.c.e_seqn;
	} else if (!addr_ok || !hdr_decode(rxbuf, br_wh_state_clk(clk), ll.c.uap, &h)) {
		stat.rx_bad++;
		ll.c.miss++;
#if defined(CONFIG_ASSERT)
		struct ll_trace_entry trace = {
			.t_us = t_start,
			.clk = clk,
			.channel = br_hop_conn(&ll.c.hop, clk) % 79,
			.event = LL_TRACE_BADHDR,
			.rx_type = 0xff,
			.pending_type = ll.c.last_tx_type,
			.pending_seqn = ll.c.tx_seqn,
			.rx_aux = ll.c.tx_valid ? LL_TRACE_TX_PENDING : 0,
		};

		ll_trace_push(&trace);
#endif
		conn_advance(4);
		goto next;
	}
	if (h.am != ll.c.am && h.am != 0) {
#if defined(CONFIG_ASSERT)
		struct ll_trace_entry trace = {
			.t_us = t_start,
			.clk = clk,
			.channel = br_hop_conn(&ll.c.hop, clk) % 79,
			.event = LL_TRACE_BADAM,
			.rx_type = h.type,
			.rx_flags = ll_trace_rx_flags(h.flow, h.arqn, h.seqn),
			.pending_type = ll.c.last_tx_type,
			.pending_seqn = ll.c.tx_seqn,
			.rx_aux = ll.c.tx_valid ? LL_TRACE_TX_PENDING : 0,
		};

		ll_trace_push(&trace);
#endif
		conn_advance(4);
		ll.c.miss++;
		goto next;
	}
	/* resynchronise on the master's packet */
	ll.c.t_ref = t_start;
	ll.c.clk_ref = clk;
	ll.c.miss = 0;
	ll.c.last_good_clk = clk;
	ll.c.first_rx = false;
	stat.rx_ok++;
	uint8_t rx_ch = br_hop_conn(&ll.c.hop, ll.c.cur_clk) % 79;

	ch_ok[rx_ch]++;
	stat.types[h.type & 15]++;
#if defined(CONFIG_ASSERT)
	if (h.type == BR_DH1) {
		ll_trace_dm1_streak = 0;
	} else if (h.type == BR_DM1 && ll_trace_dm1_streak < LL_TRACE_DM1_STREAK) {
		ll_trace_dm1_streak++;
	}
	if (ll_trace_dm1_streak == LL_TRACE_DM1_STREAK && !ll_trace_dm1_marked) {
		ll_trace_dm1_marked =
			br_ll_trace_mark(BR_LL_TRACE_DM1_STREAK, LL_TRACE_DM1_STREAK, 0);
	}
#endif

	/* ---- acknowledgement of our payload ---- */
#if defined(CONFIG_ASSERT)
	bool trace_tx_pending = ll.c.tx_valid;
	uint8_t trace_pending_type = ll.c.last_tx_type;
	uint8_t trace_pending_seqn = ll.c.tx_seqn;
#endif
	if (ll.c.tx_valid && h.arqn) {
		ll.c.tx_valid = false;
		ll.c.tx_seqn ^= 1;
		if (ll.c.enc_tx) {
			ll.c.tx_ctr++;
		}
		if (txq_r != txq_w) {
			if (txq[txq_r % TXQ_N].acl) {
				struct br_ll_ev dev = {.type = BR_EV_TX_DONE};

				k_msgq_put(&ev_q, &dev, K_NO_WAIT);
			}
			txq_r++;
		}
	}
	ll.c.peer_flow = h.flow;

	/* ---- payload ---- */
#if defined(CONFIG_ASSERT)
	struct ll_trace_entry trace = {
		.t_us = t_start,
		.clk = clk,
		.channel = rx_ch,
		.event = LL_TRACE_RX,
		.rx_type = h.type,
		.rx_flags = ll_trace_rx_flags(h.flow, h.arqn, h.seqn),
		.pending_type = trace_pending_type,
		.pending_seqn = trace_pending_seqn,
		.rx_aux = trace_tx_pending ? LL_TRACE_TX_PENDING : 0,
	};
	if (trace_tx_pending && h.arqn) {
		trace.rx_aux |= LL_TRACE_TX_ACKED;
	}
#endif
	if (h.type == BR_DM1 || h.type == BR_DH1) {
		uint8_t pl[40] = {0};
		uint8_t llid = 0, len = 0;
#if defined(CONFIG_ASSERT)
		uint32_t len_bad_before = rx_diag.len_bad;
		uint32_t crc_bad_before = rx_diag.crc_bad;
		bool trace_mic_bad = false;
		bool trace_queue_full = false;
		bool trace_llid_bad = false;
#endif
		bool ok = rx_payload(&h, clk, pl, &llid, &len);
		bool dup = ll.c.rx_seqn_init && h.seqn == ll.c.rx_seqn_last;

#if defined(CONFIG_ASSERT)
		trace.rx_flags |= LL_TRACE_PAYLOAD;
		trace.rx_len = len;
		trace.rx_llid = llid;
		if (dup) {
			trace.rx_flags |= LL_TRACE_DUP;
		}
		if (rx_diag.len_bad != len_bad_before) {
			trace.rx_flags |= LL_TRACE_LEN_BAD;
		}
		if (rx_diag.crc_bad != crc_bad_before) {
			trace.rx_flags |= LL_TRACE_CRC_BAD;
		}
#endif
		if (IS_ENABLED(CONFIG_ASSERT)) {
			rx_diag.payloads++;
			if (ok && dup) {
				rx_diag.duplicates++;
			}
		}
		if (ok && !dup && llid == 0) {
			if (IS_ENABLED(CONFIG_ASSERT)) {
				rx_diag.llid_bad++;
			}
#if defined(CONFIG_ASSERT)
			trace_llid_bad = true;
#endif
			ok = false; /* undefined logical channel */
		}
		if (ok && !dup && ll.c.enc_rx) {
			/* ciphertext (len bytes, the length field excludes the MIC) || 4 byte MIC */
			struct br_ccm_params cp = {
				.iv = {0}, .payload_counter = ll.c.rx_ctr,
				.direction = 0,
				.zero_len_cont = (llid == 1 && len == 0),
				.pkt_hdr_lsb = (h.am & 7) | (h.type << 3), .llid = llid,
			};
			uint8_t body[32];

			memcpy(cp.iv, ll.c.enc_iv, 8);
			if (ll.c.rxcc.valid && ll.c.rxcc.len == len && ll.c.rxcc.llid == llid &&
			    ll.c.rxcc.type == h.type && ll.c.rxcc.ctr == ll.c.rx_ctr) {
				ok = br_ccm_dec_finish(&ll.c.enc_ctx, &ll.c.rxcc.pre, pl + 1, len, body);
			} else {
				ok = br_ccm_decrypt_ctx(&ll.c.enc_ctx, &cp, pl + 1, len, body);
			}
			ll.c.rxcc.valid = false;
			if (ok) {
				memcpy(pl + 1, body, len);
			} else {
				stat.mic_bad++;
#if defined(CONFIG_ASSERT)
				trace_mic_bad = true;
#endif
			}
		}
		if (ok && !dup) {
			if (k_msgq_num_free_get(&ev_q) == 0) {
				if (IS_ENABLED(CONFIG_ASSERT)) {
					rx_diag.queue_full++;
				}
#if defined(CONFIG_ASSERT)
				trace_queue_full = true;
#endif
				ok = false; /* no room: NAK */
			} else {
				struct br_ll_ev ev = {.type = BR_EV_RX, .llid = llid, .len = len};

				memcpy(ev.data, pl + 1, len);
				k_msgq_put(&ev_q, &ev, K_NO_WAIT);
				ll.c.rx_seqn_last = h.seqn;
				ll.c.rx_seqn_init = true;
				if (ll.c.enc_rx) {
					ll.c.rx_ctr++;
				}
			}
		}
#if defined(CONFIG_ASSERT)
		if (ok) {
			trace.rx_flags |= LL_TRACE_PAYLOAD_OK;
		}
		if (trace_mic_bad) {
			trace.rx_aux |= LL_TRACE_MIC_BAD;
		}
		if (trace_queue_full) {
			trace.rx_aux |= LL_TRACE_QUEUE_FULL;
		}
		if (trace_llid_bad) {
			trace.rx_aux |= LL_TRACE_LLID_BAD;
		}
#endif
		ll.c.arqn = ok ? 1 : 0;
		if (!ok) {
			stat.pay_bad++;
		}
	} else if (h.type != BR_POLL && h.type != BR_NULL) {
		/* unsupported type (multi-slot, EDR, ...) */
		ll.c.arqn = 0;
	}

	/* ---- response ---- */
	{
		struct txent *e = NULL;
		uint8_t rtype = BR_NULL;
		uint8_t pb[40];
		uint32_t pbytes = 0;
		uint32_t rclk = (clk + 2) & 0x0fffffff;

		/* a master packet addressed to AM 0 (broadcast) gets no answer */
		if (h.am == 0) {
#if defined(CONFIG_ASSERT)
			trace.event = LL_TRACE_BCAST;
			ll_trace_push(&trace);
#endif
			conn_advance(4);
			goto next;
		}
		if (ll.c.peer_flow && txq_peek(&e) && (!ll.c.enc_tx || txent_enc_ready(e))) {
			uint8_t body = e->len;

			pb[0] = (e->llid & 3) | (1 << 2);
			if (ll.c.enc_tx) {
				body = e->enc_blen;
				rtype = e->enc_type;
				memcpy(pb + 1, e->enc_body, body);
			} else {
				rtype = e->len <= 17 ? BR_DM1 : BR_DH1;
				memcpy(pb + 1, e->data, e->len);
			}
			pb[0] |= e->len << 3; /* the length field never counts the MIC */
			pbytes = 1 + body;
			ll.c.last_tx_type = rtype;
			ll.c.tx_valid = true;
		} else if (ll.c.tx_valid) {
			/* should not happen: in flight entry vanished */
			ll.c.tx_valid = false;
		}
		/* the length is all the radio needs now, the bits themselves are only read
		 * from txbuf once the transmission has started, so they are built after the
		 * transmitter has been armed */
		uint32_t pnb = pbytes * 8 + 16;
		uint32_t bits = 82 + (pbytes ? (rtype == BR_DM1 ? ((pnb + 9) / 10) * 15 : pnb) : 0);

		radio_stop();
		radio_cfg_tx(ll.c.tx_ch, ll.c.peer_sw, txbuf, (bits + 7) / 8);
		nrf_radio_int_enable(NRF_RADIO, NRF_RADIO_INT_DISABLED_MASK);
		uint32_t t_txen = t_start + 625 - TX_RAMP_US;
		uint32_t t_now = now_us();


		stat.t_resp_sum += t_now - t_start;
		stat.t_resp_n++;
		if (t_now - t_start > stat.t_resp_max) {
			stat.t_resp_max = t_now - t_start;
		}
#if defined(CONFIG_ASSERT)
		trace.response_us = (uint16_t)(t_now - t_start);
		trace.tx_type = rtype;
		trace.tx_flags = (ll.c.flow_tx ? LL_TRACE_FLOW : 0) |
				 (ll.c.arqn ? LL_TRACE_ARQN : 0) |
				 (ll.c.tx_seqn ? LL_TRACE_SEQN : 0);
		trace.tx_len = e ? e->len : 0;
		trace.tx_llid = e ? e->llid : 0;
		trace.tx_seqn = ll.c.tx_seqn;
#endif
		if ((int32_t)(t_txen - t_now) < 5) {
			stat.late++;
#if defined(CONFIG_ASSERT)
			trace.tx_status = 2;
			ll_trace_push(&trace);
#endif
			conn_advance(4);
			goto next;
		}
		arm_txen(t_txen);
		ll.state = LL_CONN_TX;
		stat.tx++;
#if defined(CONFIG_ASSERT)
		trace.tx_status = 1;
		ll_trace_push(&trace);
#endif
		conn_advance(4);
		(void)build_pkt(txbuf, ll.c.peer_sw, ll.c.am, rtype, ll.c.flow_tx, ll.c.arqn, ll.c.tx_seqn, pb,
				pbytes, rtype == BR_DM1, ll.c.uap, br_wh_state_clk(rclk));
		enc_prep_head(); /* while our packet is on the air */
		return;
	}
next:
	enc_prep_head();
	if (clk_diff(ll.c.next_clk, ll.c.last_good_clk) / 2 > ll.c.sup_slots) {
		conn_lost(0x08);
		return;
	}
	conn_arm_rx();
}

/* ------------------------------------------------------------------ */
void radio_isr(const void *arg)
{
	ARG_UNUSED(arg);

	switch (ll.state) {
	case LL_SCAN:
		if (nrf_radio_event_check(NRF_RADIO, BR_RADIO_EVENT_END)) {
			nrf_radio_event_clear(NRF_RADIO, BR_RADIO_EVENT_END);
			scan_handle_end();
		}
		nrf_radio_event_clear(NRF_RADIO, NRF_RADIO_EVENT_DISABLED);
		break;
	case LL_PG_ID_TX:
		if (nrf_radio_event_check(NRF_RADIO, NRF_RADIO_EVENT_DISABLED)) {
			nrf_radio_event_clear(NRF_RADIO, NRF_RADIO_EVENT_DISABLED);
			gppi_off(BIT(ch_txen));
			if (ll.pg_variant == 0xff) {
				ll.n_cnt++;
				ll.hold_until = now_us() + (1 + isr_rand32() % 1023) * 625;
				scan_start_rx();
			} else {
				llog(L_DBG, now_us() - ll.t0, 1);
				pg_fhs_rx_start();
			}
		}
		break;
	case LL_PG_FHS_RX:
		if (nrf_radio_event_check(NRF_RADIO, BR_RADIO_EVENT_END)) {
			nrf_radio_event_clear(NRF_RADIO, BR_RADIO_EVENT_END);
			pg_fhs_done();
		}
		break;
	case LL_PG_ACK_TX:
		if (nrf_radio_event_check(NRF_RADIO, NRF_RADIO_EVENT_DISABLED)) {
			nrf_radio_event_clear(NRF_RADIO, NRF_RADIO_EVENT_DISABLED);
			gppi_off(BIT(ch_txen));
			llog(L_CONN_UP, ll.c.clk_ref, ll.c.t_ref);
			conn_arm_rx();
		}
		break;
	case LL_CONN_RX:
		if (nrf_radio_event_check(NRF_RADIO, NRF_RADIO_EVENT_BCMATCH)) {
			nrf_radio_event_clear(NRF_RADIO, NRF_RADIO_EVENT_BCMATCH);
			if (ll.c.rx_stage == 1) {
				/* the packet is complete in rxbuf, no need to wait for the window end */
				ll.c.rx_stage = 2;
				nrf_radio_int_disable(NRF_RADIO, NRF_RADIO_INT_BCMATCH_MASK);
				nrf_radio_event_clear(NRF_RADIO, BR_RADIO_EVENT_END);
				conn_rx_done();
				break;
			}
			conn_rx_early();
		}
		if (nrf_radio_event_check(NRF_RADIO, BR_RADIO_EVENT_END)) {
			nrf_radio_event_clear(NRF_RADIO, BR_RADIO_EVENT_END);
			conn_rx_done();
		}
		break;
	case LL_CONN_TX:
		if (nrf_radio_event_check(NRF_RADIO, NRF_RADIO_EVENT_DISABLED)) {
			nrf_radio_event_clear(NRF_RADIO, NRF_RADIO_EVENT_DISABLED);
			gppi_off(BIT(ch_txen));
			if (clk_diff(ll.c.next_clk, ll.c.last_good_clk) / 2 > ll.c.sup_slots) {
				conn_lost(0x08);
			} else {
				conn_arm_rx();
			}
		}
		break;
	default:
		nrf_radio_event_clear(NRF_RADIO, BR_RADIO_EVENT_END);
		nrf_radio_event_clear(NRF_RADIO, NRF_RADIO_EVENT_DISABLED);
		break;
	}
}

void timer_isr(const void *arg)
{
	ARG_UNUSED(arg);
	if (!TMR->EVENTS_COMPARE[CC_SCHED]) {
		return;
	}
	TMR->EVENTS_COMPARE[CC_SCHED] = 0;
	disarm_sched();

	switch (ll.state) {
	case LL_SCAN:
		/* do not interrupt a packet being received */
		if (nrf_radio_event_check(NRF_RADIO, BR_RADIO_EVENT_END) || (nrf_radio_state_get(NRF_RADIO) == NRF_RADIO_STATE_RX &&
					      nrf_radio_event_check(NRF_RADIO, NRF_RADIO_EVENT_ADDRESS))) {
			scan_arm_slice();
			break;
		}
		scan_start_rx();
		break;
	case LL_PG_ID_TX:
	case LL_PG_FHS_RX:
		if ((int32_t)(now_us() - ll.pg_deadline) >= 0) {
			if (ll.state == LL_PG_ID_TX && ll.pg_variant == 0xff) {
				break;
			}
			llog(L_FHS_BAD, 9, ll.state);
			llog(L_DBG, nrf_radio_event_check(NRF_RADIO, NRF_RADIO_EVENT_ADDRESS), nrf_radio_state_get(NRF_RADIO));
			scan_start_rx();
		} else {
			arm_sched(ll.pg_deadline);
		}
		break;
	case LL_CONN_RX:
		if (!nrf_radio_event_check(NRF_RADIO, NRF_RADIO_EVENT_ADDRESS)) {
			/* nothing arrived in this slot */
			uint8_t miss_ch = br_hop_conn(&ll.c.hop, ll.c.cur_clk) % 79;

			ch_miss[miss_ch]++;
#if defined(CONFIG_ASSERT)
			struct ll_trace_entry trace = {
				.t_us = now_us(),
				.clk = ll.c.cur_clk,
				.channel = miss_ch,
				.event = LL_TRACE_MISS,
				.rx_type = 0xff,
				.pending_type = ll.c.last_tx_type,
				.pending_seqn = ll.c.tx_seqn,
				.rx_aux = ll.c.tx_valid ? LL_TRACE_TX_PENDING : 0,
			};

			ll_trace_push(&trace);
#endif
			ll.c.miss++;
			conn_advance(4);
			llog(L_MISS, ll.c.miss, ll.c.cur_clk);
			if (clk_diff(ll.c.next_clk, ll.c.last_good_clk) / 2 > ll.c.sup_slots ||
			    (ll.c.first_rx && ll.c.miss > 64)) {
				radio_stop();
				conn_lost(0x08);
				break;
			}
			conn_arm_rx();
		} else {
			/* packet in progress, wait for END */
			arm_sched(now_us() + 600);
		}
		break;
	default:
		break;
	}
}

/* ------------------------------------------------------------------ */
int br_ll_init(const struct br_ll_cfg *cfg)
{
	memset(&ll, 0, sizeof(ll));
	ll.cfg = *cfg;
	uint64_t sw = br_syncword(BR_GIAC_LAP);
	uint64_t dsw = br_syncword(cfg->lap);

	for (int i = 0; i < 8; i++) {
		ll.giac_sw[i] = (sw >> (8 * i)) & 0xff;
		ll.dev_sw[i] = (dsw >> (8 * i)) & 0xff;
	}
	br_hop_init(&ll.hop_giac, BR_GIAC_LAP, 0);
	br_hop_init(&ll.hop_dev, cfg->lap, cfg->uap);
	/* thread context: the entropy driver may block here, never in the ISRs */
	isr_rng = sys_rand32_get() | 1U; /* xorshift state must be non-zero */

	br_bb_init();
	hfclk_start();

	TMR->MODE = TIMER_MODE_MODE_Timer;
	TMR->BITMODE = TIMER_BITMODE_BITMODE_32Bit;
	TMR->PRESCALER = BR_TIMER_PRESCALER; /* 1 MHz on every SoC */
	TMR->TASKS_CLEAR = 1;
	TMR->TASKS_START = 1;
	/* A wrong prescaler silently doubles every slot timing: make it visible.
	 * Expected: TIMER4 16 MHz -> 4, TIMER10 32 MHz -> 5.
	 */
	printk("br_ll: TIMER%d base %u Hz prescaler %u\n", BR_TIMER_INST_NO,
	       (unsigned int)NRF_TIMER_BASE_FREQUENCY_GET(TMR), (unsigned int)TMR->PRESCALER);

	gppi_domain = nrfx_gppi_domain_id_get((uint32_t)NRF_RADIO);
	int c0 = nrfx_gppi_channel_alloc(gppi_domain);
	int c1 = nrfx_gppi_channel_alloc(gppi_domain);
	int c2 = nrfx_gppi_channel_alloc(gppi_domain);

	if (c0 < 0 || c1 < 0 || c2 < 0) {
		printk("br_ll: no (D)PPI channels (%d %d %d)\n", c0, c1, c2);
		return -ENOMEM;
	}
	ch_addr_cap = c0;
	ch_txen = c1;
	ch_rxen = c2;
	(void)nrfx_gppi_ep_to_ch_attach(nrf_radio_event_address_get(NRF_RADIO,
								     NRF_RADIO_EVENT_ADDRESS), ch_addr_cap);
	(void)nrfx_gppi_ep_to_ch_attach(nrf_timer_task_address_get(TMR,
					nrf_timer_capture_task_get(CC_ADDR)), ch_addr_cap);
	(void)nrfx_gppi_ep_to_ch_attach(nrf_timer_event_address_get(TMR,
					nrf_timer_compare_event_get(CC_TXEN)), ch_txen);
	(void)nrfx_gppi_ep_to_ch_attach(nrf_radio_task_address_get(NRF_RADIO,
								    NRF_RADIO_TASK_TXEN), ch_txen);
	(void)nrfx_gppi_ep_to_ch_attach(nrf_timer_event_address_get(TMR,
					nrf_timer_compare_event_get(CC_RXEN)), ch_rxen);
	(void)nrfx_gppi_ep_to_ch_attach(nrf_radio_task_address_get(NRF_RADIO,
								    NRF_RADIO_TASK_RXEN), ch_rxen);
	gppi_on(ch_addr_cap);

	nrf_radio_mode_set(NRF_RADIO, NRF_RADIO_MODE_NRF_1MBIT);
	/* PCNF0/PCNF1/CRCCNF bit layouts are identical on nRF52840 and nRF54L15 */
	NRF_RADIO->PCNF0 = (RADIO_PCNF0_PLEN_8bit << RADIO_PCNF0_PLEN_Pos);
	nrf_radio_txaddress_set(NRF_RADIO, 0);
	nrf_radio_rxaddresses_set(NRF_RADIO, 1);
	NRF_RADIO->CRCCNF = 0;
	nrf_radio_fast_ramp_up_enable_set(NRF_RADIO, true);
	nrf_radio_txpower_set(NRF_RADIO, NRF_RADIO_TXPOWER_POS8DBM);

	IRQ_CONNECT(BR_RADIO_IRQ, 0, radio_isr, NULL, 0);
	IRQ_CONNECT(BR_TIMER_IRQ, 0, timer_isr, NULL, 0);
	irq_enable(BR_RADIO_IRQ);
	irq_enable(BR_TIMER_IRQ);
	ll.state = LL_IDLE;
	return 0;
}

void br_ll_scan_enable(uint8_t mask)
{
	unsigned int key = irq_lock();

	ll.scan_mask = mask;
	if (!ll.c.active && (ll.state == LL_IDLE || ll.state == LL_SCAN)) {
		scan_start_rx();
	}
	irq_unlock(key);
}

bool br_ll_tx(uint8_t llid, const uint8_t *data, uint8_t len, bool acl)
{
	unsigned int key = irq_lock();

	if (len > BR_ACL_MAX || (txq_w - txq_r) >= TXQ_N) {
		irq_unlock(key);
		return false;
	}
	struct txent *e = &txq[txq_w % TXQ_N];
	bool head = txq_w == txq_r;

	e->llid = llid;
	e->len = len;
	e->acl = acl;
	e->enc_ok = false;
	memcpy(e->data, data, len);
	txq_w++;
	irq_unlock(key);
	if (head && ll.c.active && ll.c.enc_tx) {
		/* ready before the next slot (the ISR checks the counter again) */
		txent_encrypt(e, ll.c.tx_ctr);
	}
	return true;
}

struct k_msgq *br_ll_evq(void)
{
	return &ev_q;
}

int br_ll_tx_free(void)
{
	return TXQ_N - (txq_w - txq_r);
}

void br_ll_drop_link(uint8_t reason)
{
	unsigned int key = irq_lock();

	if (ll.c.active) {
		radio_stop();
		disarm_sched();
		conn_lost(reason);
	}
	irq_unlock(key);
}

int br_ll_get_event(struct br_ll_ev *ev, int32_t timeout_ms)
{
	return k_msgq_get(&ev_q, ev, timeout_ms < 0 ? K_FOREVER : K_MSEC(timeout_ms));
}

void br_ll_set_flow(bool go)
{
	ll.c.flow_tx = go;
}

void br_ll_set_supervision(uint32_t slots)
{
	ll.c.sup_slots = slots ? slots : 12800;
}

void br_ll_log_flush(void)
{
	while (log_r != log_w) {
		struct logent *e = &logbuf[log_r % LOGN];

#ifdef BR_LL_DEBUG
		printk("LL[%u] c=%u a=%x b=%x\n", log_r, e->code, e->a, e->b);
#else
		ARG_UNUSED(e);
#endif
		log_r++;
	}
}

void br_ll_stats(void)
{
	struct ll_stats snapshot;
	struct rx_diag_stats diag;
	unsigned int key = irq_lock();

	snapshot = stat;
	if (IS_ENABLED(CONFIG_ASSERT)) {
		diag = rx_diag;
	}
	irq_unlock(key);
	printk("LLSTAT ok=%u bad=%u miss=%u late=%u tx=%u paybad=%u micbad=%u resp max=%u avg=%u\n",
	       snapshot.rx_ok, snapshot.rx_bad, snapshot.miss, snapshot.late, snapshot.tx,
	       snapshot.pay_bad, snapshot.mic_bad, snapshot.t_resp_max,
	       snapshot.t_resp_n ? snapshot.t_resp_sum / snapshot.t_resp_n : 0);
	printk("LLTYPES null=%u poll=%u dm1=%u dh1=%u other=%u\n", snapshot.types[BR_NULL],
	       snapshot.types[BR_POLL], snapshot.types[BR_DM1], snapshot.types[BR_DH1],
	       snapshot.rx_ok - snapshot.types[BR_NULL] - snapshot.types[BR_POLL] -
		       snapshot.types[BR_DM1] - snapshot.types[BR_DH1]);
	if (IS_ENABLED(CONFIG_ASSERT)) {
		printk("LLQUAL pdu=%u lenbad=%u crcbad=%u llidbad=%u qfull=%u dup=%u\n",
		       diag.payloads, diag.len_bad, diag.crc_bad, diag.llid_bad,
		       diag.queue_full, diag.duplicates);
	}
}

void br_ll_enc_start(const uint8_t key[16], const uint8_t iv[8], bool tx, bool rx)
{
	unsigned int k = irq_lock();

	br_aes128_expand(&ll.c.enc_ctx, key);
	memcpy(ll.c.enc_iv, iv, 8);
	if (tx && !ll.c.enc_tx) {
		ll.c.tx_ctr = 0;
	}
	if (rx && !ll.c.enc_rx) {
		ll.c.rx_ctr = 0;
	}
	ll.c.enc_tx = tx;
	ll.c.enc_rx = rx;
	irq_unlock(k);
}

void br_ll_enc_stop(void)
{
	unsigned int k = irq_lock();

	ll.c.enc_tx = false;
	ll.c.enc_rx = false;
	irq_unlock(k);
}

bool br_ll_enc_active(void)
{
	return ll.c.enc_tx || ll.c.enc_rx;
}

/* Print the share of empty slots per channel (percent, 2 digits, 99 = all) and reset. */
void br_ll_chan_stats(void)
{
	char line[79 * 3 + 1];
	char *p = line;

	for (int i = 0; i < 79; i++) {
		unsigned int key = irq_lock();
		uint32_t ok = ch_ok[i], miss = ch_miss[i];

		ch_ok[i] = 0;
		ch_miss[i] = 0;
		irq_unlock(key);
		uint32_t n = ok + miss;
		uint32_t pc = n ? miss * 100 / n : 0;

		if (pc > 99) {
			pc = 99;
		}
		*p++ = '0' + pc / 10;
		*p++ = '0' + pc % 10;
		*p++ = ' ';
	}
	*p = 0;
	printk("CHMISS%% %s\n", line);
}

bool br_ll_trace_mark(uint8_t reason, uint16_t count, uint32_t uptime_ms)
{
#if defined(CONFIG_ASSERT)
	if (count == 0 || reason == 0 || reason >= 32) {
		return false;
	}
	unsigned int key = irq_lock();
	uint32_t reason_bit = BIT(reason);

	if (ll_trace_seen_mask & reason_bit) {
		irq_unlock(key);
		return true;
	}
	if (atomic_get(&ll_trace_mark_pending)) {
		irq_unlock(key);
		return false;
	}
	if (ll_trace_state != 0) {
		irq_unlock(key);
		return false;
	}
	ll_trace_reason = reason;
	ll_trace_mark_count = count;
	ll_trace_app_ms = uptime_ms;
	ll_trace_seen_mask |= reason_bit;
	atomic_set(&ll_trace_mark_pending, 1);
	irq_unlock(key);
	return true;
#else
	ARG_UNUSED(reason);
	ARG_UNUSED(count);
	ARG_UNUSED(uptime_ms);
	return false;
#endif
}

void br_ll_trace_service(void)
{
#if defined(CONFIG_ASSERT)
	uint32_t start, count, trigger, trigger_us, app_ms;
	uint16_t mark_count;
	uint8_t reason;
	uint32_t uptime_ms = k_uptime_get_32();
	unsigned int key = irq_lock();

	if (ll_trace_state == 1 && ll_trace_app_ms != 0 &&
	    (int32_t)(uptime_ms - ll_trace_app_ms) >= 1000) {
		ll_trace_count = (uint16_t)(ll_trace_write - ll_trace_start);
		ll_trace_state = 2;
	}
	if (ll_trace_state != 2) {
		irq_unlock(key);
		return;
	}
	ll_trace_state = 3;
	start = ll_trace_start;
	count = ll_trace_count;
	trigger = ll_trace_trigger;
	trigger_us = ll_trace_trigger_us;
	app_ms = ll_trace_app_ms;
	mark_count = ll_trace_mark_count;
	reason = ll_trace_reason;
	irq_unlock(key);

	const char *cause = reason == BR_LL_TRACE_RTP_GAP ? "RTP_GAP" :
			    reason == BR_LL_TRACE_HOST_QDROP ? "HOST_QDROP" :
			    reason == BR_LL_TRACE_DM1_STREAK ? "DM1_STREAK" : "UNKNOWN";

	printk("LLTRACE cause=%s count=%u app_ms=%u timer_us=%u records=%u start=%u trigger=%u "
	       "events=1RX,2MISS,3BADHDR,4BADAM,5BCAST,6SKIP\n",
	       cause, mark_count, app_ms, trigger_us, count, start, trigger);
	printk("LLTR fields: seq dt_us clk ch ev rx_type rx_flags rx_aux rx_llid rx_len rx_seqn "
	       "pending_type/seqn response_us tx_status tx_flags tx_type tx_llid tx_len tx_seqn\n");
	for (uint32_t i = 0; i < count; i++) {
		struct ll_trace_entry e = ll_trace[(start + i) & LL_TRACE_MASK];

		printk("LLTR %u %d %07x %u %u %u %02x %02x %u %u %u %u/%u %u %u "
		       "%02x %u %u %u %u\n",
		       start + i, (int32_t)(e.t_us - trigger_us), e.clk, e.channel, e.event,
		       e.rx_type, e.rx_flags, e.rx_aux, e.rx_llid, e.rx_len, e.rx_seqn,
		       e.pending_type, e.pending_seqn, e.response_us, e.tx_status, e.tx_flags,
		       e.tx_type, e.tx_llid, e.tx_len, e.tx_seqn);
	}
	key = irq_lock();
	ll_trace_write = 0;
	ll_trace_state = 0;
	irq_unlock(key);
#endif
}
