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
#include <hal/nrf_oscillators.h>
#if defined(CONFIG_BR_SW_3SLOT_RX_CAPABLE)
#include <hal/nrf_rramc.h>
#endif
#endif
#include "br_bb.h"
#include "br_hw.h"
#include "br_ll.h"
#include "br_sec.h"
#if defined(CONFIG_BR_SW_3SLOT_RX_CAPABLE)
#include "br_sched.h"
#endif

/* SoC specifics (timer instance, IRQ numbers, END/PHYEND, calibration) live in
 * br_hw.h so this file stays a single code path.
 */
#define TMR BR_TMR

/* Decoupled RADIO DMA buffer sizes (bytes after the 40-bit hardware address).
 * TX and FHS always stay 1-slot (48 B). On nRF54L15 (CONFIG_BR_SW_3SLOT_RX_CAPABLE),
 * connection RX uses the 208 B long window with bounded BCC/TIMER checkpoints while
 * keeping 3-slot LMP advertisement off in D4. nRF52840 keeps its original 48 B path.
 */
#define BR_TX_BUF_LEN       48U
#define BR_FHS_BUF_LEN      48U
#define BR_RX_1SLOT_STATLEN 48U
#define BR_RX_3SLOT_STATLEN 208U
#define BR_BITOPS_GUARD     4U

#if defined(CONFIG_BR_SW_3SLOT_RX_CAPABLE)
#define BR_RX_DMA_CAP       BR_RX_3SLOT_STATLEN
#define BR_RX_CONN_STATLEN  BR_RX_3SLOT_STATLEN
#define BR_RX_TAIL_GUARD    8U
#define BR_RX_PL_CAP        192U /* DH3 max 2 + 183 + 4 + 2 = 191 B */
#define BR_RX_FEC_CAP       132U /* DM3 max 104 * 10 bits = 130 B */
#define BR_RX_DEC_CAP       188U /* DH3 max plaintext 183 B (+ pad) */
#else
#define BR_RX_DMA_CAP       BR_RX_1SLOT_STATLEN
#define BR_RX_CONN_STATLEN  BR_RX_1SLOT_STATLEN
#define BR_RX_TAIL_GUARD    BR_BITOPS_GUARD
#define BR_RX_PL_CAP        36U /* DH1 max 1 + 27 + 4 + 2 = 34 B */
#define BR_RX_FEC_CAP       36U /* DM1 max 20 * 10 bits = 25 B */
#define BR_RX_DEC_CAP       32U /* DH1 max plaintext 27 B (+ pad) */
#endif

#define BR_RX_FHS_STATLEN   BR_RX_1SLOT_STATLEN
#define BR_RX_1SLOT_PL_LEN  40U /* 1-slot decoded buffer clear size */

#if defined(CONFIG_BR_SW_3SLOT_RX_CAPABLE)
BUILD_ASSERT(IS_ENABLED(CONFIG_SOC_NRF54L15_CPUAPP),
	     "3-slot RX capability is restricted to nRF54L15");
BUILD_ASSERT(BR_ACL_RX_MAX == 183U);
BUILD_ASSERT(BR_RX_DMA_CAP == 208U);
BUILD_ASSERT(BR_RX_CONN_STATLEN == 208U);
#else
BUILD_ASSERT(BR_ACL_RX_MAX == 27U);
BUILD_ASSERT(BR_RX_DMA_CAP == 48U);
BUILD_ASSERT(BR_RX_CONN_STATLEN == 48U);
#endif
BUILD_ASSERT(BR_ACL_TX_MAX == 27U);
BUILD_ASSERT(BR_TX_BUF_LEN == 48U);
BUILD_ASSERT(!IS_ENABLED(CONFIG_BR_SW_3SLOT_RX_EXP) || IS_ENABLED(CONFIG_BR_SW_3SLOT_RX_CAPABLE),
	     "CONFIG_BR_SW_3SLOT_RX_EXP requires CONFIG_BR_SW_3SLOT_RX_CAPABLE (nRF54L15)");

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

#if defined(CONFIG_BR_SW_3SLOT_RX_CAPABLE)
enum br_rx_tmr_mode {
	RX_TMR_NONE = 0,
	RX_TMR_NO_ADDR,      /* waiting for RADIO ADDRESS */
	RX_TMR_IN_FLIGHT,    /* ADDRESS seen, waiting for Stage 0 HDR BCC=112 */
	RX_TMR_MID_FALLBACK, /* bounded fallback for Stage 1a midpoint */
	RX_TMR_END_FALLBACK, /* bounded fallback for Stage 1b/2 packet end */
};

struct ll_54l_metrics {
	/* Per-stage max elapsed time (us, TIMER10 in ISR, printed from thread) */
	uint32_t hdr_us_max;
	uint32_t ccm_prep_us_max;
	uint32_t mid_us_max;
	uint32_t bb_fin_us_max;
	uint32_t ccm_fin_us_max;
	uint32_t fin_total_us_max;
	/* Separate 1-slot vs 3-slot response timing & post-arm slack */
	uint32_t s1_ok, s1_late, s1_resp_max;
	uint64_t s1_resp_sum;
	int32_t s1_min_slack;
	bool s1_have_slack;
	uint32_t s3_ok, s3_late, s3_resp_max;
	uint64_t s3_resp_sum;
	int32_t s3_min_slack;
	bool s3_have_slack;
	/* Per-type 3-slot CRC, timing & slack breakdown (D5) */
	uint32_t dm3_crc_ok, dh3_crc_ok;
	uint32_t dm3_bb_max, dh3_bb_max;
	uint32_t dm3_fin_max, dh3_fin_max;
	int32_t dm3_min_slack, dh3_min_slack;
	bool dm3_have_slack, dh3_have_slack;
	int32_t bcc_mid_dt_min, bcc_mid_dt_max;
	int64_t bcc_mid_dt_sum;
	uint32_t bcc_mid_dt_cnt;
	uint32_t dma_mid_checks, dma_mid_miss;
	/* First-MIC-failure read-only root-cause diagnostic (zero overhead on happy path) */
	bool mic_diag_captured;
	uint8_t mic_diag_type, mic_diag_len, mic_diag_llid, mic_diag_seqn;
	uint8_t mic_diag_hit, mic_diag_probe_mask;
	uint16_t mic_diag_off;
	uint32_t mic_diag_ctr_lo;
	/* Delivered new payloads & max length per packet type */
	uint32_t deliv_dm1, deliv_dh1, deliv_dm3, deliv_dh3;
	uint32_t deliv_bytes;
	uint8_t max_len_dm1, max_len_dh1, max_len_dm3, max_len_dh3;
	/* NAK breakdown */
	uint32_t nak_fec, nak_len, nak_llid, nak_crc, nak_mic, nak_qfull, nak_unsup;
	/* Event / fallback / re-entry / queue watermark counters */
	uint32_t ev_bcc_hdr, ev_bcc_mid, ev_bcc_end, ev_phyend;
	uint32_t ev_tmr_hdr, ev_tmr_mid, ev_tmr_end;
	uint32_t evq_max_used;
	/* Empirical EasyDMA visibility probe on Rev2 */
	uint32_t dma_hdr_checks;
	uint32_t dma_b12_miss, dma_b13_miss, dma_b14_miss;
	uint32_t dma_end_checks, dma_end_miss;
	/* D4.5 low-perturbation ISR timing & BCMATCH offset diagnostics */
	int32_t bcc_hdr_dt_min, bcc_hdr_dt_max;
	int64_t bcc_hdr_dt_sum;
	uint32_t bcc_hdr_dt_cnt;
	int32_t bcc_end_dt_min, bcc_end_dt_max;
	int64_t bcc_end_dt_sum;
	uint32_t bcc_end_dt_cnt;
	int32_t tmr_end_dt_min, tmr_end_dt_max;
	uint32_t tmr_end_dt_cnt;
	uint32_t tmr_end_bcc_pend, tmr_end_bcc_miss, tmr_end_no_bcc;
	/* D4.5 streaming CCM hit/miss & finalize microsecond waterfall */
	uint32_t stream_hit, stream_miss, stream_miss_mask;
	uint32_t ccm_hit_max, ccm_hit_sum;
	uint32_t ccm_miss_max, ccm_miss_sum;
	uint32_t prep_min, prep_sum, prep_cnt, prep_init_max, prep_ks_max;
	uint32_t bb_sum, bb_cnt;
	uint32_t rstop_max, rstop_sum, rstop_cnt;
	uint32_t tail_new_max, tail_dup_max;
	uint32_t fin_new_max, fin_dup_max;
};
static struct ll_54l_metrics m54;
#endif

#if defined(CONFIG_BR_SW_DIAG)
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
		uint8_t flow_tx;    /* FLOW bit we send */
		uint8_t last_tx_type;
		struct br_aes128_ctx enc_ctx;
		uint8_t enc_iv[8];
#if defined(CONFIG_BR_SW_3SLOT_RX_CAPABLE)
		struct br_sched_ctx sched;
		struct br_pl_rx_dec rx_dec;
		struct br_ccm_dec_stream rx_stream;
		uint32_t rx_seq_id;   /* monotonically incremented on each conn_arm_rx */
		uint8_t rx_ch;        /* precomputed hop channel (% 79) for cur_clk */
		uint8_t tx_ch_1slot;  /* precomputed hop channel for clk+2 */
		uint8_t tx_ch_3slot;  /* precomputed hop channel for clk+6 */
		uint8_t rx_timer_mode;
		bool rx_dec_ready;
		bool rx_mid_done;
		bool rx_dma_probe_valid;
		uint8_t rx_b12_at_hdr;
		uint8_t rx_b13_at_hdr;
		uint8_t rx_b14_at_hdr;
		bool rx_mid_dma_valid;
		uint16_t rx_mid_dma_idx;
		uint8_t rx_mid_dma_val;
#else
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
		uint8_t peer_flow;  /* flow bit received from master */
		/* AES-CCM link encryption */
		bool enc_tx, enc_rx;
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
#endif
	} c;
} ll;

/* TX queue (always 1-slot uplink, never expanded for 3-slot RX) */
struct txent {
	uint8_t llid, len, acl;
	uint8_t data[BR_ACL_TX_MAX];
	/* AES-CCM result for the payload counter enc_ctr, computed ahead of the slot */
	volatile bool enc_ok;
	uint8_t enc_type, enc_blen;
	uint64_t enc_ctr;
	uint8_t enc_body[BR_ACL_TX_MAX + 4];
};
#define TXQ_N 16
static struct txent txq[TXQ_N];
static volatile uint32_t txq_w, txq_r;

K_MSGQ_DEFINE(ev_q, sizeof(struct br_ll_ev), 24, 4);

static uint8_t __aligned(4) rxbuf[BR_RX_DMA_CAP + BR_RX_TAIL_GUARD];
static uint8_t __aligned(4) txbuf[BR_TX_BUF_LEN + 8U];
static uint8_t __aligned(4) fhsbuf[BR_FHS_BUF_LEN + BR_BITOPS_GUARD];

BUILD_ASSERT(sizeof(rxbuf) >= BR_RX_DMA_CAP + BR_RX_TAIL_GUARD);
BUILD_ASSERT(sizeof(txbuf) >= BR_TX_BUF_LEN + 8U);
BUILD_ASSERT(sizeof(fhsbuf) >= BR_FHS_BUF_LEN + BR_BITOPS_GUARD);
BUILD_ASSERT(BR_RX_CONN_STATLEN <= BR_RX_DMA_CAP);
BUILD_ASSERT(BR_RX_FHS_STATLEN <= BR_RX_DMA_CAP);

/* Static single-packet RX hot-path workspace: keeps decoded payload, FEC scratch,
 * plaintext output, and event staging off the ISR stack. Accessed only from
 * RADIO/TIMER ISRs (same priority, non-preempting) or under irq_lock().
 */
static struct {
	uint8_t pl[BR_RX_PL_CAP + BR_RX_TAIL_GUARD];
	uint8_t fec_tmp[BR_RX_FEC_CAP + BR_RX_TAIL_GUARD];
	uint8_t dec_body[BR_RX_DEC_CAP];
	struct br_ll_ev ev;
} __aligned(4) br_ll_rx_ws;

BUILD_ASSERT(sizeof(br_ll_rx_ws.pl) >= BR_RX_1SLOT_PL_LEN);
BUILD_ASSERT(sizeof(br_ll_rx_ws.fec_tmp) >= BR_RX_1SLOT_PL_LEN);
BUILD_ASSERT(sizeof(br_ll_rx_ws.dec_body) >= BR_ACL_RX_MAX);

static inline void ll_ev_post_simple(uint8_t type, uint8_t reason)
{
	struct br_ll_ev *ev = &br_ll_rx_ws.ev;

	ev->type = type;
	ev->llid = 0;
	ev->len = 0;
	ev->reason = reason;
	k_msgq_put(&ev_q, ev, K_NO_WAIT);
}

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
#if defined(CONFIG_BR_SW_3SLOT_RX_CAPABLE)
	int32_t dt = (int32_t)(t - ll.c.sched.t_ref);

	return (ll.c.sched.clk_ref + (uint32_t)(((int64_t)dt * 2) / 625)) & 0x0fffffff;
#else
	int32_t dt = (int32_t)(t - ll.c.t_ref);

	return (ll.c.clk_ref + (uint32_t)(((int64_t)dt * 2) / 625)) & 0x0fffffff;
#endif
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
#if defined(CONFIG_SOC_SERIES_NRF54L) && defined(CONFIG_BR_SW_3SLOT_RX_CAPABLE)
	/* Keep RRAM in Standby across WFI instead of PowerDown (~15-17 us wakeup)
	 * so RADIO/TIMER ISR entry stays low-latency (~1-3 us).
	 */
	nrf_rramc_lp_mode_set(NRF_RRAMC, NRF_RRAMC_LP_STANDBY);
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
#if defined(CONFIG_BR_SW_3SLOT_RX_CAPABLE)
	nrf_radio_int_disable(NRF_RADIO, NRF_RADIO_INT_BCMATCH_MASK | BR_RADIO_INT_END_MASK |
						 NRF_RADIO_INT_DISABLED_MASK);
#else
	nrf_radio_int_disable(NRF_RADIO, NRF_RADIO_INT_BCMATCH_MASK);
#endif
	nrf_radio_event_clear(NRF_RADIO, NRF_RADIO_EVENT_BCMATCH);
	if (nrf_radio_state_get(NRF_RADIO) != NRF_RADIO_STATE_DISABLED) {
		nrf_radio_event_clear(NRF_RADIO, NRF_RADIO_EVENT_DISABLED);
		nrf_radio_task_trigger(NRF_RADIO, NRF_RADIO_TASK_DISABLE);
		while (!nrf_radio_event_check(NRF_RADIO, NRF_RADIO_EVENT_DISABLED)) {
		}
	}
#if defined(CONFIG_BR_SW_3SLOT_RX_CAPABLE)
	nrf_radio_event_clear(NRF_RADIO, NRF_RADIO_EVENT_BCMATCH);
#endif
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

#if defined(CONFIG_BR_SW_3SLOT_RX_CAPABLE)
static inline void arm_sched_safe(uint32_t t)
{
	uint32_t n = now_us();

	if ((int32_t)(t - n) < 3) {
		t = n + 3U;
	}
	arm_sched(t);
}
#endif

/* ------------------------------------------------------------------ */
/* packet building */
static uint32_t build_pkt(uint8_t *out, size_t out_cap, const uint8_t *sw, uint8_t am, uint8_t type,
			  uint8_t flow, uint8_t arqn, uint8_t seqn, const uint8_t *pl,
			  uint32_t pl_bytes, bool fec23, uint8_t uap, uint8_t wh)
{
	/* 8 B provides tail guard for br_bits_put()/ld32()/st32() at bit pos 17. */
	uint8_t hb[8] = {0};
	uint8_t tmp[40] = {0};
	uint32_t pos = 0, hp = 0;

	/* bytes 0..2 hold the constant rest of the access code: the radio may already be
	 * reading them while the rest is still being built, so never clear them */
	memset(out + 3, 0, out_cap - 3);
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
	uint8_t hb[8] = {0};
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
	memset(rxbuf, 0, BR_RX_FHS_STATLEN + BR_BITOPS_GUARD);
	radio_cfg_rx(br_hop_basic(&ll.hop_dev, x_fhs, 0), ll.dev_sw, rxbuf, BR_RX_FHS_STATLEN);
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

static inline bool conn_enc_tx(void)
{
#if defined(CONFIG_BR_SW_3SLOT_RX_CAPABLE)
	return ll.c.sched.enc_tx;
#else
	return ll.c.enc_tx;
#endif
}

static inline uint64_t conn_tx_ctr(void)
{
#if defined(CONFIG_BR_SW_3SLOT_RX_CAPABLE)
	return ll.c.sched.tx_ctr;
#else
	return ll.c.tx_ctr;
#endif
}

static inline bool conn_sup_expired(void)
{
#if defined(CONFIG_BR_SW_3SLOT_RX_CAPABLE)
	int32_t d = br_sched_clk_diff(ll.c.sched.next_clk, ll.c.sched.last_good_clk);

	return d > 0 && (uint32_t)(d / 2) > ll.c.sched.cfg.sup_slots;
#else
	return clk_diff(ll.c.next_clk, ll.c.last_good_clk) / 2 > ll.c.sup_slots;
#endif
}

#if !defined(CONFIG_BR_SW_3SLOT_RX_CAPABLE)
static inline uint32_t conn_slot_time(uint32_t clk)
{
	return ll.c.t_ref + (uint32_t)((int32_t)clk_diff(clk, ll.c.clk_ref) * 625 / 2);
}
#endif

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
	ll.c.flow_tx = 1;
	ll.c.active = true;

#if defined(CONFIG_BR_SW_3SLOT_RX_CAPABLE)
	struct br_sched_cfg scfg = {
		.own_am = f->am_addr,
		.rx_statlen_bytes = BR_RX_CONN_STATLEN,
		.rx_addr_ofs_us = RX_ADDR_OFS_US,
		.tx_ramp_us = TX_RAMP_US,
		.rx_ramp_us = RX_RAMP_US,
		.rx_guard_us = RX_GUARD_US,
		.sup_slots = 12800U,
		.allow_3slot_rx = true,
	};

	br_sched_init(&ll.c.sched, &scfg, (f->clk27_2 << 2) & BR_SCHED_CLK_MASK, t_fhs_start);
	br_ccm_dec_stream_invalidate(&ll.c.rx_stream);
	ll.c.rx_timer_mode = RX_TMR_NONE;
#else
	ll.c.clk_ref = (f->clk27_2 << 2) & 0x0fffffff;
	ll.c.t_ref = t_fhs_start;
	ll.c.next_clk = (ll.c.clk_ref + 4) & 0x0fffffff;
	ll.c.last_good_clk = ll.c.clk_ref;
	ll.c.sup_slots = 12800;
	ll.c.first_rx = true;
	ll.c.arqn = 1;
	ll.c.tx_seqn = 1;
	ll.c.rx_seqn_init = false;
#endif

	struct br_ll_ev *ev = &br_ll_rx_ws.ev;

	memset(ev, 0, sizeof(*ev));
	ev->type = BR_EV_CONNECTED;
	ev->am_addr = f->am_addr;
	ev->peer[0] = f->lap & 0xff;
	ev->peer[1] = (f->lap >> 8) & 0xff;
	ev->peer[2] = (f->lap >> 16) & 0xff;
	ev->peer[3] = f->uap;
	ev->peer[4] = f->nap & 0xff;
	ev->peer[5] = f->nap >> 8;
	k_msgq_put(&ev_q, ev, K_NO_WAIT);
}

static void conn_lost(uint8_t reason)
{
	ll.c.active = false;
#if defined(CONFIG_BR_SW_3SLOT_RX_CAPABLE)
	br_ccm_dec_stream_invalidate(&ll.c.rx_stream);
	ll.c.rx_timer_mode = RX_TMR_NONE;
#endif
#if defined(CONFIG_BR_SW_DIAG)
	ll_trace_dm1_streak = 0;
#endif
	llog(L_CONN_LOST, reason, 0);
	ll_ev_post_simple(BR_EV_DISCONNECTED, reason);
	txq_r = txq_w;
	scan_start_rx();
}

#if !defined(CONFIG_BR_SW_3SLOT_RX_CAPABLE)
static void conn_advance(uint32_t slots_clk)
{
	ll.c.next_clk = (ll.c.next_clk + slots_clk) & 0x0fffffff;
}
#endif

static void conn_arm_rx(void)
{
#if defined(CONFIG_BR_SW_3SLOT_RX_CAPABLE)
	struct br_sched_ctx *sc = &ll.c.sched;
	struct br_sched_rx_arm_plan plan;
	uint32_t now = now_us();

	br_sched_arm_rx(sc, now, &plan);
#if defined(CONFIG_BR_SW_DIAG)
	if (plan.skipped_slots > 0U) {
		struct ll_trace_entry trace = {
			.t_us = now,
			.clk = plan.clk,
			.channel = br_hop_conn(&ll.c.hop, plan.clk) % 79,
			.event = LL_TRACE_SKIP,
			.rx_type = 0xff,
			.rx_len = (uint8_t)(plan.skipped_slots > 255U ? 255U : plan.skipped_slots),
			.pending_type = ll.c.last_tx_type,
			.pending_seqn = sc->tx_seqn,
			.rx_aux = sc->tx_valid ? LL_TRACE_TX_PENDING : 0,
		};

		ll_trace_push(&trace);
	}
#endif
	uint8_t ch = br_hop_conn(&ll.c.hop, plan.clk);

	ll.c.rx_ch = ch % 79U;
	ll.c.tx_ch_1slot = br_hop_conn(&ll.c.hop, (plan.clk + 2U) & BR_SCHED_CLK_MASK);
	ll.c.tx_ch_3slot = br_hop_conn(&ll.c.hop, (plan.clk + 6U) & BR_SCHED_CLK_MASK);
	ll.c.rx_seq_id++;
	ll.c.rx_dec_ready = false;
	ll.c.rx_mid_done = false;
	ll.c.rx_dma_probe_valid = false;
	ll.c.rx_mid_dma_valid = false;
	br_ccm_dec_stream_invalidate(&ll.c.rx_stream);

	disarm_sched();
	radio_stop();

	/* Clear sync tail & poison header-boundary bytes for EasyDMA visibility probing. */
	rxbuf[0] = 0U;
	rxbuf[1] = 0U;
	rxbuf[2] = 0U;
	rxbuf[12] = 0xA5U;
	rxbuf[13] = 0xA5U;
	rxbuf[14] = 0xA5U;

	radio_cfg_rx(ch, ll.c.peer_sw, rxbuf, BR_RX_CONN_STATLEN);
	/* 54L15 208 B long window always enables ADDRESS->BCSTART for both plaintext & encrypted
	 * packets so NULL/POLL/bad-header/1-slot payloads complete promptly without waiting +1717 us.
	 */
	nrf_radio_bcc_set(NRF_RADIO, BR_SCHED_HDR_BCC);
	nrf_radio_shorts_enable(NRF_RADIO, NRF_RADIO_SHORT_ADDRESS_BCSTART_MASK);
	nrf_radio_event_clear(NRF_RADIO, NRF_RADIO_EVENT_BCMATCH);
	nrf_radio_int_enable(NRF_RADIO, BR_RADIO_INT_END_MASK | NRF_RADIO_INT_BCMATCH_MASK);

	arm_rxen(plan.t_rxen_us);
	ll.c.rx_timer_mode = RX_TMR_NO_ADDR;
	arm_sched_safe(plan.t_no_addr_us);
	ll.state = LL_CONN_RX;
#else
	uint32_t t, early;
	uint32_t now = now_us();

	for (;;) {
		t = conn_slot_time(ll.c.next_clk);
		/* Keep early + arm_sched well below 1250 us so >20 ms silences do not skip slots. */
		early = RX_RAMP_US + RX_GUARD_US + (ll.c.miss > 4 ? 100 : 0) + (ll.c.miss > 16 ? 200 : 0);
		if ((int32_t)(t - early - now) > 20) {
			break;
		}
#if defined(CONFIG_BR_SW_DIAG)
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
	radio_cfg_rx(ch, ll.c.peer_sw, rxbuf, BR_RX_CONN_STATLEN);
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
#endif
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
	return e->enc_ok && e->enc_ctr == conn_tx_ctr();
}


static void enc_prep_head(void)
{
	struct txent *e;

	if (conn_enc_tx() && txq_peek(&e) && !txent_enc_ready(e)) {
		txent_encrypt(e, conn_tx_ctr());
	}
}

#if defined(CONFIG_BR_SW_3SLOT_RX_CAPABLE)

static inline void ll_54l_record_post_slack(uint8_t rx_type, bool is_3slot, uint32_t resp_us,
					    int32_t slack_us, bool late)
{
	stat.t_resp_sum += resp_us;
	stat.t_resp_n++;
	if (resp_us > stat.t_resp_max) {
		stat.t_resp_max = resp_us;
	}
	if (is_3slot) {
		m54.s3_resp_sum += resp_us;
		if (!m54.s3_have_slack || slack_us < m54.s3_min_slack) {
			m54.s3_min_slack = slack_us;
			m54.s3_have_slack = true;
		}
		if (resp_us > m54.s3_resp_max) {
			m54.s3_resp_max = resp_us;
		}
		if (rx_type == BR_DM3) {
			if (!m54.dm3_have_slack || slack_us < m54.dm3_min_slack) {
				m54.dm3_min_slack = slack_us;
				m54.dm3_have_slack = true;
			}
		} else if (rx_type == BR_DH3) {
			if (!m54.dh3_have_slack || slack_us < m54.dh3_min_slack) {
				m54.dh3_min_slack = slack_us;
				m54.dh3_have_slack = true;
			}
		}
		if (late) {
			m54.s3_late++;
		} else {
			m54.s3_ok++;
		}
	} else {
		m54.s1_resp_sum += resp_us;
		if (!m54.s1_have_slack || slack_us < m54.s1_min_slack) {
			m54.s1_min_slack = slack_us;
			m54.s1_have_slack = true;
		}
		if (resp_us > m54.s1_resp_max) {
			m54.s1_resp_max = resp_us;
		}
		if (late) {
			m54.s1_late++;
		} else {
			m54.s1_ok++;
		}
	}
}

static void conn_rx_arm_step(const struct br_sched_step_out *step, enum br_rx_tmr_mode tmr_mode)
{
	if (step->bcc_decision == BR_BCC_ARM) {
		nrf_radio_event_clear(NRF_RADIO, NRF_RADIO_EVENT_BCMATCH);
		nrf_radio_bcc_set(NRF_RADIO, step->next_bcc);
		nrf_radio_int_enable(NRF_RADIO, NRF_RADIO_INT_BCMATCH_MASK);
	} else {
		nrf_radio_int_disable(NRF_RADIO, NRF_RADIO_INT_BCMATCH_MASK);
		nrf_radio_event_clear(NRF_RADIO, NRF_RADIO_EVENT_BCMATCH);
	}
	if (step->arm_fallback_timer) {
		ll.c.rx_timer_mode = tmr_mode;
		arm_sched_safe(step->fallback_timer_us);
	}
}

static void conn_rx_prep_ccm_stage0(const struct br_sched_ctx *sc,
				    const struct br_sched_step_out *step)
{
	if (!step->should_prep_ccm) {
		return;
	}
	uint32_t tp0 = now_us();
	struct br_ccm_params cp = {
		.iv = {0},
		.payload_counter = sc->rx_ctr,
		.direction = 0,
		.zero_len_cont =
			(sc->rx.pl_hdr.llid == BR_BB_LLID_CONT && sc->rx.pl_hdr.len == 0U),
		.pkt_hdr_lsb = (uint8_t)((sc->rx.am & 7U) | (sc->rx.type << 3)),
		.llid = sc->rx.pl_hdr.llid,
	};

	memcpy(cp.iv, ll.c.enc_iv, 8);
	br_ccm_dec_stream_init(&ll.c.enc_ctx, &cp, sc->rx.pl_hdr.len, &ll.c.rx_stream);
	uint32_t tp_mid = now_us();
	(void)br_ccm_dec_stream_prep_ks(&ll.c.enc_ctx, &ll.c.rx_stream, 1U,
					step->mid_plan.prep_ks_blocks);
	uint32_t tp1 = now_us();
	uint32_t tp_init = tp_mid - tp0;
	uint32_t tp_ks = tp1 - tp_mid;
	uint32_t tp_dt = tp1 - tp0;

	if (tp_dt > m54.ccm_prep_us_max) {
		m54.ccm_prep_us_max = tp_dt;
	}
	if (m54.prep_cnt == 0U || tp_dt < m54.prep_min) {
		m54.prep_min = tp_dt;
	}
	if (tp_init > m54.prep_init_max) {
		m54.prep_init_max = tp_init;
	}
	if (tp_ks > m54.prep_ks_max) {
		m54.prep_ks_max = tp_ks;
	}
	m54.prep_sum += tp_dt;
	m54.prep_cnt++;
}

static void conn_rx_post_events(const struct br_sched_ctx *sc, bool defer_tx_done, bool defer_rx_ev,
				const uint8_t *pl, const uint8_t *dec_body)
{
	if (defer_tx_done) {
		ll_ev_post_simple(BR_EV_TX_DONE, 0);
	}
	if (defer_rx_ev) {
		struct br_ll_ev *ev = &br_ll_rx_ws.ev;
		uint8_t dlen = sc->rx.pl_hdr.len;
		const uint8_t *src_body =
			sc->enc_rx ? dec_body : (pl + sc->rx.pl_hdr.hdr_bytes);

		ev->type = BR_EV_RX;
		ev->llid = sc->rx.pl_hdr.llid;
		ev->len = dlen;
		ev->reason = 0;
		if (dlen > 0U) {
			memcpy(ev->data, src_body, dlen);
		}
		(void)k_msgq_put(&ev_q, ev, K_NO_WAIT);

		uint32_t used = k_msgq_num_used_get(&ev_q);

		if (used > m54.evq_max_used) {
			m54.evq_max_used = used;
		}
		m54.deliv_bytes += dlen;
		switch (sc->rx.type) {
		case BR_DM1:
			m54.deliv_dm1++;
			if (dlen > m54.max_len_dm1) {
				m54.max_len_dm1 = dlen;
			}
			break;
		case BR_DH1:
			m54.deliv_dh1++;
			if (dlen > m54.max_len_dh1) {
				m54.max_len_dh1 = dlen;
			}
			break;
		case BR_DM3:
			m54.deliv_dm3++;
			if (dlen > m54.max_len_dm3) {
				m54.max_len_dm3 = dlen;
			}
			break;
		case BR_DH3:
			m54.deliv_dh3++;
			if (dlen > m54.max_len_dh3) {
				m54.max_len_dh3 = dlen;
			}
			break;
		default:
			break;
		}
	}
	br_ccm_dec_stream_invalidate(&ll.c.rx_stream);
}

static void conn_rx_finalize(enum br_rx_event_src src, bool end_bcc_trig)
{
	struct br_sched_ctx *sc = &ll.c.sched;

	if (sc->rx.finalized || sc->rx.stage == BR_RX_ST_IDLE) {
		sc->dup_evt_ignored_cnt++;
		return;
	}

	uint32_t t_fin0 = now_us();

	disarm_sched();
	ll.c.rx_timer_mode = RX_TMR_NONE;
	nrf_radio_int_disable(NRF_RADIO, NRF_RADIO_INT_BCMATCH_MASK);
	nrf_radio_event_clear(NRF_RADIO, NRF_RADIO_EVENT_BCMATCH);

#if defined(CONFIG_BR_SW_DIAG)
	uint32_t clk = sc->cur_clk;
#endif
	uint32_t t_start = sc->rx.t_start_us;
	uint8_t *pl = br_ll_rx_ws.pl;
	uint8_t *dec_body = br_ll_rx_ws.dec_body;
	enum br_pl_status pl_st = sc->rx.pl_hdr_st;
	bool pl_ok = false;
	bool mic_ok = true;
	bool check_end_dma = false;
	uint16_t dma_last_idx = 0U;
	uint8_t b_last_before_stop = 0U;

	if (sc->rx.hdr_valid && sc->rx.am == sc->cfg.own_am && sc->rx.has_payload &&
	    sc->rx.pl_hdr_st == BR_PL_OK && ll.c.rx_dec_ready) {
		if (end_bcc_trig && sc->rx.geom.dma_bytes > 0U &&
		    sc->rx.geom.dma_bytes <= BR_RX_CONN_STATLEN) {
			dma_last_idx = (uint16_t)(sc->rx.geom.dma_bytes - 1U);
			b_last_before_stop = ((const volatile uint8_t *)rxbuf)[dma_last_idx];
			check_end_dma = true;
		}
		uint32_t t_bb0 = now_us();

		pl_st = br_pl_rx_dec_finish(&ll.c.rx_dec, rxbuf, BR_RX_CONN_STATLEN,
					    sizeof(rxbuf), pl, sizeof(br_ll_rx_ws.pl), NULL, NULL);
		uint32_t bb_dt = now_us() - t_bb0;

		if (bb_dt > m54.bb_fin_us_max) {
			m54.bb_fin_us_max = bb_dt;
		}
		if (sc->rx.type == BR_DM3 && bb_dt > m54.dm3_bb_max) {
			m54.dm3_bb_max = bb_dt;
		} else if (sc->rx.type == BR_DH3 && bb_dt > m54.dh3_bb_max) {
			m54.dh3_bb_max = bb_dt;
		}
		m54.bb_sum += bb_dt;
		m54.bb_cnt++;
		pl_ok = (pl_st == BR_PL_OK);
		if (pl_ok) {
			if (sc->rx.type == BR_DM3) {
				m54.dm3_crc_ok++;
			} else if (sc->rx.type == BR_DH3) {
				m54.dh3_crc_ok++;
			}
		}

		/* Empirical EasyDMA visibility check at BCC=112 vs verified END contents. */
		if (pl_ok && ll.c.rx_dma_probe_valid && sc->rx.geom.dma_bytes >= 15U) {
			m54.dma_hdr_checks++;
			if (ll.c.rx_b12_at_hdr != ((const volatile uint8_t *)rxbuf)[12]) {
				m54.dma_b12_miss++;
			}
			if (ll.c.rx_b13_at_hdr != ((const volatile uint8_t *)rxbuf)[13]) {
				m54.dma_b13_miss++;
			}
			if (ll.c.rx_b14_at_hdr != ((const volatile uint8_t *)rxbuf)[14]) {
				m54.dma_b14_miss++;
			}
		}

		if (pl_ok && !sc->rx.is_dup && sc->enc_rx) {
			uint32_t t_ccm0 = now_us();
			uint8_t hbytes = sc->rx.pl_hdr.hdr_bytes;
			uint8_t len = sc->rx.pl_hdr.len;
			struct br_ccm_params cp = {
				.iv = {0},
				.payload_counter = sc->rx_ctr,
				.direction = 0,
				.zero_len_cont =
					(sc->rx.pl_hdr.llid == BR_BB_LLID_CONT && len == 0U),
				.pkt_hdr_lsb = (uint8_t)((sc->rx.am & 7U) | (sc->rx.type << 3)),
				.llid = sc->rx.pl_hdr.llid,
			};
			bool hit;

			memcpy(cp.iv, ll.c.enc_iv, 8);
			hit = br_ccm_dec_stream_matches(&ll.c.rx_stream, &cp, len);
			if (hit) {
				uint16_t off = ll.c.rx_stream.off;
				uint16_t rem = (uint16_t)(len - off);

				mic_ok = br_ccm_dec_stream_update(&ll.c.enc_ctx, &ll.c.rx_stream,
								  pl + hbytes + off, rem,
								  dec_body + off) &&
					 br_ccm_dec_stream_finish(&ll.c.rx_stream,
								  pl + hbytes + len);
			} else {
				const struct br_ccm_dec_stream *st = &ll.c.rx_stream;
				uint32_t mask = 0U;

				if (!st->valid) {
					mask |= BIT(0);
				}
				if (st->len != len) {
					mask |= BIT(1);
				}
				if (st->pkt_hdr_lsb != (cp.pkt_hdr_lsb & 0x7fU)) {
					mask |= BIT(2);
				}
				if (st->llid != (cp.llid & 0x03U)) {
					mask |= BIT(3);
				}
				if (st->direction != (cp.direction & 1U)) {
					mask |= BIT(4);
				}
				if (st->zero_len_cont != cp.zero_len_cont) {
					mask |= BIT(5);
				}
				if (st->payload_counter !=
				    (cp.payload_counter & 0x0000007FFFFFFFFFULL)) {
					mask |= BIT(6);
				}
				m54.stream_miss_mask |= mask;
				mic_ok = br_ccm_decrypt_ctx(&ll.c.enc_ctx, &cp, pl + hbytes, len,
							    dec_body);
			}
			/* One-time read-only diagnostic on first MIC failure (never alters mic_ok). */
			if (!mic_ok && !m54.mic_diag_captured) {
				static uint8_t probe_pt[BR_RX_DEC_CAP];
				uint8_t pmask = 0U;
				struct br_ccm_params tp = cp;

				if (br_ccm_decrypt_ctx(&ll.c.enc_ctx, &tp, pl + hbytes, len,
						       probe_pt)) {
					pmask |= BIT(0);
				}
				tp.payload_counter = sc->rx_ctr + 1ULL;
				if (br_ccm_decrypt_ctx(&ll.c.enc_ctx, &tp, pl + hbytes, len,
						       probe_pt)) {
					pmask |= BIT(1);
				}
				tp.payload_counter = sc->rx_ctr + 2ULL;
				if (br_ccm_decrypt_ctx(&ll.c.enc_ctx, &tp, pl + hbytes, len,
						       probe_pt)) {
					pmask |= BIT(2);
				}
				if (sc->rx_ctr > 0ULL) {
					tp.payload_counter = sc->rx_ctr - 1ULL;
					if (br_ccm_decrypt_ctx(&ll.c.enc_ctx, &tp, pl + hbytes, len,
							       probe_pt)) {
						pmask |= BIT(3);
					}
				}
				m54.mic_diag_type = sc->rx.type;
				m54.mic_diag_len = len;
				m54.mic_diag_llid = sc->rx.pl_hdr.llid;
				m54.mic_diag_seqn = sc->rx.seqn;
				m54.mic_diag_hit = hit ? 1U : 0U;
				m54.mic_diag_off = ll.c.rx_stream.off;
				m54.mic_diag_ctr_lo = (uint32_t)sc->rx_ctr;
				m54.mic_diag_probe_mask = pmask;
				m54.mic_diag_captured = true;
			}
			/* One-shot validity clear now; full workspace wipe deferred past arm_txen(). */
			ll.c.rx_stream.valid = false;
			uint32_t ccm_dt = now_us() - t_ccm0;

			if (hit) {
				m54.stream_hit++;
				m54.ccm_hit_sum += ccm_dt;
				if (ccm_dt > m54.ccm_hit_max) {
					m54.ccm_hit_max = ccm_dt;
				}
			} else {
				m54.stream_miss++;
				m54.ccm_miss_sum += ccm_dt;
				if (ccm_dt > m54.ccm_miss_max) {
					m54.ccm_miss_max = ccm_dt;
				}
			}
			if (ccm_dt > m54.ccm_fin_us_max) {
				m54.ccm_fin_us_max = ccm_dt;
			}
		} else {
			ll.c.rx_stream.valid = false;
		}
	} else {
		ll.c.rx_stream.valid = false;
	}

	/* Clean all RX events and disable RADIO BEFORE switching direction. */
	uint32_t t_rstop0 = now_us();

	radio_stop();
	uint32_t t_after_rstop = now_us();
	uint32_t rstop_dt = t_after_rstop - t_rstop0;

	if (rstop_dt > m54.rstop_max) {
		m54.rstop_max = rstop_dt;
	}
	m54.rstop_sum += rstop_dt;
	m54.rstop_cnt++;

	if (check_end_dma) {
		m54.dma_end_checks++;
		if (((const volatile uint8_t *)rxbuf)[dma_last_idx] != b_last_before_stop) {
			m54.dma_end_miss++;
		}
	}
	if (ll.c.rx_mid_dma_valid && pl_ok) {
		m54.dma_mid_checks++;
		if (((const volatile uint8_t *)rxbuf)[ll.c.rx_mid_dma_idx] != ll.c.rx_mid_dma_val) {
			m54.dma_mid_miss++;
		}
	}

	bool was_tx_valid = sc->tx_valid;
#if defined(CONFIG_BR_SW_DIAG)
	uint8_t trace_pending_type = ll.c.last_tx_type;
	uint8_t trace_pending_seqn = sc->tx_seqn;
#endif
	uint32_t qfree = k_msgq_num_free_get(&ev_q);
	bool will_emit_tx_done = was_tx_valid && sc->tx_is_acl && sc->rx.hdr_valid &&
				 sc->rx.am == sc->cfg.own_am && sc->rx.arqn != 0U;

	if (will_emit_tx_done && qfree > 0U) {
		qfree--;
	}

	struct br_sched_fin_in fin_in = {
		.src = src,
		.t_now_us = now_us(),
		.pl_decode_ok = pl_ok,
		.pl_st = pl_st,
		.mic_ok = mic_ok,
		.evq_free = qfree,
	};
	struct br_sched_fin_out fin_out;

	br_sched_finalize_rx(sc, &fin_in, &fin_out);
	if (!fin_out.finalized) {
		return;
	}

	uint8_t rx_ch = ll.c.rx_ch;
	bool defer_tx_done = false;
	bool defer_rx_ev = false;

	if (!sc->rx.hdr_valid) {
		stat.rx_bad++;
#if defined(CONFIG_BR_SW_DIAG)
		struct ll_trace_entry trace = {
			.t_us = t_start,
			.clk = clk,
			.channel = rx_ch,
			.event = LL_TRACE_BADHDR,
			.rx_type = 0xff,
			.pending_type = trace_pending_type,
			.pending_seqn = trace_pending_seqn,
			.rx_aux = was_tx_valid ? LL_TRACE_TX_PENDING : 0,
		};

		ll_trace_push(&trace);
#endif
		goto next;
	}

	if (sc->rx.am != sc->cfg.own_am && sc->rx.am != 0U) {
#if defined(CONFIG_BR_SW_DIAG)
		struct ll_trace_entry trace = {
			.t_us = t_start,
			.clk = clk,
			.channel = rx_ch,
			.event = LL_TRACE_BADAM,
			.rx_type = sc->rx.type,
			.rx_flags = ll_trace_rx_flags(sc->rx.flow, sc->rx.arqn, sc->rx.seqn),
			.pending_type = trace_pending_type,
			.pending_seqn = trace_pending_seqn,
			.rx_aux = was_tx_valid ? LL_TRACE_TX_PENDING : 0,
		};

		ll_trace_push(&trace);
#endif
		goto next;
	}

	stat.rx_ok++;
	ch_ok[rx_ch]++;
	stat.types[sc->rx.type & 15U]++;

#if defined(CONFIG_BR_SW_DIAG)
	if (sc->rx.type == BR_DH1 || sc->rx.type == BR_DH3) {
		ll_trace_dm1_streak = 0;
	} else if (sc->rx.type == BR_DM1 && ll_trace_dm1_streak < LL_TRACE_DM1_STREAK) {
		ll_trace_dm1_streak++;
	}
	if (ll_trace_dm1_streak == LL_TRACE_DM1_STREAK && !ll_trace_dm1_marked) {
		ll_trace_dm1_marked =
			br_ll_trace_mark(BR_LL_TRACE_DM1_STREAK, LL_TRACE_DM1_STREAK, 0);
	}
#endif

	/* Broadcast (AM == 0): resynced by br_sched_finalize_rx, never consumes own TX ACK or replies. */
	if (sc->rx.am == 0U) {
#if defined(CONFIG_BR_SW_DIAG)
		struct ll_trace_entry trace = {
			.t_us = t_start,
			.clk = clk,
			.channel = rx_ch,
			.event = LL_TRACE_BCAST,
			.rx_type = sc->rx.type,
			.rx_flags = ll_trace_rx_flags(sc->rx.flow, sc->rx.arqn, sc->rx.seqn),
			.pending_type = trace_pending_type,
			.pending_seqn = trace_pending_seqn,
			.rx_aux = was_tx_valid ? LL_TRACE_TX_PENDING : 0,
		};

		ll_trace_push(&trace);
#endif
		goto next;
	}

	/* Uplink ACK pop (LMP or ACL): tx_valid transitioned true -> false inside br_sched_finalize_rx.
	 * Queue pop happens now so TX selection sees the next entry; k_msgq_put() is deferred until
	 * right after arm_txen() (or at next: on late/non-TX paths) to keep the TX arm path tight.
	 */
	if (was_tx_valid && !sc->tx_valid && txq_r != txq_w) {
		defer_tx_done = fin_out.emit_tx_done;
		txq_r++;
	}

	/* Payload accounting & commit-once delivery (k_msgq_put deferred past arm_txen) */
	if (sc->rx.has_payload) {
		if (IS_ENABLED(CONFIG_BR_SW_DIAG)) {
			rx_diag.payloads++;
			if (fin_out.nak_reason == BR_NAK_NONE && fin_out.is_dup) {
				rx_diag.duplicates++;
			}
		}
		switch (fin_out.nak_reason) {
		case BR_NAK_NONE:
			break;
		case BR_NAK_FEC:
			m54.nak_fec++;
			stat.pay_bad++;
			break;
		case BR_NAK_LEN:
			m54.nak_len++;
			if (IS_ENABLED(CONFIG_BR_SW_DIAG)) {
				rx_diag.len_bad++;
			}
			stat.pay_bad++;
			break;
		case BR_NAK_LLID:
			m54.nak_llid++;
			if (IS_ENABLED(CONFIG_BR_SW_DIAG)) {
				rx_diag.llid_bad++;
			}
			stat.pay_bad++;
			break;
		case BR_NAK_CRC:
			m54.nak_crc++;
			if (IS_ENABLED(CONFIG_BR_SW_DIAG)) {
				rx_diag.crc_bad++;
			}
			stat.pay_bad++;
			break;
		case BR_NAK_MIC:
			m54.nak_mic++;
			stat.mic_bad++;
			stat.pay_bad++;
			break;
		case BR_NAK_QUEUE_FULL:
			m54.nak_qfull++;
			if (IS_ENABLED(CONFIG_BR_SW_DIAG)) {
				rx_diag.queue_full++;
			}
			stat.pay_bad++;
			break;
		default:
			stat.pay_bad++;
			break;
		}

		if (fin_out.deliver_rx) {
			defer_rx_ev = true;
		}
	} else if (fin_out.nak_reason == BR_NAK_UNSUPPORTED_TYPE) {
		m54.nak_unsup++;
	}

	/* ---- response at k+1 (1-slot) or k+3 (3-slot) ---- */
	{
		struct txent *e = NULL;
		uint8_t rtype = BR_NULL;
		uint8_t pb[40];
		uint32_t pbytes = 0U;
		bool is_3slot = (fin_out.slots_occupied == 3U);
		uint32_t rclk = fin_out.reply_clk;
		uint8_t tx_ch = is_3slot ? ll.c.tx_ch_3slot : ll.c.tx_ch_1slot;
		uint32_t resp_ofs_us = is_3slot ? 1875U : 625U;
		uint32_t t_txen_raw = t_start + resp_ofs_us - TX_RAMP_US;

#if defined(CONFIG_BR_SW_DIAG)
		struct ll_trace_entry trace = {
			.t_us = t_start,
			.clk = clk,
			.channel = rx_ch,
			.event = LL_TRACE_RX,
			.rx_type = sc->rx.type,
			.rx_flags = ll_trace_rx_flags(sc->rx.flow, sc->rx.arqn, sc->rx.seqn),
			.pending_type = trace_pending_type,
			.pending_seqn = trace_pending_seqn,
			.rx_aux = was_tx_valid ? LL_TRACE_TX_PENDING : 0,
		};

		if (was_tx_valid && !sc->tx_valid) {
			trace.rx_aux |= LL_TRACE_TX_ACKED;
		}
		if (sc->rx.has_payload) {
			trace.rx_flags |= LL_TRACE_PAYLOAD;
			trace.rx_len = sc->rx.pl_hdr.len;
			trace.rx_llid = sc->rx.pl_hdr.llid;
			if (fin_out.is_dup) {
				trace.rx_flags |= LL_TRACE_DUP;
			}
			if (fin_out.nak_reason == BR_NAK_NONE) {
				trace.rx_flags |= LL_TRACE_PAYLOAD_OK;
			} else if (fin_out.nak_reason == BR_NAK_LEN) {
				trace.rx_flags |= LL_TRACE_LEN_BAD;
			} else if (fin_out.nak_reason == BR_NAK_CRC ||
				   fin_out.nak_reason == BR_NAK_FEC) {
				trace.rx_flags |= LL_TRACE_CRC_BAD;
			} else if (fin_out.nak_reason == BR_NAK_MIC) {
				trace.rx_aux |= LL_TRACE_MIC_BAD;
			} else if (fin_out.nak_reason == BR_NAK_QUEUE_FULL) {
				trace.rx_aux |= LL_TRACE_QUEUE_FULL;
			} else if (fin_out.nak_reason == BR_NAK_LLID) {
				trace.rx_aux |= LL_TRACE_LLID_BAD;
			}
		}
#endif
		if (sc->peer_flow && txq_peek(&e) && (!sc->enc_tx || txent_enc_ready(e))) {
			uint8_t body = e->len;

			pb[0] = (e->llid & 3U) | (1U << 2);
			if (sc->enc_tx) {
				body = e->enc_blen;
				rtype = e->enc_type;
				memcpy(pb + 1, e->enc_body, body);
			} else {
				rtype = e->len <= 17U ? BR_DM1 : BR_DH1;
				memcpy(pb + 1, e->data, e->len);
			}
			pb[0] |= (uint8_t)(e->len << 3);
			pbytes = 1U + body;
		} else if (sc->tx_valid) {
			sc->tx_valid = false;
			sc->tx_is_acl = false;
		}

		uint32_t pnb = pbytes * 8U + 16U;
		uint32_t bits =
			82U + (pbytes ? (rtype == BR_DM1 ? ((pnb + 9U) / 10U) * 15U : pnb) : 0U);

		if (!fin_out.reply_armed) {
			stat.late++;
			ll_54l_record_post_slack(sc->rx.type, is_3slot, now_us() - t_start,
						 fin_out.slack_us, true);
#if defined(CONFIG_BR_SW_DIAG)
			trace.response_us = (uint16_t)(now_us() - t_start);
			trace.tx_type = rtype;
			trace.tx_flags = (ll.c.flow_tx ? LL_TRACE_FLOW : 0) |
					 (fin_out.tx_arqn ? LL_TRACE_ARQN : 0) |
					 (sc->tx_seqn ? LL_TRACE_SEQN : 0);
			trace.tx_len = e ? e->len : 0;
			trace.tx_llid = e ? e->llid : 0;
			trace.tx_seqn = sc->tx_seqn;
			trace.tx_status = 2;
			ll_trace_push(&trace);
#endif
			goto next;
		}

		radio_cfg_tx(tx_ch, ll.c.peer_sw, txbuf, (bits + 7U) / 8U);
		nrf_radio_int_enable(NRF_RADIO, NRF_RADIO_INT_DISABLED_MASK);

		uint32_t t_pre_arm = now_us();
		int32_t pre_slack =
			(int32_t)((t_txen_raw - BR_SCHED_TX_GUARD_US) - t_pre_arm);

		if (pre_slack < 0) {
			/* Missed deadline during event push / TX config: never arm a past TXEN. */
			radio_stop();
			stat.late++;
			ll_54l_record_post_slack(sc->rx.type, is_3slot, t_pre_arm - t_start,
						 pre_slack, true);
#if defined(CONFIG_BR_SW_DIAG)
			trace.response_us = (uint16_t)(t_pre_arm - t_start);
			trace.tx_type = rtype;
			trace.tx_flags = (ll.c.flow_tx ? LL_TRACE_FLOW : 0) |
					 (fin_out.tx_arqn ? LL_TRACE_ARQN : 0) |
					 (sc->tx_seqn ? LL_TRACE_SEQN : 0);
			trace.tx_len = e ? e->len : 0;
			trace.tx_llid = e ? e->llid : 0;
			trace.tx_seqn = sc->tx_seqn;
			trace.tx_status = 2;
			ll_trace_push(&trace);
#endif
			goto next;
		}

		arm_txen(fin_out.t_txen_us);
		uint32_t t_armed = now_us();
		int32_t post_slack =
			(int32_t)((t_txen_raw - BR_SCHED_TX_GUARD_US) - t_armed);
		uint32_t fin_dt = t_armed - t_fin0;
		uint32_t tail_dt = t_armed - t_after_rstop;

		if (fin_dt > m54.fin_total_us_max) {
			m54.fin_total_us_max = fin_dt;
		}
		if (sc->rx.type == BR_DM3 && fin_dt > m54.dm3_fin_max) {
			m54.dm3_fin_max = fin_dt;
		} else if (sc->rx.type == BR_DH3 && fin_dt > m54.dh3_fin_max) {
			m54.dh3_fin_max = fin_dt;
		}
		if (sc->rx.has_payload) {
			if (fin_out.deliver_rx) {
				if (fin_dt > m54.fin_new_max) {
					m54.fin_new_max = fin_dt;
				}
				if (tail_dt > m54.tail_new_max) {
					m54.tail_new_max = tail_dt;
				}
			} else if (fin_out.is_dup) {
				if (fin_dt > m54.fin_dup_max) {
					m54.fin_dup_max = fin_dt;
				}
				if (tail_dt > m54.tail_dup_max) {
					m54.tail_dup_max = tail_dt;
				}
			}
		}
		ll_54l_record_post_slack(sc->rx.type, is_3slot, t_armed - t_start, post_slack,
					 false);

		if (e != NULL) {
			br_sched_tx_mark_inflight(sc, e->acl != 0U);
			ll.c.last_tx_type = rtype;
		}
		ll.state = LL_CONN_TX;
		stat.tx++;
#if defined(CONFIG_BR_SW_DIAG)
		trace.response_us = (uint16_t)(t_armed - t_start);
		trace.tx_type = rtype;
		trace.tx_flags = (ll.c.flow_tx ? LL_TRACE_FLOW : 0) |
				 (fin_out.tx_arqn ? LL_TRACE_ARQN : 0) |
				 (sc->tx_seqn ? LL_TRACE_SEQN : 0);
		trace.tx_len = e ? e->len : 0;
		trace.tx_llid = e ? e->llid : 0;
		trace.tx_seqn = sc->tx_seqn;
		trace.tx_status = 1;
		ll_trace_push(&trace);
#endif
		(void)build_pkt(txbuf, BR_TX_BUF_LEN, ll.c.peer_sw, ll.c.am, rtype, ll.c.flow_tx,
				fin_out.tx_arqn, sc->tx_seqn, pb, pbytes, rtype == BR_DM1,
				ll.c.uap, br_wh_state_clk(rclk));
		conn_rx_post_events(sc, defer_tx_done, defer_rx_ev, pl, dec_body);
		enc_prep_head();
		return;
	}
next:
	conn_rx_post_events(sc, defer_tx_done, defer_rx_ev, pl, dec_body);
	enc_prep_head();
	if (fin_out.link_lost) {
		conn_lost(0x08);
		return;
	}
	conn_arm_rx();
}

static void conn_rx_stage_mid(bool phyend_pending, enum br_rx_event_src trig_src)
{
	struct br_sched_ctx *sc = &ll.c.sched;

	if (sc->rx.finalized || sc->rx.stage != BR_RX_ST_WAIT_MID) {
		sc->dup_evt_ignored_cnt++;
		return;
	}

	uint32_t t_mid0 = now_us();

	if (trig_src == BR_RX_EVT_BCMATCH && !phyend_pending && sc->rx.mid_plan.use_mid) {
		int32_t mid_bcc_dt =
			(int32_t)(t_mid0 - (TMR->CC[CC_ADDR] + (uint32_t)sc->rx.mid_plan.bcc_mid));

		if (m54.bcc_mid_dt_cnt == 0U || mid_bcc_dt < m54.bcc_mid_dt_min) {
			m54.bcc_mid_dt_min = mid_bcc_dt;
		}
		if (m54.bcc_mid_dt_cnt == 0U || mid_bcc_dt > m54.bcc_mid_dt_max) {
			m54.bcc_mid_dt_max = mid_bcc_dt;
		}
		m54.bcc_mid_dt_sum += mid_bcc_dt;
		m54.bcc_mid_dt_cnt++;
	}

	disarm_sched();
	ll.c.rx_timer_mode = RX_TMR_NONE;

	int32_t bit_dt = (int32_t)(t_mid0 - TMR->CC[CC_ADDR]);
	uint32_t cur_bit = (bit_dt > 0) ? (uint32_t)bit_dt : 0U;
	bool end_now = phyend_pending || nrf_radio_event_check(NRF_RADIO, BR_RADIO_EVENT_END);
	struct br_sched_step_out step;

	br_sched_on_mid(sc, cur_bit, end_now, &step);
	if (step.action == BR_RX_ACT_NONE) {
		return;
	}

	/* Arm end checkpoint BEFORE running midpoint FEC/dewhiten/CCM MAC work. */
	if (step.action == BR_RX_ACT_ARM_END) {
		conn_rx_arm_step(&step, RX_TMR_END_FALLBACK);
	}

	if (ll.c.rx_dec_ready && sc->rx.mid_plan.use_mid) {
		size_t mid_avail = end_now ? BR_RX_CONN_STATLEN
					   : (size_t)((sc->rx.mid_plan.bcc_mid - 2U) / 8U);

		if (trig_src == BR_RX_EVT_BCMATCH && !end_now && mid_avail > 0U &&
		    mid_avail <= BR_RX_CONN_STATLEN) {
			ll.c.rx_mid_dma_idx = (uint16_t)(mid_avail - 1U);
			ll.c.rx_mid_dma_val =
				((const volatile uint8_t *)rxbuf)[ll.c.rx_mid_dma_idx];
			ll.c.rx_mid_dma_valid = true;
		}
		enum br_pl_status mst = br_pl_rx_dec_step(
			&ll.c.rx_dec, rxbuf, mid_avail, sizeof(rxbuf), br_ll_rx_ws.pl,
			sizeof(br_ll_rx_ws.pl), sc->rx.mid_plan.mid_decode_bytes);

		if (mst == BR_PL_OK && ll.c.rx_stream.valid) {
			if (!br_ccm_dec_stream_update(&ll.c.enc_ctx, &ll.c.rx_stream,
						      br_ll_rx_ws.pl + sc->rx.pl_hdr.hdr_bytes,
						      sc->rx.mid_plan.mid_mac_bytes,
						      br_ll_rx_ws.dec_body)) {
				br_ccm_dec_stream_invalidate(&ll.c.rx_stream);
			}
		} else {
			br_ccm_dec_stream_invalidate(&ll.c.rx_stream);
		}
		ll.c.rx_mid_done = true;
	}

	uint32_t mid_dt = now_us() - t_mid0;

	if (mid_dt > m54.mid_us_max) {
		m54.mid_us_max = mid_dt;
	}

	if (step.action == BR_RX_ACT_FINALIZE_NOW) {
		conn_rx_finalize(trig_src, false);
	}
}

static void conn_rx_stage0_hdr(bool phyend_pending, enum br_rx_event_src trig_src)
{
	struct br_sched_ctx *sc = &ll.c.sched;

	if (sc->rx.finalized ||
	    (sc->rx.stage != BR_RX_ST_WAIT_ADDR && sc->rx.stage != BR_RX_ST_WAIT_HDR)) {
		sc->dup_evt_ignored_cnt++;
		return;
	}

	uint32_t t_enter = now_us();

	if (!sc->rx.addr_seen) {
		br_sched_on_addr(sc, TMR->CC[CC_ADDR]);
	}
	if (trig_src == BR_RX_EVT_BCMATCH && !phyend_pending) {
		int32_t hdr_bcc_dt = (int32_t)(t_enter - (TMR->CC[CC_ADDR] + BR_SCHED_HDR_BCC));

		if (m54.bcc_hdr_dt_cnt == 0U || hdr_bcc_dt < m54.bcc_hdr_dt_min) {
			m54.bcc_hdr_dt_min = hdr_bcc_dt;
		}
		if (m54.bcc_hdr_dt_cnt == 0U || hdr_bcc_dt > m54.bcc_hdr_dt_max) {
			m54.bcc_hdr_dt_max = hdr_bcc_dt;
		}
		m54.bcc_hdr_dt_sum += hdr_bcc_dt;
		m54.bcc_hdr_dt_cnt++;

		ll.c.rx_b12_at_hdr = ((const volatile uint8_t *)rxbuf)[12];
		ll.c.rx_b13_at_hdr = ((const volatile uint8_t *)rxbuf)[13];
		ll.c.rx_b14_at_hdr = ((const volatile uint8_t *)rxbuf)[14];
		ll.c.rx_dma_probe_valid = true;
	}

	disarm_sched();
	ll.c.rx_timer_mode = RX_TMR_NONE;

	uint8_t wh = br_wh_state_clk(sc->cur_clk);
	bool addr_ok = (rxbuf[0] == ll.c.peer_sw[5] && rxbuf[1] == ll.c.peer_sw[6] &&
			rxbuf[2] == ll.c.peer_sw[7]);
	struct hdr h = {0};
	struct br_sched_hdr_in hin = {0};

	hin.sync_hec_ok = addr_ok && hdr_decode(rxbuf, wh, ll.c.uap, &h);
	ll.c.rx_dec_ready = false;
	if (hin.sync_hec_ok) {
		hin.am = h.am;
		hin.type = h.type;
		hin.flow = h.flow;
		hin.arqn = h.arqn;
		hin.seqn = h.seqn;
		if (h.am == sc->cfg.own_am &&
		    (h.type == BR_DM1 || h.type == BR_DH1 ||
		     (sc->cfg.allow_3slot_rx && (h.type == BR_DM3 || h.type == BR_DH3)))) {
			size_t hdr_avail =
				phyend_pending ? BR_RX_CONN_STATLEN : (BR_SCHED_HDR_BCC / 8U);

			hin.pl_hdr_st = br_pl_rx_dec_begin(&ll.c.rx_dec, h.type, rxbuf, hdr_avail,
							   sizeof(rxbuf), wh, ll.c.uap,
							   sc->enc_rx);
			hin.pl_hdr = ll.c.rx_dec.hdr;
			ll.c.rx_dec_ready = (hin.pl_hdr_st == BR_PL_OK);
		} else {
			hin.pl_hdr_st = BR_PL_ERR_TYPE;
		}
	}

	uint32_t t_after_hdr = now_us();
	uint32_t hdr_dt = t_after_hdr - t_enter;

	if (hdr_dt > m54.hdr_us_max) {
		m54.hdr_us_max = hdr_dt;
	}
	int32_t bit_dt = (int32_t)(t_after_hdr - TMR->CC[CC_ADDR]);
	uint32_t cur_bit = (bit_dt > 0) ? (uint32_t)bit_dt : 0U;
	bool end_now = phyend_pending || nrf_radio_event_check(NRF_RADIO, BR_RADIO_EVENT_END);
	struct br_sched_step_out step;

	br_sched_on_hdr(sc, &hin, cur_bit, end_now, &step);

	switch (step.action) {
	case BR_RX_ACT_ARM_MID:
		conn_rx_arm_step(&step, RX_TMR_MID_FALLBACK);
		conn_rx_prep_ccm_stage0(sc, &step);
		break;
	case BR_RX_ACT_RUN_MID_NOW:
		conn_rx_prep_ccm_stage0(sc, &step);
		conn_rx_stage_mid(end_now, trig_src);
		break;
	case BR_RX_ACT_ARM_END:
		conn_rx_arm_step(&step, RX_TMR_END_FALLBACK);
		conn_rx_prep_ccm_stage0(sc, &step);
		break;
	case BR_RX_ACT_FINALIZE_NOW:
		conn_rx_finalize(trig_src, false);
		break;
	case BR_RX_ACT_NONE:
	default:
		break;
	}
}

static void conn_rx_handle_bcc(bool phyend_pending)
{
	struct br_sched_ctx *sc = &ll.c.sched;

	if (sc->rx.finalized) {
		sc->dup_evt_ignored_cnt++;
		return;
	}
	switch (sc->rx.stage) {
	case BR_RX_ST_WAIT_ADDR:
	case BR_RX_ST_WAIT_HDR:
		m54.ev_bcc_hdr++;
		conn_rx_stage0_hdr(phyend_pending, BR_RX_EVT_BCMATCH);
		break;
	case BR_RX_ST_WAIT_MID:
		m54.ev_bcc_mid++;
		conn_rx_stage_mid(phyend_pending, BR_RX_EVT_BCMATCH);
		break;
	case BR_RX_ST_WAIT_END:
	{
		uint32_t t_end_isr = now_us();
		int32_t end_bcc_dt =
			(int32_t)(t_end_isr - (TMR->CC[CC_ADDR] + (uint32_t)sc->rx.geom.bcc_end));

		if (m54.bcc_end_dt_cnt == 0U || end_bcc_dt < m54.bcc_end_dt_min) {
			m54.bcc_end_dt_min = end_bcc_dt;
		}
		if (m54.bcc_end_dt_cnt == 0U || end_bcc_dt > m54.bcc_end_dt_max) {
			m54.bcc_end_dt_max = end_bcc_dt;
		}
		m54.bcc_end_dt_sum += end_bcc_dt;
		m54.bcc_end_dt_cnt++;
		m54.ev_bcc_end++;
		conn_rx_finalize(BR_RX_EVT_BCMATCH, true);
		break;
	}
	default:
		sc->dup_evt_ignored_cnt++;
		break;
	}
}

#else /* !CONFIG_BR_SW_3SLOT_RX_CAPABLE (nRF52840 original 48 B 1-slot path) */

/* Decode the payload of a DM1/DH1 packet. Returns true when the CRC (and the MIC
 * when encryption is on) is valid. On success *llid, *len, and pl describe the body.
 */
static bool rx_payload(const struct hdr *h, uint32_t clk, uint8_t *pl, uint8_t *llid, uint8_t *len)
{
	uint8_t *tmp = br_ll_rx_ws.fec_tmp;
	uint16_t maxl = h->type == BR_DM1 ? 17U : 27U;
	/* the length field excludes the MIC, which sits between the body and the CRC */
	uint8_t mic = ll.c.enc_rx ? 4 : 0;

	if (h->type == BR_DM1) {
		memset(tmp, 0, BR_RX_1SLOT_PL_LEN);
		/* blocks beyond the payload are noise: rely on the CRC only */
		(void)br_fec23_get(tmp, rxbuf, 82, mic ? 20 : 16);
		memcpy(pl, tmp, mic ? 25 : 20);
	} else {
		br_bits_copy(pl, 0, rxbuf, 82, mic ? 272 : 240);
	}
	br_whiten(pl, 0, h->type == BR_DH1 ? (mic ? 272 : 240) : (mic ? 200 : 160), br_wh_state_clk(clk), 18);

	uint8_t phdr = pl[0];
	uint16_t l = (uint16_t)(phdr >> 3);

	if (l > maxl || l > BR_ACL_RX_MAX) {
		if (IS_ENABLED(CONFIG_BR_SW_DIAG)) {
			rx_diag.len_bad++;
		}
		return false;
	}
	uint16_t crc = br_crc16(pl, 8U * (1U + l + mic), ll.c.uap);
	uint16_t rcv = 0;

	for (int j = 0; j < 16; j++) {
		rcv = (rcv << 1) | br_bits_get(pl, 8U * (1U + l + mic) + j, 1);
	}
	if (crc != rcv) {
		if (IS_ENABLED(CONFIG_BR_SW_DIAG)) {
			rx_diag.crc_bad++;
		}
		return false;
	}
	*llid = phdr & 3;
	*len = (uint8_t)l;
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

	if (bcc < 8U * BR_RX_CONN_STATLEN) {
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
#if defined(CONFIG_BR_SW_DIAG)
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
#if defined(CONFIG_BR_SW_DIAG)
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
#if defined(CONFIG_BR_SW_DIAG)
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
#if defined(CONFIG_BR_SW_DIAG)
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
				ll_ev_post_simple(BR_EV_TX_DONE, 0);
			}
			txq_r++;
		}
	}
	ll.c.peer_flow = h.flow;

	/* ---- payload ---- */
#if defined(CONFIG_BR_SW_DIAG)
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
		uint8_t *pl = br_ll_rx_ws.pl;
		uint8_t llid = 0, len = 0;

		memset(pl, 0, BR_RX_1SLOT_PL_LEN);
#if defined(CONFIG_BR_SW_DIAG)
		uint32_t len_bad_before = rx_diag.len_bad;
		uint32_t crc_bad_before = rx_diag.crc_bad;
		bool trace_mic_bad = false;
		bool trace_queue_full = false;
		bool trace_llid_bad = false;
#endif
		bool ok = rx_payload(&h, clk, pl, &llid, &len);
		bool dup = ll.c.rx_seqn_init && h.seqn == ll.c.rx_seqn_last;

#if defined(CONFIG_BR_SW_DIAG)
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
		if (IS_ENABLED(CONFIG_BR_SW_DIAG)) {
			rx_diag.payloads++;
			if (ok && dup) {
				rx_diag.duplicates++;
			}
		}
		if (ok && !dup && llid == 0) {
			if (IS_ENABLED(CONFIG_BR_SW_DIAG)) {
				rx_diag.llid_bad++;
			}
#if defined(CONFIG_BR_SW_DIAG)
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
			uint8_t *body = br_ll_rx_ws.dec_body;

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
#if defined(CONFIG_BR_SW_DIAG)
				trace_mic_bad = true;
#endif
			}
		}
		if (ok && !dup) {
			if (k_msgq_num_free_get(&ev_q) == 0) {
				if (IS_ENABLED(CONFIG_BR_SW_DIAG)) {
					rx_diag.queue_full++;
				}
#if defined(CONFIG_BR_SW_DIAG)
				trace_queue_full = true;
#endif
				ok = false; /* no room: NAK */
			} else {
				struct br_ll_ev *ev = &br_ll_rx_ws.ev;

				ev->type = BR_EV_RX;
				ev->llid = llid;
				ev->len = len;
				ev->reason = 0;
				memcpy(ev->data, pl + 1, len);
				k_msgq_put(&ev_q, ev, K_NO_WAIT);
				ll.c.rx_seqn_last = h.seqn;
				ll.c.rx_seqn_init = true;
				if (ll.c.enc_rx) {
					ll.c.rx_ctr++;
				}
			}
		}
#if defined(CONFIG_BR_SW_DIAG)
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
#if defined(CONFIG_BR_SW_DIAG)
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
#if defined(CONFIG_BR_SW_DIAG)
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
#if defined(CONFIG_BR_SW_DIAG)
			trace.tx_status = 2;
			ll_trace_push(&trace);
#endif
			conn_advance(4);
			goto next;
		}
		arm_txen(t_txen);
		ll.state = LL_CONN_TX;
		stat.tx++;
#if defined(CONFIG_BR_SW_DIAG)
		trace.tx_status = 1;
		ll_trace_push(&trace);
#endif
		conn_advance(4);
		(void)build_pkt(txbuf, BR_TX_BUF_LEN, ll.c.peer_sw, ll.c.am, rtype, ll.c.flow_tx,
				ll.c.arqn, ll.c.tx_seqn, pb, pbytes, rtype == BR_DM1, ll.c.uap,
				br_wh_state_clk(rclk));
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
#endif /* CONFIG_BR_SW_3SLOT_RX_CAPABLE */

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
#if defined(CONFIG_BR_SW_3SLOT_RX_CAPABLE)
			llog(L_CONN_UP, ll.c.sched.clk_ref, ll.c.sched.t_ref);
#else
			llog(L_CONN_UP, ll.c.clk_ref, ll.c.t_ref);
#endif
			conn_arm_rx();
		}
		break;
	case LL_CONN_RX:
#if defined(CONFIG_BR_SW_3SLOT_RX_CAPABLE)
	{
		uint32_t seq_id = ll.c.rx_seq_id;
		bool ev_bcc = nrf_radio_event_check(NRF_RADIO, NRF_RADIO_EVENT_BCMATCH);
		bool ev_end = nrf_radio_event_check(NRF_RADIO, BR_RADIO_EVENT_END);

		if (ev_bcc) {
			nrf_radio_event_clear(NRF_RADIO, NRF_RADIO_EVENT_BCMATCH);
		}
		if (ev_end) {
			nrf_radio_event_clear(NRF_RADIO, BR_RADIO_EVENT_END);
		}
		if (ev_bcc) {
			conn_rx_handle_bcc(ev_end);
		}
		if (ev_end && ll.state == LL_CONN_RX && ll.c.rx_seq_id == seq_id &&
		    !ll.c.sched.rx.finalized) {
			m54.ev_phyend++;
			if (ll.c.sched.rx.stage == BR_RX_ST_WAIT_ADDR ||
			    ll.c.sched.rx.stage == BR_RX_ST_WAIT_HDR) {
				conn_rx_stage0_hdr(true, BR_RX_EVT_PHYEND);
			} else if (ll.c.sched.rx.stage == BR_RX_ST_WAIT_MID) {
				conn_rx_stage_mid(true, BR_RX_EVT_PHYEND);
			} else {
				conn_rx_finalize(BR_RX_EVT_PHYEND, false);
			}
		}
		break;
	}
#else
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
#endif
	case LL_CONN_TX:
		if (nrf_radio_event_check(NRF_RADIO, NRF_RADIO_EVENT_DISABLED)) {
			nrf_radio_event_clear(NRF_RADIO, NRF_RADIO_EVENT_DISABLED);
			gppi_off(BIT(ch_txen));
			if (conn_sup_expired()) {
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
#if defined(CONFIG_BR_SW_3SLOT_RX_CAPABLE)
	{
		struct br_sched_ctx *sc = &ll.c.sched;
		uint8_t mode = ll.c.rx_timer_mode;

		ll.c.rx_timer_mode = RX_TMR_NONE;
		if (sc->rx.finalized) {
			sc->dup_evt_ignored_cnt++;
			break;
		}
		if (mode == RX_TMR_NO_ADDR) {
			if (!nrf_radio_event_check(NRF_RADIO, NRF_RADIO_EVENT_ADDRESS)) {
				uint8_t miss_ch = br_hop_conn(&ll.c.hop, sc->cur_clk) % 79;

				ch_miss[miss_ch]++;
#if defined(CONFIG_BR_SW_DIAG)
				struct ll_trace_entry trace = {
					.t_us = now_us(),
					.clk = sc->cur_clk,
					.channel = miss_ch,
					.event = LL_TRACE_MISS,
					.rx_type = 0xff,
					.pending_type = ll.c.last_tx_type,
					.pending_seqn = sc->tx_seqn,
					.rx_aux = sc->tx_valid ? LL_TRACE_TX_PENDING : 0,
				};

				ll_trace_push(&trace);
#endif
				bool lost = br_sched_on_no_addr_timeout(sc);

				llog(L_MISS, sc->miss, sc->cur_clk);
				radio_stop();
				if (lost) {
					conn_lost(0x08);
				} else {
					conn_arm_rx();
				}
			} else {
				/* ADDRESS fired: switch from wait-addr to bounded Stage 0 header deadline. */
				if (!sc->rx.addr_seen) {
					br_sched_on_addr(sc, TMR->CC[CC_ADDR]);
				}
				uint32_t t_hdr_dl = sc->rx.t_start_us + RX_ADDR_OFS_US +
						    BR_SCHED_HDR_BCC +
						    BR_SCHED_FALLBACK_MARGIN_US;

				if ((int32_t)(t_hdr_dl - now_us()) <= 2) {
					m54.ev_tmr_hdr++;
					conn_rx_stage0_hdr(
						nrf_radio_event_check(NRF_RADIO, BR_RADIO_EVENT_END),
						BR_RX_EVT_TIMER_FALLBACK);
				} else {
					ll.c.rx_timer_mode = RX_TMR_IN_FLIGHT;
					arm_sched_safe(t_hdr_dl);
				}
			}
		} else if (mode == RX_TMR_IN_FLIGHT) {
			if (sc->rx.stage == BR_RX_ST_WAIT_ADDR ||
			    sc->rx.stage == BR_RX_ST_WAIT_HDR) {
				m54.ev_tmr_hdr++;
				conn_rx_stage0_hdr(
					nrf_radio_event_check(NRF_RADIO, BR_RADIO_EVENT_END),
					BR_RX_EVT_TIMER_FALLBACK);
			}
		} else if (mode == RX_TMR_MID_FALLBACK) {
			if (sc->rx.stage == BR_RX_ST_WAIT_MID) {
				m54.ev_tmr_mid++;
				conn_rx_stage_mid(
					nrf_radio_event_check(NRF_RADIO, BR_RADIO_EVENT_END),
					BR_RX_EVT_TIMER_FALLBACK);
			}
		} else if (mode == RX_TMR_END_FALLBACK) {
			uint32_t t_tmr_isr = now_us();
			int32_t tmr_dt = (int32_t)(t_tmr_isr - (TMR->CC[CC_ADDR] +
								(uint32_t)sc->rx.geom.bcc_end));

			if (m54.tmr_end_dt_cnt == 0U || tmr_dt < m54.tmr_end_dt_min) {
				m54.tmr_end_dt_min = tmr_dt;
			}
			if (m54.tmr_end_dt_cnt == 0U || tmr_dt > m54.tmr_end_dt_max) {
				m54.tmr_end_dt_max = tmr_dt;
			}
			m54.tmr_end_dt_cnt++;
			if (sc->rx.armed_bcc == 0U) {
				m54.tmr_end_no_bcc++;
			} else if (nrf_radio_event_check(NRF_RADIO, NRF_RADIO_EVENT_BCMATCH)) {
				m54.tmr_end_bcc_pend++;
			} else {
				m54.tmr_end_bcc_miss++;
			}
			m54.ev_tmr_end++;
			conn_rx_finalize(BR_RX_EVT_TIMER_FALLBACK, false);
		}
		break;
	}
#else
		if (!nrf_radio_event_check(NRF_RADIO, NRF_RADIO_EVENT_ADDRESS)) {
			/* nothing arrived in this slot */
			uint8_t miss_ch = br_hop_conn(&ll.c.hop, ll.c.cur_clk) % 79;

			ch_miss[miss_ch]++;
#if defined(CONFIG_BR_SW_DIAG)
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
#endif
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
#if defined(CONFIG_SOC_SERIES_NRF54L)
#if defined(CONFIG_BR_SW_3SLOT_RX_CAPABLE)
	printk("br_ll: 54L pll_freq=%u(1=128M,3=64M) icache=%u constlat=%u "
	       "rramc_lp=%u(0=PD,1=Standby) lp_raw=0x%08x\n",
	       (unsigned int)nrf_oscillators_pll_freq_get(NRF_OSCILLATORS),
	       (unsigned int)(NRF_ICACHE->ENABLE & 1U),
	       (unsigned int)((NRF_POWER->CONSTLATSTAT & POWER_CONSTLATSTAT_STATUS_Msk) >>
			      POWER_CONSTLATSTAT_STATUS_Pos),
	       (unsigned int)((NRF_RRAMC->POWER.LOWPOWERCONFIG &
			       RRAMC_POWER_LOWPOWERCONFIG_MODE_Msk) >>
			      RRAMC_POWER_LOWPOWERCONFIG_MODE_Pos),
	       (unsigned int)NRF_RRAMC->POWER.LOWPOWERCONFIG);
#else
	printk("br_ll: 54L pll_freq=%u(1=128M,3=64M) icache=%u\n",
	       (unsigned int)nrf_oscillators_pll_freq_get(NRF_OSCILLATORS),
	       (unsigned int)(NRF_ICACHE->ENABLE & 1U));
#endif
#endif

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

	if (len > BR_ACL_TX_MAX || (txq_w - txq_r) >= TXQ_N) {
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
	bool do_enc = head && ll.c.active && conn_enc_tx();
	uint64_t ctr = do_enc ? conn_tx_ctr() : 0U;

	irq_unlock(key);
	if (do_enc) {
		/* ready before the next slot (the ISR checks the counter again) */
		txent_encrypt(e, ctr);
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
#if defined(CONFIG_BR_SW_3SLOT_RX_CAPABLE)
	ll.c.sched.cfg.sup_slots = slots ? slots : 12800U;
#else
	ll.c.sup_slots = slots ? slots : 12800;
#endif
}

bool br_ll_is_connected(void)
{
	return ll.c.active;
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
#if defined(CONFIG_BR_SW_3SLOT_RX_CAPABLE)
	struct ll_54l_metrics m54_snap;
	uint32_t bcc_close, fb_fin, dup_ign, skip_cnt;
#endif
	unsigned int key = irq_lock();

	snapshot = stat;
	if (IS_ENABLED(CONFIG_BR_SW_DIAG)) {
		diag = rx_diag;
	}
#if defined(CONFIG_BR_SW_3SLOT_RX_CAPABLE)
	m54_snap = m54;
	bcc_close = ll.c.sched.bcc_too_close_cnt;
	fb_fin = ll.c.sched.fallback_fin_cnt;
	dup_ign = ll.c.sched.dup_evt_ignored_cnt;
	skip_cnt = ll.c.sched.skip_cnt;
#endif
	irq_unlock(key);
	printk("LLSTAT ok=%u bad=%u miss=%u late=%u tx=%u paybad=%u micbad=%u resp max=%u avg=%u\n",
	       snapshot.rx_ok, snapshot.rx_bad, snapshot.miss, snapshot.late, snapshot.tx,
	       snapshot.pay_bad, snapshot.mic_bad, snapshot.t_resp_max,
	       snapshot.t_resp_n ? snapshot.t_resp_sum / snapshot.t_resp_n : 0);
#if defined(CONFIG_BR_SW_3SLOT_RX_CAPABLE)
	printk("LLTYPES null=%u poll=%u dm1=%u dh1=%u dm3=%u dh3=%u other=%u\n",
	       snapshot.types[BR_NULL], snapshot.types[BR_POLL], snapshot.types[BR_DM1],
	       snapshot.types[BR_DH1], snapshot.types[BR_DM3], snapshot.types[BR_DH3],
	       snapshot.rx_ok - snapshot.types[BR_NULL] - snapshot.types[BR_POLL] -
		       snapshot.types[BR_DM1] - snapshot.types[BR_DH1] - snapshot.types[BR_DM3] -
		       snapshot.types[BR_DH3]);
	uint32_t s1_tot = m54_snap.s1_ok + m54_snap.s1_late;
	uint32_t s3_tot = m54_snap.s3_ok + m54_snap.s3_late;

	printk("LL54TIME hdr=%u prep=%u mid=%u bb=%u ccm=%u fin=%u us | "
	       "1s ok=%u late=%u ravg=%u rmax=%u mslack=%d | "
	       "3s ok=%u late=%u ravg=%u rmax=%u mslack=%d\n",
	       m54_snap.hdr_us_max, m54_snap.ccm_prep_us_max, m54_snap.mid_us_max,
	       m54_snap.bb_fin_us_max, m54_snap.ccm_fin_us_max, m54_snap.fin_total_us_max,
	       m54_snap.s1_ok, m54_snap.s1_late,
	       s1_tot ? (uint32_t)(m54_snap.s1_resp_sum / s1_tot) : 0U, m54_snap.s1_resp_max,
	       m54_snap.s1_have_slack ? m54_snap.s1_min_slack : 0, m54_snap.s3_ok,
	       m54_snap.s3_late, s3_tot ? (uint32_t)(m54_snap.s3_resp_sum / s3_tot) : 0U,
	       m54_snap.s3_resp_max, m54_snap.s3_have_slack ? m54_snap.s3_min_slack : 0);
	if (s3_tot > 0U || m54_snap.deliv_dm3 > 0U || m54_snap.deliv_dh3 > 0U ||
	    m54_snap.dm3_crc_ok > 0U || m54_snap.dh3_crc_ok > 0U) {
		printk("LL54_3S dm3(crc=%u del=%u max=%u bb=%u fin=%u mslk=%d) "
		       "dh3(crc=%u del=%u max=%u bb=%u fin=%u mslk=%d) "
		       "mid_dt=%d/%d/%d dma_mid=%u(miss=%u)\n",
		       m54_snap.dm3_crc_ok, m54_snap.deliv_dm3, m54_snap.max_len_dm3,
		       m54_snap.dm3_bb_max, m54_snap.dm3_fin_max,
		       m54_snap.dm3_have_slack ? m54_snap.dm3_min_slack : 0, m54_snap.dh3_crc_ok,
		       m54_snap.deliv_dh3, m54_snap.max_len_dh3, m54_snap.dh3_bb_max,
		       m54_snap.dh3_fin_max,
		       m54_snap.dh3_have_slack ? m54_snap.dh3_min_slack : 0,
		       m54_snap.bcc_mid_dt_cnt ? m54_snap.bcc_mid_dt_min : 0,
		       m54_snap.bcc_mid_dt_cnt
			       ? (int32_t)(m54_snap.bcc_mid_dt_sum /
					   (int64_t)m54_snap.bcc_mid_dt_cnt)
			       : 0,
		       m54_snap.bcc_mid_dt_cnt ? m54_snap.bcc_mid_dt_max : 0,
		       m54_snap.dma_mid_checks, m54_snap.dma_mid_miss);
	}
	printk("LL54EVT bcc(h/m/e)=%u/%u/%u phyend=%u tmr(h/m/e)=%u/%u/%u "
	       "close=%u fb=%u dupign=%u skip=%u evqmax=%u/24\n",
	       m54_snap.ev_bcc_hdr, m54_snap.ev_bcc_mid, m54_snap.ev_bcc_end, m54_snap.ev_phyend,
	       m54_snap.ev_tmr_hdr, m54_snap.ev_tmr_mid, m54_snap.ev_tmr_end, bcc_close, fb_fin,
	       dup_ign, skip_cnt, m54_snap.evq_max_used);
	printk("LL54DELIV dm1=%u(max%u) dh1=%u(max%u) dm3=%u(max%u) dh3=%u(max%u) B=%u | "
	       "nak(f/l/i/c/m/q/u)=%u/%u/%u/%u/%u/%u/%u | "
	       "dma hdr=%u(b12=%u,b13=%u,b14=%u) end=%u(miss=%u)\n",
	       m54_snap.deliv_dm1, m54_snap.max_len_dm1, m54_snap.deliv_dh1, m54_snap.max_len_dh1,
	       m54_snap.deliv_dm3, m54_snap.max_len_dm3, m54_snap.deliv_dh3, m54_snap.max_len_dh3,
	       m54_snap.deliv_bytes, m54_snap.nak_fec, m54_snap.nak_len, m54_snap.nak_llid,
	       m54_snap.nak_crc, m54_snap.nak_mic, m54_snap.nak_qfull, m54_snap.nak_unsup,
	       m54_snap.dma_hdr_checks, m54_snap.dma_b12_miss, m54_snap.dma_b13_miss,
	       m54_snap.dma_b14_miss, m54_snap.dma_end_checks, m54_snap.dma_end_miss);
	printk("LL54BCC hdr_dt=%d/%d/%d end_dt=%d/%d/%d tmr_dt=%d/%d "
	       "tmr_end(pend/miss/nobcc)=%u/%u/%u\n",
	       m54_snap.bcc_hdr_dt_cnt ? m54_snap.bcc_hdr_dt_min : 0,
	       m54_snap.bcc_hdr_dt_cnt ? (int32_t)(m54_snap.bcc_hdr_dt_sum / (int64_t)m54_snap.bcc_hdr_dt_cnt) : 0,
	       m54_snap.bcc_hdr_dt_cnt ? m54_snap.bcc_hdr_dt_max : 0,
	       m54_snap.bcc_end_dt_cnt ? m54_snap.bcc_end_dt_min : 0,
	       m54_snap.bcc_end_dt_cnt ? (int32_t)(m54_snap.bcc_end_dt_sum / (int64_t)m54_snap.bcc_end_dt_cnt) : 0,
	       m54_snap.bcc_end_dt_cnt ? m54_snap.bcc_end_dt_max : 0,
	       m54_snap.tmr_end_dt_cnt ? m54_snap.tmr_end_dt_min : 0,
	       m54_snap.tmr_end_dt_cnt ? m54_snap.tmr_end_dt_max : 0,
	       m54_snap.tmr_end_bcc_pend, m54_snap.tmr_end_bcc_miss, m54_snap.tmr_end_no_bcc);
	printk("LL54CCM hit=%u miss=%u(m=0x%x) ccm_h=%u/%u ccm_m=%u/%u "
	       "prep=%u/%u/%u(i=%u,k=%u) bb=%u/%u rstop=%u/%u tail(n/d)=%u/%u fin(n/d)=%u/%u\n",
	       m54_snap.stream_hit, m54_snap.stream_miss, m54_snap.stream_miss_mask,
	       m54_snap.stream_hit ? m54_snap.ccm_hit_sum / m54_snap.stream_hit : 0U,
	       m54_snap.ccm_hit_max,
	       m54_snap.stream_miss ? m54_snap.ccm_miss_sum / m54_snap.stream_miss : 0U,
	       m54_snap.ccm_miss_max,
	       m54_snap.prep_cnt ? m54_snap.prep_min : 0U,
	       m54_snap.prep_cnt ? m54_snap.prep_sum / m54_snap.prep_cnt : 0U,
	       m54_snap.ccm_prep_us_max, m54_snap.prep_init_max, m54_snap.prep_ks_max,
	       m54_snap.bb_cnt ? m54_snap.bb_sum / m54_snap.bb_cnt : 0U, m54_snap.bb_fin_us_max,
	       m54_snap.rstop_cnt ? m54_snap.rstop_sum / m54_snap.rstop_cnt : 0U, m54_snap.rstop_max,
	       m54_snap.tail_new_max, m54_snap.tail_dup_max,
	       m54_snap.fin_new_max, m54_snap.fin_dup_max);
	if (m54_snap.mic_diag_captured) {
		printk("LL54MICDBG type=%u len=%u llid=%u seq=%u hit=%u off=%u ctr=%u "
		       "probe(0/+1/+2/-1)=0x%x\n",
		       m54_snap.mic_diag_type, m54_snap.mic_diag_len, m54_snap.mic_diag_llid,
		       m54_snap.mic_diag_seqn, m54_snap.mic_diag_hit, m54_snap.mic_diag_off,
		       m54_snap.mic_diag_ctr_lo, m54_snap.mic_diag_probe_mask);
	}
#else
	printk("LLTYPES null=%u poll=%u dm1=%u dh1=%u other=%u\n", snapshot.types[BR_NULL],
	       snapshot.types[BR_POLL], snapshot.types[BR_DM1], snapshot.types[BR_DH1],
	       snapshot.rx_ok - snapshot.types[BR_NULL] - snapshot.types[BR_POLL] -
		       snapshot.types[BR_DM1] - snapshot.types[BR_DH1]);
#endif
	if (IS_ENABLED(CONFIG_BR_SW_DIAG)) {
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
#if defined(CONFIG_BR_SW_3SLOT_RX_CAPABLE)
	br_ccm_dec_stream_invalidate(&ll.c.rx_stream);
	for (uint32_t i = txq_r; i != txq_w; i++) {
		txq[i % TXQ_N].enc_ok = false;
	}
	if (tx && !ll.c.sched.enc_tx) {
		ll.c.sched.tx_ctr = 0;
	}
	if (rx && !ll.c.sched.enc_rx) {
		ll.c.sched.rx_ctr = 0;
	}
	ll.c.sched.enc_tx = tx;
	ll.c.sched.enc_rx = rx;
#else
	if (tx && !ll.c.enc_tx) {
		ll.c.tx_ctr = 0;
	}
	if (rx && !ll.c.enc_rx) {
		ll.c.rx_ctr = 0;
	}
	ll.c.enc_tx = tx;
	ll.c.enc_rx = rx;
#endif
	irq_unlock(k);
}

void br_ll_enc_stop(void)
{
	unsigned int k = irq_lock();

#if defined(CONFIG_BR_SW_3SLOT_RX_CAPABLE)
	br_ccm_dec_stream_invalidate(&ll.c.rx_stream);
	ll.c.sched.enc_tx = false;
	ll.c.sched.enc_rx = false;
#else
	ll.c.enc_tx = false;
	ll.c.enc_rx = false;
#endif
	irq_unlock(k);
}

bool br_ll_enc_active(void)
{
#if defined(CONFIG_BR_SW_3SLOT_RX_CAPABLE)
	return ll.c.sched.enc_tx || ll.c.sched.enc_rx;
#else
	return ll.c.enc_tx || ll.c.enc_rx;
#endif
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
#if defined(CONFIG_BR_SW_DIAG)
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
#if defined(CONFIG_BR_SW_DIAG)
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
