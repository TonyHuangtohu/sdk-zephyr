/*
 * Pure-C Bluetooth BR 1-slot / 3-slot RX/TX scheduling, BCC checkpointing,
 * and commit-once ARQ state machine model.
 *
 * Hardware-independent so it can be verified offline with deterministic event
 * sequences (D3) and reused directly from br_ll.c ISRs (D4/D5).
 */
#ifndef BR_SCHED_H_
#define BR_SCHED_H_

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "br_bb.h"

#define BR_SCHED_CLK_MASK          0x0FFFFFFFU
#define BR_SCHED_HDR_BCC           112U /* 82 + 30 air bits (covers 2 DM3 FEC codewords) */
#define BR_SCHED_BCC_MIN_LEAD_BITS 8U   /* < 8 us to target BCC: use short timer fallback */
#define BR_SCHED_TX_GUARD_US       5U   /* software arm deadline = t_txen - 5 us */
/* Must exceed nRF54L15 WFI wakeup latency (~13-17 us measured on Rev2) so
 * TIMER10 COMPARE (lower IRQn) does not preempt RADIO BCMATCH during wakeup.
 */
#define BR_SCHED_FALLBACK_MARGIN_US 28U /* timer guard past nominal BCC completion */
#define BR_SCHED_1SLOT_FALLBACK_US 470U /* bounded 1-slot timeout (DM1 17B: 439+28=467 <= 470) */

enum br_rx_stage {
	BR_RX_ST_IDLE = 0,
	BR_RX_ST_WAIT_ADDR,
	BR_RX_ST_WAIT_HDR,
	BR_RX_ST_WAIT_MID,
	BR_RX_ST_WAIT_END,
	BR_RX_ST_DONE,
};

enum br_bcc_decision {
	BR_BCC_ARM = 0,     /* safe lead time: arm BCC = target_bcc + fallback timer */
	BR_BCC_READY_NOW,   /* cur_bit >= target_bcc or PHYEND already pending: process now */
	BR_BCC_TOO_CLOSE,   /* target_bcc - cur_bit <= MIN_LEAD: use short timer fallback */
	BR_BCC_USE_PHYEND,  /* target_bcc >= statlen*8: wait for PHYEND + fallback timer */
};

enum br_rx_event_src {
	BR_RX_EVT_BCMATCH = 1,
	BR_RX_EVT_PHYEND,
	BR_RX_EVT_TIMER_FALLBACK,
};

enum br_rx_action_kind {
	BR_RX_ACT_NONE = 0,       /* duplicate/stale event ignored */
	BR_RX_ACT_ARM_MID,        /* arm midpoint BCC/timer, then run Stage 0 CCM prep */
	BR_RX_ACT_RUN_MID_NOW,    /* midpoint bits already readable: run mid now & plan end */
	BR_RX_ACT_ARM_END,        /* arm end BCC/timer (or PHYEND) */
	BR_RX_ACT_FINALIZE_NOW,   /* packet ready or rejected early: finalize once now */
};

enum br_rx_nak_reason {
	BR_NAK_NONE = 0,
	BR_NAK_BAD_HDR,
	BR_NAK_UNSUPPORTED_TYPE,
	BR_NAK_FEC,
	BR_NAK_LEN,
	BR_NAK_LLID,
	BR_NAK_CRC,
	BR_NAK_MIC,
	BR_NAK_QUEUE_FULL,
};

struct br_sched_cfg {
	uint8_t own_am;
	uint16_t rx_statlen_bytes; /* 48 for 1-slot, 208 for 54L15 3-slot window */
	uint16_t rx_addr_ofs_us;   /* 53 */
	uint16_t tx_ramp_us;       /* 40 on 54L15, 49 on 52840 */
	uint16_t rx_ramp_us;       /* 40 on 54L15, 41 on 52840 */
	uint16_t rx_guard_us;      /* 40 on 54L15, 25 on 52840 */
	uint32_t sup_slots;        /* supervision timeout in slots (default 12800) */
	bool allow_3slot_rx;       /* true on 54L15 3-slot pipeline, false on 52840 */
};

struct br_sched_mid_plan {
	bool use_mid;
	uint16_t bcc_mid;          /* 930 (DM3), 618 (DH3 96..143), 1130 (DH3 144..183) */
	uint16_t mid_decode_bytes; /* 70 (DM3), 66 (DH3 96..143), 130 (DH3 144..183) */
	uint16_t mid_mac_bytes;    /* 64 or 128 */
	uint8_t prep_ks_blocks;    /* ceil(len / 16), <= 12 (0 if no Stage 0 pregen) */
};

struct br_sched_hdr_in {
	bool sync_hec_ok; /* true iff syncword tail + FEC 1/3 + HEC verified */
	uint8_t am;
	uint8_t type;
	uint8_t flow;
	uint8_t arqn;
	uint8_t seqn;
	/* Payload header result (valid for DM1/DH1/DM3/DH3 when sync_hec_ok && am == own_am) */
	enum br_pl_status pl_hdr_st;
	struct br_pl_hdr pl_hdr;
};

struct br_sched_step_out {
	enum br_rx_action_kind action;
	enum br_bcc_decision bcc_decision;
	uint16_t next_bcc;
	uint32_t fallback_timer_us; /* absolute timer value for short/bounded fallback */
	bool arm_fallback_timer;
	struct br_sched_mid_plan mid_plan;
	bool should_prep_ccm;       /* run Stage 0 CCM init (+ prep_ks if prep_ks_blocks > 0) */
};

struct br_sched_fin_in {
	enum br_rx_event_src src;
	uint32_t t_now_us;         /* timer sampled at finalize / arm time */
	bool pl_decode_ok;         /* true iff baseband FEC + length + LLID + CRC passed */
	enum br_pl_status pl_st;   /* exact baseband status when !pl_decode_ok */
	bool mic_ok;               /* true iff CCM MIC passed (ignored if !enc_rx or dup) */
	uint32_t evq_free;         /* free entries in RX event queue */
};

struct br_sched_fin_out {
	bool finalized;            /* false if duplicate/ignored event (already finalized) */
	bool deliver_rx;           /* true iff new valid payload must be pushed to ev_q */
	bool emit_tx_done;         /* true iff in-flight uplink ACL packet was ACKed */
	bool is_dup;
	bool reply_armed;          /* true iff TXEN was armed before deadline */
	bool reply_late;           /* true iff deadline passed (TXEN NOT armed) */
	bool link_lost;            /* true iff supervision timeout exceeded */
	uint8_t tx_arqn;           /* ARQN to send (1=ACK, 0=NAK) */
	uint8_t slots_occupied;    /* 1 or 3 */
	enum br_rx_nak_reason nak_reason;
	uint32_t reply_clk;        /* (clk + 2) for 1-slot, (clk + 6) for 3-slot */
	uint32_t t_txen_us;        /* guarded CC_TXEN target when reply_armed */
	int32_t slack_us;          /* (t_txen - 5) - t_now (signed; negative preserved) */
	uint32_t next_rx_clk;      /* next master RX slot clock */
};

struct br_sched_rx_arm_plan {
	uint32_t clk;
	uint32_t t_slot_us;
	uint32_t t_rxen_us;        /* guarded CC_RXEN */
	uint32_t t_no_addr_us;     /* CC_SCHED no-address timeout */
	uint16_t early_us;
	uint32_t skipped_slots;
};

struct br_sched_slot_stats {
	uint32_t ok_pkts;
	uint32_t late;
	int32_t min_slack_us;
	bool have_slack;
};

struct br_sched_ctx {
	struct br_sched_cfg cfg;
	/* Connection timing & clock state */
	uint32_t clk_ref;
	uint32_t t_ref;
	uint32_t next_clk;
	uint32_t cur_clk;
	uint32_t last_good_clk;
	uint32_t miss;
	bool first_rx;
	/* ARQ & encryption counters */
	bool tx_valid;
	bool tx_is_acl;
	uint8_t tx_seqn;
	bool rx_seqn_init;
	uint8_t rx_seqn_last;
	uint8_t arqn;
	uint8_t peer_flow;
	bool enc_tx;
	bool enc_rx;
	uint64_t tx_ctr;
	uint64_t rx_ctr;
	/* Current RX slot transaction */
	struct {
		enum br_rx_stage stage;
		bool addr_seen;
		bool finalized;
		uint32_t t_start_us;
		bool hdr_valid;
		uint8_t am;
		uint8_t type;
		uint8_t flow;
		uint8_t arqn;
		uint8_t seqn;
		uint8_t slots;
		bool has_payload;
		bool is_dup;
		enum br_pl_status pl_hdr_st;
		struct br_pl_hdr pl_hdr;
		struct br_pl_geom geom;
		struct br_sched_mid_plan mid_plan;
		uint16_t armed_bcc;
		uint32_t finalize_count;
	} rx;
	/* Observability counters */
	struct br_sched_slot_stats st_1slot;
	struct br_sched_slot_stats st_3slot;
	uint32_t skip_cnt;
	uint32_t bcc_too_close_cnt;
	uint32_t fallback_fin_cnt;
	uint32_t dup_evt_ignored_cnt;
};

/* Wraparound-safe 28-bit Bluetooth clock and 32-bit us timer helpers */
int32_t br_sched_clk_diff(uint32_t a, uint32_t b);
uint32_t br_sched_slot_time(uint32_t t_ref, uint32_t clk_ref, uint32_t clk);
uint32_t br_sched_cc_guard(uint32_t t);

/* BCC checkpoint planner: handles 112->114 boundary, already-reached bits, and statlen cap */
enum br_bcc_decision br_sched_plan_bcc(uint32_t cur_bit, uint16_t target_bcc,
				       uint16_t statlen_bytes, bool phyend_pending);

/* Section 4.4 midpoint pipeline threshold selector */
void br_sched_plan_mid(uint8_t type, uint16_t body_len, bool encrypted, bool is_dup,
		       struct br_sched_mid_plan *plan);

/* Connection lifecycle */
void br_sched_init(struct br_sched_ctx *sc, const struct br_sched_cfg *cfg, uint32_t clk_ref,
		   uint32_t t_ref_us);
void br_sched_set_enc(struct br_sched_ctx *sc, bool enc_tx, bool enc_rx);
void br_sched_tx_mark_inflight(struct br_sched_ctx *sc, bool is_acl);

/* Arm the next master RX slot (handles SKIP advance without alternating-SKIP under silence) */
void br_sched_arm_rx(struct br_sched_ctx *sc, uint32_t t_now_us,
		     struct br_sched_rx_arm_plan *plan);

/* Called when RADIO ADDRESS fires */
void br_sched_on_addr(struct br_sched_ctx *sc, uint32_t t_addr_us);

/* Called when header bits are ready (Stage 0, e.g. BCC=112 or early PHYEND) */
void br_sched_on_hdr(struct br_sched_ctx *sc, const struct br_sched_hdr_in *in, uint32_t cur_bit,
		     bool phyend_pending, struct br_sched_step_out *out);

/* Called when midpoint bits are ready (Stage 1a: DM3 BCC=930 or DH3 BCC=618/1130) */
void br_sched_on_mid(struct br_sched_ctx *sc, uint32_t cur_bit, bool phyend_pending,
		     struct br_sched_step_out *out);

/* Finalize current RX slot exactly once (from BCMATCH end, PHYEND, fallback timer, or Stage 0) */
void br_sched_finalize_rx(struct br_sched_ctx *sc, const struct br_sched_fin_in *in,
			  struct br_sched_fin_out *out);

/* Called when no-address SCHED timer fires before ADDRESS is observed */
bool br_sched_on_no_addr_timeout(struct br_sched_ctx *sc);

#endif /* BR_SCHED_H_ */
