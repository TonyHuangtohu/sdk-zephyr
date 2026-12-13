/*
 * Hardware-independent BR 1-slot / 3-slot scheduling, BCC state machine,
 * and commit-once ARQ core.
 */
#include <string.h>
#include "br_sched.h"

int32_t br_sched_clk_diff(uint32_t a, uint32_t b)
{
	uint32_t d = (a - b) & BR_SCHED_CLK_MASK;

	if ((d & 0x08000000U) != 0U) {
		return (int32_t)(d | 0xF0000000U);
	}
	return (int32_t)d;
}

uint32_t br_sched_slot_time(uint32_t t_ref, uint32_t clk_ref, uint32_t clk)
{
	int32_t dclk = br_sched_clk_diff(clk, clk_ref);
	int64_t dt_us = ((int64_t)dclk * 625LL) / 2LL;

	return (uint32_t)((int64_t)t_ref + dt_us);
}

uint32_t br_sched_cc_guard(uint32_t t)
{
	return (t == 1U) ? 2U : t;
}

enum br_bcc_decision br_sched_plan_bcc(uint32_t cur_bit, uint16_t target_bcc,
				       uint16_t statlen_bytes, bool phyend_pending)
{
	uint32_t statlen_bits = (uint32_t)statlen_bytes * 8U;

	if (phyend_pending || cur_bit >= (uint32_t)target_bcc) {
		return BR_BCC_READY_NOW;
	}
	if ((uint32_t)target_bcc >= statlen_bits) {
		return BR_BCC_USE_PHYEND;
	}
	if (((uint32_t)target_bcc - cur_bit) <= BR_SCHED_BCC_MIN_LEAD_BITS) {
		return BR_BCC_TOO_CLOSE;
	}
	return BR_BCC_ARM;
}

void br_sched_plan_mid(uint8_t type, uint16_t body_len, bool encrypted, bool is_dup,
		       struct br_sched_mid_plan *plan)
{
	if (plan == NULL) {
		return;
	}
	memset(plan, 0, sizeof(*plan));

	if (!encrypted || is_dup) {
		return;
	}

	uint8_t nblocks = (uint8_t)((body_len + 15U) / 16U);

	if (type == BR_DM3) {
		if (body_len >= 96U && body_len <= 111U) {
			/* 56 FEC blocks = 840 air bits -> 70 B (2 B hdr + 68 B ct), air bit 922 -> 116 B -> BCC 930 */
			plan->use_mid = true;
			plan->bcc_mid = (uint16_t)(((BR_DM3_MID_AIR_BIT + 7U) / 8U) * 8U + 2U); /* 930 */
			plan->mid_decode_bytes = BR_DM3_MID_BYTES; /* 70 */
			plan->mid_mac_bytes = 64U;                 /* 4 AES blocks */
			plan->prep_ks_blocks = nblocks;            /* 6..7 */
		} else if (body_len >= 112U && body_len <= 121U) {
			/* 80 FEC blocks = 1200 air bits -> 100 B (2 B hdr + 98 B ct), air bit 1282 -> 161 B -> BCC 1290 */
			plan->use_mid = true;
			plan->bcc_mid = (uint16_t)(((BR_DM3_MID_HI_AIR_BIT + 7U) / 8U) * 8U + 2U); /* 1290 */
			plan->mid_decode_bytes = BR_DM3_MID_HI_BYTES; /* 100 */
			plan->mid_mac_bytes = 96U;                    /* 6 AES blocks */
			plan->prep_ks_blocks = nblocks;               /* 7..8 */
		}
	} else if (type == BR_DH3) {
		if (body_len >= 96U && body_len <= 143U) {
			/* 2 B hdr + 64 B ct = 66 B -> air bit 610 -> 77 B -> BCC 618 */
			plan->use_mid = true;
			plan->bcc_mid = 618U;
			plan->mid_decode_bytes = 66U;
			plan->mid_mac_bytes = 64U;      /* 4 AES blocks */
			plan->prep_ks_blocks = nblocks; /* 6..9 */
		} else if (body_len >= 144U && body_len <= 183U) {
			/* 2 B hdr + 128 B ct = 130 B -> air bit 1122 -> 141 B -> BCC 1130 */
			plan->use_mid = true;
			plan->bcc_mid = 1130U;
			plan->mid_decode_bytes = 130U;
			plan->mid_mac_bytes = 128U;     /* 8 AES blocks */
			plan->prep_ks_blocks = nblocks; /* 9..12 */
		}
	} else if (type == BR_DM1 || type == BR_DH1) {
		plan->prep_ks_blocks = nblocks; /* 0..2 */
	}
}

void br_sched_init(struct br_sched_ctx *sc, const struct br_sched_cfg *cfg, uint32_t clk_ref,
		   uint32_t t_ref_us)
{
	if (sc == NULL || cfg == NULL) {
		return;
	}
	memset(sc, 0, sizeof(*sc));
	sc->cfg = *cfg;
	if (sc->cfg.sup_slots == 0U) {
		sc->cfg.sup_slots = 12800U;
	}
	sc->clk_ref = clk_ref & BR_SCHED_CLK_MASK;
	sc->t_ref = t_ref_us;
	sc->next_clk = (sc->clk_ref + 4U) & BR_SCHED_CLK_MASK;
	sc->last_good_clk = sc->clk_ref;
	sc->first_rx = true;
	sc->arqn = 0U;
	sc->tx_seqn = 1U;
	sc->peer_flow = 1U;
}

void br_sched_set_enc(struct br_sched_ctx *sc, bool enc_tx, bool enc_rx)
{
	if (sc == NULL) {
		return;
	}
	sc->enc_tx = enc_tx;
	sc->enc_rx = enc_rx;
	if (enc_tx) {
		sc->tx_ctr = 0;
	}
	if (enc_rx) {
		sc->rx_ctr = 0;
	}
}

void br_sched_tx_mark_inflight(struct br_sched_ctx *sc, bool is_acl)
{
	if (sc == NULL) {
		return;
	}
	sc->tx_valid = true;
	sc->tx_is_acl = is_acl;
}

static uint16_t miss_widen_us(uint32_t miss)
{
	return (uint16_t)((miss > 4U ? 100U : 0U) + (miss > 16U ? 200U : 0U));
}

static bool supervision_expired(const struct br_sched_ctx *sc)
{
	int32_t elapsed_ticks = br_sched_clk_diff(sc->next_clk, sc->last_good_clk);

	if (elapsed_ticks < 0) {
		return false;
	}
	if ((uint32_t)(elapsed_ticks / 2) > sc->cfg.sup_slots) {
		return true;
	}
	return sc->first_rx && sc->miss > 64U;
}

void br_sched_arm_rx(struct br_sched_ctx *sc, uint32_t t_now_us,
		     struct br_sched_rx_arm_plan *plan)
{
	uint32_t t_slot;
	uint16_t early;
	uint32_t skipped = 0;

	for (;;) {
		t_slot = br_sched_slot_time(sc->t_ref, sc->clk_ref, sc->next_clk);
		early = (uint16_t)(sc->cfg.rx_ramp_us + sc->cfg.rx_guard_us +
				   miss_widen_us(sc->miss));
		if ((int32_t)(t_slot - (uint32_t)early - t_now_us) > 20) {
			break;
		}
		sc->next_clk = (sc->next_clk + 4U) & BR_SCHED_CLK_MASK;
		sc->miss++;
		sc->skip_cnt++;
		skipped++;
	}

	memset(&sc->rx, 0, sizeof(sc->rx));
	sc->rx.stage = BR_RX_ST_WAIT_ADDR;
	sc->rx.slots = 1U;
	sc->cur_clk = sc->next_clk;

	if (plan != NULL) {
		plan->clk = sc->cur_clk;
		plan->t_slot_us = t_slot;
		plan->t_rxen_us = br_sched_cc_guard(t_slot - (uint32_t)early);
		plan->t_no_addr_us = t_slot + 150U + (uint32_t)miss_widen_us(sc->miss);
		plan->early_us = early;
		plan->skipped_slots = skipped;
	}
}

void br_sched_on_addr(struct br_sched_ctx *sc, uint32_t t_addr_us)
{
	if (sc == NULL || sc->rx.finalized) {
		return;
	}
	sc->rx.addr_seen = true;
	sc->rx.t_start_us = t_addr_us - (uint32_t)sc->cfg.rx_addr_ofs_us;
	if (sc->rx.stage == BR_RX_ST_WAIT_ADDR) {
		sc->rx.stage = BR_RX_ST_WAIT_HDR;
	}
}

static uint32_t calc_fallback_timer(const struct br_sched_ctx *sc, uint16_t target_bcc,
				    uint8_t slots)
{
	uint32_t nominal_end =
		sc->rx.t_start_us + (uint32_t)sc->cfg.rx_addr_ofs_us + (uint32_t)target_bcc +
		BR_SCHED_FALLBACK_MARGIN_US;

	if (slots == 1U) {
		uint32_t cap_1slot = sc->rx.t_start_us + BR_SCHED_1SLOT_FALLBACK_US;

		if ((int32_t)(nominal_end - cap_1slot) > 0) {
			nominal_end = cap_1slot;
		}
	}
	return nominal_end;
}

static void plan_end_stage(struct br_sched_ctx *sc, uint32_t cur_bit, bool phyend_pending,
			   struct br_sched_step_out *out)
{
	uint16_t bcc_end = sc->rx.geom.bcc_end;
	enum br_bcc_decision dec =
		br_sched_plan_bcc(cur_bit, bcc_end, sc->cfg.rx_statlen_bytes, phyend_pending);

	out->bcc_decision = dec;
	out->next_bcc = bcc_end;
	if (dec == BR_BCC_READY_NOW) {
		out->action = BR_RX_ACT_FINALIZE_NOW;
		sc->rx.stage = BR_RX_ST_WAIT_END;
	} else {
		if (dec == BR_BCC_TOO_CLOSE) {
			sc->bcc_too_close_cnt++;
		}
		sc->rx.stage = BR_RX_ST_WAIT_END;
		sc->rx.armed_bcc = (dec == BR_BCC_ARM) ? bcc_end : 0U;
		out->action = BR_RX_ACT_ARM_END;
		out->arm_fallback_timer = true;
		out->fallback_timer_us = calc_fallback_timer(sc, bcc_end, sc->rx.slots);
	}
}

void br_sched_on_hdr(struct br_sched_ctx *sc, const struct br_sched_hdr_in *in, uint32_t cur_bit,
		     bool phyend_pending, struct br_sched_step_out *out)
{
	if (sc == NULL || in == NULL || out == NULL) {
		return;
	}
	memset(out, 0, sizeof(*out));
	if (sc->rx.finalized ||
	    (sc->rx.stage != BR_RX_ST_WAIT_HDR && sc->rx.stage != BR_RX_ST_WAIT_ADDR)) {
		sc->dup_evt_ignored_cnt++;
		out->action = BR_RX_ACT_NONE;
		return;
	}

	sc->rx.hdr_valid = in->sync_hec_ok;
	if (!in->sync_hec_ok) {
		/* Untrusted header: never guess 3-slot, finalize immediately as bad header. */
		sc->rx.slots = 1U;
		out->action = BR_RX_ACT_FINALIZE_NOW;
		return;
	}

	sc->rx.am = in->am;
	sc->rx.type = in->type;
	sc->rx.flow = in->flow;
	sc->rx.arqn = in->arqn;
	sc->rx.seqn = in->seqn;

	uint8_t ptype_slots = br_ptype_slots(in->type);
	bool trusted_3slot = (ptype_slots == 3U) && sc->cfg.allow_3slot_rx;

	sc->rx.slots = trusted_3slot ? 3U : 1U;

	/* Broadcast (am == 0) or another device (am != own_am): no reply, finalize now. */
	if (in->am != sc->cfg.own_am) {
		out->action = BR_RX_ACT_FINALIZE_NOW;
		return;
	}

	/* NULL / POLL have no payload: finish immediately at Stage 0 (never wait for 208 B END). */
	if (in->type == BR_NULL || in->type == BR_POLL) {
		sc->rx.has_payload = false;
		out->action = BR_RX_ACT_FINALIZE_NOW;
		return;
	}

	bool type_supported = (in->type == BR_DM1 || in->type == BR_DH1) ||
			      (sc->cfg.allow_3slot_rx &&
			       (in->type == BR_DM3 || in->type == BR_DH3));

	if (!type_supported) {
		sc->rx.has_payload = false;
		out->action = BR_RX_ACT_FINALIZE_NOW;
		return;
	}

	sc->rx.has_payload = true;
	sc->rx.is_dup = sc->rx_seqn_init && (in->seqn == sc->rx_seqn_last);
	sc->rx.pl_hdr_st = in->pl_hdr_st;
	sc->rx.pl_hdr = in->pl_hdr;

	/* Invalid payload header (FEC/len/LLID/buf): finalize immediately to NAK at right slot. */
	if (in->pl_hdr_st != BR_PL_OK ||
	    !br_pl_calc_geom(in->type, in->pl_hdr.len, sc->enc_rx, &sc->rx.geom)) {
		out->action = BR_RX_ACT_FINALIZE_NOW;
		return;
	}

	br_sched_plan_mid(in->type, in->pl_hdr.len, sc->enc_rx, sc->rx.is_dup, &sc->rx.mid_plan);
	out->mid_plan = sc->rx.mid_plan;
	out->should_prep_ccm = sc->enc_rx && !sc->rx.is_dup && (sc->rx.mid_plan.prep_ks_blocks > 0U);

	if (sc->rx.mid_plan.use_mid) {
		uint16_t bcc_mid = sc->rx.mid_plan.bcc_mid;
		enum br_bcc_decision dec = br_sched_plan_bcc(
			cur_bit, bcc_mid, sc->cfg.rx_statlen_bytes, phyend_pending);

		out->bcc_decision = dec;
		out->next_bcc = bcc_mid;
		sc->rx.stage = BR_RX_ST_WAIT_MID;
		if (dec == BR_BCC_READY_NOW) {
			out->action = BR_RX_ACT_RUN_MID_NOW;
		} else {
			if (dec == BR_BCC_TOO_CLOSE) {
				sc->bcc_too_close_cnt++;
			}
			sc->rx.armed_bcc = (dec == BR_BCC_ARM) ? bcc_mid : 0U;
			out->action = BR_RX_ACT_ARM_MID;
			out->arm_fallback_timer = true;
			out->fallback_timer_us = calc_fallback_timer(sc, bcc_mid, sc->rx.slots);
		}
		return;
	}

	/* No midpoint needed (1-slot, plaintext, duplicate, or encrypted 3-slot L <= 95): plan end. */
	plan_end_stage(sc, cur_bit, phyend_pending, out);
}

void br_sched_on_mid(struct br_sched_ctx *sc, uint32_t cur_bit, bool phyend_pending,
		     struct br_sched_step_out *out)
{
	if (sc == NULL || out == NULL) {
		return;
	}
	memset(out, 0, sizeof(*out));
	if (sc->rx.finalized || sc->rx.stage != BR_RX_ST_WAIT_MID) {
		sc->dup_evt_ignored_cnt++;
		out->action = BR_RX_ACT_NONE;
		return;
	}
	/* Always plan/arm end checkpoint BEFORE caller runs midpoint MAC work. */
	plan_end_stage(sc, cur_bit, phyend_pending, out);
}

static void record_slot_timing(struct br_sched_slot_stats *st, int32_t slack_us, bool late)
{
	if (!st->have_slack || slack_us < st->min_slack_us) {
		st->min_slack_us = slack_us;
		st->have_slack = true;
	}
	if (late) {
		st->late++;
	} else {
		st->ok_pkts++;
	}
}

void br_sched_finalize_rx(struct br_sched_ctx *sc, const struct br_sched_fin_in *in,
			  struct br_sched_fin_out *out)
{
	if (sc == NULL || in == NULL || out == NULL) {
		return;
	}
	memset(out, 0, sizeof(*out));
	if (sc->rx.finalized || sc->rx.stage == BR_RX_ST_IDLE) {
		sc->dup_evt_ignored_cnt++;
		out->finalized = false;
		return;
	}

	sc->rx.finalized = true;
	sc->rx.stage = BR_RX_ST_DONE;
	sc->rx.finalize_count++;
	out->finalized = true;
	if (in->src == BR_RX_EVT_TIMER_FALLBACK) {
		sc->fallback_fin_cnt++;
	}

	uint8_t slots = sc->rx.hdr_valid ? sc->rx.slots : 1U;
	uint32_t adv_clk = (slots == 3U) ? 8U : 4U;

	out->slots_occupied = slots;

	/* 1. Bad packet header: never guess 3-slot, never reply, never consume TX ACK. */
	if (!sc->rx.hdr_valid) {
		sc->arqn = 0U;
		sc->miss++;
		sc->next_clk = (sc->cur_clk + 4U) & BR_SCHED_CLK_MASK;
		out->nak_reason = BR_NAK_BAD_HDR;
		out->next_rx_clk = sc->next_clk;
		out->link_lost = supervision_expired(sc);
		return;
	}

	/* 2. Other device (am != own_am) or broadcast (am == 0):
	 *    Never consume own TX ACK, rx_ctr, rx_seqn_last, or ev_q; never reply.
	 *    Skip known 3-slot occupancy without fake misses on slots 2 & 3.
	 */
	if (sc->rx.am != sc->cfg.own_am) {
		sc->arqn = 0U;
		if (sc->rx.am == 0U) {
			/* Broadcast from our master still resynchronizes piconet timing. */
			sc->t_ref = sc->rx.t_start_us;
			sc->clk_ref = sc->cur_clk;
			sc->last_good_clk = sc->cur_clk;
			sc->miss = 0;
			sc->first_rx = false;
		} else {
			sc->miss++;
		}
		sc->next_clk = (sc->cur_clk + adv_clk) & BR_SCHED_CLK_MASK;
		out->next_rx_clk = sc->next_clk;
		out->link_lost = supervision_expired(sc);
		return;
	}

	/* 3. Valid header addressed to us: anchor t_ref/clk_ref to packet START (slot k). */
	sc->t_ref = sc->rx.t_start_us;
	sc->clk_ref = sc->cur_clk;
	sc->last_good_clk = sc->cur_clk;
	sc->miss = 0;
	sc->first_rx = false;

	/* Uplink ACK processing (independent of downlink payload outcome). */
	if (sc->tx_valid && sc->rx.arqn != 0U) {
		sc->tx_valid = false;
		sc->tx_seqn ^= 1U;
		if (sc->enc_tx) {
			sc->tx_ctr++;
		}
		if (sc->tx_is_acl) {
			out->emit_tx_done = true;
		}
		sc->tx_is_acl = false;
	}
	sc->peer_flow = sc->rx.flow;

	/* 4. Downlink payload commit-once ARQ evaluation. */
	if (sc->rx.has_payload) {
		bool dup = sc->rx.is_dup;
		bool ok = true;
		enum br_rx_nak_reason reason = BR_NAK_NONE;

		out->is_dup = dup;
		if (sc->rx.pl_hdr_st != BR_PL_OK) {
			ok = false;
			switch (sc->rx.pl_hdr_st) {
			case BR_PL_ERR_FEC:
				reason = BR_NAK_FEC;
				break;
			case BR_PL_ERR_LEN:
				reason = BR_NAK_LEN;
				break;
			case BR_PL_ERR_LLID:
				reason = BR_NAK_LLID;
				break;
			default:
				reason = BR_NAK_CRC;
				break;
			}
		} else if (!in->pl_decode_ok) {
			ok = false;
			if (in->pl_st == BR_PL_ERR_FEC) {
				reason = BR_NAK_FEC;
			} else if (in->pl_st == BR_PL_ERR_LEN) {
				reason = BR_NAK_LEN;
			} else if (in->pl_st == BR_PL_ERR_LLID) {
				reason = BR_NAK_LLID;
			} else {
				reason = BR_NAK_CRC;
			}
		}

		if (ok && !dup && sc->enc_rx && !in->mic_ok) {
			ok = false;
			reason = BR_NAK_MIC;
		}

		if (ok && !dup) {
			if (in->evq_free == 0U) {
				/* Queue full: NAK, do NOT commit seqn or rx_ctr! */
				ok = false;
				reason = BR_NAK_QUEUE_FULL;
			} else {
				/* Commit exactly once */
				out->deliver_rx = true;
				sc->rx_seqn_last = sc->rx.seqn;
				sc->rx_seqn_init = true;
				if (sc->enc_rx) {
					sc->rx_ctr++;
				}
			}
		}

		sc->arqn = ok ? 1U : 0U;
		out->nak_reason = reason;
	} else {
		/* Core Vol 2 Part B §7.6.1: NULL/POLL carry no CRC-checked payload and are never
		 * acknowledged; never carry a stale ARQN=1 from an earlier slot into NULL/POLL,
		 * otherwise a missed/BAD_HDR data packet followed by NULL/POLL would be falsely
		 * ACKed and desynchronize AES-CCM rx_ctr.
		 */
		sc->arqn = 0U;
		if (sc->rx.type != BR_POLL && sc->rx.type != BR_NULL) {
			out->nak_reason = BR_NAK_UNSUPPORTED_TYPE;
		}
	}

	out->tx_arqn = sc->arqn;

	/* 5. Response slot scheduling: k+1 (+625 us, clk+2) for 1-slot; k+3 (+1875 us, clk+6) for 3-slot. */
	uint32_t resp_ofs_us = (slots == 3U) ? 1875U : 625U;
	uint32_t reply_clk = (sc->cur_clk + ((slots == 3U) ? 6U : 2U)) & BR_SCHED_CLK_MASK;
	uint32_t t_txen_raw = sc->rx.t_start_us + resp_ofs_us - (uint32_t)sc->cfg.tx_ramp_us;
	int32_t slack_us =
		(int32_t)((t_txen_raw - BR_SCHED_TX_GUARD_US) - in->t_now_us);
	struct br_sched_slot_stats *sst = (slots == 3U) ? &sc->st_3slot : &sc->st_1slot;

	out->reply_clk = reply_clk;
	out->slack_us = slack_us;

	/* Always advance next_clk by trusted slot occupancy (even when response is late). */
	sc->next_clk = (sc->cur_clk + adv_clk) & BR_SCHED_CLK_MASK;
	out->next_rx_clk = sc->next_clk;

	if (slack_us < 0) {
		out->reply_armed = false;
		out->reply_late = true;
		record_slot_timing(sst, slack_us, true);
	} else {
		out->reply_armed = true;
		out->reply_late = false;
		out->t_txen_us = br_sched_cc_guard(t_txen_raw);
		record_slot_timing(sst, slack_us, false);
	}
	out->link_lost = supervision_expired(sc);
}

bool br_sched_on_no_addr_timeout(struct br_sched_ctx *sc)
{
	if (sc == NULL || sc->rx.finalized || sc->rx.addr_seen) {
		return false;
	}
	sc->arqn = 0U;
	sc->rx.finalized = true;
	sc->rx.stage = BR_RX_ST_DONE;
	sc->miss++;
	sc->next_clk = (sc->cur_clk + 4U) & BR_SCHED_CLK_MASK;
	return supervision_expired(sc);
}
