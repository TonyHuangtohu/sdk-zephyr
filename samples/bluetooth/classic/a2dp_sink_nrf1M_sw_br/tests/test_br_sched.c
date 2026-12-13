/*
 * Offline event-sequence scheduling & flow-control test suite for D3 (P1 Scheduling Model).
 *
 * Links directly against production ../src/br_sched.c and ../src/br_bb.c, verifying
 * every Section 4 / Section 7 scheduling & ARQ invariant:
 *  - 112 -> 114 zero-length plaintext DH1 boundary & delayed ISR handling
 *  - NULL/POLL short completion under 208 B long RX window
 *  - Simultaneous BCMATCH + PHYEND + TIMER arrival -> strictly finalize once
 *  - Short -> Long -> Short transitions (k+1 vs k+3, clk+2 vs clk+6, clk+4 vs clk+8)
 *  - Trusted 3-slot packets NEVER transmit at k+1 (valid, L=0, dup, CRC/FEC/MIC/qfull NAK)
 *  - Commit-once ARQ: duplicates, queue-full NAK + retransmit, simultaneous TX_DONE + RX
 *  - Bad header, other-device AM, broadcast AM (3-slot occupancy skip, no TX ACK consume)
 *  - Late TX response (no past TXEN retry, negative min_slack preserved, correct next_clk)
 *  - 28-bit Bluetooth clock & 32-bit us timer wraparound + nRF54L anomaly-24 CC guard
 *  - Long silence miss-widening (no alternating SKIP) & clean recovery + supervision timeout
 */
#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>

#include "br_bb.h"
#include "br_sched.h"

static unsigned int g_checks;
static unsigned int g_failures;

#define CHECK(cond, fmt, ...)                                                                      \
	do {                                                                                       \
		g_checks++;                                                                        \
		if (!(cond)) {                                                                     \
			g_failures++;                                                              \
			fprintf(stderr, "FAIL [%s:%d]: " fmt "\n", __func__, __LINE__,             \
				##__VA_ARGS__);                                                    \
			return false;                                                              \
		}                                                                                  \
	} while (0)

static struct br_sched_cfg make_54l15_cfg(void)
{
	struct br_sched_cfg c = {
		.own_am = 1U,
		.rx_statlen_bytes = 208U,
		.rx_addr_ofs_us = 53U,
		.tx_ramp_us = 40U,
		.rx_ramp_us = 40U,
		.rx_guard_us = 40U,
		.sup_slots = 12800U,
		.allow_3slot_rx = true,
	};
	return c;
}

static struct br_sched_hdr_in make_hdr(uint8_t am, uint8_t type, uint8_t arqn, uint8_t seqn,
				       uint8_t llid, uint16_t len, enum br_pl_status pl_st)
{
	struct br_sched_hdr_in h;

	memset(&h, 0, sizeof(h));
	h.sync_hec_ok = true;
	h.am = am;
	h.type = type;
	h.flow = 1U;
	h.arqn = arqn;
	h.seqn = seqn;
	h.pl_hdr_st = pl_st;
	h.pl_hdr.llid = llid;
	h.pl_hdr.flow = 1U;
	h.pl_hdr.hdr_bytes = br_ptype_pl_hdr_bytes(type);
	h.pl_hdr.raw_len = len;
	h.pl_hdr.len = (pl_st == BR_PL_OK) ? (uint8_t)len : 0U;
	return h;
}

/* ---------------- Test 1: 112 -> 114 Boundary, Delayed ISR & Short Packets ---------------- */
static bool test_112_to_114_and_short_packets(void)
{
	struct br_sched_ctx sc;
	struct br_sched_cfg cfg = make_54l15_cfg();
	struct br_sched_rx_arm_plan arm;
	struct br_sched_step_out step;
	struct br_sched_fin_out fin;

	/* 1a. Zero-length plaintext DH1 (bcc_end = 114) when Stage 0 fires at cur_bit = 112 */
	br_sched_init(&sc, &cfg, 0x100U, 10000U);
	br_sched_set_enc(&sc, false, false);
	br_sched_arm_rx(&sc, 10000U, &arm);
	CHECK(arm.clk == 0x104U && arm.t_slot_us == 11250U, "arm mismatch");

	br_sched_on_addr(&sc, 11250U + 53U);
	struct br_sched_hdr_in dh1_0 =
		make_hdr(1U, BR_DH1, 1U, 0U, BR_BB_LLID_CONT, 0U, BR_PL_OK);
	br_sched_on_hdr(&sc, &dh1_0, 112U, false, &step);

	/* 114 - 112 = 2 <= 8 -> must NOT blind-arm BCC=114; must use short fallback timer! */
	CHECK(step.action == BR_RX_ACT_ARM_END && step.bcc_decision == BR_BCC_TOO_CLOSE &&
	      step.next_bcc == 114U && step.arm_fallback_timer && sc.rx.armed_bcc == 0U &&
	      sc.bcc_too_close_cnt == 1U,
	      "112->114 should trigger BR_BCC_TOO_CLOSE with short timer fallback");
	CHECK(step.fallback_timer_us == 11250U + 53U + 114U + BR_SCHED_FALLBACK_MARGIN_US,
	      "112->114 fallback timer mismatch: %u", step.fallback_timer_us);

	/* Timer fallback fires well before +580 us and finalizes cleanly */
	struct br_sched_fin_in fin_in = {
		.src = BR_RX_EVT_TIMER_FALLBACK,
		.t_now_us = step.fallback_timer_us + 5U,
		.pl_decode_ok = true,
		.pl_st = BR_PL_OK,
		.mic_ok = true,
		.evq_free = 10U,
	};
	br_sched_finalize_rx(&sc, &fin_in, &fin);
	CHECK(fin.finalized && fin.deliver_rx && fin.reply_armed && !fin.reply_late &&
	      fin.slots_occupied == 1U && fin.reply_clk == 0x106U &&
	      fin.t_txen_us == 11250U + 625U - 40U && fin.next_rx_clk == 0x108U &&
	      fin.slack_us > 350 && sc.fallback_fin_cnt == 1U,
	      "112->114 fallback finalize mismatch");

	/* 1b. Same 0-byte DH1 with delayed ISR entry (cur_bit = 116 >= 114) -> READY_NOW! */
	br_sched_arm_rx(&sc, 12000U, &arm);
	br_sched_on_addr(&sc, 12500U + 53U);
	struct br_sched_hdr_in dh1_0b =
		make_hdr(1U, BR_DH1, 1U, 1U, BR_BB_LLID_CONT, 0U, BR_PL_OK);
	br_sched_on_hdr(&sc, &dh1_0b, 116U, false, &step);
	CHECK(step.action == BR_RX_ACT_FINALIZE_NOW && step.bcc_decision == BR_BCC_READY_NOW,
	      "delayed ISR cur_bit=116 >= 114 must finalize immediately");
	fin_in.src = BR_RX_EVT_BCMATCH;
	fin_in.t_now_us = 12500U + 180U;
	br_sched_finalize_rx(&sc, &fin_in, &fin);
	CHECK(fin.finalized && fin.deliver_rx && fin.reply_armed && fin.reply_clk == 0x10AU,
	      "delayed ISR immediate finalize failed");

	/* 1c. NULL and POLL under 208 B long window finish immediately at Stage 0 (no 1717 us wait) */
	static const uint8_t ctrl_types[2] = {BR_NULL, BR_POLL};

	for (int i = 0; i < 2; i++) {
		br_sched_arm_rx(&sc, sc.t_ref + 700U, &arm);
		br_sched_on_addr(&sc, arm.t_slot_us + 53U);
		struct br_sched_hdr_in h = make_hdr(1U, ctrl_types[i], 1U, 1U, 0U, 0U, BR_PL_OK);

		br_sched_on_hdr(&sc, &h, 112U, false, &step);
		CHECK(step.action == BR_RX_ACT_FINALIZE_NOW,
		      "NULL/POLL must finalize immediately at Stage 0");
		fin_in.t_now_us = arm.t_slot_us + 180U;
		br_sched_finalize_rx(&sc, &fin_in, &fin);
		CHECK(fin.finalized && !fin.deliver_rx && fin.reply_armed &&
		      fin.slots_occupied == 1U && fin.t_txen_us == arm.t_slot_us + 585U,
		      "NULL/POLL response timing wrong");
	}

	printf("[PASS] test_112_to_114_and_short_packets (112->114 fallback, delayed ISR, NULL/POLL)\n");
	return true;
}

/* ---------------- Test 2: Simultaneous BCMATCH + PHYEND + TIMER -> Finalize Once ---------------- */
static bool test_simultaneous_events_finalize_once(void)
{
	struct br_sched_ctx sc;
	struct br_sched_cfg cfg = make_54l15_cfg();
	struct br_sched_rx_arm_plan arm;
	struct br_sched_step_out step;
	struct br_sched_fin_out fin1, fin2, fin3;

	br_sched_init(&sc, &cfg, 0x200U, 20000U);
	br_sched_set_enc(&sc, true, true);
	br_sched_arm_rx(&sc, 20000U, &arm);
	br_sched_on_addr(&sc, arm.t_slot_us + 53U);

	struct br_sched_hdr_in h = make_hdr(1U, BR_DM1, 0U, 0U, BR_BB_LLID_START, 17U, BR_PL_OK);

	br_sched_on_hdr(&sc, &h, 112U, false, &step);
	CHECK(step.action == BR_RX_ACT_ARM_END && step.next_bcc == 386U &&
	      step.fallback_timer_us == arm.t_slot_us + 53U + 386U + BR_SCHED_FALLBACK_MARGIN_US,
	      "DM1 17B enc end plan mismatch");
	/* D4.5 invariant: fallback margin clears nRF54L15 WFI wakeup (~17 us) without clamping
	 * worst-case 1-slot DM1(17B), while keeping 1-slot fallback bounded well before +580 us.
	 */
	CHECK(BR_SCHED_FALLBACK_MARGIN_US >= 25U &&
	      (step.fallback_timer_us - arm.t_slot_us) <= BR_SCHED_1SLOT_FALLBACK_US &&
	      BR_SCHED_1SLOT_FALLBACK_US <= 480U,
	      "1-slot fallback bounds violated: margin=%u cap=%u",
	      BR_SCHED_FALLBACK_MARGIN_US, BR_SCHED_1SLOT_FALLBACK_US);

	/* BCMATCH, PHYEND, and TIMER_FALLBACK arrive concurrently */
	struct br_sched_fin_in f_in = {
		.src = BR_RX_EVT_BCMATCH,
		.t_now_us = arm.t_slot_us + 490U,
		.pl_decode_ok = true,
		.pl_st = BR_PL_OK,
		.mic_ok = true,
		.evq_free = 8U,
	};
	br_sched_finalize_rx(&sc, &f_in, &fin1);
	f_in.src = BR_RX_EVT_PHYEND;
	br_sched_finalize_rx(&sc, &f_in, &fin2);
	f_in.src = BR_RX_EVT_TIMER_FALLBACK;
	br_sched_finalize_rx(&sc, &f_in, &fin3);

	CHECK(fin1.finalized && fin1.deliver_rx && !fin2.finalized && !fin3.finalized &&
	      sc.rx.finalize_count == 1U && sc.rx_ctr == 1ULL && sc.dup_evt_ignored_cnt == 2U,
	      "simultaneous events must finalize strictly once (cnt=%u ctr=%llu dup=%u)",
	      sc.rx.finalize_count, (unsigned long long)sc.rx_ctr, sc.dup_evt_ignored_cnt);

	/* Stale mid event after finalize also ignored */
	br_sched_on_mid(&sc, 930U, false, &step);
	CHECK(step.action == BR_RX_ACT_NONE && sc.dup_evt_ignored_cnt == 3U,
	      "stale mid after finalize must be ignored");

	printf("[PASS] test_simultaneous_events_finalize_once (BCMATCH+PHYEND+TIMER -> exactly 1)\n");
	return true;
}

/* ---------------- Test 3: Short -> Long -> Short & 3-Slot k+3 Invariant ---------------- */
static bool test_short_long_short_and_3slot_k3(void)
{
	struct br_sched_ctx sc;
	struct br_sched_cfg cfg = make_54l15_cfg();
	struct br_sched_rx_arm_plan arm;
	struct br_sched_step_out step;
	struct br_sched_fin_out fin;

	br_sched_init(&sc, &cfg, 0x100U, 50000U);
	br_sched_set_enc(&sc, true, true);

	/* 1) 1-slot DH1 27 B at clk=0x104 */
	br_sched_arm_rx(&sc, 50000U, &arm);
	CHECK(arm.clk == 0x104U && arm.t_slot_us == 51250U, "slot1 arm");
	br_sched_on_addr(&sc, arm.t_slot_us + 53U);
	struct br_sched_hdr_in h1 = make_hdr(1U, BR_DH1, 0U, 0U, BR_BB_LLID_START, 27U, BR_PL_OK);

	br_sched_on_hdr(&sc, &h1, 112U, false, &step);
	CHECK(step.action == BR_RX_ACT_ARM_END && step.next_bcc == 362U && step.should_prep_ccm &&
	      !step.mid_plan.use_mid,
	      "DH1 27B plan mismatch");
	struct br_sched_fin_in f_in = {BR_RX_EVT_BCMATCH, arm.t_slot_us + 480U, true, BR_PL_OK,
				       true, 10U};
	br_sched_finalize_rx(&sc, &f_in, &fin);
	CHECK(fin.finalized && fin.deliver_rx && fin.reply_armed && fin.slots_occupied == 1U &&
	      fin.reply_clk == 0x106U && fin.t_txen_us == arm.t_slot_us + 585U &&
	      fin.next_rx_clk == 0x108U && sc.rx_ctr == 1ULL,
	      "DH1 27B finalize mismatch");

	/* 2) 3-slot DM3 121 B at clk=0x108 (midpoint BCC=1290 -> end BCC=1650 -> reply k+3!) */
	br_sched_arm_rx(&sc, arm.t_slot_us + 950U, &arm);
	CHECK(arm.clk == 0x108U && arm.t_slot_us == 52500U && arm.skipped_slots == 0U, "slot2 arm");
	br_sched_on_addr(&sc, arm.t_slot_us + 53U);
	struct br_sched_hdr_in h2 = make_hdr(1U, BR_DM3, 0U, 1U, BR_BB_LLID_START, 121U, BR_PL_OK);

	br_sched_on_hdr(&sc, &h2, 112U, false, &step);
	CHECK(step.action == BR_RX_ACT_ARM_MID && step.next_bcc == 1290U && step.should_prep_ccm &&
	      step.mid_plan.use_mid && step.mid_plan.mid_decode_bytes == 100U &&
	      step.mid_plan.mid_mac_bytes == 96U && step.mid_plan.prep_ks_blocks == 8U,
	      "DM3 121B mid plan mismatch");
	br_sched_on_mid(&sc, 1290U, false, &step);
	CHECK(step.action == BR_RX_ACT_ARM_END && step.next_bcc == 1650U,
	      "DM3 121B end plan mismatch");
	f_in.t_now_us = arm.t_slot_us + 1763U; /* +1703 + 60 us tail */
	br_sched_finalize_rx(&sc, &f_in, &fin);
	CHECK(fin.finalized && fin.deliver_rx && fin.reply_armed && fin.slots_occupied == 3U &&
	      fin.reply_clk == 0x10EU && fin.t_txen_us == arm.t_slot_us + 1835U &&
	      fin.slack_us == 67 && fin.next_rx_clk == 0x110U && sc.miss == 0U && sc.rx_ctr == 2ULL,
	      "DM3 121B k+3 finalize mismatch: rclk=0x%X slack=%d next=0x%X", fin.reply_clk,
	      fin.slack_us, fin.next_rx_clk);

	/* 3) 3-slot DH3 183 B at clk=0x110 (midpoint BCC=1130 -> end BCC=1618 -> reply k+3!) */
	br_sched_arm_rx(&sc, arm.t_slot_us + 2100U, &arm);
	CHECK(arm.clk == 0x110U && arm.t_slot_us == 55000U && arm.skipped_slots == 0U, "slot3 arm");
	br_sched_on_addr(&sc, arm.t_slot_us + 53U);
	struct br_sched_hdr_in h3 = make_hdr(1U, BR_DH3, 0U, 0U, BR_BB_LLID_CONT, 183U, BR_PL_OK);

	br_sched_on_hdr(&sc, &h3, 112U, false, &step);
	CHECK(step.action == BR_RX_ACT_ARM_MID && step.next_bcc == 1130U && step.should_prep_ccm &&
	      step.mid_plan.mid_decode_bytes == 130U && step.mid_plan.mid_mac_bytes == 128U &&
	      step.mid_plan.prep_ks_blocks == 12U,
	      "DH3 183B mid plan mismatch");
	br_sched_on_mid(&sc, 1130U, false, &step);
	CHECK(step.action == BR_RX_ACT_ARM_END && step.next_bcc == 1618U,
	      "DH3 183B end plan mismatch");
	f_in.t_now_us = arm.t_slot_us + 1730U;
	br_sched_finalize_rx(&sc, &f_in, &fin);
	CHECK(fin.finalized && fin.deliver_rx && fin.reply_armed && fin.slots_occupied == 3U &&
	      fin.reply_clk == 0x116U && fin.t_txen_us == arm.t_slot_us + 1835U &&
	      fin.slack_us == 100 && fin.next_rx_clk == 0x118U && sc.rx_ctr == 3ULL,
	      "DH3 183B k+3 finalize mismatch");

	/* 4) 3-slot DH3 120 B at clk=0x118 (mid range 96..143 -> BCC=618, 66B/64B MAC) */
	br_sched_arm_rx(&sc, arm.t_slot_us + 2100U, &arm);
	CHECK(arm.clk == 0x118U && arm.t_slot_us == 57500U, "slot4 arm");
	br_sched_on_addr(&sc, arm.t_slot_us + 53U);
	struct br_sched_hdr_in h4 = make_hdr(1U, BR_DH3, 0U, 1U, BR_BB_LLID_CONT, 120U, BR_PL_OK);

	br_sched_on_hdr(&sc, &h4, 112U, false, &step);
	CHECK(step.action == BR_RX_ACT_ARM_MID && step.next_bcc == 618U &&
	      step.mid_plan.mid_decode_bytes == 66U && step.mid_plan.mid_mac_bytes == 64U &&
	      step.mid_plan.prep_ks_blocks == 8U,
	      "DH3 120B mid plan mismatch");
	br_sched_on_mid(&sc, 618U, false, &step);
	CHECK(step.action == BR_RX_ACT_ARM_END, "DH3 120B end plan");
	f_in.t_now_us = arm.t_slot_us + 1200U;
	br_sched_finalize_rx(&sc, &f_in, &fin);
	CHECK(fin.finalized && fin.deliver_rx && fin.reply_armed && fin.reply_clk == 0x11EU &&
	      fin.t_txen_us == arm.t_slot_us + 1835U && fin.next_rx_clk == 0x120U,
	      "DH3 120B k+3 finalize mismatch");

	/* 5) Very short 3-slot DM3 (L = 0) at clk=0x120: STILL replies at k+3 (NEVER k+1!) */
	br_sched_arm_rx(&sc, arm.t_slot_us + 2100U, &arm);
	CHECK(arm.clk == 0x120U && arm.t_slot_us == 60000U, "slot5 arm");
	br_sched_on_addr(&sc, arm.t_slot_us + 53U);
	struct br_sched_hdr_in h5 = make_hdr(1U, BR_DM3, 0U, 0U, BR_BB_LLID_CONT, 0U, BR_PL_OK);

	br_sched_on_hdr(&sc, &h5, 112U, false, &step);
	CHECK(step.action == BR_RX_ACT_ARM_END && !step.mid_plan.use_mid, "DM3 L=0 no mid");
	f_in.t_now_us = arm.t_slot_us + 300U;
	br_sched_finalize_rx(&sc, &f_in, &fin);
	CHECK(fin.finalized && fin.deliver_rx && fin.reply_armed && fin.slots_occupied == 3U &&
	      fin.reply_clk == 0x126U && fin.t_txen_us == arm.t_slot_us + 1835U &&
	      fin.next_rx_clk == 0x128U,
	      "DM3 L=0 MUST reply at k+3, never k+1!");

	/* 6) Back to 1-slot DM1 17 B at clk=0x128 -> k+1 TXEN +585 us */
	br_sched_arm_rx(&sc, arm.t_slot_us + 2100U, &arm);
	CHECK(arm.clk == 0x128U && arm.t_slot_us == 62500U, "slot6 arm");
	br_sched_on_addr(&sc, arm.t_slot_us + 53U);
	struct br_sched_hdr_in h6 = make_hdr(1U, BR_DM1, 0U, 1U, BR_BB_LLID_LMP, 17U, BR_PL_OK);

	br_sched_on_hdr(&sc, &h6, 112U, false, &step);
	CHECK(step.action == BR_RX_ACT_ARM_END && step.next_bcc == 386U, "DM1 17B end");
	f_in.t_now_us = arm.t_slot_us + 500U;
	br_sched_finalize_rx(&sc, &f_in, &fin);
	CHECK(fin.finalized && fin.deliver_rx && fin.reply_armed && fin.slots_occupied == 1U &&
	      fin.reply_clk == 0x12AU && fin.t_txen_us == arm.t_slot_us + 585U &&
	      fin.next_rx_clk == 0x12CU && sc.st_1slot.ok_pkts == 2U && sc.st_3slot.ok_pkts == 4U,
	      "back-to-1-slot transition mismatch");

	printf("[PASS] test_short_long_short_and_3slot_k3 (1->3->3->3->3(L=0)->1, zero k+1 leaks)\n");
	return true;
}

/* ---------------- Test 4: Commit-Once ARQ, Queue Full + Retx, Simultaneous TX_DONE + RX ---------------- */
static bool test_commit_once_arq_and_tx_done(void)
{
	struct br_sched_ctx sc;
	struct br_sched_cfg cfg = make_54l15_cfg();
	struct br_sched_rx_arm_plan arm;
	struct br_sched_step_out step;
	struct br_sched_fin_out fin;

	br_sched_init(&sc, &cfg, 0x300U, 100000U);
	br_sched_set_enc(&sc, true, true);
	br_sched_tx_mark_inflight(&sc, true); /* uplink ACL in flight */

	/* 4a. Simultaneous TX_DONE (arqn=1) AND new 3-slot RX delivery (seqn=0) */
	br_sched_arm_rx(&sc, 100000U, &arm);
	br_sched_on_addr(&sc, arm.t_slot_us + 53U);
	struct br_sched_hdr_in h = make_hdr(1U, BR_DH3, 1U, 0U, BR_BB_LLID_START, 183U, BR_PL_OK);

	br_sched_on_hdr(&sc, &h, 112U, false, &step);
	br_sched_on_mid(&sc, 1130U, false, &step);
	struct br_sched_fin_in f_in = {BR_RX_EVT_BCMATCH, arm.t_slot_us + 1720U, true, BR_PL_OK,
				       true, 4U};
	br_sched_finalize_rx(&sc, &f_in, &fin);
	CHECK(fin.finalized && fin.emit_tx_done && fin.deliver_rx && fin.tx_arqn == 1U &&
	      !sc.tx_valid && sc.tx_seqn == 0U && sc.tx_ctr == 1ULL && sc.rx_ctr == 1ULL &&
	      sc.rx_seqn_last == 0U && fin.reply_clk == 0x30AU,
	      "simultaneous TX_DONE + RX delivery mismatch");

	/* 4b. Duplicate 3-slot packet (seqn=0 again): ACK at k+3, NO delivery, NO rx_ctr bump, NO CCM mid! */
	br_sched_arm_rx(&sc, arm.t_slot_us + 2100U, &arm);
	br_sched_on_addr(&sc, arm.t_slot_us + 53U);
	h = make_hdr(1U, BR_DH3, 0U, 0U, BR_BB_LLID_START, 183U, BR_PL_OK);
	br_sched_on_hdr(&sc, &h, 112U, false, &step);
	CHECK(!step.should_prep_ccm && !step.mid_plan.use_mid && step.action == BR_RX_ACT_ARM_END,
	      "duplicate 3-slot must not pre-run CCM");
	f_in.t_now_us = arm.t_slot_us + 1700U;
	f_in.mic_ok = false; /* ignored for duplicate */
	br_sched_finalize_rx(&sc, &f_in, &fin);
	CHECK(fin.finalized && fin.is_dup && !fin.deliver_rx && fin.tx_arqn == 1U &&
	      sc.rx_ctr == 1ULL && fin.slots_occupied == 3U && fin.reply_clk == 0x312U,
	      "duplicate 3-slot ARQ handling wrong");

	/* 4c. Queue full (evq_free == 0) on new 3-slot packet (seqn=1): NAK at k+3, NO commit! */
	br_sched_arm_rx(&sc, arm.t_slot_us + 2100U, &arm);
	br_sched_on_addr(&sc, arm.t_slot_us + 53U);
	h = make_hdr(1U, BR_DM3, 0U, 1U, BR_BB_LLID_START, 121U, BR_PL_OK);
	br_sched_on_hdr(&sc, &h, 112U, false, &step);
	br_sched_on_mid(&sc, 1290U, false, &step);
	f_in.t_now_us = arm.t_slot_us + 1750U;
	f_in.mic_ok = true;
	f_in.evq_free = 0U; /* FULL! */
	br_sched_finalize_rx(&sc, &f_in, &fin);
	CHECK(fin.finalized && !fin.deliver_rx && fin.tx_arqn == 0U &&
	      fin.nak_reason == BR_NAK_QUEUE_FULL && sc.rx_ctr == 1ULL && sc.rx_seqn_last == 0U &&
	      fin.slots_occupied == 3U && fin.reply_clk == 0x31AU,
	      "queue-full must NAK without advancing seqn or rx_ctr");

	/* 4d. Master retransmits seqn=1; queue now free -> accepted as NEW with unchanged rx_ctr! */
	br_sched_arm_rx(&sc, arm.t_slot_us + 2100U, &arm);
	br_sched_on_addr(&sc, arm.t_slot_us + 53U);
	h = make_hdr(1U, BR_DM3, 0U, 1U, BR_BB_LLID_START, 121U, BR_PL_OK);
	br_sched_on_hdr(&sc, &h, 112U, false, &step);
	CHECK(!sc.rx.is_dup && step.should_prep_ccm, "retransmit after qfull must be treated NEW");
	br_sched_on_mid(&sc, 1290U, false, &step);
	f_in.t_now_us = arm.t_slot_us + 1750U;
	f_in.evq_free = 1U;
	br_sched_finalize_rx(&sc, &f_in, &fin);
	CHECK(fin.finalized && !fin.is_dup && fin.deliver_rx && fin.tx_arqn == 1U &&
	      sc.rx_ctr == 2ULL && sc.rx_seqn_last == 1U && fin.reply_clk == 0x322U,
	      "retransmit after qfull must deliver once & bump rx_ctr");

	/* 4e. MIC bad & CRC bad & bad payload header len=256 on 3-slot -> NAK at k+3, no commit */
	static const struct {
		enum br_pl_status hdr_st;
		bool dec_ok;
		enum br_pl_status dec_st;
		bool mic_ok;
		enum br_rx_nak_reason exp_nak;
	} negs[3] = {
		{BR_PL_OK, true, BR_PL_OK, false, BR_NAK_MIC},
		{BR_PL_OK, false, BR_PL_ERR_CRC, true, BR_NAK_CRC},
		{BR_PL_ERR_LEN, false, BR_PL_ERR_LEN, false, BR_NAK_LEN},
	};

	for (int i = 0; i < 3; i++) {
		br_sched_arm_rx(&sc, arm.t_slot_us + 2100U, &arm);
		br_sched_on_addr(&sc, arm.t_slot_us + 53U);
		h = make_hdr(1U, BR_DH3, 0U, 0U, BR_BB_LLID_START,
			     negs[i].hdr_st == BR_PL_OK ? 183U : 256U, negs[i].hdr_st);
		br_sched_on_hdr(&sc, &h, 112U, false, &step);
		if (step.action == BR_RX_ACT_ARM_MID) {
			br_sched_on_mid(&sc, 1130U, false, &step);
		}
		f_in.t_now_us = arm.t_slot_us + 1720U;
		f_in.pl_decode_ok = negs[i].dec_ok;
		f_in.pl_st = negs[i].dec_st;
		f_in.mic_ok = negs[i].mic_ok;
		f_in.evq_free = 8U;
		br_sched_finalize_rx(&sc, &f_in, &fin);
		CHECK(fin.finalized && !fin.deliver_rx && fin.tx_arqn == 0U &&
		      fin.nak_reason == negs[i].exp_nak && fin.slots_occupied == 3U &&
		      fin.t_txen_us == arm.t_slot_us + 1835U && sc.rx_ctr == 2ULL &&
		      sc.rx_seqn_last == 1U,
		      "3-slot neg %d mismatch: nak=%d slots=%u", i, fin.nak_reason,
		      fin.slots_occupied);
	}

	printf("[PASS] test_commit_once_arq_and_tx_done (TX_DONE+RX, dup, qfull+retx, MIC/CRC/len NAK)\n");
	return true;
}

/* ---------------- Test 5: Bad Header, Other Device, Broadcast & Late Response ---------------- */
static bool test_bad_hdr_other_bcast_and_late(void)
{
	struct br_sched_ctx sc;
	struct br_sched_cfg cfg = make_54l15_cfg();
	struct br_sched_rx_arm_plan arm;
	struct br_sched_step_out step;
	struct br_sched_fin_out fin;

	br_sched_init(&sc, &cfg, 0x400U, 200000U);
	br_sched_set_enc(&sc, true, true);
	br_sched_tx_mark_inflight(&sc, true);

	/* 5a. Bad packet header (even if corrupted type bits look like DH3): NO 3-slot guess, NO reply, NO TX ACK, clears stale ARQN! */
	sc.arqn = 1U;
	br_sched_arm_rx(&sc, 200000U, &arm);
	br_sched_on_addr(&sc, arm.t_slot_us + 53U);
	struct br_sched_hdr_in bad_h = {
		.sync_hec_ok = false, .am = 1U, .type = BR_DH3, .arqn = 1U, .seqn = 0U,
	};
	br_sched_on_hdr(&sc, &bad_h, 112U, false, &step);
	CHECK(step.action == BR_RX_ACT_FINALIZE_NOW, "bad hdr must finalize immediately");
	struct br_sched_fin_in f_in = {BR_RX_EVT_BCMATCH, arm.t_slot_us + 170U, false,
				       BR_PL_ERR_TYPE, false, 8U};
	br_sched_finalize_rx(&sc, &f_in, &fin);
	CHECK(fin.finalized && !fin.reply_armed && !fin.deliver_rx && !fin.emit_tx_done &&
	      fin.slots_occupied == 1U && fin.next_rx_clk == 0x408U && sc.tx_valid &&
	      sc.tx_ctr == 0ULL && sc.miss == 1U && sc.arqn == 0U,
	      "bad header must not guess 3-slot, consume TX ACK, or leave stale ARQN=1");

	/* 5a2. NULL/POLL must NEVER transmit stale ARQN=1 from an earlier slot */
	{
		struct br_sched_ctx sc_np;
		struct br_sched_rx_arm_plan arm_np;
		struct br_sched_step_out step_np;
		struct br_sched_fin_out fin_np;

		br_sched_init(&sc_np, &cfg, 0x400U, 200000U);
		sc_np.arqn = 1U;
		br_sched_arm_rx(&sc_np, 200000U, &arm_np);
		br_sched_on_addr(&sc_np, arm_np.t_slot_us + 53U);
		struct br_sched_hdr_in null_h = make_hdr(1U, BR_NULL, 0U, 0U, 0U, 0U, BR_PL_OK);
		struct br_sched_fin_in fin_in_np = {BR_RX_EVT_BCMATCH, arm_np.t_slot_us + 200U,
						    false, BR_PL_OK, false, 8U};

		br_sched_on_hdr(&sc_np, &null_h, 112U, false, &step_np);
		br_sched_finalize_rx(&sc_np, &fin_in_np, &fin_np);
		CHECK(fin_np.finalized && fin_np.reply_armed && fin_np.tx_arqn == 0U &&
			      sc_np.arqn == 0U,
		      "NULL must never transmit stale ARQN=1");
	}

	/* 5b. Other device (am=5) trusted 3-slot DH3: NO reply, NO TX ACK consume, skips 3 slots (clk+8) */
	br_sched_arm_rx(&sc, arm.t_slot_us + 800U, &arm);
	CHECK(arm.clk == 0x408U, "other-dev arm clk");
	br_sched_on_addr(&sc, arm.t_slot_us + 53U);
	struct br_sched_hdr_in other_h =
		make_hdr(5U, BR_DH3, 1U, 0U, BR_BB_LLID_START, 183U, BR_PL_OK);
	br_sched_on_hdr(&sc, &other_h, 112U, false, &step);
	CHECK(step.action == BR_RX_ACT_FINALIZE_NOW, "other-dev must finalize immediately");
	br_sched_finalize_rx(&sc, &f_in, &fin);
	CHECK(fin.finalized && !fin.reply_armed && !fin.deliver_rx && !fin.emit_tx_done &&
	      fin.slots_occupied == 3U && fin.next_rx_clk == 0x410U && sc.tx_valid &&
	      sc.rx_ctr == 0ULL,
	      "other-dev 3-slot must skip clk+8 without consuming own state");

	/* 5c. Broadcast (am=0) trusted 3-slot DM3: NO reply, NO TX ACK consume, resyncs & skips clk+8 */
	br_sched_arm_rx(&sc, arm.t_slot_us + 2100U, &arm);
	CHECK(arm.clk == 0x410U, "bcast arm clk");
	br_sched_on_addr(&sc, arm.t_slot_us + 53U);
	struct br_sched_hdr_in bcast_h =
		make_hdr(0U, BR_DM3, 1U, 0U, BR_BB_LLID_START, 100U, BR_PL_OK);
	br_sched_on_hdr(&sc, &bcast_h, 112U, false, &step);
	br_sched_finalize_rx(&sc, &f_in, &fin);
	CHECK(fin.finalized && !fin.reply_armed && !fin.deliver_rx && !fin.emit_tx_done &&
	      fin.slots_occupied == 3U && fin.next_rx_clk == 0x418U && sc.tx_valid &&
	      sc.miss == 0U && sc.clk_ref == 0x410U,
	      "broadcast 3-slot must resync and skip clk+8 without reply/ACK");

	/* 5d. Late 3-slot response (slack = -5 us): NO TXEN armed, late++, negative min_slack, clk+8 */
	br_sched_arm_rx(&sc, arm.t_slot_us + 2100U, &arm);
	CHECK(arm.clk == 0x418U, "late arm clk");
	br_sched_on_addr(&sc, arm.t_slot_us + 53U);
	struct br_sched_hdr_in h_late =
		make_hdr(1U, BR_DM3, 0U, 0U, BR_BB_LLID_START, 121U, BR_PL_OK);
	br_sched_on_hdr(&sc, &h_late, 112U, false, &step);
	br_sched_on_mid(&sc, 1290U, false, &step);
	f_in.src = BR_RX_EVT_BCMATCH;
	f_in.t_now_us = arm.t_slot_us + 1835U; /* deadline is +1830 -> slack = -5 us! */
	f_in.pl_decode_ok = true;
	f_in.pl_st = BR_PL_OK;
	f_in.mic_ok = true;
	br_sched_finalize_rx(&sc, &f_in, &fin);
	CHECK(fin.finalized && !fin.reply_armed && fin.reply_late && fin.slack_us == -5 &&
	      fin.slots_occupied == 3U && fin.next_rx_clk == 0x420U && sc.st_3slot.late == 1U &&
	      sc.st_3slot.min_slack_us == -5,
	      "late 3-slot must not arm TXEN and must preserve negative slack (-5)");

	printf("[PASS] test_bad_hdr_other_bcast_and_late (isolation + 3-slot skip + late negative slack)\n");
	return true;
}

/* ---------------- Test 6: 28-bit CLK & 32-bit TIMER Wraparound, Anomaly-24 & Silence ---------------- */
static bool test_wraparound_and_silence_recovery(void)
{
	struct br_sched_ctx sc;
	struct br_sched_cfg cfg = make_54l15_cfg();
	struct br_sched_rx_arm_plan arm;
	struct br_sched_step_out step;
	struct br_sched_fin_out fin;

	/* 6a. Simultaneous 28-bit Bluetooth clock wraparound AND 32-bit us timer wraparound */
	CHECK(br_sched_clk_diff(0x00000004U, 0x0FFFFFFCU) == 8, "28-bit positive wrap diff");
	CHECK(br_sched_clk_diff(0x0FFFFFFCU, 0x00000004U) == -8, "28-bit negative wrap diff");
	CHECK(br_sched_cc_guard(1U) == 2U && br_sched_cc_guard(2U) == 2U &&
	      br_sched_cc_guard(0U) == 0U,
	      "nRF54L anomaly-24 CC guard");

	uint32_t clk0 = 0x0FFFFFF8U;
	uint32_t t0 = 0xFFFFF400U; /* ~3072 us before 32-bit wrap */

	br_sched_init(&sc, &cfg, clk0, t0);
	br_sched_set_enc(&sc, false, false);

	/* First RX slot at 0x0FFFFFFC (t_slot = 0xFFFFF400 + 1250 = 0xFFFFF8E2) */
	br_sched_arm_rx(&sc, t0 + 100U, &arm);
	CHECK(arm.clk == 0x0FFFFFFCU && arm.t_slot_us == (t0 + 1250U), "pre-wrap arm");
	br_sched_on_addr(&sc, arm.t_slot_us + 53U);
	struct br_sched_hdr_in h3 = make_hdr(1U, BR_DH3, 0U, 0U, BR_BB_LLID_START, 183U, BR_PL_OK);

	br_sched_on_hdr(&sc, &h3, 112U, false, &step);
	struct br_sched_fin_in f_in = {BR_RX_EVT_BCMATCH, arm.t_slot_us + 1700U, true, BR_PL_OK,
				       true, 8U};
	br_sched_finalize_rx(&sc, &f_in, &fin);
	/* reply_clk wraps to 0x00000002, next_rx_clk wraps to 0x00000004, t_txen wraps past 0! */
	uint32_t exp_txen = arm.t_slot_us + 1835U; /* wraps around 2^32 */

	CHECK(fin.finalized && fin.deliver_rx && fin.reply_armed && fin.reply_clk == 0x00000002U &&
	      fin.next_rx_clk == 0x00000004U && fin.t_txen_us == br_sched_cc_guard(exp_txen) &&
	      fin.slack_us == 130 && !fin.link_lost,
	      "wraparound 3-slot mismatch: rclk=0x%X next=0x%X slack=%d", fin.reply_clk,
	      fin.next_rx_clk, fin.slack_us);

	/* Hit exact CC == 1 anomaly-24 guard on TXEN */
	br_sched_init(&sc, &cfg, 0x00000000U, 0xFFFFFFFFU - 1833U); /* t_start + 1835 == 1! */
	br_sched_arm_rx(&sc, sc.t_ref, &arm);
	/* t_slot = t_ref + 1250; shift t_addr so t_start + 1835 == 1 */
	uint32_t target_t_start = 1U - 1835U;

	br_sched_on_addr(&sc, target_t_start + 53U);
	br_sched_on_hdr(&sc, &h3, 112U, false, &step);
	f_in.t_now_us = target_t_start + 1700U;
	br_sched_finalize_rx(&sc, &f_in, &fin);
	CHECK(fin.reply_armed && fin.t_txen_us == 2U, "TXEN CC==1 must be guarded to 2");

	/* 6b. Long silence (30 consecutive no-address timeouts): no alternating SKIP, then recover */
	br_sched_init(&sc, &cfg, 0x1000U, 300000U);
	br_sched_set_enc(&sc, false, false);
	/* Establish one good packet first so first_rx == false */
	br_sched_arm_rx(&sc, 300000U, &arm);
	br_sched_on_addr(&sc, arm.t_slot_us + 53U);
	struct br_sched_hdr_in h_ok = make_hdr(1U, BR_NULL, 1U, 0U, 0U, 0U, BR_PL_OK);

	br_sched_on_hdr(&sc, &h_ok, 112U, false, &step);
	f_in.t_now_us = arm.t_slot_us + 180U;
	br_sched_finalize_rx(&sc, &f_in, &fin);
	CHECK(!sc.first_rx && sc.miss == 0U, "initial sync");

	uint32_t t_now = arm.t_slot_us + 700U;

	for (int m = 0; m < 30; m++) {
		br_sched_arm_rx(&sc, t_now, &arm);
		CHECK(arm.skipped_slots == 0U, "silence miss %d must not cause alternating SKIP!",
		      m);
		/* No address arrives -> no-address timeout fires at arm.t_no_addr_us */
		t_now = arm.t_no_addr_us + 5U;
		bool lost = br_sched_on_no_addr_timeout(&sc);

		CHECK(!lost, "should not lose link after %d misses", m + 1);
	}
	CHECK(sc.miss == 30U && sc.skip_cnt == 0U, "expected 30 misses and 0 skips");

	/* Master returns with a 3-slot packet -> clean recovery! */
	br_sched_arm_rx(&sc, t_now, &arm);
	CHECK(arm.skipped_slots == 0U && arm.early_us == 40U + 40U + 300U,
	      "widened early window expected 380 us got %u", arm.early_us);
	br_sched_on_addr(&sc, arm.t_slot_us + 53U);
	br_sched_on_hdr(&sc, &h3, 112U, false, &step);
	f_in.t_now_us = arm.t_slot_us + 1700U;
	br_sched_finalize_rx(&sc, &f_in, &fin);
	CHECK(fin.finalized && fin.deliver_rx && fin.reply_armed && sc.miss == 0U,
	      "recovery after 30-slot silence failed");

	/* 6c. Supervision timeout across 28-bit clock wraparound */
	sc.cfg.sup_slots = 10U;
	sc.last_good_clk = 0x0FFFFFFCU;
	sc.next_clk = 0x00000010U; /* diff = 20 half-slots = 10 slots -> boundary, not lost */
	br_sched_arm_rx(&sc, br_sched_slot_time(sc.t_ref, sc.clk_ref, sc.next_clk) - 600U, &arm);
	CHECK(br_sched_on_no_addr_timeout(&sc), "next_clk=0x14 -> 12 slots > 10 must lose link");

	printf("[PASS] test_wraparound_and_silence_recovery (28b/32b wrap, anomaly-24, 30-miss silence)\n");
	return true;
}

/* ---------------- Test 7: Table 4.4 Thresholds & 52840 Isolation Mode ---------------- */
static bool test_thresholds_and_52840_mode(void)
{
	struct br_sched_mid_plan mp;

	/* Encrypted new DM3: <=95 no mid; 96..111 -> BCC 930 / 70 B / 64 B MAC;
	 * 112..121 -> BCC 1290 / 100 B / 96 B MAC (verify L=112 240 us gap to end 1530)
	 */
	br_sched_plan_mid(BR_DM3, 95U, true, false, &mp);
	CHECK(!mp.use_mid, "DM3 L=95 should not use mid");
	br_sched_plan_mid(BR_DM3, 96U, true, false, &mp);
	CHECK(mp.use_mid && mp.bcc_mid == 930U && mp.mid_decode_bytes == 70U &&
	      mp.mid_mac_bytes == 64U && mp.prep_ks_blocks == 6U,
	      "DM3 L=96 mid plan mismatch");
	br_sched_plan_mid(BR_DM3, 111U, true, false, &mp);
	CHECK(mp.use_mid && mp.bcc_mid == 930U && mp.mid_decode_bytes == 70U &&
	      mp.mid_mac_bytes == 64U && mp.prep_ks_blocks == 7U,
	      "DM3 L=111 mid plan mismatch");
	br_sched_plan_mid(BR_DM3, 112U, true, false, &mp);
	struct br_pl_geom g112;

	CHECK(br_pl_calc_geom(BR_DM3, 112U, true, &g112), "DM3 L=112 geom");
	CHECK(mp.use_mid && mp.bcc_mid == 1290U && mp.mid_decode_bytes == 100U &&
	      mp.mid_mac_bytes == 96U && mp.prep_ks_blocks == 7U && g112.bcc_end == 1530U &&
	      (g112.bcc_end - mp.bcc_mid) == 240U,
	      "DM3 L=112 mid/end gap expected 240 us got %u", g112.bcc_end - mp.bcc_mid);
	br_sched_plan_mid(BR_DM3, 121U, true, false, &mp);
	CHECK(mp.use_mid && mp.bcc_mid == 1290U && mp.mid_decode_bytes == 100U &&
	      mp.mid_mac_bytes == 96U && mp.prep_ks_blocks == 8U,
	      "DM3 L=121 mid plan mismatch");

	/* Encrypted new DH3: <=95 no mid; 96..143 -> BCC 618 / 66 B / 64 B MAC;
	 * 144..183 -> BCC 1130 / 130 B / 128 B MAC (verify L=144 176 us gap to end 1306)
	 */
	br_sched_plan_mid(BR_DH3, 95U, true, false, &mp);
	CHECK(!mp.use_mid, "DH3 L=95 should not use mid");
	br_sched_plan_mid(BR_DH3, 96U, true, false, &mp);
	CHECK(mp.use_mid && mp.bcc_mid == 618U && mp.mid_decode_bytes == 66U &&
	      mp.mid_mac_bytes == 64U && mp.prep_ks_blocks == 6U,
	      "DH3 L=96 mid plan mismatch");
	br_sched_plan_mid(BR_DH3, 143U, true, false, &mp);
	CHECK(mp.use_mid && mp.bcc_mid == 618U && mp.mid_mac_bytes == 64U &&
	      mp.prep_ks_blocks == 9U,
	      "DH3 L=143 mid plan mismatch");
	br_sched_plan_mid(BR_DH3, 144U, true, false, &mp);
	struct br_pl_geom g144;

	CHECK(br_pl_calc_geom(BR_DH3, 144U, true, &g144), "DH3 L=144 geom");
	CHECK(mp.use_mid && mp.bcc_mid == 1130U && mp.mid_decode_bytes == 130U &&
	      mp.mid_mac_bytes == 128U && mp.prep_ks_blocks == 9U && g144.bcc_end == 1306U &&
	      (g144.bcc_end - mp.bcc_mid) == 176U,
	      "DH3 L=144 mid/end gap expected 176 us got %u", g144.bcc_end - mp.bcc_mid);

	/* Plaintext or duplicate 3-slot never triggers AES midpoint */
	br_sched_plan_mid(BR_DH3, 183U, false, false, &mp);
	CHECK(!mp.use_mid && mp.prep_ks_blocks == 0U, "plain DH3 must not use AES mid");
	br_sched_plan_mid(BR_DM3, 121U, true, true, &mp);
	CHECK(!mp.use_mid && mp.prep_ks_blocks == 0U, "dup DM3 must not use AES mid");

	/* nRF52840 mode (allow_3slot_rx=false, statlen=48): rejects DM3/DH3 cleanly without 3-slot */
	struct br_sched_ctx sc;
	struct br_sched_cfg cfg52 = {
		.own_am = 1U,
		.rx_statlen_bytes = 48U,
		.rx_addr_ofs_us = 53U,
		.tx_ramp_us = 49U,
		.rx_ramp_us = 41U,
		.rx_guard_us = 25U,
		.sup_slots = 12800U,
		.allow_3slot_rx = false,
	};
	struct br_sched_rx_arm_plan arm;
	struct br_sched_step_out step;
	struct br_sched_fin_out fin;

	br_sched_init(&sc, &cfg52, 0x500U, 500000U);
	br_sched_arm_rx(&sc, 500000U, &arm);
	br_sched_on_addr(&sc, arm.t_slot_us + 53U);
	struct br_sched_hdr_in h = make_hdr(1U, BR_DH3, 0U, 0U, BR_BB_LLID_START, 183U, BR_PL_OK);

	br_sched_on_hdr(&sc, &h, 112U, false, &step);
	CHECK(step.action == BR_RX_ACT_FINALIZE_NOW && !step.should_prep_ccm,
	      "52840 mode must reject DH3 immediately");
	struct br_sched_fin_in f_in = {BR_RX_EVT_BCMATCH, arm.t_slot_us + 200U, false,
				       BR_PL_ERR_TYPE, false, 8U};
	br_sched_finalize_rx(&sc, &f_in, &fin);
	CHECK(fin.finalized && !fin.deliver_rx && fin.tx_arqn == 0U &&
	      fin.nak_reason == BR_NAK_UNSUPPORTED_TYPE && fin.slots_occupied == 1U &&
	      fin.next_rx_clk == 0x508U,
	      "52840 mode DH3 rejection mismatch");

	printf("[PASS] test_thresholds_and_52840_mode (95/96, 143/144=176us gap, 52840 isolation)\n");
	return true;
}

int main(void)
{
	br_bb_init();

	bool ok = true;

	ok = test_112_to_114_and_short_packets() && ok;
	ok = test_simultaneous_events_finalize_once() && ok;
	ok = test_short_long_short_and_3slot_k3() && ok;
	ok = test_commit_once_arq_and_tx_done() && ok;
	ok = test_bad_hdr_other_bcast_and_late() && ok;
	ok = test_wraparound_and_silence_recovery() && ok;
	ok = test_thresholds_and_52840_mode() && ok;

	printf("\nD3 OFFLINE SCHEDULING TEST SUMMARY: %u checks, %u failures -> %s\n", g_checks,
	       g_failures, (ok && g_failures == 0U) ? "ALL PASS" : "FAILED");
	return (ok && g_failures == 0U) ? 0 : 1;
}
