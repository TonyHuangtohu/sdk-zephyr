/*
 * Offline unit test suite for D5 LMP_max_slot / LMP_max_slot_req bidirectional
 * negotiation (Section 5 of nRF54L15_DM3_DH3_综合实施方案.md).
 */
#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>

#include "br_lmp_slot.h"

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

static bool test_default_and_non_exp_mode(void)
{
	struct br_lmp_slot_state st;
	uint8_t val = 0U, err = 0U;

	br_lmp_slot_reset(&st, false);
	CHECK(st.tx_max_slots == 1U && st.rx_max_slots == 1U, "default limits must be 1/1");

	/* Even with setup complete + peer supporting 3-slot, EXP=n must never advertise 3-slot. */
	br_lmp_slot_on_peer_features(&st, 0xFFU);
	br_lmp_slot_on_setup_complete(&st);
	CHECK(!br_lmp_slot_should_send_adv(&st), "EXP=n must not advertise LMP_MAX_SLOT(3)");

	/* Peer requests 1 -> accept; 3 or 5 -> reject 0x20 (UNSUP); 0/2/4/bad len -> reject 0x1E */
	uint8_t req1[2] = {(BR_LMP_OP_MAX_SLOT_REQ << 1) | 0, 1};
	uint8_t req3[2] = {(BR_LMP_OP_MAX_SLOT_REQ << 1) | 0, 3};
	uint8_t req5[2] = {(BR_LMP_OP_MAX_SLOT_REQ << 1) | 0, 5};
	uint8_t req0[2] = {(BR_LMP_OP_MAX_SLOT_REQ << 1) | 0, 0};
	uint8_t req2[2] = {(BR_LMP_OP_MAX_SLOT_REQ << 1) | 0, 2};
	uint8_t req_short[1] = {(BR_LMP_OP_MAX_SLOT_REQ << 1) | 0};
	uint8_t req_long[3] = {(BR_LMP_OP_MAX_SLOT_REQ << 1) | 0, 1, 0};

	CHECK(br_lmp_slot_on_max_slot_req(&st, req1, 2, &val, &err) == BR_LMP_SLOT_REQ_ACCEPT &&
		      val == 1U && err == 0U,
	      "EXP=n accept req(1)");
	CHECK(br_lmp_slot_on_max_slot_req(&st, req3, 2, &val, &err) == BR_LMP_SLOT_REQ_REJECT &&
		      val == 3U && err == BR_LMP_ERR_UNSUP_PARAM,
	      "EXP=n reject req(3) with 0x20");
	CHECK(br_lmp_slot_on_max_slot_req(&st, req5, 2, &val, &err) == BR_LMP_SLOT_REQ_REJECT &&
		      val == 5U && err == BR_LMP_ERR_UNSUP_PARAM,
	      "EXP=n reject req(5) with 0x20");
	CHECK(br_lmp_slot_on_max_slot_req(&st, req0, 2, &val, &err) == BR_LMP_SLOT_REQ_REJECT &&
		      err == BR_LMP_ERR_INVALID_PARAM,
	      "EXP=n reject req(0) with 0x1E");
	CHECK(br_lmp_slot_on_max_slot_req(&st, req2, 2, &val, &err) == BR_LMP_SLOT_REQ_REJECT &&
		      err == BR_LMP_ERR_INVALID_PARAM,
	      "EXP=n reject req(2) with 0x1E");
	CHECK(br_lmp_slot_on_max_slot_req(&st, req_short, 1, &val, &err) ==
			      BR_LMP_SLOT_REQ_REJECT &&
		      err == BR_LMP_ERR_INVALID_PARAM,
	      "reject len=1 with 0x1E");
	CHECK(br_lmp_slot_on_max_slot_req(&st, req_long, 3, &val, &err) == BR_LMP_SLOT_REQ_REJECT &&
		      err == BR_LMP_ERR_INVALID_PARAM,
	      "reject len=3 with 0x1E");
	CHECK(st.rx_max_slots == 1U && st.tx_max_slots == 1U, "rejects leave limits unchanged");

	printf("[PASS] test_default_and_non_exp_mode\n");
	return true;
}

static bool test_exp_arrival_orders_and_queue_full_retry(void)
{
	struct br_lmp_slot_state st;

	/* Order A: peer features arrive BEFORE setup complete */
	br_lmp_slot_reset(&st, true);
	br_lmp_slot_on_peer_features(&st, 0xBFU); /* bit 0 = 1 */
	CHECK(!br_lmp_slot_should_send_adv(&st), "must wait for setup_complete");
	br_lmp_slot_on_setup_complete(&st);
	CHECK(br_lmp_slot_should_send_adv(&st), "Order A ready to send LMP_MAX_SLOT(3)");

	/* Simulate TX queue full: must NOT mark sent or update rx_max_slots */
	br_lmp_slot_on_adv_tx_result(&st, false);
	CHECK(!st.rx_adv_sent && st.rx_adv_pending && st.rx_max_slots == 1U &&
		      st.adv_retry_cnt == 1U,
	      "queue-full must not mark advertised");
	CHECK(br_lmp_slot_should_send_adv(&st), "should still retry after queue-full");

	/* Retry succeeds */
	br_lmp_slot_on_adv_tx_result(&st, true);
	CHECK(st.rx_adv_sent && !st.rx_adv_pending && st.rx_max_slots == 3U,
	      "successful queue updates rx_max_slots=3");
	CHECK(!br_lmp_slot_should_send_adv(&st), "must not re-send after success");

	/* Order B: setup complete arrives BEFORE peer features */
	br_lmp_slot_reset(&st, true);
	br_lmp_slot_on_setup_complete(&st);
	CHECK(!br_lmp_slot_should_send_adv(&st), "must wait for peer features");
	br_lmp_slot_on_peer_features(&st, 0x1CU); /* bit 0 = 0 (peer lacks 3-slot) */
	CHECK(!br_lmp_slot_should_send_adv(&st), "peer without 3-slot bit must not trigger adv");
	br_lmp_slot_on_peer_features(&st, 0x1DU); /* bit 0 = 1 */
	CHECK(br_lmp_slot_should_send_adv(&st), "Order B ready once peer supports 3-slot");

	/* Peer rejects our LMP_MAX_SLOT(3) -> revert to 1, no retry loop */
	br_lmp_slot_on_adv_tx_result(&st, true);
	uint8_t rej_other[3] = {0x08, 42, 0x19}; /* LMP_NOT_ACCEPTED for QOS_REQ */
	uint8_t rej_slot[3] = {0x09, BR_LMP_OP_MAX_SLOT, BR_LMP_ERR_UNSUP_PARAM};
	uint8_t err = 0U;

	CHECK(!br_lmp_slot_on_not_accepted(&st, rej_other, 3, &err),
	      "ignore unrelated LMP_NOT_ACCEPTED");
	CHECK(br_lmp_slot_on_not_accepted(&st, rej_slot, 3, &err) && err == BR_LMP_ERR_UNSUP_PARAM,
	      "catch LMP_NOT_ACCEPTED(MAX_SLOT)");
	CHECK(st.rx_adv_rejected && st.rx_max_slots == 1U && !br_lmp_slot_should_send_adv(&st),
	      "reverted to 1 and no retry loop after rejection");

	printf("[PASS] test_exp_arrival_orders_and_queue_full_retry\n");
	return true;
}

static bool test_bidirectional_max_slot_and_req_semantics(void)
{
	struct br_lmp_slot_state st;
	uint8_t val = 0U, err = 0U;

	br_lmp_slot_reset(&st, true);

	/* Incoming LMP_MAX_SLOT updates ONLY tx_max_slots (peer allowing us to TX) */
	uint8_t ms3[2] = {(BR_LMP_OP_MAX_SLOT << 1) | 0, 3};
	uint8_t ms5[2] = {(BR_LMP_OP_MAX_SLOT << 1) | 0, 5};
	uint8_t ms1[2] = {(BR_LMP_OP_MAX_SLOT << 1) | 0, 1};
	uint8_t ms4[2] = {(BR_LMP_OP_MAX_SLOT << 1) | 0, 4};
	uint8_t ms_badlen[3] = {(BR_LMP_OP_MAX_SLOT << 1) | 0, 3, 0};

	CHECK(br_lmp_slot_on_max_slot(&st, ms3, 2, &val) == BR_LMP_SLOT_OK && val == 3U &&
		      st.tx_max_slots == 3U && st.rx_max_slots == 1U,
	      "LMP_MAX_SLOT(3) updates only tx_max_slots");
	CHECK(br_lmp_slot_on_max_slot(&st, ms5, 2, &val) == BR_LMP_SLOT_OK && st.tx_max_slots == 5U &&
		      st.rx_max_slots == 1U,
	      "LMP_MAX_SLOT(5) updates only tx_max_slots");
	CHECK(br_lmp_slot_on_max_slot(&st, ms4, 2, &val) == BR_LMP_SLOT_ERR_INVALID &&
		      st.tx_max_slots == 5U,
	      "invalid LMP_MAX_SLOT(4) ignored");
	CHECK(br_lmp_slot_on_max_slot(&st, ms_badlen, 3, &val) == BR_LMP_SLOT_ERR_LEN &&
		      st.tx_max_slots == 5U,
	      "bad-len LMP_MAX_SLOT ignored");
	CHECK(br_lmp_slot_on_max_slot(&st, ms1, 2, &val) == BR_LMP_SLOT_OK && st.tx_max_slots == 1U,
	      "LMP_MAX_SLOT(1) updates tx_max_slots back to 1");

	/* Incoming LMP_MAX_SLOT_REQ(5) -> rejected 0x20, NEVER accepted as 3 */
	uint8_t req5[2] = {(BR_LMP_OP_MAX_SLOT_REQ << 1) | 0, 5};
	uint8_t req3[2] = {(BR_LMP_OP_MAX_SLOT_REQ << 1) | 0, 3};
	uint8_t req1[2] = {(BR_LMP_OP_MAX_SLOT_REQ << 1) | 0, 1};

	CHECK(br_lmp_slot_on_max_slot_req(&st, req5, 2, &val, &err) == BR_LMP_SLOT_REQ_REJECT &&
		      err == BR_LMP_ERR_UNSUP_PARAM && st.rx_max_slots == 1U,
	      "EXP=y rejects req(5) with 0x20");

	/* Peer requests 3 BEFORE setup_complete -> accept, and do not redundantly send adv */
	CHECK(br_lmp_slot_on_max_slot_req(&st, req3, 2, &val, &err) == BR_LMP_SLOT_REQ_ACCEPT &&
		      val == 3U,
	      "EXP=y accepts req(3)");
	br_lmp_slot_commit_req_accept(&st, 3U);
	CHECK(st.rx_max_slots == 3U && st.rx_peer_negotiated, "committed rx_max_slots=3");

	br_lmp_slot_on_peer_features(&st, 0xFFU);
	br_lmp_slot_on_setup_complete(&st);
	CHECK(!br_lmp_slot_should_send_adv(&st), "must not duplicate LMP_MAX_SLOT(3) after req(3)");

	/* Peer later downgrades to 1 via LMP_MAX_SLOT_REQ(1) -> must NOT overwrite back to 3 */
	CHECK(br_lmp_slot_on_max_slot_req(&st, req1, 2, &val, &err) == BR_LMP_SLOT_REQ_ACCEPT,
	      "accept downgrade req(1)");
	br_lmp_slot_commit_req_accept(&st, 1U);
	CHECK(st.rx_max_slots == 1U && !br_lmp_slot_should_send_adv(&st),
	      "downgrade to 1 must not be clobbered by local adv");

	/* New connection resets cleanly back to 1/1 */
	br_lmp_slot_reset(&st, true);
	CHECK(st.tx_max_slots == 1U && st.rx_max_slots == 1U && !st.rx_adv_sent &&
		      !st.rx_peer_negotiated,
	      "reconnect resets all slot state");

	printf("[PASS] test_bidirectional_max_slot_and_req_semantics\n");
	return true;
}

int main(void)
{
	bool ok = true;

	ok = test_default_and_non_exp_mode() && ok;
	ok = test_exp_arrival_orders_and_queue_full_retry() && ok;
	ok = test_bidirectional_max_slot_and_req_semantics() && ok;

	printf("\nD5 OFFLINE LMP MAX_SLOT TEST SUMMARY: %u checks, %u failures -> %s\n", g_checks,
	       g_failures, (ok && g_failures == 0U) ? "ALL PASS" : "FAIL");
	return (ok && g_failures == 0U) ? 0 : 1;
}
