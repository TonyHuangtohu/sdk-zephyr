/*
 * Pure-C Bluetooth BR/EDR LMP_max_slot / LMP_max_slot_req state machine.
 */
#include <string.h>
#include "br_lmp_slot.h"

static bool slot_val_is_legal(uint8_t n)
{
	return n == 1U || n == 3U || n == 5U;
}

void br_lmp_slot_reset(struct br_lmp_slot_state *st, bool exp_enabled)
{
	if (st == NULL) {
		return;
	}
	memset(st, 0, sizeof(*st));
	st->tx_max_slots = 1U;
	st->rx_max_slots = 1U;
	st->exp_enabled = exp_enabled;
}

void br_lmp_slot_on_peer_features(struct br_lmp_slot_state *st, uint8_t feat_byte0)
{
	if (st == NULL) {
		return;
	}
	st->peer_feat_valid = true;
	st->peer_supports_3slot = ((feat_byte0 & 0x01U) != 0U);
}

void br_lmp_slot_on_setup_complete(struct br_lmp_slot_state *st)
{
	if (st == NULL) {
		return;
	}
	st->setup_complete = true;
}

bool br_lmp_slot_should_send_adv(const struct br_lmp_slot_state *st)
{
	if (st == NULL) {
		return false;
	}
	return st->exp_enabled && st->setup_complete && st->peer_feat_valid &&
	       st->peer_supports_3slot && !st->rx_adv_sent && !st->rx_adv_rejected &&
	       !st->rx_peer_negotiated && st->rx_max_slots < 3U;
}

void br_lmp_slot_on_adv_tx_result(struct br_lmp_slot_state *st, bool queued)
{
	if (st == NULL) {
		return;
	}
	if (queued) {
		st->rx_adv_sent = true;
		st->rx_adv_pending = false;
		st->rx_max_slots = 3U;
	} else {
		st->rx_adv_pending = true;
		if (st->adv_retry_cnt < 255U) {
			st->adv_retry_cnt++;
		}
	}
}

enum br_lmp_slot_rx_res br_lmp_slot_on_max_slot(struct br_lmp_slot_state *st, const uint8_t *pdu,
						uint8_t len, uint8_t *val_out)
{
	if (val_out != NULL) {
		*val_out = (pdu != NULL && len >= 2U) ? pdu[1] : 0U;
	}
	if (st == NULL || pdu == NULL || len != 2U) {
		return BR_LMP_SLOT_ERR_LEN;
	}
	uint8_t n = pdu[1];

	if (!slot_val_is_legal(n)) {
		return BR_LMP_SLOT_ERR_INVALID;
	}
	/* Peer is informing us of our TX allowance; never alters our RX allowance. */
	st->tx_max_slots = n;
	return BR_LMP_SLOT_OK;
}

enum br_lmp_slot_req_action br_lmp_slot_on_max_slot_req(const struct br_lmp_slot_state *st,
							const uint8_t *pdu, uint8_t len,
							uint8_t *req_val_out,
							uint8_t *err_code_out)
{
	uint8_t n = (pdu != NULL && len >= 2U) ? pdu[1] : 0U;

	if (req_val_out != NULL) {
		*req_val_out = n;
	}
	if (st == NULL || pdu == NULL || len != 2U) {
		if (err_code_out != NULL) {
			*err_code_out = BR_LMP_ERR_INVALID_PARAM;
		}
		return BR_LMP_SLOT_REQ_REJECT;
	}
	if (!slot_val_is_legal(n)) {
		if (err_code_out != NULL) {
			*err_code_out = BR_LMP_ERR_INVALID_PARAM;
		}
		return BR_LMP_SLOT_REQ_REJECT;
	}
	if (n == 1U) {
		if (err_code_out != NULL) {
			*err_code_out = 0U;
		}
		return BR_LMP_SLOT_REQ_ACCEPT;
	}
	if (n == 3U && st->exp_enabled) {
		if (err_code_out != NULL) {
			*err_code_out = 0U;
		}
		return BR_LMP_SLOT_REQ_ACCEPT;
	}
	/* Legal value (5, or 3 when exp_enabled=false) that we do not support. */
	if (err_code_out != NULL) {
		*err_code_out = BR_LMP_ERR_UNSUP_PARAM;
	}
	return BR_LMP_SLOT_REQ_REJECT;
}

void br_lmp_slot_commit_req_accept(struct br_lmp_slot_state *st, uint8_t accepted_slots)
{
	if (st == NULL || !slot_val_is_legal(accepted_slots)) {
		return;
	}
	st->rx_max_slots = accepted_slots;
	st->rx_peer_negotiated = true;
	st->rx_adv_pending = false;
}

bool br_lmp_slot_on_not_accepted(struct br_lmp_slot_state *st, const uint8_t *pdu, uint8_t len,
				 uint8_t *err_out)
{
	if (st == NULL || pdu == NULL || len < 3U || pdu[1] != BR_LMP_OP_MAX_SLOT) {
		return false;
	}
	if (err_out != NULL) {
		*err_out = pdu[2];
	}
	st->rx_adv_rejected = true;
	st->rx_adv_pending = false;
	if (!st->rx_peer_negotiated) {
		st->rx_max_slots = 1U;
	}
	return true;
}
