/*
 * Pure-C Bluetooth BR/EDR LMP_max_slot / LMP_max_slot_req bidirectional
 * negotiation state machine (Core Spec Vol 2 Part C §4.1.10).
 *
 * Used only on nRF54L15 (CONFIG_BR_SW_3SLOT_RX_CAPABLE) and verified offline
 * with deterministic unit tests in tests/test_br_lmp_slot.c.
 */
#ifndef BR_LMP_SLOT_H_
#define BR_LMP_SLOT_H_

#include <stdint.h>
#include <stdbool.h>

#define BR_LMP_OP_MAX_SLOT          45U
#define BR_LMP_OP_MAX_SLOT_REQ      46U
#define BR_LMP_ERR_INVALID_PARAM    0x1EU
#define BR_LMP_ERR_UNSUP_PARAM      0x20U

enum br_lmp_slot_rx_res {
	BR_LMP_SLOT_OK = 0,
	BR_LMP_SLOT_ERR_LEN,
	BR_LMP_SLOT_ERR_INVALID,
};

enum br_lmp_slot_req_action {
	BR_LMP_SLOT_REQ_ACCEPT = 0,
	BR_LMP_SLOT_REQ_REJECT,
};

struct br_lmp_slot_state {
	uint8_t tx_max_slots;     /* Peer's allowance for our uplink TX (default 1) */
	uint8_t rx_max_slots;     /* Our allowance for peer's downlink TX (default 1) */
	bool exp_enabled;         /* True iff CONFIG_BR_SW_3SLOT_RX_EXP=y on nRF54L15 */
	bool setup_complete;      /* LMP setup complete reached */
	bool peer_feat_valid;     /* Peer Page 0 features received */
	bool peer_supports_3slot; /* (peer_feat[0] & 0x01) != 0 */
	bool rx_adv_sent;         /* Local LMP_MAX_SLOT(3) successfully queued */
	bool rx_adv_pending;      /* Local LMP_MAX_SLOT(3) waiting for TX queue retry */
	bool rx_adv_rejected;     /* Peer sent LMP_NOT_ACCEPTED for LMP_MAX_SLOT */
	bool rx_peer_negotiated;  /* Peer negotiated rx_max_slots via LMP_MAX_SLOT_REQ */
	uint8_t adv_retry_cnt;    /* Queue-full retry count for local LMP_MAX_SLOT(3) */
};

void br_lmp_slot_reset(struct br_lmp_slot_state *st, bool exp_enabled);
void br_lmp_slot_on_peer_features(struct br_lmp_slot_state *st, uint8_t feat_byte0);
void br_lmp_slot_on_setup_complete(struct br_lmp_slot_state *st);

/* True when local controller should attempt to transmit LMP_MAX_SLOT(3) (tid=1). */
bool br_lmp_slot_should_send_adv(const struct br_lmp_slot_state *st);

/* Record result of br_ll_tx() for local LMP_MAX_SLOT(3). */
void br_lmp_slot_on_adv_tx_result(struct br_lmp_slot_state *st, bool queued);

/* Handle incoming LMP_MAX_SLOT (peer updating our TX slot allowance). */
enum br_lmp_slot_rx_res br_lmp_slot_on_max_slot(struct br_lmp_slot_state *st, const uint8_t *pdu,
						uint8_t len, uint8_t *val_out);

/* Decide accept/reject for incoming LMP_MAX_SLOT_REQ (peer requesting its TX allowance). */
enum br_lmp_slot_req_action br_lmp_slot_on_max_slot_req(const struct br_lmp_slot_state *st,
							const uint8_t *pdu, uint8_t len,
							uint8_t *req_val_out,
							uint8_t *err_code_out);

/* Commit accepted rx_max_slots ONLY after LMP_ACCEPTED was queued successfully. */
void br_lmp_slot_commit_req_accept(struct br_lmp_slot_state *st, uint8_t accepted_slots);

/* Handle incoming LMP_NOT_ACCEPTED; returns true if it rejected our LMP_MAX_SLOT. */
bool br_lmp_slot_on_not_accepted(struct br_lmp_slot_state *st, const uint8_t *pdu, uint8_t len,
				 uint8_t *err_out);

#endif /* BR_LMP_SLOT_H_ */
