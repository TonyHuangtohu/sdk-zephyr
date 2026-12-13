/*
 * Software BR/EDR link controller (slave only) for nRF52840.
 */
#ifndef BR_LL_H_
#define BR_LL_H_

#include <stdint.h>
#include <stdbool.h>

/* LLID values of the baseband payload header */
#define BR_LLID_CONT 1
#define BR_LLID_START 2
#define BR_LLID_LMP 3

/* Separate uplink (TX) and downlink (RX) ACL payload body capacities (MIC excluded).
 * Uplink stays 1-slot (DH1, 27 B) on all platforms; downlink capacity is widened to
 * 183 B (DH3) only on 3-slot-capable nRF54L15 builds.
 */
#define BR_ACL_TX_MAX 27U /* DH1 */
#if defined(CONFIG_BR_SW_3SLOT_RX_CAPABLE)
#define BR_ACL_RX_MAX 183U /* DH3 */
#else
#define BR_ACL_RX_MAX 27U /* DH1 */
#endif

struct br_ll_cfg {
	uint32_t lap;
	uint8_t uap;
	uint16_t nap;
	uint32_t cod;
};

enum br_ll_ev_type {
	BR_EV_CONNECTED,    /* baseband connection established (after FHS) */
	BR_EV_DISCONNECTED, /* link lost */
	BR_EV_RX,           /* payload received */
	BR_EV_TX_DONE,      /* an ACL payload was acknowledged by the peer */
};

enum br_ll_trace_reason {
	BR_LL_TRACE_RTP_GAP = 1,
	BR_LL_TRACE_HOST_QDROP,
	BR_LL_TRACE_DM1_STREAK,
};

struct br_ll_ev {
	uint8_t type;
	uint8_t llid;
	uint8_t len;
	uint8_t reason;
	uint8_t data[BR_ACL_RX_MAX];
	/* BR_EV_CONNECTED */
	uint8_t peer[6]; /* BD_ADDR, little endian as in HCI */
	uint8_t am_addr;
	uint8_t flow;
};

int br_ll_init(const struct br_ll_cfg *cfg);
/* set scan enable bits: bit0 inquiry scan, bit1 page scan */
void br_ll_scan_enable(uint8_t mask);
/* queue a payload for transmission, returns false if the queue is full */
bool br_ll_tx(uint8_t llid, const uint8_t *data, uint8_t len, bool acl);
struct k_msgq *br_ll_evq(void);
/* number of free TX queue entries */
int br_ll_tx_free(void);
void br_ll_drop_link(uint8_t reason);
/* blocking fetch of the next event (K_FOREVER allowed) */
int br_ll_get_event(struct br_ll_ev *ev, int32_t timeout_ms);
/* set the flow control state we signal to the master (true = GO) */
void br_ll_set_flow(bool go);
/* supervision timeout in slots (0 = default) */
void br_ll_set_supervision(uint32_t slots);
/* link statistics + log drain, call from a thread */
void br_ll_log_flush(void);
/* peer clock offset helper: piconet clock (CLK27-0) now */
uint32_t br_ll_clock(void);


/* AES-CCM link encryption: key already size-reduced, iv = ACO / EN_RAND */
void br_ll_enc_start(const uint8_t key[16], const uint8_t iv[8], bool tx, bool rx);
void br_ll_enc_stop(void);
bool br_ll_enc_active(void);
bool br_ll_is_connected(void);
void br_ll_stats(void);
void br_ll_chan_stats(void);
bool br_ll_trace_mark(uint8_t reason, uint16_t count, uint32_t uptime_ms);
void br_ll_trace_service(void);

#endif
