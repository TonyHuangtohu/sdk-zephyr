/*
 * Software BR/EDR controller for the Zephyr Bluetooth host:
 *  - virtual HCI transport driver
 *  - HCI command handling
 *  - Link Manager (LMP) responder
 *
 * Everything below runs from one thread, so no locking is needed.
 */
#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/init.h>
#include <zephyr/random/random.h>
#include <zephyr/sys/printk.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/util.h>
#include <zephyr/drivers/bluetooth.h>
#include <zephyr/bluetooth/hci_types.h>
#include <zephyr/bluetooth/buf.h>
#include "br_ll.h"
#include "br_ctrl.h"
#if defined(CONFIG_BR_SW_3SLOT_RX_CAPABLE)
#include "br_lmp_slot.h"
#endif

#define DT_DRV_COMPAT custom_br_sw_hci

/* ---- local identity ----
 * Each kit needs its own BD_ADDR: the PC keys a device (name, link key) by address,
 * so two kits sharing one address look like a single device. Only the LAP's low
 * byte differs; it must stay outside the reserved inquiry LAPs 0x9E8B00-0x9E8B3F.
 */
#if defined(CONFIG_SOC_SERIES_NRF54L)
#define DEV_LAP 0x3A2B54u /* A1:B2:47:3A:2B:54 */
#else
#define DEV_LAP 0x3A2B1Cu /* A1:B2:47:3A:2B:1C (unchanged, known to the test PC) */
#endif
#define DEV_UAP 0x47u
#define DEV_NAP 0xA1B2u
#define HCI_ACL_MTU BR_ACL_TX_MAX /* DH1 uplink body, the MIC is not part of the length field */
#define HCI_ACL_NUM 8

BUILD_ASSERT(HCI_ACL_MTU == 27U);
BUILD_ASSERT(BR_ACL_RX_MAX <= 255U);
BUILD_ASSERT(!IS_ENABLED(CONFIG_BR_SW_3SLOT_RX_EXP) || IS_ENABLED(CONFIG_BR_SW_3SLOT_RX_CAPABLE),
	     "CONFIG_BR_SW_3SLOT_RX_EXP requires CONFIG_BR_SW_3SLOT_RX_CAPABLE (nRF54L15)");

#define OP(ogf, ocf) (((ogf) << 10) | (ocf))

#define LM_TRACE 0 /* 1: print every LMP PDU and HCI command (slow console, not for streaming) */

/* ---------------------------------------------------------------------- */
static struct {
	const struct device *dev;
	bt_hci_recv_t recv;
	uint8_t bd_addr[6];
	uint8_t name[248];
	uint8_t cod[3];
	uint8_t scan_enable;
	uint8_t ssp_mode;
	uint8_t sc_host;
	uint8_t le_host;
	uint8_t inq_mode;
	uint16_t page_timeout;
	uint16_t def_link_policy;
	uint8_t event_mask[8];
	bool started;
} hc;

K_FIFO_DEFINE(host_fifo);

/* LM connection state */
static struct {
	bool up;
	bool conn_req_pending; /* waiting for HCI_Accept/Reject */
	bool host_accepted;
	bool rx_setup;
	bool tx_setup;
	bool complete;
	uint8_t peer[6];
	uint16_t handle;
	uint8_t peer_feat[8];
	uint8_t peer_ext_feat[3][8];
	uint8_t peer_max_page;
	bool peer_ext_valid[3];
	bool pending_rf, pending_rv;
	uint8_t pending_ext_page; /* 0xff = none */
	uint8_t peer_ver, peer_subver_lo;
	uint16_t peer_manuf, peer_subver;
	bool peer_feat_valid;
	uint8_t acl_outstanding; /* ACL packets handed to the LL, not yet acknowledged */
	uint8_t pending_acked;
	int64_t detach_at;
	uint8_t detach_reason;
#if defined(CONFIG_BR_SW_3SLOT_RX_CAPABLE)
	struct br_lmp_slot_state slot;
#endif
} lm;

/* our LMP features (page 0):
 *  - default / 52840 / non-exp 54L15: 0x1C (3-slot bit 0 cleared, 5-slot bit 1 cleared)
 *  - explicit nRF54L15 D5 experiment (CONFIG_BR_SW_3SLOT_RX_EXP=y): 0x1D (RX-only 3-slot exp)
 */
#if defined(CONFIG_BR_SW_3SLOT_RX_EXP)
BUILD_ASSERT(IS_ENABLED(CONFIG_SOC_NRF54L15_CPUAPP),
	     "3-slot RX experiment is restricted to nRF54L15");
#define BR_LOCAL_FEAT_BYTE0 (0x01U | 0x04U | 0x08U | 0x10U)
BUILD_ASSERT(BR_LOCAL_FEAT_BYTE0 == 0x1DU);
BUILD_ASSERT((BR_LOCAL_FEAT_BYTE0 & 0x02U) == 0U); /* never advertise 5-slot */
#else
#define BR_LOCAL_FEAT_BYTE0 (0x04U | 0x08U | 0x10U)
BUILD_ASSERT(BR_LOCAL_FEAT_BYTE0 == 0x1CU);
BUILD_ASSERT((BR_LOCAL_FEAT_BYTE0 & 0x03U) == 0U);
#endif

static const uint8_t local_feat_air[8] = {
	/* byte0: encryption, slot offset, timing accuracy */
	BR_LOCAL_FEAT_BYTE0,
	/* byte1 */ 0x00,
	/* byte2: flow control lag? none */ 0x00,
	/* byte3: RSSI with inquiry results, enhanced inquiry? none */ 0x40,
	/* byte4: */ 0x00,
	/* byte5 */ 0x00,
	/* byte6: extended inquiry response, simple pairing, encapsulated PDU */ 0x01 | 0x08 | 0x10,
	/* byte7: extended features */ 0x80,
};

/* ---------------------------------------------------------------------- */
/* HCI event helpers */
static struct net_buf *evt_alloc(uint8_t evt, uint8_t plen)
{
	struct net_buf *buf = bt_buf_get_evt(evt, false, K_FOREVER);
	struct bt_hci_evt_hdr hdr = {.evt = evt, .len = plen};

	net_buf_add_mem(buf, &hdr, sizeof(hdr));
	return buf;
}

static void evt_send(struct net_buf *buf)
{
	if (hc.recv(hc.dev, buf)) {
		net_buf_unref(buf);
	}
}

static void evt_simple(uint8_t evt, const void *p, uint8_t len)
{
	struct net_buf *buf = evt_alloc(evt, len);

	net_buf_add_mem(buf, p, len);
	evt_send(buf);
}

static void evt_cc(uint16_t opcode, const void *rp, uint8_t rlen)
{
	struct net_buf *buf = evt_alloc(BT_HCI_EVT_CMD_COMPLETE, 3 + rlen);
	struct bt_hci_evt_cmd_complete cc = {.ncmd = 1, .opcode = sys_cpu_to_le16(opcode)};

	net_buf_add_mem(buf, &cc, sizeof(cc));
	if (rlen) {
		net_buf_add_mem(buf, rp, rlen);
	}
	evt_send(buf);
}

static void evt_cc_status(uint16_t opcode, uint8_t status)
{
	evt_cc(opcode, &status, 1);
}

static void evt_cs(uint16_t opcode, uint8_t status)
{
	struct bt_hci_evt_cmd_status cs = {.status = status, .ncmd = 1,
					   .opcode = sys_cpu_to_le16(opcode)};

	evt_simple(BT_HCI_EVT_CMD_STATUS, &cs, sizeof(cs));
}

/* ---------------------------------------------------------------------- */
static void local_ext_page(uint8_t page, uint8_t out[8]);

/* Thread-context diagnostics only; never dump pairing secrets or ACL payloads. */
static void lmp_rate_trace(const char *direction, const uint8_t *pdu, uint8_t len)
{
	if (!IS_ENABLED(CONFIG_BR_SW_DIAG)) {
		return;
	}
	if (len == 0) {
		printk("LMRATE t=%u %s invalid empty PDU\n",
		       (uint32_t)k_uptime_get(), direction);
		return;
	}

	uint8_t op = pdu[0] >> 1;
	uint8_t selected = op;

	if ((op == LMP_ACCEPTED || op == LMP_NOT_ACCEPTED) && len >= 2) {
		selected = pdu[1];
	}
	switch (selected) {
	case LMP_INCR_POWER_REQ:
	case LMP_DECR_POWER_REQ:
	case LMP_MAX_POWER:
	case LMP_MIN_POWER:
	case LMP_SWITCH_REQ:
	case LMP_AUTO_RATE:
	case LMP_PREFERRED_RATE:
	case LMP_FEATURES_REQ:
	case LMP_FEATURES_RES:
	case LMP_QOS:
	case LMP_QOS_REQ:
	case LMP_MAX_SLOT:
	case LMP_MAX_SLOT_REQ:
	case LMP_TIMING_ACC_REQ:
	case LMP_TIMING_ACC_RES:
	case LMP_SLOT_OFFSET:
	case LMP_SET_AFH:
		break;
	case LMP_ESC4:
		if (op == LMP_ESC4 && len >= 2 &&
		    (pdu[1] == LMP_EXT_PKT_TYPE_TABLE_REQ ||
		     pdu[1] == LMP_EXT_POWER_CTRL_REQ ||
		     pdu[1] == LMP_EXT_POWER_CTRL_RES ||
		     (len >= 4 &&
		      (pdu[1] == LMP_EXT_ACCEPTED || pdu[1] == LMP_EXT_NOT_ACCEPTED) &&
		      pdu[2] == LMP_ESC4 &&
		      (pdu[3] == LMP_EXT_PKT_TYPE_TABLE_REQ ||
		       pdu[3] == LMP_EXT_POWER_CTRL_REQ ||
		       pdu[3] == LMP_EXT_POWER_CTRL_RES)))) {
			break;
		}
		return;
	default:
		return;
	}

	char hex[17 * 2 + 1];
	size_t captured = MIN((size_t)len, 17U);

	bin2hex(pdu, captured, hex, sizeof(hex));
	printk("LMRATE t=%u %s op=%u tid=%u len=%u pdu=%s%s\n",
	       (uint32_t)k_uptime_get(), direction, op, pdu[0] & 1, len,
	       hex, captured < len ? "..." : "");
}

/* LMP transmit helpers */
static bool lmp_tx(const uint8_t *pdu, uint8_t len)
{
	if (LM_TRACE) {
		printk("LMP> op=%u len=%u:", pdu[0] >> 1, len);
		for (int i = 1; i < len && i < 17; i++) {
			printk(" %02x", pdu[i]);
		}
		printk("\n");
	}
	bool queued = br_ll_tx(BR_LLID_LMP, pdu, len, false);

	lmp_rate_trace(queued ? "TXQ" : "TXDROP", pdu, len);
	return queued;
}

static void lmp_accepted(uint8_t tid, uint8_t op)
{
	uint8_t p[2] = {(LMP_ACCEPTED << 1) | tid, op};

	lmp_tx(p, 2);
}

static void lmp_not_accepted(uint8_t tid, uint8_t op, uint8_t err)
{
	uint8_t p[3] = {(LMP_NOT_ACCEPTED << 1) | tid, op, err};

	lmp_tx(p, 3);
}

__maybe_unused static void lmp_ext_accepted(uint8_t tid, uint8_t ext)
{
	uint8_t p[4] = {(LMP_ESC4 << 1) | tid, LMP_EXT_ACCEPTED, LMP_ESC4, ext};

	lmp_tx(p, 4);
}

static void lmp_ext_not_accepted(uint8_t tid, uint8_t ext, uint8_t err)
{
	uint8_t p[5] = {(LMP_ESC4 << 1) | tid, LMP_EXT_NOT_ACCEPTED, LMP_ESC4, ext, err};

	lmp_tx(p, 5);
}

static void lmp_detach_local(uint8_t reason)
{
	uint8_t d[2] = {(LMP_DETACH << 1) | 1, reason};

	lmp_tx(d, 2);
	lm.detach_at = k_uptime_get() + 300;
	lm.detach_reason = reason;
}

#include "br_ctrl_sec.inc"

/* ---------------------------------------------------------------------- */
/* connection events */
static void send_conn_request(void)
{
	uint8_t p[10];

	memcpy(p, lm.peer, 6);
	p[6] = 0x04;
	p[7] = 0x00;
	p[8] = 0x00; /* class of device unknown */
	p[9] = 0x01; /* ACL */
	lm.conn_req_pending = true;
	evt_simple(BT_HCI_EVT_CONN_REQUEST, p, sizeof(p));
}

static void send_conn_complete(uint8_t status)
{
	struct bt_hci_evt_conn_complete cc = {0};

	cc.status = status;
	cc.handle = sys_cpu_to_le16(lm.handle);
	memcpy(cc.bdaddr.val, lm.peer, 6);
	cc.link_type = 0x01;
	cc.encr_enabled = 0;
	evt_simple(BT_HCI_EVT_CONN_COMPLETE, &cc, sizeof(cc));
}

static void send_disconnect_complete(uint8_t status, uint8_t reason)
{
	struct bt_hci_evt_disconn_complete dc = {
		.status = status, .handle = sys_cpu_to_le16(lm.handle), .reason = reason};

	evt_simple(BT_HCI_EVT_DISCONN_COMPLETE, &dc, sizeof(dc));
}

#if defined(CONFIG_BR_SW_3SLOT_RX_CAPABLE)
static void lm_maybe_allow_3slot_rx(void)
{
	if (!lm.up || !br_lmp_slot_should_send_adv(&lm.slot)) {
		return;
	}
	uint8_t p[2] = {(LMP_MAX_SLOT << 1) | 1, 3};
	bool queued = lmp_tx(p, 2);

	br_lmp_slot_on_adv_tx_result(&lm.slot, queued);
	if (queued) {
		printk("LMSLOT: TX LMP_MAX_SLOT(3) tid=1 peer_f0=0x%02x rx_max=%u tx_max=%u\n",
		       lm.peer_feat[0], lm.slot.rx_max_slots, lm.slot.tx_max_slots);
	} else {
		printk("LMSLOT: TXDROP LMP_MAX_SLOT(3) retry=%u (deferred)\n",
		       lm.slot.adv_retry_cnt);
	}
}
#endif

static void lm_try_complete(void)
{
	if (lm.complete || !lm.host_accepted || !lm.rx_setup) {
		return;
	}
	if (!lm.tx_setup) {
		uint8_t p[1] = {(LMP_SETUP_COMPLETE << 1) | 1};

		lmp_tx(p, 1);
		lm.tx_setup = true;
	}
	lm.complete = true;
	lm.handle = BR_ACL_HANDLE;
	send_conn_complete(0);
#if defined(CONFIG_BR_SW_3SLOT_RX_CAPABLE)
	br_lmp_slot_on_setup_complete(&lm.slot);
	lm_maybe_allow_3slot_rx();
#endif
}

static void lm_link_down(uint8_t reason)
{
	if (!lm.up) {
		return;
	}
	bool was_complete = lm.complete;

	if (was_complete) {
		send_disconnect_complete(0, reason);
	} else if (lm.conn_req_pending || lm.host_accepted) {
		/* connection never completed */
		lm.handle = BR_ACL_HANDLE;
		send_conn_complete(reason ? reason : ERR_CONN_TIMEOUT);
	}
	br_ll_enc_stop();
	memset(&lm, 0, sizeof(lm));
#if defined(CONFIG_BR_SW_3SLOT_RX_CAPABLE)
	br_lmp_slot_reset(&lm.slot, IS_ENABLED(CONFIG_BR_SW_3SLOT_RX_EXP));
#endif
}

/* ---------------------------------------------------------------------- */
/* remote information events */
static void ev_remote_features(void)
{
	struct bt_hci_evt_remote_features e = {.status = 0, .handle = sys_cpu_to_le16(lm.handle)};

	memcpy(e.features, lm.peer_feat, 8);
	evt_simple(BT_HCI_EVT_REMOTE_FEATURES, &e, sizeof(e));
}

static void ev_remote_ext_features(uint8_t page)
{
	struct bt_hci_evt_remote_ext_features e = {.status = 0, .handle = sys_cpu_to_le16(lm.handle),
						   .page = page, .max_page = lm.peer_max_page};

	memcpy(e.features, lm.peer_ext_feat[page < 3 ? page : 0], 8);
	evt_simple(BT_HCI_EVT_REMOTE_EXT_FEATURES, &e, sizeof(e));
}

static void ev_remote_version(void)
{
	struct bt_hci_evt_remote_version_info e = {.status = 0, .handle = sys_cpu_to_le16(lm.handle),
						   .version = lm.peer_ver,
						   .manufacturer = sys_cpu_to_le16(lm.peer_manuf),
						   .subversion = sys_cpu_to_le16(lm.peer_subver)};

	evt_simple(BT_HCI_EVT_REMOTE_VERSION_INFO, &e, sizeof(e));
}

/* LMP receive */
static void lmp_rx(const uint8_t *p, uint8_t len)
{
	uint8_t tid = p[0] & 1;
	uint8_t op = p[0] >> 1;

	lmp_rate_trace("RX", p, len);
	if (LM_TRACE) {
		printk("LMP< op=%u tid=%u len=%u:", op, tid, len);
		for (int i = 1; i < len && i < 17; i++) {
			printk(" %02x", p[i]);
		}
		printk("\n");
	}

	if (sec_on_lmp(op, tid, p, len)) {
		return;
	}

	switch (op) {
	case LMP_FEATURES_REQ: {
		uint8_t r[9] = {(LMP_FEATURES_RES << 1) | tid};

		if (len >= 9) {
			memcpy(lm.peer_feat, p + 1, 8);
			memcpy(lm.peer_ext_feat[0], p + 1, 8);
			lm.peer_feat_valid = true;
#if defined(CONFIG_BR_SW_3SLOT_RX_CAPABLE)
			br_lmp_slot_on_peer_features(&lm.slot, lm.peer_feat[0]);
#endif
		}
		memcpy(r + 1, local_feat_air, 8);
		lmp_tx(r, 9);
#if defined(CONFIG_BR_SW_3SLOT_RX_CAPABLE)
		lm_maybe_allow_3slot_rx();
#endif
		break;
	}
	case LMP_FEATURES_RES:
		if (len >= 9) {
			memcpy(lm.peer_feat, p + 1, 8);
			memcpy(lm.peer_ext_feat[0], p + 1, 8);
			lm.peer_feat_valid = true;
			if (lm.pending_rf) {
				lm.pending_rf = false;
				ev_remote_features();
			}
#if defined(CONFIG_BR_SW_3SLOT_RX_CAPABLE)
			br_lmp_slot_on_peer_features(&lm.slot, lm.peer_feat[0]);
			lm_maybe_allow_3slot_rx();
#endif
		}
		break;
	case LMP_VERSION_RES:
		if (len >= 6) {
			lm.peer_ver = p[1];
			lm.peer_manuf = p[2] | (p[3] << 8);
			lm.peer_subver = p[4] | (p[5] << 8);
			if (lm.pending_rv) {
				lm.pending_rv = false;
				ev_remote_version();
			}
		}
		break;
	case LMP_VERSION_REQ: {
		uint8_t r[6] = {(LMP_VERSION_RES << 1) | tid, BR_LMP_VERSION,
				BR_MANUFACTURER & 0xff, BR_MANUFACTURER >> 8, 0x01, 0x00};

		lmp_tx(r, 6);
		break;
	}
	case LMP_NAME_REQ: {
		uint8_t off = len > 1 ? p[1] : 0;
		size_t nlen = strlen((char *)hc.name);
		uint8_t r[17] = {(LMP_NAME_RES << 1) | tid, off, (uint8_t)nlen};

		if (off < nlen) {
			size_t n = nlen - off;

			memcpy(r + 3, hc.name + off, n > 14 ? 14 : n);
		}
		lmp_tx(r, 17);
		break;
	}
	case LMP_HOST_CONN_REQ:
		if (!lm.conn_req_pending && !lm.host_accepted) {
			send_conn_request();
		}
		break;
	case LMP_SETUP_COMPLETE:
		lm.rx_setup = true;
		lm_try_complete();
		break;
	case LMP_MAX_SLOT:
#if defined(CONFIG_BR_SW_3SLOT_RX_CAPABLE)
	{
		uint8_t val = 0U;
		enum br_lmp_slot_rx_res res = br_lmp_slot_on_max_slot(&lm.slot, p, len, &val);

		if (res == BR_LMP_SLOT_OK) {
			printk("LMSLOT: RX LMP_MAX_SLOT(%u) -> tx_max=%u rx_max=%u (uplink stays 1-slot)\n",
			       val, lm.slot.tx_max_slots, lm.slot.rx_max_slots);
		} else {
			printk("LMSLOT: RX invalid LMP_MAX_SLOT len=%u val=%u (ignored)\n", len,
			       val);
		}
	}
#endif
		break;
	case LMP_MAX_SLOT_REQ:
#if defined(CONFIG_BR_SW_3SLOT_RX_CAPABLE)
	{
		uint8_t req_val = 0U;
		uint8_t err_code = 0U;
		enum br_lmp_slot_req_action act =
			br_lmp_slot_on_max_slot_req(&lm.slot, p, len, &req_val, &err_code);

		if (act == BR_LMP_SLOT_REQ_ACCEPT) {
			uint8_t rsp[2] = {(LMP_ACCEPTED << 1) | tid, op};
			bool queued = lmp_tx(rsp, 2);

			if (queued) {
				br_lmp_slot_commit_req_accept(&lm.slot, req_val);
			}
			printk("LMSLOT: RX LMP_MAX_SLOT_REQ(%u) tid=%u -> %s rx_max=%u tx_max=%u\n",
			       req_val, tid, queued ? "ACCEPT" : "ACCEPT_TXDROP",
			       lm.slot.rx_max_slots, lm.slot.tx_max_slots);
		} else {
			uint8_t rsp[3] = {(LMP_NOT_ACCEPTED << 1) | tid, op, err_code};

			(void)lmp_tx(rsp, 3);
			printk("LMSLOT: RX LMP_MAX_SLOT_REQ(%u) len=%u tid=%u -> REJECT(0x%02x) rx_max=%u\n",
			       req_val, len, tid, err_code, lm.slot.rx_max_slots);
		}
	}
#else
		lmp_accepted(tid, op);
#endif
		break;
	case LMP_TIMING_ACC_REQ: {
		uint8_t r[3] = {(LMP_TIMING_ACC_RES << 1) | tid, 50, 10};

		lmp_tx(r, 3);
		break;
	}
	case LMP_SUPERVISION_TO:
		if (len >= 3) {
			uint16_t to = p[1] | (p[2] << 8);

			br_ll_set_supervision(to ? to : 0);
		}
		break;
	case LMP_QOS:
	case LMP_AUTO_RATE:
	case LMP_PREFERRED_RATE:
	case LMP_SLOT_OFFSET:
	case LMP_SET_AFH:
		break;
	case LMP_QOS_REQ:
		lmp_accepted(tid, op);
		break;
	case LMP_CLKOFFSET_REQ: {
		uint8_t r[3] = {(LMP_CLKOFFSET_RES << 1) | tid, 0, 0};

		lmp_tx(r, 3);
		break;
	}
	case LMP_DETACH:
		lm_link_down(len > 1 ? p[1] : ERR_REMOTE_USER_TERM);
		br_ll_drop_link(0);
		break;
	case LMP_ACCEPTED:
		break;
	case LMP_NOT_ACCEPTED:
#if defined(CONFIG_BR_SW_3SLOT_RX_CAPABLE)
	{
		uint8_t rej_err = 0U;

		if (br_lmp_slot_on_not_accepted(&lm.slot, p, len, &rej_err)) {
			printk("LMSLOT: RX LMP_NOT_ACCEPTED(MAX_SLOT, err=0x%02x) -> rx_max=%u\n",
			       rej_err, lm.slot.rx_max_slots);
		}
	}
#endif
		break;
	case LMP_ENC_KEY_SIZE_MASK_REQ: {
		uint8_t r[3] = {(LMP_ENC_KEY_SIZE_MASK_RES << 1) | tid, 0xff, 0xff};

		lmp_tx(r, 3);
		break;
	}
	case LMP_ESC4: {
		uint8_t ext = len > 1 ? p[1] : 0;

		if (ext == LMP_EXT_FEATURES_REQ && len >= 12) {
			uint8_t page = p[2];
			uint8_t r[12] = {(LMP_ESC4 << 1) | tid, LMP_EXT_FEATURES_RES, page, 2};

#if defined(CONFIG_BR_SW_3SLOT_RX_CAPABLE)
			if (page == 0) {
				memcpy(lm.peer_feat, p + 4, 8);
				memcpy(lm.peer_ext_feat[0], p + 4, 8);
				lm.peer_feat_valid = true;
				br_lmp_slot_on_peer_features(&lm.slot, lm.peer_feat[0]);
			}
#endif
			if (page == 0) {
				memcpy(r + 4, local_feat_air, 8);
			} else if (page <= 2) {
				local_ext_page(page, r + 4);
			}
			lmp_tx(r, 12);
#if defined(CONFIG_BR_SW_3SLOT_RX_CAPABLE)
			if (page == 0) {
				lm_maybe_allow_3slot_rx();
			}
#endif
		} else if (ext == LMP_EXT_FEATURES_RES && len >= 12) {
			uint8_t page = p[2];

			lm.peer_max_page = p[3];
			if (page < 3) {
				memcpy(lm.peer_ext_feat[page], p + 4, 8);
				lm.peer_ext_valid[page] = true;
			}
#if defined(CONFIG_BR_SW_3SLOT_RX_CAPABLE)
			if (page == 0) {
				memcpy(lm.peer_feat, p + 4, 8);
				lm.peer_feat_valid = true;
				br_lmp_slot_on_peer_features(&lm.slot, lm.peer_feat[0]);
			}
#endif
			if (lm.pending_ext_page == page) {
				lm.pending_ext_page = 0xff;
				ev_remote_ext_features(page);
			}
#if defined(CONFIG_BR_SW_3SLOT_RX_CAPABLE)
			if (page == 0) {
				lm_maybe_allow_3slot_rx();
			}
#endif
		} else if (ext == LMP_EXT_PING_REQ) {
			/* the answer carries a MIC (the link is encrypted): that is the point */
			uint8_t r[2] = {(LMP_ESC4 << 1) | tid, LMP_EXT_PING_RES};

			lmp_tx(r, 2);
		} else {
			lmp_ext_not_accepted(tid, ext, ERR_UNSUPPORTED_LMP);
		}
		break;
	}
	default:
		lmp_not_accepted(tid, op, ERR_UNSUPPORTED_LMP);
		break;
	}
}

/* ---------------------------------------------------------------------- */
/* HCI commands */
static void hci_reset(void)
{
	memset(&lm, 0, sizeof(lm));
#if defined(CONFIG_BR_SW_3SLOT_RX_CAPABLE)
	br_lmp_slot_reset(&lm.slot, IS_ENABLED(CONFIG_BR_SW_3SLOT_RX_EXP));
#endif
	hc.scan_enable = 0;
	br_ll_scan_enable(0);
}

static void local_ext_page(uint8_t page, uint8_t out[8])
{
	memset(out, 0, 8);
	if (page == 0) {
		memcpy(out, local_feat_air, 8);
	} else if (page == 1) {
		out[0] = (hc.ssp_mode ? 0x01 : 0x00) | (hc.le_host ? 0x02 : 0x00) | (hc.sc_host ? 0x08 : 0x00);
	} else if (page == 2) {
		out[1] = 0x01 | 0x02; /* Secure Connections (controller support), Ping */
	}
}

static void cmd_read_local_ext_features(const uint8_t *p)
{
	uint8_t r[11] = {0, p[0], 2};

	if (p[0] > 2) {
		evt_cc_status(OP(4, 4), 0x12);
		return;
	}
	local_ext_page(p[0], r + 3);
	if (p[0] == 0) {
		/* the host insists on an LE capable controller */
		r[3 + 4] |= 0x40;
	}
	evt_cc(OP(4, 4), r, 11);
}

static void handle_cmd(struct net_buf *buf)
{
	struct bt_hci_cmd_hdr *hdr = (void *)buf->data;
	uint16_t opcode = sys_le16_to_cpu(hdr->opcode);
	const uint8_t *p = buf->data + sizeof(*hdr);
	uint8_t plen = hdr->param_len;
	uint8_t rp[264];

	if (LM_TRACE) {
		printk("HCI cmd %04x len %u\n", opcode, plen);
	}
	memset(rp, 0, sizeof(rp));

	switch (opcode) {
	case BT_HCI_OP_RESET:
		hci_reset();
		evt_cc_status(opcode, 0);
		break;
	case BT_HCI_OP_READ_LOCAL_VERSION_INFO:
		rp[1] = 6; /* HCI version 4.0 */
		sys_put_le16(0x0001, rp + 2);
		rp[4] = BR_LMP_VERSION;
		sys_put_le16(BR_MANUFACTURER, rp + 5);
		sys_put_le16(0x0001, rp + 7);
		evt_cc(opcode, rp, 9);
		break;
	case BT_HCI_OP_READ_SUPPORTED_COMMANDS:
		/* only the few bits the host looks at: none set */
		evt_cc(opcode, rp, 65);
		break;
	case BT_HCI_OP_READ_LOCAL_FEATURES:
		memcpy(rp + 1, local_feat_air, 8);
		rp[1 + 4] |= 0x40; /* LE supported */
		evt_cc(opcode, rp, 9);
		break;
	case BT_HCI_OP_READ_LOCAL_EXT_FEATURES:
		cmd_read_local_ext_features(p);
		break;
	case BT_HCI_OP_READ_BUFFER_SIZE:
		sys_put_le16(HCI_ACL_MTU, rp + 1);
		rp[3] = 0;
		sys_put_le16(HCI_ACL_NUM, rp + 4);
		sys_put_le16(0, rp + 6);
		evt_cc(opcode, rp, 8);
		break;
	case BT_HCI_OP_READ_BD_ADDR:
		memcpy(rp + 1, hc.bd_addr, 6);
		evt_cc(opcode, rp, 7);
		break;
	case BT_HCI_OP_SET_EVENT_MASK:
		memcpy(hc.event_mask, p, 8);
		evt_cc_status(opcode, 0);
		break;
	case BT_HCI_OP_WRITE_LOCAL_NAME:
		memset(hc.name, 0, sizeof(hc.name));
		memcpy(hc.name, p, plen < 248 ? plen : 248);
		hc.name[247] = 0;
		evt_cc_status(opcode, 0);
		break;
	case OP(3, 0x0014): /* Read_Local_Name */
		memcpy(rp + 1, hc.name, 248);
		evt_cc(opcode, rp, 249);
		break;
	case BT_HCI_OP_WRITE_CLASS_OF_DEVICE:
		memcpy(hc.cod, p, 3);
		evt_cc_status(opcode, 0);
		break;
	case BT_HCI_OP_READ_CLASS_OF_DEVICE:
		memcpy(rp + 1, hc.cod, 3);
		evt_cc(opcode, rp, 4);
		break;
	case BT_HCI_OP_WRITE_SCAN_ENABLE:
		hc.scan_enable = p[0];
		br_ll_scan_enable(p[0] & 3);
		evt_cc_status(opcode, 0);
		break;
	case BT_HCI_OP_WRITE_SSP_MODE:
		hc.ssp_mode = p[0];
		evt_cc_status(opcode, 0);
		break;
	case BT_HCI_OP_WRITE_SC_HOST_SUPP:
		hc.sc_host = p[0];
		evt_cc_status(opcode, 0);
		break;
	case BT_HCI_OP_LE_WRITE_LE_HOST_SUPP:
		hc.le_host = p[0];
		evt_cc_status(opcode, 0);
		break;
	case BT_HCI_OP_WRITE_INQUIRY_MODE:
		hc.inq_mode = p[0];
		evt_cc_status(opcode, 0);
		break;
	case BT_HCI_OP_WRITE_PAGE_TIMEOUT:
	case BT_HCI_OP_WRITE_PAGE_SCAN_ACTIVITY:
	case BT_HCI_OP_WRITE_INQUIRY_SCAN_ACTIVITY:
	case BT_HCI_OP_WRITE_PAGE_SCAN_TYPE:
	case BT_HCI_OP_WRITE_INQUIRY_SCAN_TYPE:
	case BT_HCI_OP_WRITE_CURRENT_IAC_LAP:
	case OP(3, 0x0052): /* Write_Extended_Inquiry_Response */
		evt_cc_status(opcode, 0);
		break;
	case BT_HCI_OP_WRITE_DEFAULT_LINK_POLICY_SETTINGS:
		hc.def_link_policy = sys_get_le16(p);
		evt_cc_status(opcode, 0);
		break;
	case BT_HCI_OP_READ_DEFAULT_LINK_POLICY_SETTINGS:
		sys_put_le16(hc.def_link_policy, rp + 1);
		evt_cc(opcode, rp, 3);
		break;
	case BT_HCI_OP_ACCEPT_CONN_REQ:
		if (lm.up && lm.conn_req_pending) {
			evt_cs(opcode, 0);
			lm.conn_req_pending = false;
			lm.host_accepted = true;
			lmp_accepted(0, LMP_HOST_CONN_REQ);
			lm_try_complete();
		} else {
			evt_cs(opcode, ERR_UNKNOWN_CONN);
		}
		break;
	case BT_HCI_OP_REJECT_CONN_REQ:
		if (lm.up && lm.conn_req_pending) {
			evt_cs(opcode, 0);
			lmp_not_accepted(0, LMP_HOST_CONN_REQ, p[6]);
			lm.conn_req_pending = false;
			br_ll_drop_link(0);
		} else {
			evt_cs(opcode, ERR_UNKNOWN_CONN);
		}
		break;
	case BT_HCI_OP_DISCONNECT:
		if (lm.up && lm.complete) {
			uint8_t d[2] = {(LMP_DETACH << 1) | 1, p[2]};

			evt_cs(opcode, 0);
			lmp_tx(d, 2);
			lm.detach_at = k_uptime_get() + 300;
			lm.detach_reason = p[2];
		} else {
			evt_cs(opcode, ERR_UNKNOWN_CONN);
		}
		break;
	case BT_HCI_OP_READ_REMOTE_FEATURES:
		if (lm.up && lm.complete) {
			evt_cs(opcode, 0);
			if (lm.peer_feat_valid) {
				ev_remote_features();
			} else {
				uint8_t r[9] = {(LMP_FEATURES_REQ << 1) | 1};

				memcpy(r + 1, local_feat_air, 8);
				lm.pending_rf = true;
				lmp_tx(r, 9);
			}
		} else {
			evt_cs(opcode, ERR_UNKNOWN_CONN);
		}
		break;
	case BT_HCI_OP_READ_REMOTE_EXT_FEATURES:
		if (lm.up && lm.complete) {
			uint8_t page = p[2];

			evt_cs(opcode, 0);
			if (page == 0 && lm.peer_feat_valid) {
				ev_remote_ext_features(0);
			} else if (page < 3 && lm.peer_max_page >= page && lm.peer_ext_valid[page]) {
				ev_remote_ext_features(page);
			} else {
				uint8_t r[12] = {(LMP_ESC4 << 1) | 1, LMP_EXT_FEATURES_REQ, page, 2};

				/* the request carries our own features of that page */
				local_ext_page(page, r + 4);
				lm.pending_ext_page = page;
				lmp_tx(r, 12);
			}
		} else {
			evt_cs(opcode, ERR_UNKNOWN_CONN);
		}
		break;
	case BT_HCI_OP_READ_REMOTE_VERSION_INFO:
		if (lm.up && lm.complete) {
			evt_cs(opcode, 0);
			if (lm.peer_ver) {
				ev_remote_version();
			} else {
				uint8_t r[6] = {(LMP_VERSION_REQ << 1) | 1, BR_LMP_VERSION,
						BR_MANUFACTURER & 0xff, BR_MANUFACTURER >> 8, 0x01, 0x00};

				lm.pending_rv = true;
				lmp_tx(r, 6);
			}
		} else {
			evt_cs(opcode, ERR_UNKNOWN_CONN);
		}
		break;
	/* LE commands: pretend an LE controller without any LE capability */
	case BT_HCI_OP_LE_READ_BUFFER_SIZE:
	case BT_HCI_OP_LE_READ_LOCAL_FEATURES:
		evt_cc(opcode, rp, opcode == BT_HCI_OP_LE_READ_BUFFER_SIZE ? 4 : 9);
		break;
	case BT_HCI_OP_LE_SET_EVENT_MASK:
	case BT_HCI_OP_LE_WRITE_DEFAULT_DATA_LEN:
		evt_cc_status(opcode, 0);
		break;
	default:
		if (sec_on_hci(opcode, p, plen)) {
			break;
		}
		printk("HCI cmd %04x unsupported\n", opcode);
		evt_cc_status(opcode, ERR_UNKNOWN_CMD);
		break;
	}
}

static void handle_acl_out(struct net_buf *buf)
{
	struct bt_hci_acl_hdr *hdr = (void *)buf->data;
	uint16_t h = sys_le16_to_cpu(hdr->handle);
	uint16_t len = sys_le16_to_cpu(hdr->len);
	uint8_t pb = (h >> 12) & 3;
	const uint8_t *d = buf->data + sizeof(*hdr);

	if (!lm.up || len > BR_ACL_TX_MAX) {
		return;
	}
	if (!br_ll_tx(pb == 1 ? BR_LLID_CONT : BR_LLID_START, d, len, true)) {
		printk("ACL tx queue full\n");
	}
}

static void handle_ll_event(const struct br_ll_ev *ev)
{
	switch (ev->type) {
	case BR_EV_CONNECTED:
		memset(&lm, 0, sizeof(lm));
#if defined(CONFIG_BR_SW_3SLOT_RX_CAPABLE)
		br_lmp_slot_reset(&lm.slot, IS_ENABLED(CONFIG_BR_SW_3SLOT_RX_EXP));
#endif
		sec_reset();
		br_ll_enc_stop();
		lm.up = true;
		lm.pending_ext_page = 0xff;
		memcpy(lm.peer, ev->peer, 6);
		lm.handle = BR_ACL_HANDLE;
		printk("LM: baseband up\n");
		break;
	case BR_EV_DISCONNECTED:
		printk("LM: baseband down (%u)\n", ev->reason);
		lm_link_down(ev->reason);
		break;
	case BR_EV_RX:
		if (ev->llid == BR_LLID_LMP) {
			lmp_rx(ev->data, ev->len);
		} else if (lm.complete) {
			struct net_buf *b = bt_buf_get_rx(BT_BUF_ACL_IN, K_FOREVER);


			struct bt_hci_acl_hdr hdr = {
				.handle = sys_cpu_to_le16(lm.handle |
							  ((ev->llid == BR_LLID_START ? 2 : 1) << 12)),
				.len = sys_cpu_to_le16(ev->len)};

			net_buf_add_mem(b, &hdr, sizeof(hdr));
			net_buf_add_mem(b, ev->data, ev->len);
			if (hc.recv(hc.dev, b)) {
				net_buf_unref(b);
			}
		}
		break;
	case BR_EV_TX_DONE: {
		uint8_t p[5] = {1, 0, 0, 1, 0};

		sys_put_le16(lm.handle, p + 1);
		sys_put_le16(1, p + 3);
		if (lm.complete) {
			evt_simple(BT_HCI_EVT_NUM_COMPLETED_PACKETS, p, 5);
		}
#if defined(CONFIG_BR_SW_3SLOT_RX_CAPABLE)
		if (lm.slot.rx_adv_pending) {
			lm_maybe_allow_3slot_rx();
		}
#endif
		break;
	}
	}
}

/* ---------------------------------------------------------------------- */
static K_THREAD_STACK_DEFINE(ctrl_stack, 4096);
static struct k_thread ctrl_thread;

static void ctrl_main(void *a, void *b, void *c)
{
	struct k_poll_event ev[2];

	k_poll_event_init(&ev[0], K_POLL_TYPE_FIFO_DATA_AVAILABLE, K_POLL_MODE_NOTIFY_ONLY,
			  &host_fifo);
	k_poll_event_init(&ev[1], K_POLL_TYPE_MSGQ_DATA_AVAILABLE, K_POLL_MODE_NOTIFY_ONLY,
			  br_ll_evq());
	for (;;) {
		ev[0].state = K_POLL_STATE_NOT_READY;
		ev[1].state = K_POLL_STATE_NOT_READY;
		k_poll(ev, 2, K_MSEC(100));

		struct net_buf *buf;

		while ((buf = k_fifo_get(&host_fifo, K_NO_WAIT)) != NULL) {
			switch (net_buf_pull_u8(buf)) {
			case BT_HCI_H4_CMD:
				handle_cmd(buf);
				break;
			case BT_HCI_H4_ACL:
				handle_acl_out(buf);
				break;
			default:
				break;
			}
			net_buf_unref(buf);
		}
		struct br_ll_ev lev;

		while (br_ll_get_event(&lev, 0) == 0) {
			handle_ll_event(&lev);
		}
#if defined(CONFIG_BR_SW_3SLOT_RX_CAPABLE)
		if (lm.up && lm.slot.rx_adv_pending) {
			lm_maybe_allow_3slot_rx();
		}
#endif
		if (lm.detach_at && k_uptime_get() > lm.detach_at) {
			lm.detach_at = 0;
			lm_link_down(lm.detach_reason);
			br_ll_drop_link(0);
		}
		br_ll_log_flush();
	}
}

static int br_hci_open(const struct device *dev, bt_hci_recv_t recv)
{
	struct br_ll_cfg cfg = {.lap = DEV_LAP, .uap = DEV_UAP, .nap = DEV_NAP, .cod = 0x240414};

	hc.dev = dev;
	hc.recv = recv;
	hc.bd_addr[0] = DEV_LAP & 0xff;
	hc.bd_addr[1] = (DEV_LAP >> 8) & 0xff;
	hc.bd_addr[2] = (DEV_LAP >> 16) & 0xff;
	hc.bd_addr[3] = DEV_UAP;
	hc.bd_addr[4] = DEV_NAP & 0xff;
	hc.bd_addr[5] = DEV_NAP >> 8;
	printk("BD_ADDR %02X:%02X:%02X:%02X:%02X:%02X\n", hc.bd_addr[5], hc.bd_addr[4],
	       hc.bd_addr[3], hc.bd_addr[2], hc.bd_addr[1], hc.bd_addr[0]);
	hc.cod[0] = 0x14;
	hc.cod[1] = 0x04;
	hc.cod[2] = 0x24;
	if (!hc.started) {
#if defined(CONFIG_BR_SW_3SLOT_RX_CAPABLE)
		printk("br_ctrl: 54L feat0=0x%02x exp_3slot=%u\n", (unsigned int)local_feat_air[0],
		       (unsigned int)IS_ENABLED(CONFIG_BR_SW_3SLOT_RX_EXP));
#endif
		if (IS_ENABLED(CONFIG_BR_SW_DIAG)) {
			printk("LMRATE: selective ctrl-thread tracing enabled\n");
		}
		br_ll_init(&cfg);
		hc.started = true;
		k_thread_create(&ctrl_thread, ctrl_stack, K_THREAD_STACK_SIZEOF(ctrl_stack), ctrl_main,
				NULL, NULL, NULL, K_PRIO_PREEMPT(2), 0, K_NO_WAIT);
		k_thread_name_set(&ctrl_thread, "br_ctrl");
	}
	return 0;
}

static int br_hci_close(const struct device *dev)
{
	return 0;
}

static int br_hci_send(const struct device *dev, struct net_buf *buf)
{
	k_fifo_put(&host_fifo, buf);
	return 0;
}

static DEVICE_API(bt_hci, br_hci_api) = {
	.open = br_hci_open,
	.close = br_hci_close,
	.send = br_hci_send,
};

#define BR_HCI_DEFINE(inst)                                                                        \
	DEVICE_DT_INST_DEFINE(inst, NULL, NULL, NULL, NULL, POST_KERNEL,                           \
			      CONFIG_KERNEL_INIT_PRIORITY_DEVICE, &br_hci_api)

DT_INST_FOREACH_STATUS_OKAY(BR_HCI_DEFINE)
