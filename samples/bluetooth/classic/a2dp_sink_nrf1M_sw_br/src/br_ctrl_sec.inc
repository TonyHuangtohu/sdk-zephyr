/*
 * Link manager security procedures (included by br_ctrl.c):
 *   - Secure Simple Pairing with P-256 (responder role, numeric comparison / just works)
 *   - Secure Authentication (h4/h5)
 *   - AES-CCM encryption start
 * Everything runs in the controller thread.
 */
#include <psa/crypto.h>
#include "br_sec.h"

enum ssp_state {
	SSP_IDLE,
	SSP_WAIT_HOST_IO,   /* IO capability request sent to host */
	SSP_WAIT_ENCAP_HDR, /* waiting for the initiator's public key header */
	SSP_RX_PUBKEY,      /* receiving the initiator's public key */
	SSP_TX_PUBKEY_HDR,  /* sent our key header, wait for accepted */
	SSP_TX_PUBKEY,      /* sending our key payloads */
	SSP_WAIT_NUM_A,     /* sent Cb, waiting for LMP_SIMPLE_PAIRING_NUMBER (Na) */
	SSP_WAIT_NUM_ACC,   /* sent Nb, waiting for accepted */
	SSP_WAIT_USER,      /* waiting for the host's confirmation */
	SSP_WAIT_DHKEY_A,   /* waiting for the initiator's DHKey check */
	SSP_WAIT_DHKEY_ACC, /* sent Eb, waiting for accepted */
	/* initiator role (we asked for the pairing) */
	SSPI_WAIT_KEY_REPLY, /* link key request sent to the host */
	SSPI_WAIT_HOST_IO,   /* IO capability request sent to the host */
	SSPI_WAIT_IO_RES,    /* LMP_IO_CAPABILITY_REQ sent */
	SSPI_TX_HDR,         /* our public key header sent */
	SSPI_TX_PK,          /* our public key payloads */
	SSPI_WAIT_PEER_HDR,  /* wait for the responder's key header */
	SSPI_RX_PK,          /* receiving the responder's key */
	SSPI_WAIT_CONFIRM,   /* wait for the responder's commitment */
	SSPI_WAIT_NUM_ACC,   /* sent Na, waiting for accepted */
	SSPI_WAIT_NUM_B,     /* wait for the responder's nonce */
	SSPI_WAIT_USER,      /* host confirmation */
	SSPI_WAIT_DH_ACC,    /* sent Ea, waiting for accepted */
	SSPI_WAIT_DH_B,      /* wait for the responder's Eb */
};

static struct {
	enum ssp_state st;
	uint8_t io_local[3], io_peer[3]; /* IO capability, OOB, authentication requirements */
	uint8_t priv[32], pub_local[64], pub_peer[64];
	uint8_t dhkey[32];
	uint8_t nonce_local[16], nonce_peer[16];
	uint8_t tid;                /* transaction id used by the initiator */
	bool init;                  /* we are the pairing initiator */
	uint8_t commit_peer[16];
	bool auth_requested;        /* HCI Authentication_Requested pending */
	bool au_init;               /* we started the authentication */
	bool enc_requested;
	uint8_t rx_idx, tx_idx;
	bool user_ok;
	bool dh_pending;            /* DHKey check received before the host confirmed */
	uint8_t dh_val[16];
	/* link key and authentication */
	bool have_key;
	uint8_t link_key[16];
	uint8_t key_type;
	bool key_req_pending;       /* waiting for the host's link key reply */
	uint8_t au_rand_c[16];
	uint8_t au_rand_p[16];
	bool au_active;
	uint8_t aco[8];
	bool have_aco;
	uint8_t sres_c[4], sres_p[4];
	bool tx_sres_sent;
	/* encryption */
	uint8_t enc_key_size;
	bool enc_mode_on;
	bool enc_active;
	uint8_t aes_key[16];
} sec;

static void sec_reset(void)
{
	memset(&sec, 0, sizeof(sec));
}

static void sec_rand(uint8_t *buf, size_t len)
{
	if (psa_generate_random(buf, len) != PSA_SUCCESS) {
		sys_rand_get(buf, len);
	}
}

/* central / peripheral addresses: we are always the peripheral */
static const uint8_t *addr_c(void) { return lm.peer; }
static const uint8_t *addr_p(void) { return hc.bd_addr; }

/* ---------------- HCI events ---------------- */
static void ev_bdaddr(uint8_t evt)
{
	evt_simple(evt, lm.peer, 6);
}

static void ev_simple_pairing_complete(uint8_t status)
{
	uint8_t p[7];

	p[0] = status;
	memcpy(p + 1, lm.peer, 6);
	evt_simple(BT_HCI_EVT_SSP_COMPLETE, p, 7);
}

static void ev_link_key_notification(void)
{
	uint8_t p[23];

	memcpy(p, lm.peer, 6);
	memcpy(p + 6, sec.link_key, 16);
	p[22] = sec.key_type;
	evt_simple(BT_HCI_EVT_LINK_KEY_NOTIFY, p, 23);
}

static void ev_encrypt_change(uint8_t status, uint8_t enc)
{
	uint8_t p[4];

	p[0] = status;
	sys_put_le16(lm.handle, p + 1);
	p[3] = enc;
	evt_simple(BT_HCI_EVT_ENCRYPT_CHANGE, p, 4);
}

/* ---------------- LMP helpers ---------------- */
static void lmp_ext1(uint8_t tid, uint8_t ext, const uint8_t *par, uint8_t plen)
{
	uint8_t pdu[20];

	pdu[0] = (LMP_ESC4 << 1) | tid;
	pdu[1] = ext;
	memcpy(pdu + 2, par, plen);
	lmp_tx(pdu, 2 + plen);
}

static void lmp_op16(uint8_t op, uint8_t tid, const uint8_t v[16])
{
	uint8_t pdu[17];

	pdu[0] = (op << 1) | tid;
	memcpy(pdu + 1, v, 16);
	lmp_tx(pdu, 17);
}

static void ssp_fail(uint8_t status)
{
	ev_simple_pairing_complete(status);
	sec.st = SSP_IDLE;
	sec.user_ok = false;
	sec.dh_pending = false;
}

/* ---------------- Secure Simple Pairing (responder) ---------------- */
static void ssp_send_pubkey_hdr(void)
{
	uint8_t pdu[4] = {(LMP_ENCAP_HDR << 1) | 1, 1, 2, 64};

	lmp_tx(pdu, 4);
	sec.st = SSP_TX_PUBKEY_HDR;
	sec.tx_idx = 0;
}

static void ssp_send_pubkey_payload(void)
{
	uint8_t pdu[17];

	pdu[0] = (LMP_ENCAP_PAYLOAD << 1) | 1;
	memcpy(pdu + 1, sec.pub_local + 16 * sec.tx_idx, 16);
	lmp_tx(pdu, 17);
	sec.st = SSP_TX_PUBKEY;
}

static void ssp_send_confirm(void)
{
	uint8_t c[16];

	sec_rand(sec.nonce_local, 16);
	/* Cb = f1(PKbx, PKax, Nb, 0) */
	br_f1(sec.pub_local, sec.pub_peer, sec.nonce_local, 0, c);
	lmp_op16(LMP_SP_CONFIRM, 1, c);
	sec.st = SSP_WAIT_NUM_A;
}

static void ssp_do_dhkey_check_a(void)
{
	/* verify Ea = f3(DHKey, Na, Nb, 0, IOcapA, A, B) */
	uint8_t zero[16] = {0}, e[16];

	br_f3(sec.dhkey, sec.nonce_peer, sec.nonce_local, zero, sec.io_peer, addr_c(), addr_p(), e);
	if (memcmp(e, sec.dh_val, 16) != 0) {
		printk("SSP: DHKey check A mismatch\n");
		lmp_not_accepted(sec.tid, LMP_DHKEY_CHECK, ERR_AUTH_FAIL);
		ssp_fail(ERR_AUTH_FAIL);
		return;
	}
	lmp_accepted(sec.tid, LMP_DHKEY_CHECK);
	/* Eb = f3(DHKey, Nb, Na, 0, IOcapB, B, A) */
	br_f3(sec.dhkey, sec.nonce_local, sec.nonce_peer, zero, sec.io_local, addr_p(), addr_c(), e);
	lmp_op16(LMP_DHKEY_CHECK, 1, e);
	sec.st = SSP_WAIT_DHKEY_ACC;
}

static void ssp_finish(void)
{
	/* link key = f2(DHKey, Nc, Np, "btlk", A_c, A_p); the central is the initiator */
	br_f2(sec.dhkey, sec.nonce_peer, sec.nonce_local, addr_c(), addr_p(), sec.link_key);
	sec.have_key = true;
	/* just works (no MITM) -> unauthenticated combination key P-256 */
	bool mitm = (sec.io_local[0] != 3 && sec.io_peer[0] != 3);

	sec.key_type = mitm ? 0x09 : 0x08;
	sec.st = SSP_IDLE;
	ev_simple_pairing_complete(0);
	ev_link_key_notification();
	printk("SSP: pairing complete, key type %u\n", sec.key_type);
}

static bool ssp_on_lmp(uint8_t op, uint8_t tid, const uint8_t *p, uint8_t len)
{
	switch (op) {
	case LMP_ESC4:
		if (len < 2) {
			return false;
		}
		if (p[1] == LMP_EXT_IO_CAP_REQ && len >= 5) {
			if (!hc.ssp_mode) {
				lmp_ext_not_accepted(tid, LMP_EXT_IO_CAP_REQ, 0x37);
				return true;
			}
			sec.tid = tid;
			memcpy(sec.io_peer, p + 2, 3);
			/* tell the host what the peer announced and ask for our capabilities */
			uint8_t r[9];

			memcpy(r, lm.peer, 6);
			r[6] = sec.io_peer[0];
			r[7] = sec.io_peer[1];
			r[8] = sec.io_peer[2];
			evt_simple(BT_HCI_EVT_IO_CAPA_RESP, r, 9);
			ev_bdaddr(BT_HCI_EVT_IO_CAPA_REQ);
			sec.st = SSP_WAIT_HOST_IO;
			return true;
		}
		if (p[1] == LMP_EXT_NUM_CMP_FAILED || p[1] == LMP_EXT_PASSKEY_FAILED ||
		    p[1] == LMP_EXT_OOB_FAILED) {
			ssp_fail(ERR_AUTH_FAIL);
			return true;
		}
		return false;
	case LMP_ENCAP_HDR:
		if (sec.st != SSP_WAIT_ENCAP_HDR || len < 4) {
			return false;
		}
		if (p[1] != 1 || p[2] != 2 || p[3] != 64) {
			lmp_not_accepted(tid, LMP_ENCAP_HDR, 0x20);
			return true;
		}
		lmp_accepted(tid, LMP_ENCAP_HDR);
		sec.rx_idx = 0;
		sec.st = SSP_RX_PUBKEY;
		return true;
	case LMP_ENCAP_PAYLOAD:
		if (sec.st != SSP_RX_PUBKEY || len < 17) {
			return false;
		}
		memcpy(sec.pub_peer + 16 * sec.rx_idx, p + 1, 16);
		sec.rx_idx++;
		if (sec.rx_idx < 4) {
			lmp_accepted(tid, LMP_ENCAP_PAYLOAD);
			return true;
		}
		/* complete: validate, generate our own key pair and the shared secret */
		if (!br_p256_pub_valid(sec.pub_peer)) {
			lmp_not_accepted(tid, LMP_ENCAP_PAYLOAD, ERR_AUTH_FAIL);
			ssp_fail(ERR_AUTH_FAIL);
			return true;
		}
		lmp_accepted(tid, LMP_ENCAP_PAYLOAD);
		if (br_p256_gen_keypair(sec.priv, sec.pub_local) != 0 ||
		    br_p256_dhkey(sec.priv, sec.pub_peer, sec.dhkey) != 0) {
			printk("SSP: ECDH failure\n");
			ssp_fail(ERR_UNSPECIFIED);
			return true;
		}
		ssp_send_pubkey_hdr();
		return true;
	case LMP_ACCEPTED:
		if (len < 2) {
			return false;
		}
		if (sec.st == SSP_TX_PUBKEY_HDR && p[1] == LMP_ENCAP_HDR) {
			sec.tx_idx = 0;
			ssp_send_pubkey_payload();
			return true;
		}
		if (sec.st == SSP_TX_PUBKEY && p[1] == LMP_ENCAP_PAYLOAD) {
			sec.tx_idx++;
			if (sec.tx_idx < 4) {
				ssp_send_pubkey_payload();
			} else {
				ssp_send_confirm();
			}
			return true;
		}
		if (sec.st == SSP_WAIT_NUM_ACC && p[1] == LMP_SP_NUMBER) {
			/* the initiator verified our commitment: show the numeric value */
			uint8_t r[10];
			uint32_t v = br_g(sec.pub_peer, sec.pub_local, sec.nonce_peer, sec.nonce_local) % 1000000;

			memcpy(r, lm.peer, 6);
			sys_put_le32(v, r + 6);
			evt_simple(BT_HCI_EVT_USER_CONFIRM_REQ, r, 10);
			sec.st = SSP_WAIT_USER;
			return true;
		}
		if (sec.st == SSP_WAIT_DHKEY_ACC && p[1] == LMP_DHKEY_CHECK) {
			ssp_finish();
			return true;
		}
		return false;
	case LMP_NOT_ACCEPTED:
		if (sec.st != SSP_IDLE && len >= 3 &&
		    (p[1] == LMP_ENCAP_HDR || p[1] == LMP_ENCAP_PAYLOAD || p[1] == LMP_SP_NUMBER ||
		     p[1] == LMP_DHKEY_CHECK || p[1] == LMP_SP_CONFIRM)) {
			ssp_fail(p[2]);
			return true;
		}
		return false;
	case LMP_SP_NUMBER:
		if (sec.st != SSP_WAIT_NUM_A || len < 17) {
			return false;
		}
		memcpy(sec.nonce_peer, p + 1, 16);
		lmp_accepted(tid, LMP_SP_NUMBER);
		lmp_op16(LMP_SP_NUMBER, 1, sec.nonce_local);
		sec.st = SSP_WAIT_NUM_ACC;
		return true;
	case LMP_DHKEY_CHECK:
		if ((sec.st != SSP_WAIT_USER && sec.st != SSP_WAIT_DHKEY_A) || len < 17) {
			return false;
		}
		memcpy(sec.dh_val, p + 1, 16);
		sec.tid = tid;
		if (sec.st == SSP_WAIT_USER && !sec.user_ok) {
			sec.dh_pending = true;
			return true;
		}
		ssp_do_dhkey_check_a();
		return true;
	}
	return false;
}

static void ssp_on_host_io_reply(const uint8_t *p)
{
	/* p: bdaddr(6), io_cap, oob, auth_req */
	sec.io_local[0] = p[6];
	sec.io_local[1] = p[7];
	sec.io_local[2] = p[8];
	if (sec.st == SSPI_WAIT_HOST_IO) {
		/* initiator: now ask the peer for its capabilities */
		lmp_ext1(1, LMP_EXT_IO_CAP_REQ, sec.io_local, 3);
		sec.st = SSPI_WAIT_IO_RES;
		return;
	}
	uint8_t r[3] = {sec.io_local[0], sec.io_local[1], sec.io_local[2]};

	lmp_ext1(sec.tid, LMP_EXT_IO_CAP_RES, r, 3);
	sec.st = SSP_WAIT_ENCAP_HDR;
}

static void sspi_on_user_confirm(bool ok);

static void ssp_on_user_confirm(bool ok)
{
	if (sec.st == SSPI_WAIT_USER) {
		sspi_on_user_confirm(ok);
		return;
	}
	if (sec.st != SSP_WAIT_USER) {
		return;
	}
	if (!ok) {
		lmp_ext1(1, LMP_EXT_NUM_CMP_FAILED, NULL, 0);
		ssp_fail(0x05);
		return;
	}
	sec.user_ok = true;
	sec.st = SSP_WAIT_DHKEY_A;
	if (sec.dh_pending) {
		sec.dh_pending = false;
		ssp_do_dhkey_check_a();
	}
}

/* ---------------- Secure authentication ---------------- */
static void auth_have_key_respond(void)
{
	/* both nonces known: compute SRES/ACO and answer */
	uint8_t kd[16], h[16];

	br_h4(sec.link_key, addr_c(), addr_p(), kd);
	br_h5(kd, sec.au_rand_c, sec.au_rand_p, h);
	br_h5_split(h, sec.sres_c, sec.sres_p, sec.aco);
	sec.have_aco = true;
	/* the peripheral sends SRES_P first */
	uint8_t pdu[5] = {(LMP_SRES << 1) | sec.tid, sec.sres_p[0], sec.sres_p[1], sec.sres_p[2], sec.sres_p[3]};

	lmp_tx(pdu, 5);
	sec.tx_sres_sent = true;
	printk("AUTH: sent SRES_P\n");
}

static void auth_on_au_rand(uint8_t tid, const uint8_t *rand)
{
	memcpy(sec.au_rand_c, rand, 16);
	sec.tid = tid;
	if (!sec.have_key) {
		/* ask the host for the link key */
		sec.key_req_pending = true;
		ev_bdaddr(BT_HCI_EVT_LINK_KEY_REQ);
		return;
	}
	sec_rand(sec.au_rand_p, 16);
	lmp_op16(LMP_AU_RAND, tid, sec.au_rand_p);
	auth_have_key_respond();
}

static void auth_start_initiator(void);
static void sspi_start_pairing(void);

static void sec_on_link_key_reply(const uint8_t *key)
{
	if (sec.st == SSPI_WAIT_KEY_REPLY) {
		sec.st = SSP_IDLE;
		memcpy(sec.link_key, key, 16);
		sec.have_key = true;
		sec.key_type = 0x08;
		auth_start_initiator();
		return;
	}
	if (!sec.key_req_pending) {
		return;
	}
	sec.key_req_pending = false;
	memcpy(sec.link_key, key, 16);
	sec.have_key = true;
	sec.key_type = 0x08;
	sec_rand(sec.au_rand_p, 16);
	lmp_op16(LMP_AU_RAND, sec.tid, sec.au_rand_p);
	auth_have_key_respond();
}

static void sec_on_link_key_neg(void)
{
	if (sec.st == SSPI_WAIT_KEY_REPLY) {
		sspi_start_pairing();
		return;
	}
	if (!sec.key_req_pending) {
		return;
	}
	sec.key_req_pending = false;
	lmp_not_accepted(sec.tid, LMP_AU_RAND, ERR_KEY_MISSING);
}

static bool auth_on_lmp(uint8_t op, uint8_t tid, const uint8_t *p, uint8_t len)
{
	switch (op) {
	case LMP_AU_RAND:
		if (len < 17) {
			return false;
		}
		auth_on_au_rand(tid, p + 1);
		return true;
	case LMP_SRES:
		if (len < 5 || !sec.tx_sres_sent) {
			return false;
		}
		if (memcmp(p + 1, sec.sres_c, 4) != 0) {
			printk("AUTH: SRES_C mismatch\n");
			lmp_detach_local(ERR_AUTH_FAIL);
		} else {
			printk("AUTH: success\n");
		}
		sec.tx_sres_sent = false;
		return true;
	}
	return false;
}

/* ---------------- Encryption ---------------- */
static bool enc_on_lmp(uint8_t op, uint8_t tid, const uint8_t *p, uint8_t len)
{
	switch (op) {
	case LMP_ENC_MODE_REQ:
		if (len < 2) {
			return false;
		}
		if (p[1] == 0) {
			/* with Secure Connections on both sides encryption cannot be switched off */
			if (!sec.enc_active && !hc.sc_host) {
				lmp_accepted(tid, op);
			} else {
				lmp_not_accepted(tid, op, 0x25);
			}
			return true;
		}
		lmp_accepted(tid, op);
		sec.enc_mode_on = true;
		return true;
	case LMP_ENC_KEY_SIZE_REQ:
		if (len < 2) {
			return false;
		}
		if (p[1] >= 7 && p[1] <= 16) {
			sec.enc_key_size = p[1];
			lmp_accepted(tid, op);
		} else {
			lmp_not_accepted(tid, op, 0x20);
		}
		return true;
	case LMP_START_ENC_REQ: {
		uint8_t h3o[16];

		if (!sec.have_key || !sec.have_aco) {
			lmp_not_accepted(tid, op, ERR_KEY_MISSING);
			return true;
		}
		br_h3(sec.link_key, addr_c(), addr_p(), sec.aco, h3o);
		br_reverse(sec.aes_key, h3o, 16);
		uint8_t ks = sec.enc_key_size ? sec.enc_key_size : 16;

		for (int i = 0; i < 16 - ks; i++) {
			sec.aes_key[15 - i] = 0;
		}
		br_ll_enc_start(sec.aes_key, sec.aco, true, true);
		sec.enc_active = true;
		lmp_accepted(tid, op);
		ev_encrypt_change(0, 2);
		printk("ENC: AES-CCM encryption started (key size %u)\n", ks);
		return true;
	}
	case LMP_STOP_ENC_REQ:
		br_ll_enc_stop();
		sec.enc_active = false;
		lmp_accepted(tid, op);
		ev_encrypt_change(0, 0);
		return true;
	}
	return false;
}

/* ---------------- initiator role (our host asked for authentication) ---------------- */
static void sspi_send_pubkey_hdr(void)
{
	uint8_t pdu[4] = {(LMP_ENCAP_HDR << 1) | 1, 1, 2, 64};

	lmp_tx(pdu, 4);
	sec.st = SSPI_TX_HDR;
	sec.tx_idx = 0;
}

static void sspi_send_pubkey_payload(void)
{
	uint8_t pdu[17];

	pdu[0] = (LMP_ENCAP_PAYLOAD << 1) | 1;
	memcpy(pdu + 1, sec.pub_local + 16 * sec.tx_idx, 16);
	lmp_tx(pdu, 17);
	sec.st = SSPI_TX_PK;
}

static void ev_auth_complete(uint8_t status)
{
	uint8_t p[3];

	p[0] = status;
	sys_put_le16(lm.handle, p + 1);
	evt_simple(BT_HCI_EVT_AUTH_COMPLETE, p, 3);
}

/* start the secure authentication (we send the first AU_RAND) */
static void auth_start_initiator(void)
{
	sec_rand(sec.au_rand_p, 16);
	sec.au_init = true;
	sec.tx_sres_sent = false;
	lmp_op16(LMP_AU_RAND, 1, sec.au_rand_p);
}

static void sspi_finish(void)
{
	/* the responder is the central: Nc = Nb (peer), Np = Na (local) */
	br_f2(sec.dhkey, sec.nonce_peer, sec.nonce_local, addr_c(), addr_p(), sec.link_key);
	sec.have_key = true;
	bool mitm = (sec.io_local[0] != 3 && sec.io_peer[0] != 3);

	sec.key_type = mitm ? 0x09 : 0x08;
	sec.st = SSP_IDLE;
	ev_simple_pairing_complete(0);
	ev_link_key_notification();
	printk("SSP(i): pairing complete, key type %u\n", sec.key_type);
	auth_start_initiator();
}

static void sspi_fail(uint8_t status)
{
	ssp_fail(status);
	if (sec.auth_requested) {
		sec.auth_requested = false;
		ev_auth_complete(status);
	}
}

static bool sspi_on_lmp(uint8_t op, uint8_t tid, const uint8_t *p, uint8_t len)
{
	uint8_t c[16], e[16];
	uint8_t zero[16] = {0};

	switch (op) {
	case LMP_ESC4:
		if (len >= 5 && p[1] == LMP_EXT_IO_CAP_RES && sec.st == SSPI_WAIT_IO_RES) {
			uint8_t r[9];

			memcpy(sec.io_peer, p + 2, 3);
			memcpy(r, lm.peer, 6);
			memcpy(r + 6, sec.io_peer, 3);
			evt_simple(BT_HCI_EVT_IO_CAPA_RESP, r, 9);
			if (br_p256_gen_keypair(sec.priv, sec.pub_local) != 0) {
				sspi_fail(ERR_UNSPECIFIED);
				return true;
			}
			sspi_send_pubkey_hdr();
			return true;
		}
		if (len >= 3 && p[1] == LMP_EXT_NOT_ACCEPTED && sec.st != SSP_IDLE) {
			sspi_fail(len >= 5 ? p[4] : ERR_AUTH_FAIL);
			return true;
		}
		if (len >= 2 && (p[1] == LMP_EXT_NUM_CMP_FAILED || p[1] == LMP_EXT_PASSKEY_FAILED)) {
			sspi_fail(ERR_AUTH_FAIL);
			return true;
		}
		return false;
	case LMP_ACCEPTED:
		if (len < 2) {
			return false;
		}
		if (sec.st == SSPI_TX_HDR && p[1] == LMP_ENCAP_HDR) {
			sec.tx_idx = 0;
			sspi_send_pubkey_payload();
			return true;
		}
		if (sec.st == SSPI_TX_PK && p[1] == LMP_ENCAP_PAYLOAD) {
			sec.tx_idx++;
			if (sec.tx_idx < 4) {
				sspi_send_pubkey_payload();
			} else {
				sec.st = SSPI_WAIT_PEER_HDR;
			}
			return true;
		}
		if (sec.st == SSPI_WAIT_NUM_ACC && p[1] == LMP_SP_NUMBER) {
			sec.st = SSPI_WAIT_NUM_B;
			return true;
		}
		if (sec.st == SSPI_WAIT_DH_ACC && p[1] == LMP_DHKEY_CHECK) {
			sec.st = SSPI_WAIT_DH_B;
			return true;
		}
		return false;
	case LMP_NOT_ACCEPTED:
		if (sec.st >= SSPI_WAIT_KEY_REPLY && len >= 3) {
			sspi_fail(p[2]);
			return true;
		}
		return false;
	case LMP_ENCAP_HDR:
		if (sec.st != SSPI_WAIT_PEER_HDR || len < 4) {
			return false;
		}
		if (p[1] != 1 || p[2] != 2 || p[3] != 64) {
			lmp_not_accepted(tid, LMP_ENCAP_HDR, 0x20);
			return true;
		}
		lmp_accepted(tid, LMP_ENCAP_HDR);
		sec.rx_idx = 0;
		sec.st = SSPI_RX_PK;
		return true;
	case LMP_ENCAP_PAYLOAD:
		if (sec.st != SSPI_RX_PK || len < 17) {
			return false;
		}
		memcpy(sec.pub_peer + 16 * sec.rx_idx, p + 1, 16);
		sec.rx_idx++;
		lmp_accepted(tid, LMP_ENCAP_PAYLOAD);
		if (sec.rx_idx == 4) {
			if (!br_p256_pub_valid(sec.pub_peer) ||
			    br_p256_dhkey(sec.priv, sec.pub_peer, sec.dhkey) != 0) {
				sspi_fail(ERR_AUTH_FAIL);
				return true;
			}
			sec.st = SSPI_WAIT_CONFIRM;
		}
		return true;
	case LMP_SP_CONFIRM:
		if (sec.st != SSPI_WAIT_CONFIRM || len < 17) {
			return false;
		}
		memcpy(sec.commit_peer, p + 1, 16);
		sec_rand(sec.nonce_local, 16);
		lmp_op16(LMP_SP_NUMBER, 1, sec.nonce_local);
		sec.st = SSPI_WAIT_NUM_ACC;
		return true;
	case LMP_SP_NUMBER:
		if (sec.st != SSPI_WAIT_NUM_B || len < 17) {
			return false;
		}
		memcpy(sec.nonce_peer, p + 1, 16);
		/* Cb = f1(PKbx, PKax, Nb, 0) */
		br_f1(sec.pub_peer, sec.pub_local, sec.nonce_peer, 0, c);
		if (memcmp(c, sec.commit_peer, 16) != 0) {
			printk("SSP(i): commitment mismatch\n");
			lmp_not_accepted(tid, LMP_SP_NUMBER, ERR_AUTH_FAIL);
			sspi_fail(ERR_AUTH_FAIL);
			return true;
		}
		lmp_accepted(tid, LMP_SP_NUMBER);
		{
			uint8_t r[10];
			uint32_t v = br_g(sec.pub_local, sec.pub_peer, sec.nonce_local, sec.nonce_peer) % 1000000;

			memcpy(r, lm.peer, 6);
			sys_put_le32(v, r + 6);
			evt_simple(BT_HCI_EVT_USER_CONFIRM_REQ, r, 10);
		}
		sec.st = SSPI_WAIT_USER;
		return true;
	case LMP_DHKEY_CHECK:
		if (sec.st != SSPI_WAIT_DH_B || len < 17) {
			return false;
		}
		/* Eb = f3(DHKey, Nb, Na, 0, IOcapB, B, A) */
		br_f3(sec.dhkey, sec.nonce_peer, sec.nonce_local, zero, sec.io_peer, addr_c(), addr_p(), e);
		if (memcmp(e, p + 1, 16) != 0) {
			printk("SSP(i): DHKey check B mismatch\n");
			lmp_not_accepted(tid, LMP_DHKEY_CHECK, ERR_AUTH_FAIL);
			sspi_fail(ERR_AUTH_FAIL);
			return true;
		}
		lmp_accepted(tid, LMP_DHKEY_CHECK);
		sspi_finish();
		return true;
	}
	return false;
}

static void sspi_on_user_confirm(bool ok)
{
	uint8_t zero[16] = {0}, e[16];

	if (sec.st != SSPI_WAIT_USER) {
		return;
	}
	if (!ok) {
		lmp_ext1(1, LMP_EXT_NUM_CMP_FAILED, NULL, 0);
		sspi_fail(ERR_AUTH_FAIL);
		return;
	}
	/* Ea = f3(DHKey, Na, Nb, 0, IOcapA, A, B), A = initiator = us */
	br_f3(sec.dhkey, sec.nonce_local, sec.nonce_peer, zero, sec.io_local, addr_p(), addr_c(), e);
	lmp_op16(LMP_DHKEY_CHECK, 1, e);
	sec.st = SSPI_WAIT_DH_ACC;
}

/* the host has no link key: pair as the initiator */
static void sspi_start_pairing(void)
{
	sec.init = true;
	sec.st = SSPI_WAIT_HOST_IO;
	ev_bdaddr(BT_HCI_EVT_IO_CAPA_REQ);
}

/* initiator side of the secure authentication */
static bool auth_i_on_lmp(uint8_t op, uint8_t tid, const uint8_t *p, uint8_t len)
{
	if (!sec.au_init) {
		return false;
	}
	switch (op) {
	case LMP_AU_RAND: {
		uint8_t kd[16], h[16];

		if (len < 17) {
			return false;
		}
		memcpy(sec.au_rand_c, p + 1, 16);
		br_h4(sec.link_key, addr_c(), addr_p(), kd);
		br_h5(kd, sec.au_rand_c, sec.au_rand_p, h);
		br_h5_split(h, sec.sres_c, sec.sres_p, sec.aco);
		sec.have_aco = true;
		uint8_t pdu[5] = {(LMP_SRES << 1) | 1, sec.sres_p[0], sec.sres_p[1], sec.sres_p[2],
				  sec.sres_p[3]};

		lmp_tx(pdu, 5);
		sec.tx_sres_sent = true;
		return true;
	}
	case LMP_SRES:
		if (len < 5 || !sec.tx_sres_sent) {
			return false;
		}
		sec.au_init = false;
		sec.tx_sres_sent = false;
		if (memcmp(p + 1, sec.sres_c, 4) != 0) {
			printk("AUTH(i): SRES_C mismatch\n");
			ev_auth_complete(ERR_AUTH_FAIL);
			sec.auth_requested = false;
			lmp_detach_local(ERR_AUTH_FAIL);
		} else {
			printk("AUTH(i): success\n");
			if (sec.auth_requested) {
				sec.auth_requested = false;
				ev_auth_complete(0);
			}
		}
		return true;
	case LMP_NOT_ACCEPTED:
		if (len >= 3 && p[1] == LMP_AU_RAND) {
			sec.au_init = false;
			if (sec.auth_requested) {
				sec.auth_requested = false;
				ev_auth_complete(p[2]);
			}
			return true;
		}
		return false;
	}
	return false;
}

/* returns true when the PDU was consumed */
static bool sec_on_lmp(uint8_t op, uint8_t tid, const uint8_t *p, uint8_t len)
{
	if (sec.init || sec.st >= SSPI_WAIT_KEY_REPLY) {
		if (sspi_on_lmp(op, tid, p, len)) {
			return true;
		}
	}
	if (auth_i_on_lmp(op, tid, p, len)) {
		return true;
	}
	return ssp_on_lmp(op, tid, p, len) || auth_on_lmp(op, tid, p, len) || enc_on_lmp(op, tid, p, len);
}

/* HCI commands of the security family; returns true when handled */
static bool sec_on_hci(uint16_t opcode, const uint8_t *p, uint8_t plen)
{
	uint8_t rp[8] = {0};

	switch (opcode) {
	case BT_HCI_OP_IO_CAPABILITY_REPLY:
		memcpy(rp + 1, p, 6);
		evt_cc(opcode, rp, 7);
		ssp_on_host_io_reply(p);
		return true;
	case BT_HCI_OP_IO_CAPABILITY_NEG_REPLY:
		memcpy(rp + 1, p, 6);
		evt_cc(opcode, rp, 7);
		lmp_ext_not_accepted(sec.tid, LMP_EXT_IO_CAP_REQ, p[6]);
		sec.st = SSP_IDLE;
		return true;
	case BT_HCI_OP_USER_CONFIRM_REPLY:
		memcpy(rp + 1, p, 6);
		evt_cc(opcode, rp, 7);
		ssp_on_user_confirm(true);
		return true;
	case BT_HCI_OP_USER_CONFIRM_NEG_REPLY:
		memcpy(rp + 1, p, 6);
		evt_cc(opcode, rp, 7);
		ssp_on_user_confirm(false);
		return true;
	case BT_HCI_OP_LINK_KEY_REPLY:
		memcpy(rp + 1, p, 6);
		evt_cc(opcode, rp, 7);
		sec_on_link_key_reply(p + 6);
		return true;
	case BT_HCI_OP_LINK_KEY_NEG_REPLY:
		memcpy(rp + 1, p, 6);
		evt_cc(opcode, rp, 7);
		sec_on_link_key_neg();
		return true;
	case BT_HCI_OP_AUTH_REQUESTED:
		if (lm.up && lm.complete) {
			evt_cs(opcode, 0);
			sec.auth_requested = true;
			if (sec.have_key) {
				auth_start_initiator();
			} else {
				sec.st = SSPI_WAIT_KEY_REPLY;
				ev_bdaddr(BT_HCI_EVT_LINK_KEY_REQ);
			}
		} else {
			evt_cs(opcode, ERR_UNKNOWN_CONN);
		}
		return true;
	case BT_HCI_OP_SET_CONN_ENCRYPT:
		if (lm.up && lm.complete) {
			evt_cs(opcode, 0);
			if (p[2] && sec.have_key && sec.have_aco) {
				uint8_t m[2] = {(LMP_ENC_MODE_REQ << 1) | 1, 1};

				sec.enc_requested = true;
				lmp_tx(m, 2);
			} else {
				ev_encrypt_change(ERR_KEY_MISSING, 0);
			}
		} else {
			evt_cs(opcode, ERR_UNKNOWN_CONN);
		}
		return true;
	case BT_HCI_OP_READ_ENCRYPTION_KEY_SIZE:
		rp[0] = 0;
		sys_put_le16(lm.handle, rp + 1);
		rp[3] = sec.enc_active ? (sec.enc_key_size ? sec.enc_key_size : 16) : 0;
		evt_cc(opcode, rp, 4);
		return true;
	}
	return false;
}
