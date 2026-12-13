/*
 * br_sec.h - Bluetooth BR/EDR Secure Simple Pairing (Secure Connections, P-256)
 *            and AES-CCM link encryption primitives.
 *
 * Implemented from Bluetooth Core 5.4, Vol 2 Part H (sections 7.6, 7.7, 9);
 * verified against Vol 2 Part G sample data (see br_sec_selftest()).
 *
 * ---------------------------------------------------------------------------
 * BYTE ORDER CONVENTION (read this first)
 * ---------------------------------------------------------------------------
 * The spec writes sample data as big-endian hex ("most significant octet on
 * the left") and defines f1/g/f2/f3/h3/h4/h5 on big-endian bit strings:
 * a multi-octet integer is fed to SHA-256/HMAC most-significant octet first,
 * and the first octet out of HMAC is the MOST significant octet of the
 * result integer.
 *
 * LMP / HCI carry multi-octet parameters LITTLE-endian (least significant
 * octet first; P-256 public key = X[31..0] || Y[31..0], i.e. X little endian
 * followed by Y little endian).
 *
 * Therefore, unless explicitly stated otherwise, EVERY byte array in this API
 * is in LMP/HCI order = little-endian integer (array[0] = least significant
 * octet), both for inputs and for outputs.  The library reverses the arrays
 * internally.  Example: spec sample f1 U = 20b003d2...0e359de6 (big-endian)
 * is passed as u[0]=0xe6, u[1]=0x9d, ..., u[31]=0x20.
 *
 * Exceptions (all documented at the function):
 *   - br_sha256 / br_hmac_sha256 / br_aes128_*: plain byte-oriented, no
 *     reversal (standard FIPS 180-4 / 198 / 197 byte streams).
 *   - br_h5(): raw HMAC output in stream (big-endian) order, see there; use
 *     br_h5_split() to get SRES_C, SRES_P, ACO in LMP order.
 *   - br_ccm_*: params->key is the AES key in the byte order the AES block
 *     cipher consumes (= spec CCM sample "K" written left to right), see the
 *     note at struct br_ccm_params about deriving it from h3().
 *
 * Verified mappings (all pass against the spec sample data):
 *   f1/f2/f3/h3/h4 output: spec big-endian value  ->  out[] = reversed.
 *   BD_ADDR a1/a2: spec "56123737bfce" -> a[] = {ce,bf,37,37,12,56}, which
 *     is the usual HCI/LMP BD_ADDR byte order (LSO first).
 *   IOcap[3] for f3: spec IOcap = AuthReq(MSO) || OOB(mid) || IOcap(LSO),
 *     so the LMP order array is iocap[0] = IO capability,
 *     iocap[1] = OOB authentication data present, iocap[2] = auth requirements.
 *   Nonces / random numbers (n1,n2,x,y,r) are 128-bit integers, LE arrays as
 *     carried in LMP_SIMPLE_PAIRING_NUMBER / LMP_SIMPLE_PAIRING_CONFIRM.
 *   DHKey (W): LE array (br_p256_dhkey output = X coordinate, little endian).
 * ---------------------------------------------------------------------------
 */
#ifndef BR_SEC_H_
#define BR_SEC_H_

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ------------------------------------------------------------------------ */
/* Hashes (plain byte streams, no endian conversion)                        */
/* ------------------------------------------------------------------------ */
void br_sha256(const uint8_t *msg, uint32_t len, uint8_t out[32]);
void br_hmac_sha256(const uint8_t *key, uint32_t klen, const uint8_t *msg, uint32_t len,
		    uint8_t out[32]);

/* ------------------------------------------------------------------------ */
/* SSP functions (all arrays little endian, see the convention above)       */
/* ------------------------------------------------------------------------ */

/*
 * f1(U,V,X,Z) = HMAC-SHA-256_X(U||V||Z) / 2^128      (spec 7.7.1)
 * u, v : P-256 public key X coordinates, 32-byte LE (as on the air).
 *        Commitment Ca = f1(PKax, PKbx, Na, 0), Cb = f1(PKbx, PKax, Nb, 0).
 * x    : 128-bit nonce, LE (HMAC key).
 * z    : 0x00 for numeric comparison/OOB, 0x80|bit for passkey entry.
 * out  : 128-bit commitment value, LE (as sent in LMP_SIMPLE_PAIRING_CONFIRM).
 */
void br_f1(const uint8_t u[32], const uint8_t v[32], const uint8_t x[16], uint8_t z,
	   uint8_t out[16]);

/*
 * g(U,V,X,Y) = SHA-256(U||V||X||Y) mod 2^32           (spec 7.7.2)
 * Arguments as for f1 (u,v 32-byte LE public key X coords, x,y 128-bit LE
 * nonces).  Returns the 32-bit integer; numeric comparison value = ret % 1000000.
 * Called by the initiator as g(PKax, PKbx, Na, Nb) and by the responder
 * with the same argument order (A = initiator).
 */
uint32_t br_g(const uint8_t u[32], const uint8_t v[32], const uint8_t x[16], const uint8_t y[16]);

/*
 * f2(W,N1,N2,"btlk",A1,A2) -> 128 bit link key        (spec 7.7.3)
 * w      : DHKey, 32-byte LE (as returned by br_p256_dhkey()).
 * n1,n2  : 128-bit nonces, LE.  Link key LK = f2(DHKey, Nc, Np, "btlk",
 *          BD_ADDR_C, BD_ADDR_P): n1 = central's nonce, n2 = peripheral's.
 * a1,a2  : 48-bit BD_ADDRs in HCI/LMP order (LSO first); a1 = central.
 * out    : 128-bit link key, LE (array[0] = least significant octet; this
 *          is the representation to feed back into br_h3()/br_h4() as t).
 */
void br_f2(const uint8_t w[32], const uint8_t n1[16], const uint8_t n2[16], const uint8_t a1[6],
	   const uint8_t a2[6], uint8_t out[16]);

/*
 * f3(W,N1,N2,R,IOcap,A1,A2) -> 128 bit DHKey check    (spec 7.7.4)
 * w      : DHKey, 32-byte LE.
 * n1,n2,r: 128-bit values, LE.  (Ea = f3(DHKey, Na, Nb, rb, IOcapA, A, B);
 *          Eb = f3(DHKey, Nb, Na, ra, IOcapB, B, A); r = 0 for numeric
 *          comparison.)
 * iocap  : 3 octets in LMP order: [0]=IO capability, [1]=OOB authentication
 *          data present, [2]=authentication requirements (spec integer is
 *          AuthReq||OOB||IOcap, MSO first, hence reversed internally).
 * a1,a2  : BD_ADDRs, HCI/LMP order.
 * out    : 128-bit check value, LE (as sent in LMP_DHKEY_CHECK).
 */
void br_f3(const uint8_t w[32], const uint8_t n1[16], const uint8_t n2[16], const uint8_t r[16],
	   const uint8_t iocap[3], const uint8_t a1[6], const uint8_t a2[6], uint8_t out[16]);

/*
 * h3(T,"btak",A1,A2,ACO) -> 128 bit AES key           (spec 7.7.6)
 * t      : 128-bit link key, LE (as produced by br_f2()).
 * a1     : central BD_ADDR, a2 : peripheral BD_ADDR (HCI order).
 * aco    : 64-bit ACO, LE (aco[0] = least significant octet), see br_h5_split().
 * out    : 128-bit result as a LE integer, i.e. out[0] = LAST octet of the
 *          HMAC output.  NOTE: the spec's "AES Encryption key" sample is the
 *          big-endian written value, and the CCM sample sets use the key
 *          bytes in that written order.  Hence the AES-CCM key bytes are
 *          aes_key[i] = out[15 - i]  (use br_reverse(aes_key, out, 16)).
 */
void br_h3(const uint8_t t[16], const uint8_t a1[6], const uint8_t a2[6], const uint8_t aco[8],
	   uint8_t out[16]);

/*
 * h4(T,"btdk",A1,A2) -> 128 bit device authentication key   (spec 7.7.7)
 * t : link key, LE.  a1 = central, a2 = peripheral BD_ADDR.
 * out : device authentication key, LE integer (feed as s into br_h5()).
 */
void br_h4(const uint8_t t[16], const uint8_t a1[6], const uint8_t a2[6], uint8_t out[16]);

/*
 * h5(S,R1,R2) = HMAC-SHA-256_S(R1||R2) / 2^128        (spec 7.7.8)
 * s      : device authentication key from br_h4(), LE.
 * r1     : AU_RAND_C (central's random), LE;  r2 : AU_RAND_P, LE.
 * out    : RAW, NOT reversed: the first 16 octets of the HMAC output in
 *          stream order, exactly as the spec splits it:
 *            out[0..3]   = first 32 bits  = SRES_C
 *            out[4..7]   = next  32 bits  = SRES_P
 *            out[8..15]  = last  64 bits  = ACO
 *          (spec sample: 746af87e 1eeb1137 c683b97d9d421f91).
 *          If you need the values as LMP little-endian integers (the
 *          interpretation used by this library and by br_h3()/CCM iv),
 *          call br_h5_split().
 */
void br_h5(const uint8_t s[16], const uint8_t r1[16], const uint8_t r2[16], uint8_t out[16]);

/*
 * Extra: split a br_h5() result into LMP-order (little-endian integer) values:
 *   sres_c[i] = out[3 - i], sres_p[i] = out[7 - i], aco[i] = out[15 - i].
 * aco[] is what br_h3() takes and what goes into br_ccm_params.iv for
 * encryption start (IV octet i = aco[i], spec Table 9.2, aco[0] = LSO).
 * (UNCERTAIN: the spec does not state explicitly whether ACO[0] is the first
 * or last HMAC octet; the integer convention of Part G ("least significant
 * octet on the right") was used.  Also whether SRES goes on the air reversed.)
 */
void br_h5_split(const uint8_t h5out[16], uint8_t sres_c[4], uint8_t sres_p[4], uint8_t aco[8]);

/* Extra: dst[i] = src[n-1-i] (dst and src may be identical). */
void br_reverse(uint8_t *dst, const uint8_t *src, uint32_t n);

/* ------------------------------------------------------------------------ */
/* AES-128                                                                  */
/* ------------------------------------------------------------------------ */

/* FIPS-197 AES-128 ECB single block, plain bytes, expands the key on each call. */
void br_aes128_encrypt(const uint8_t key[16], const uint8_t in[16], uint8_t out[16]);

/* Expand-once variant. */
struct br_aes128_ctx {
	uint32_t rk[44];
	uint8_t key[16]; /* for the hardware ECB path */
};
/* Select the nRF52 ECB peripheral for the CCM block operations (default on). */
void br_aes128_use_hw(bool on);
void br_aes128_expand(struct br_aes128_ctx *ctx, const uint8_t key[16]);
void br_aes128_ctx_encrypt(const struct br_aes128_ctx *ctx, const uint8_t in[16], uint8_t out[16]);

/* ------------------------------------------------------------------------ */
/* P-256 (PSA Crypto)                                                       */
/* ------------------------------------------------------------------------ */
/*
 * Key formats (LMP order, little endian):
 *   priv[32] : private key d, LE.
 *   pub[64]  : X[0..31] (LE) || Y[32..63] (LE), identical to the payload of
 *              LMP_ENCAPSULATED_PAYLOAD for P-256 (major 1, minor 2) and to
 *              HCI LE Read Local P-256 Public Key.
 *   dhkey[32]: ECDH shared secret = X coordinate of d*Q, LE (feed it directly
 *              as w[] to br_f2()/br_f3()).
 * All return 0 on success, negative on failure.
 */
int br_p256_gen_keypair(uint8_t priv[32], uint8_t pub[64]);
int br_p256_dhkey(const uint8_t priv[32], const uint8_t peer_pub[64], uint8_t dhkey[32]);
/* Extra: public key from private key (for tests / key restore). */
int br_p256_pub_from_priv(const uint8_t priv[32], uint8_t pub[64]);
/* true if x,y < p and y^2 = x^3 - 3x + b (mod p).  Pure C, no PSA. */
bool br_p256_pub_valid(const uint8_t pub[64]);

/* ------------------------------------------------------------------------ */
/* AES-CCM for BR/EDR ACL, payload counter nonce (spec Vol 2 Part H 9)      */
/* ------------------------------------------------------------------------ */
struct br_ccm_params {
	/*
	 * AES key bytes as consumed by AES (after key-size reduction, if any:
	 * least significant octets replaced by 0x00, spec 9.4).
	 * Equals the spec CCM sample "K" written left to right.  When derived
	 * from br_h3() (LE integer): key[i] = h3out[15 - i].
	 */
	uint8_t key[16];
	/*
	 * IV (nonce octets 5..12): iv[i] = nonce octet 5+i = ACO[i] (LE, from
	 * br_h5_split()) at encryption start, or EN_RAND[i] after resume.
	 * Spec sample "Initialization vector: 66778899 aabbccdd" corresponds to
	 * iv[] = {dd,cc,bb,aa,99,88,77,66}.
	 */
	uint8_t iv[8];
	uint64_t payload_counter;  /* 39 bit, nonce octets 0..3 = LSO first, octet 4 bits 3..0 = bits 35..32 */
	uint8_t direction;         /* 0 central->peripheral, 1 peripheral->central */
	bool zero_len_cont;        /* zero-length ACL-U continuation */
	uint8_t pkt_hdr_lsb;       /* LT_ADDR (bits 2..0) | TYPE << 3 of the packet header; bit 7 ignored */
	uint8_t llid;              /* payload header LLID (bits 1..0) */
};

/* encrypt: pt[len] -> ct[len+4] (ciphertext || 4 byte MIC).  pt == ct (in place) is allowed. */
void br_ccm_encrypt(const struct br_ccm_params *p, const uint8_t *pt, uint16_t len, uint8_t *ct);
/* decrypt: ct[len+4] (ciphertext || MIC) -> pt[len]; returns true if MIC valid
 * (pt is written regardless).  In place is allowed. */
bool br_ccm_decrypt(const struct br_ccm_params *p, const uint8_t *ct, uint16_t len, uint8_t *pt);

/*
 * Split decryption (1-slot legacy): everything that does not depend on the ciphertext
 * (the B0/B1 CBC-MAC chain and the key stream) can be computed while the packet is
 * still being received. len is the plaintext length (<= 32).
 */
struct br_ccm_pre {
	uint32_t y[4];
	uint32_t s0[4];
	uint32_t ks[2][4];
};
void br_ccm_dec_prepare(const struct br_aes128_ctx *ctx, const struct br_ccm_params *p, uint16_t len,
			struct br_ccm_pre *pre);
bool br_ccm_dec_finish(const struct br_aes128_ctx *ctx, const struct br_ccm_pre *pre, const uint8_t *ct,
		       uint16_t len, uint8_t *pt);

/*
 * Streaming / segmented decryption for 3-slot (DM3 121 B / DH3 183 B) and batched long
 * payloads. Stores up to BR_CCM_STREAM_MAX_BLOCKS (12) pre-generated keystream blocks
 * (192 B, covering up to 192 B of ciphertext in one batch without heap or stack bloat).
 * Longer inputs (such as 367 B Part G spec vectors) are processed in <= 12-block batches.
 */
#define BR_CCM_STREAM_MAX_BLOCKS 12U

struct br_ccm_dec_stream {
	uint32_t y[4];
	uint32_t s0[4];
	uint32_t ks[BR_CCM_STREAM_MAX_BLOCKS][4];
	uint8_t a_tmpl[16];
	uint16_t len;
	uint16_t off;
	uint16_t ks_base_blk; /* 1-based counter index of ks[0], or 0 when empty */
	uint8_t ks_count;     /* number of pre-generated blocks in ks[] (<= 12) */
	uint8_t pkt_hdr_lsb;
	uint8_t llid;
	uint8_t direction;
	bool zero_len_cont;
	uint64_t payload_counter;
	bool valid;
};

void br_ccm_dec_stream_init(const struct br_aes128_ctx *ctx, const struct br_ccm_params *p,
			    uint16_t len, struct br_ccm_dec_stream *s);
bool br_ccm_dec_stream_prep_ks(const struct br_aes128_ctx *ctx, struct br_ccm_dec_stream *s,
			       uint16_t start_blk, uint8_t nblocks);
bool br_ccm_dec_stream_update(const struct br_aes128_ctx *ctx, struct br_ccm_dec_stream *s,
			      const uint8_t *ct_chunk, uint16_t chunk_len, uint8_t *pt_chunk);
bool br_ccm_dec_stream_finish(struct br_ccm_dec_stream *s, const uint8_t rx_mic[4]);
void br_ccm_dec_stream_invalidate(struct br_ccm_dec_stream *s);
bool br_ccm_dec_stream_matches(const struct br_ccm_dec_stream *s, const struct br_ccm_params *p,
			       uint16_t len);

/* Same with a pre-expanded key (p->key is ignored): saves ~1.5 us per call. */
void br_ccm_encrypt_ctx(const struct br_aes128_ctx *ctx, const struct br_ccm_params *p,
			const uint8_t *pt, uint16_t len, uint8_t *ct);
bool br_ccm_decrypt_ctx(const struct br_aes128_ctx *ctx, const struct br_ccm_params *p,
			const uint8_t *ct, uint16_t len, uint8_t *pt);

/* ------------------------------------------------------------------------ */
/* Self test                                                                */
/* ------------------------------------------------------------------------ */
/* Runs all embedded spec sample vectors, prints PASS/FAIL per case with
 * printk, also prints timing; returns the number of failures (0 = all OK). */
int br_sec_selftest(void);

#ifdef __cplusplus
}
#endif

#endif /* BR_SEC_H_ */
