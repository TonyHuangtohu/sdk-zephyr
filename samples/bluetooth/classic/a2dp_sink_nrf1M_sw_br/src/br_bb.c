#include <string.h>
#include "br_bb.h"

#define PN 0x83848D96BBCC54FCULL

static inline uint32_t ld32(const uint8_t *p)
{
	uint32_t w;

	memcpy(&w, p, 4);
	return w;
}

static inline void st32(uint8_t *p, uint32_t w)
{
	memcpy(p, &w, 4);
}

/* n <= 24 */
static inline void put24(uint8_t *buf, uint32_t pos, uint32_t val, unsigned int n)
{
	uint8_t *p = buf + (pos >> 3);
	unsigned int sh = pos & 7;
	uint32_t mask = ((1u << n) - 1) << sh;

	st32(p, (ld32(p) & ~mask) | ((val << sh) & mask));
}

static inline uint32_t get24(const uint8_t *buf, uint32_t pos, unsigned int n)
{
	return (ld32(buf + (pos >> 3)) >> (pos & 7)) & ((1u << n) - 1);
}

void br_bits_put(uint8_t *buf, uint32_t *pos, uint32_t val, unsigned int n)
{
	uint32_t p = *pos;

	*pos = p + n;
	if (n <= 24) {
		put24(buf, p, val, n);
		return;
	}
	put24(buf, p, val & 0xffffff, 24);
	put24(buf, p + 24, val >> 24, n - 24);
}

uint32_t br_bits_get(const uint8_t *buf, uint32_t pos, unsigned int n)
{
	if (n <= 24) {
		return get24(buf, pos, n);
	}
	return get24(buf, pos, 24) | (get24(buf, pos + 24, n - 24) << 24);
}

uint64_t br_syncword(uint32_t lap)
{
	const uint64_t G = 0260534236651ULL;
	uint32_t barker = (lap & 0x800000) ? 0x13 : 0x2c;
	uint64_t info = ((uint64_t)(lap & 0xffffff) | ((uint64_t)barker << 24));

	info ^= (PN >> 34);
	uint64_t r = info << 34;

	for (int i = 63; i >= 34; i--) {
		if ((r >> i) & 1) {
			r ^= G << (i - 34);
		}
	}
	return ((info << 34) | (r & ((1ULL << 34) - 1))) ^ PN;
}

/* ---------------- hop selection ---------------- */
static uint8_t perm5(uint8_t z, uint8_t p_high, uint16_t p_low)
{
	static const uint8_t i1[14] = {0, 2, 1, 3, 0, 1, 0, 3, 1, 0, 2, 1, 0, 1};
	static const uint8_t i2[14] = {1, 3, 2, 4, 4, 3, 2, 4, 4, 3, 4, 3, 3, 2};
	uint8_t zb[5];
	uint16_t p = (p_low & 0x1ff) | ((uint16_t)(p_high & 0x1f) << 9);

	for (int i = 0; i < 5; i++) {
		zb[i] = (z >> i) & 1;
	}
	for (int i = 13; i >= 0; i--) {
		if ((p >> i) & 1) {
			uint8_t t = zb[i1[i]];

			zb[i1[i]] = zb[i2[i]];
			zb[i2[i]] = t;
		}
	}
	uint8_t o = 0;

	for (int i = 0; i < 5; i++) {
		o |= zb[i] << i;
	}
	return o;
}

/* index in the register bank -> RF channel: even channels first, then odd */
static inline uint8_t bank_to_ch(uint8_t idx)
{
	return (uint8_t)((idx * 2) % 79);
}

void br_hop_init(struct br_hop_ctx *h, uint32_t lap, uint8_t uap)
{
	uint32_t addr = (lap & 0xffffff) | ((uint32_t)(uap & 0xf) << 24);

	h->a = (addr >> 23) & 0x1f;
	h->b = (addr >> 19) & 0x0f;
	h->c = ((addr >> 4) & 0x10) + ((addr >> 3) & 0x08) + ((addr >> 2) & 0x04) +
	       ((addr >> 1) & 0x02) + (addr & 0x01);
	h->d = (addr >> 10) & 0x1ff;
	h->e = ((addr >> 7) & 0x40) + ((addr >> 6) & 0x20) + ((addr >> 5) & 0x10) +
	       ((addr >> 4) & 0x08) + ((addr >> 3) & 0x04) + ((addr >> 2) & 0x02) +
	       ((addr >> 1) & 0x01);
	h->afh_n = 79;
}

void br_hop_set_afh(struct br_hop_ctx *h, const uint8_t *map10)
{
	uint8_t n = 0;

	for (int ch = 0; ch < 79; ch++) {
		h->afh_used[ch] = (map10[ch >> 3] >> (ch & 7)) & 1;
	}
	for (int i = 0; i < 79; i++) {
		uint8_t ch = bank_to_ch(i);

		if (h->afh_used[ch]) {
			h->afh_tab[n++] = ch;
		}
	}
	h->afh_n = (n < 20) ? 79 : n; /* spec: at least 20 channels */
}

uint8_t br_hop_basic(const struct br_hop_ctx *h, uint8_t x, uint8_t y1)
{
	uint8_t perm = perm5(((x + h->a) & 0x1f) ^ h->b, (y1 ? 0x1f : 0) ^ h->c, h->d);

	return bank_to_ch((perm + h->e + (y1 ? 32 : 0)) % 79);
}

uint8_t br_hop_conn(const struct br_hop_ctx *h, uint32_t clk)
{
	uint8_t x = (clk >> 2) & 0x1f;
	uint8_t y1 = (clk >> 1) & 1;
	uint8_t a = (h->a ^ (clk >> 21)) & 0x1f;
	uint8_t c = (h->c ^ (clk >> 16)) & 0x1f;
	uint16_t d = (h->d ^ (clk >> 7)) & 0x1ff;
	uint32_t base_f = (clk >> 3) & 0x1fffff0;
	uint8_t perm = perm5(((x + a) & 0x1f) ^ h->b, (y1 ? 0x1f : 0) ^ c, d);
	uint32_t y2 = y1 ? 32 : 0;
	uint8_t ch = bank_to_ch((perm + h->e + base_f % 79 + y2) % 79);

	if (h->afh_n >= 79 || h->afh_used[ch]) {
		return ch;
	}
	return h->afh_tab[(perm + h->e + base_f % h->afh_n + y2) % h->afh_n];
}

/* ---------------- HEC / CRC ---------------- */
uint8_t br_hec(uint32_t hdr10, uint8_t uap)
{
	uint8_t r = uap;

	for (int i = 0; i < 10; i++) {
		uint8_t fb = ((r >> 7) ^ (hdr10 >> i)) & 1;

		r <<= 1;
		if (fb) {
			r ^= 0xA7;
		}
	}
	return r; /* sent MSB first */
}

static uint16_t crc_tab[256];
static uint8_t rev_tab[256];
static bool crc_ready;

static void crc_init(void)
{
	for (int i = 0; i < 256; i++) {
		uint16_t r = (uint16_t)i << 8;

		for (int k = 0; k < 8; k++) {
			r = (r & 0x8000) ? (r << 1) ^ 0x1021 : (r << 1);
		}
		crc_tab[i] = r;
		uint8_t v = 0;

		for (int k = 0; k < 8; k++) {
			if (i & (1 << k)) {
				v |= 1 << (7 - k);
			}
		}
		rev_tab[i] = v;
	}
	crc_ready = true;
}

static inline uint16_t crc16_update_bytes(uint16_t r, const uint8_t *buf, size_t nbytes)
{
	for (size_t i = 0; i < nbytes; i++) {
		r = (uint16_t)((r << 8) ^ crc_tab[(r >> 8) ^ rev_tab[buf[i]]]);
	}
	return r;
}

uint16_t br_crc16(const uint8_t *buf, uint32_t nbits, uint8_t uap)
{
	uint16_t r = uap;
	uint32_t i = 0;

	if (!crc_ready) {
		crc_init();
	}
	/* bytes are processed LSB first == MSB first of the reversed byte */
	for (; i + 8 <= nbits; i += 8) {
		r = (r << 8) ^ crc_tab[(r >> 8) ^ rev_tab[buf[i >> 3]]];
	}
	for (; i < nbits; i++) {
		uint16_t fb = ((r >> 15) ^ (buf[i >> 3] >> (i & 7))) & 1;

		r <<= 1;
		if (fb) {
			r ^= 0x1021;
		}
	}
	return r; /* sent MSB first */
}

/* ---------------- whitening ---------------- */
/*
 * LFSR g(D) = D^7 + D^4 + 1. The register state is a 7 bit value, bit i is
 * register stage i, the output is stage 6. wh_tab holds the output sequence of
 * every state, 254 bits (two periods) so any 8 bit window can be fetched.
 */
static uint8_t wh_tab[128][32];
static bool wh_ready;

static void wh_init(void)
{
	for (int st = 1; st < 128; st++) {
		uint8_t r[7];

		for (int i = 0; i < 7; i++) {
			r[i] = (st >> i) & 1;
		}
		memset(wh_tab[st], 0, 32);
		for (int n = 0; n < 254; n++) {
			uint8_t out = r[6];

			if (out) {
				wh_tab[st][n >> 3] |= 1u << (n & 7);
			}
			r[6] = r[5];
			r[5] = r[4];
			r[4] = r[3] ^ out;
			r[3] = r[2];
			r[2] = r[1];
			r[1] = r[0];
			r[0] = out;
		}
	}
	wh_ready = true;
}

/* whitening state for the master clock CLK (connection state):
 * stage 6 = 1, stages 0..5 = CLK1..CLK6 */
uint8_t br_wh_state_clk(uint32_t clk)
{
	return 0x40 | ((clk >> 1) & 0x3f);
}

/* whitening state used for FHS packets in inquiry / page response */
uint8_t br_wh_state_x(uint8_t x)
{
	return (x & 0x1f) | 0x60;
}

void br_whiten(uint8_t *buf, uint32_t pos, uint32_t nbits, uint8_t st, uint32_t off)
{
	const uint8_t *t = wh_tab[st & 0x7f];
	uint32_t k = off % 127;

	/* 24 bit chunks: any position, the table is two periods long */
	while (nbits) {
		unsigned int n = nbits > 24 ? 24 : nbits;
		uint32_t v = (ld32(t + (k >> 3)) >> (k & 7)) & ((1u << n) - 1);
		uint8_t *p = buf + (pos >> 3);

		st32(p, ld32(p) ^ (v << (pos & 7)));
		pos += n;
		nbits -= n;
		k += n;
		if (k >= 127) {
			k -= 127;
		}
	}
}

/* ---------------- FEC ---------------- */
void br_fec13_put(uint8_t *dst, uint32_t *dpos, const uint8_t *src, uint32_t spos, uint32_t nbits)
{
	/* process 4 source bits (-> 12 bits) at a time */
	static const uint16_t ex[16] = {
		0x000, 0x007, 0x038, 0x03f, 0x1c0, 0x1c7, 0x1f8, 0x1ff,
		0xe00, 0xe07, 0xe38, 0xe3f, 0xfc0, 0xfc7, 0xff8, 0xfff,
	};

	while (nbits) {
		unsigned int n = nbits < 4 ? nbits : 4;
		uint32_t v = br_bits_get(src, spos, n);

		br_bits_put(dst, dpos, ex[v], n * 3);
		spos += n;
		nbits -= n;
	}
}

/* shortened Hamming (15,10): g(D) = D^5 + D^4 + D^2 + 1 */
static uint8_t fec23_par_slow(uint16_t data10)
{
	uint8_t par = 0;

	for (int i = 0; i < 10; i++) {
		uint8_t fb = ((par >> 4) ^ (data10 >> i)) & 1;

		par = (par << 1) & 0x1f;
		if (fb) {
			par ^= 0x15; /* D^4 + D^2 + 1 */
		}
	}
	return par;
}

/* parity field as it appears in the bit stream: first sent bit in bit 0 */
static uint8_t fec23_pr[1024];
static uint8_t fec23_syn[32];
static bool fec23_ready;

static void fec23_init(void)
{
	for (int i = 0; i < 1024; i++) {
		uint8_t p = fec23_par_slow(i);

		fec23_pr[i] = ((p & 1) << 4) | ((p & 2) << 2) | (p & 4) | ((p & 8) >> 2) | ((p & 16) >> 4);
	}
	memset(fec23_syn, 0xff, sizeof(fec23_syn));
	for (int i = 0; i < 10; i++) {
		fec23_syn[fec23_pr[1u << i]] = i;
	}
	for (int j = 0; j < 5; j++) {
		fec23_syn[1u << j] = 10 + j;
	}
	fec23_ready = true;
}

void br_fec23_put(uint8_t *dst, uint32_t *dpos, const uint8_t *src, uint32_t nbits)
{
	uint32_t dp = *dpos;

	for (uint32_t i = 0; i < nbits; i += 10) {
		uint32_t d = get24(src, i, 10);

		if (nbits - i < 10) {
			d &= (1u << (nbits - i)) - 1;
		}
		put24(dst, dp, d | ((uint32_t)fec23_pr[d] << 10), 15);
		dp += 15;
	}
	*dpos = dp;
}

uint32_t br_fec13_get(const uint8_t *src, uint32_t spos, unsigned int nbits)
{
	uint32_t v = 0;

	for (unsigned int i = 0; i < nbits; i++, spos += 3) {
		v |= (uint32_t)((0xE8u >> get24(src, spos, 3)) & 1) << i;
	}
	return v;
}

/* ---------------- FHS ---------------- */
uint32_t br_build_fhs(uint8_t *out, const struct br_fhs *f, uint32_t ac_lap,
		      uint8_t hec_uap, uint8_t wh, uint8_t am_addr)
{
	/* 8 B provides tail guard for put24()/ld32()/st32() at bit pos 17 (bytes 2..5). */
	uint8_t hdr[8] = {0};
	uint8_t pl[24] = {0};
	uint32_t pos = 0, p = 0, hp = 0;
	uint64_t sw = br_syncword(ac_lap);

	memset(out, 0, 48);
	/* remaining 24 bits of the access code (after the 40 bit hw address) */
	br_bits_put(out, &pos, (uint32_t)(sw >> 40) & 0xffffff, 24);
	/* trailer continues the 1010 alternation of the last sync word bit */
	br_bits_put(out, &pos, ((sw >> 63) & 1) ? 0x5 : 0xA, 4);

	/* header: AM_ADDR(3) TYPE(4) FLOW ARQN SEQN, HEC(8) */
	uint32_t h10 = (am_addr & 7) | (BR_FHS << 3) | (1 << 7);
	uint8_t hec = br_hec(h10, hec_uap);

	br_bits_put(hdr, &hp, h10, 10);
	for (int k = 7; k >= 0; k--) {
		br_bits_put(hdr, &hp, (hec >> k) & 1, 1);
	}
	br_whiten(hdr, 0, 18, wh, 0);
	br_fec13_put(out, &pos, hdr, 0, 18);

	/* FHS payload: 144 bits + CRC16 */
	uint64_t sw_own = br_syncword(f->lap);

	br_bits_put(pl, &p, (uint32_t)(sw_own & 0xffffffff), 32);
	br_bits_put(pl, &p, (uint32_t)((sw_own >> 32) & 0x3), 2); /* 34 parity bits */
	br_bits_put(pl, &p, f->lap, 24);
	br_bits_put(pl, &p, f->eir, 1);
	br_bits_put(pl, &p, 0, 1);
	br_bits_put(pl, &p, f->sr, 2);
	br_bits_put(pl, &p, f->sp, 2);
	br_bits_put(pl, &p, f->uap, 8);
	br_bits_put(pl, &p, f->nap, 16);
	br_bits_put(pl, &p, f->cod, 24);
	br_bits_put(pl, &p, f->am_addr, 3);
	br_bits_put(pl, &p, f->clk27_2, 26);
	br_bits_put(pl, &p, f->page_scan_mode, 3);
	uint16_t crc = br_crc16(pl, 144, hec_uap);

	for (int k = 15; k >= 0; k--) {
		br_bits_put(pl, &p, (crc >> k) & 1, 1);
	}
	br_whiten(pl, 0, 160, wh, 18);
	br_fec23_put(out, &pos, pl, 160);
	return pos;
}

void br_parse_fhs(const uint8_t *b, struct br_fhs *f)
{
	f->lap = br_bits_get(b, 34, 24);
	f->eir = br_bits_get(b, 58, 1);
	f->sr = br_bits_get(b, 60, 2);
	f->sp = br_bits_get(b, 62, 2);
	f->uap = br_bits_get(b, 64, 8);
	f->nap = br_bits_get(b, 72, 16);
	f->cod = br_bits_get(b, 88, 24);
	f->am_addr = br_bits_get(b, 112, 3);
	f->clk27_2 = br_bits_get(b, 115, 26);
	f->page_scan_mode = br_bits_get(b, 141, 3);
}

/* ---------------- stream helpers / FEC 2/3 decode ---------------- */
void br_bits_copy(uint8_t *dst, uint32_t dpos, const uint8_t *src, uint32_t spos, uint32_t nbits)
{
	while (nbits) {
		unsigned int n = nbits > 24 ? 24 : nbits;

		put24(dst, dpos, get24(src, spos, n), n);
		dpos += n;
		spos += n;
		nbits -= n;
	}
}

/* decode nblocks FEC 2/3 blocks starting at bit spos, write 10*nblocks data bits
 * to dst (aligned). returns false when an uncorrectable block was found. */
bool br_fec23_get(uint8_t *dst, const uint8_t *src, uint32_t spos, uint32_t nblocks)
{
	bool ok = true;
	uint32_t dpos = 0;

	for (uint32_t b = 0; b < nblocks; b++, spos += 15, dpos += 10) {
		uint32_t blk = get24(src, spos, 15);
		uint32_t d = blk & 0x3ff;
		uint8_t syn = fec23_pr[d] ^ (blk >> 10);

		if (syn) {
			uint8_t pos = fec23_syn[syn];

			if (pos == 0xff) {
				ok = false;
			} else if (pos < 10) {
				d ^= 1u << pos;
			}
		}
		put24(dst, dpos, d, 10);
	}
	return ok;
}

void br_bb_init(void)
{
	wh_init();
	crc_init();
	fec23_init();
}

/* ---------------- DM1/DH1/DM3/DH3 payload header & segmented decode ---------------- */
static inline void bb_ensure_init(void)
{
	if (!wh_ready || !crc_ready || !fec23_ready) {
		br_bb_init();
	}
}

uint8_t br_ptype_pl_hdr_bytes(uint8_t type)
{
	switch (type) {
	case BR_DM1:
	case BR_DH1:
		return 1U;
	case BR_DM3:
	case BR_DH3:
		return 2U;
	default:
		return 0U;
	}
}

uint16_t br_ptype_max_len(uint8_t type)
{
	switch (type) {
	case BR_DM1:
		return 17U;
	case BR_DH1:
		return 27U;
	case BR_DM3:
		return 121U;
	case BR_DH3:
		return 183U;
	default:
		return 0U;
	}
}

bool br_ptype_has_fec23(uint8_t type)
{
	return type == BR_DM1 || type == BR_DM3;
}

uint8_t br_ptype_slots(uint8_t type)
{
	switch (type) {
	case BR_NULL:
	case BR_POLL:
	case BR_FHS:
	case BR_DM1:
	case BR_DH1:
	case BR_AUX1:
		return 1U;
	case BR_DM3:
	case BR_DH3:
		return 3U;
	case BR_DM5:
	case BR_DH5:
		return 5U;
	default:
		return 0U;
	}
}

bool br_pl_calc_geom(uint8_t type, uint16_t body_len, bool encrypted, struct br_pl_geom *g)
{
	uint8_t hdr_bytes = br_ptype_pl_hdr_bytes(type);
	uint16_t max_len = br_ptype_max_len(type);

	if (g == NULL || hdr_bytes == 0U || body_len > max_len) {
		return false;
	}

	uint8_t mic_bytes = encrypted ? 4U : 0U;
	uint16_t uncoded_bytes = (uint16_t)(hdr_bytes + body_len + mic_bytes + 2U);
	uint16_t uncoded_bits = (uint16_t)(uncoded_bytes * 8U);
	bool fec23 = br_ptype_has_fec23(type);
	uint16_t fec_blocks = fec23 ? (uint16_t)((uncoded_bits + 9U) / 10U) : 0U;
	uint16_t fec_out_bytes =
		fec23 ? (uint16_t)((fec_blocks * 10U + 7U) / 8U) : uncoded_bytes;
	uint16_t air_pl_bits = fec23 ? (uint16_t)(fec_blocks * 15U) : uncoded_bits;
	uint16_t dma_bits = (uint16_t)(BR_RX_PAYLOAD_BIT_OFF + air_pl_bits);
	uint16_t dma_bytes = (uint16_t)((dma_bits + 7U) / 8U);

	g->hdr_bytes = hdr_bytes;
	g->mic_bytes = mic_bytes;
	g->body_len = body_len;
	g->uncoded_bytes = uncoded_bytes;
	g->uncoded_bits = uncoded_bits;
	g->fec_blocks = fec_blocks;
	g->fec_out_bytes = fec_out_bytes;
	g->air_pl_bits = air_pl_bits;
	g->dma_bits = dma_bits;
	g->dma_bytes = dma_bytes;
	g->bcc_end = (uint16_t)(dma_bytes * 8U + 2U);
	g->full_air_bits = (uint16_t)(44U + dma_bits);
	return true;
}

enum br_pl_status br_pl_hdr_parse(uint8_t type, const uint8_t *raw, size_t raw_bytes,
				  struct br_pl_hdr *out)
{
	if (raw == NULL || out == NULL) {
		return BR_PL_ERR_BUF;
	}
	memset(out, 0, sizeof(*out));

	uint8_t hdr_bytes = br_ptype_pl_hdr_bytes(type);
	uint16_t max_len = br_ptype_max_len(type);

	if (hdr_bytes == 0U) {
		return BR_PL_ERR_TYPE;
	}
	if (raw_bytes < hdr_bytes) {
		return BR_PL_ERR_BUF;
	}

	uint16_t len16;
	uint8_t llid;
	uint8_t flow;

	if (hdr_bytes == 1U) {
		uint8_t h8 = raw[0];

		llid = h8 & 0x03U;
		flow = (h8 >> 2) & 0x01U;
		len16 = (uint16_t)((h8 >> 3) & 0x1FU);
	} else {
		uint16_t h16 = (uint16_t)raw[0] | ((uint16_t)raw[1] << 8);

		llid = (uint8_t)(h16 & 0x03U);
		flow = (uint8_t)((h16 >> 2) & 0x01U);
		/* Core Vol 2 Part B 6.6.2: bits 3..12 are 10-bit LENGTH; bits 13..15 are RFU. */
		len16 = (uint16_t)((h16 >> 3) & 0x03FFU);
	}

	out->llid = llid;
	out->flow = flow;
	out->hdr_bytes = hdr_bytes;
	out->raw_len = len16;

	/* Validate in 16-bit BEFORE narrowing so values like 256 never wrap to 0. */
	if (len16 > max_len) {
		return BR_PL_ERR_LEN;
	}
	if (llid == BR_BB_LLID_UNDEF || (hdr_bytes == 2U && llid == BR_BB_LLID_LMP)) {
		return BR_PL_ERR_LLID;
	}

	out->len = (uint8_t)len16;
	return BR_PL_OK;
}

enum br_pl_status br_pl_hdr_decode_rx(uint8_t type, const uint8_t *rxbuf, size_t rx_avail_bytes,
				      size_t rx_buf_size, uint8_t wh_state, struct br_pl_hdr *out)
{
	if (rxbuf == NULL || out == NULL) {
		return BR_PL_ERR_BUF;
	}
	memset(out, 0, sizeof(*out));
	bb_ensure_init();

	uint8_t hdr_bytes = br_ptype_pl_hdr_bytes(type);

	if (hdr_bytes == 0U) {
		return BR_PL_ERR_TYPE;
	}

	bool fec23 = br_ptype_has_fec23(type);
	uint32_t hdr_air_bits = fec23 ? ((uint32_t)hdr_bytes * 15U) : ((uint32_t)hdr_bytes * 8U);
	uint32_t end_air_bit = BR_RX_PAYLOAD_BIT_OFF + hdr_air_bits;
	size_t need_avail = (size_t)((end_air_bit + 7U) / 8U);
	uint32_t last_spos =
		fec23 ? (BR_RX_PAYLOAD_BIT_OFF + ((uint32_t)hdr_bytes - 1U) * 15U)
		      : BR_RX_PAYLOAD_BIT_OFF;
	size_t need_buf = (size_t)(last_spos >> 3) + 4U;

	if (rx_avail_bytes < need_avail || rx_buf_size < need_buf || rx_buf_size < rx_avail_bytes) {
		return BR_PL_ERR_BUF;
	}

	/* 8-byte scratch buffer: 2 DM3 FEC blocks touch tmp[1..4] on the 2nd put24(). */
	uint8_t tmp[8] = {0};

	if (fec23) {
		if (!br_fec23_get(tmp, rxbuf, BR_RX_PAYLOAD_BIT_OFF, hdr_bytes)) {
			return BR_PL_ERR_FEC;
		}
	} else {
		br_bits_copy(tmp, 0, rxbuf, BR_RX_PAYLOAD_BIT_OFF, (uint32_t)hdr_bytes * 8U);
	}
	br_whiten(tmp, 0, (uint32_t)hdr_bytes * 8U, wh_state, BR_PAYLOAD_WH_OFF);

	return br_pl_hdr_parse(type, tmp, hdr_bytes, out);
}

enum br_pl_status br_pl_rx_dec_begin(struct br_pl_rx_dec *dec, uint8_t type, const uint8_t *rxbuf,
				     size_t rx_avail_bytes, size_t rx_buf_size, uint8_t wh_state,
				     uint8_t uap, bool encrypted)
{
	if (dec == NULL) {
		return BR_PL_ERR_BUF;
	}
	memset(dec, 0, sizeof(*dec));
	if (rxbuf == NULL) {
		return BR_PL_ERR_BUF;
	}

	enum br_pl_status st =
		br_pl_hdr_decode_rx(type, rxbuf, rx_avail_bytes, rx_buf_size, wh_state, &dec->hdr);

	if (st != BR_PL_OK) {
		return st;
	}
	if (!br_pl_calc_geom(type, dec->hdr.len, encrypted, &dec->geom)) {
		return BR_PL_ERR_LEN;
	}

	dec->type = type;
	dec->wh_state = wh_state;
	dec->uap = uap;
	dec->encrypted = encrypted;
	dec->fec_ok = true;
	dec->dec_bytes = 0U;
	dec->fec_done = 0U;
	dec->next_air_bit = BR_RX_PAYLOAD_BIT_OFF;
	dec->crc_state = uap;
	dec->crc_done = 0U;
	return BR_PL_OK;
}

enum br_pl_status br_pl_rx_dec_step(struct br_pl_rx_dec *dec, const uint8_t *rxbuf,
				    size_t rx_avail_bytes, size_t rx_buf_size, uint8_t *pl,
				    size_t pl_buf_size, uint16_t target_bytes)
{
	if (dec == NULL || rxbuf == NULL || pl == NULL || dec->geom.uncoded_bytes == 0U) {
		return BR_PL_ERR_BUF;
	}
	if (target_bytes < dec->dec_bytes || target_bytes > dec->geom.uncoded_bytes) {
		return BR_PL_ERR_BUF;
	}
	if (target_bytes == dec->dec_bytes) {
		return dec->fec_ok ? BR_PL_OK : BR_PL_ERR_FEC;
	}

	uint16_t new_bytes = (uint16_t)(target_bytes - dec->dec_bytes);
	uint32_t new_bits = (uint32_t)new_bytes * 8U;
	size_t wh_touch_end = (size_t)dec->dec_bytes + (size_t)(((new_bits - 1U) / 24U) * 3U) + 4U;

	if (br_ptype_has_fec23(dec->type)) {
		uint16_t target_blocks;

		if (target_bytes == dec->geom.uncoded_bytes) {
			target_blocks = dec->geom.fec_blocks;
		} else {
			/* 4 FEC blocks = 40 data bits = 5 bytes keeps pl output byte-aligned. */
			if ((target_bytes % 5U) != 0U) {
				return BR_PL_ERR_BUF;
			}
			target_blocks = (uint16_t)(((uint32_t)target_bytes * 8U) / 10U);
		}
		if (target_blocks < dec->fec_done || target_blocks > dec->geom.fec_blocks) {
			return BR_PL_ERR_BUF;
		}

		uint16_t nblocks = (uint16_t)(target_blocks - dec->fec_done);
		uint32_t end_air_bit = dec->next_air_bit + (uint32_t)nblocks * 15U;
		size_t need_avail = (size_t)((end_air_bit + 7U) / 8U);
		size_t src_touch_end =
			nblocks ? ((size_t)((dec->next_air_bit + ((uint32_t)nblocks - 1U) * 15U) >> 3) + 4U)
				: 0U;
		size_t fec_touch_end =
			nblocks ? ((size_t)dec->dec_bytes + (size_t)((((uint32_t)nblocks - 1U) * 10U) >> 3) + 4U)
				: 0U;
		size_t need_pl_buf = fec_touch_end > wh_touch_end ? fec_touch_end : wh_touch_end;

		if (rx_avail_bytes < need_avail || rx_buf_size < src_touch_end ||
		    rx_buf_size < rx_avail_bytes || pl_buf_size < need_pl_buf) {
			return BR_PL_ERR_BUF;
		}

		if (nblocks > 0U) {
			if (!br_fec23_get(pl + dec->dec_bytes, rxbuf, dec->next_air_bit, nblocks)) {
				dec->fec_ok = false;
			}
			dec->fec_done = target_blocks;
			dec->next_air_bit = end_air_bit;
		}
		br_whiten(pl + dec->dec_bytes, 0, new_bits, dec->wh_state,
			  BR_PAYLOAD_WH_OFF + 8U * (uint32_t)dec->dec_bytes);
		dec->dec_bytes = target_bytes;
		if (dec->fec_ok && dec->geom.uncoded_bytes >= 2U) {
			uint16_t crc_limit = (uint16_t)(dec->geom.uncoded_bytes - 2U);
			uint16_t crc_target = target_bytes < crc_limit ? target_bytes : crc_limit;

			if (crc_target > dec->crc_done) {
				bb_ensure_init();
				dec->crc_state = crc16_update_bytes(dec->crc_state,
								    pl + dec->crc_done,
								    crc_target - dec->crc_done);
				dec->crc_done = crc_target;
			}
		}
		return dec->fec_ok ? BR_PL_OK : BR_PL_ERR_FEC;
	}

	/* Uncoded payload (DH1 / DH3): arbitrary byte boundary splits. */
	uint32_t end_air_bit = dec->next_air_bit + new_bits;
	size_t need_avail = (size_t)((end_air_bit + 7U) / 8U);
	uint32_t last_spos = dec->next_air_bit + ((new_bits - 1U) / 24U) * 24U;
	size_t src_touch_end = (size_t)(last_spos >> 3) + 4U;

	if (rx_avail_bytes < need_avail || rx_buf_size < src_touch_end ||
	    rx_buf_size < rx_avail_bytes || pl_buf_size < wh_touch_end) {
		return BR_PL_ERR_BUF;
	}

	br_bits_copy(pl + dec->dec_bytes, 0, rxbuf, dec->next_air_bit, new_bits);
	br_whiten(pl + dec->dec_bytes, 0, new_bits, dec->wh_state,
		  BR_PAYLOAD_WH_OFF + 8U * (uint32_t)dec->dec_bytes);
	dec->next_air_bit = end_air_bit;
	dec->dec_bytes = target_bytes;
	if (dec->geom.uncoded_bytes >= 2U) {
		uint16_t crc_limit = (uint16_t)(dec->geom.uncoded_bytes - 2U);
		uint16_t crc_target = target_bytes < crc_limit ? target_bytes : crc_limit;

		if (crc_target > dec->crc_done) {
			bb_ensure_init();
			dec->crc_state = crc16_update_bytes(dec->crc_state, pl + dec->crc_done,
							    crc_target - dec->crc_done);
			dec->crc_done = crc_target;
		}
	}
	return BR_PL_OK;
}

enum br_pl_status br_pl_rx_dec_finish(struct br_pl_rx_dec *dec, const uint8_t *rxbuf,
				      size_t rx_avail_bytes, size_t rx_buf_size, uint8_t *pl,
				      size_t pl_buf_size, uint16_t *calc_crc_out,
				      uint16_t *rcv_crc_out)
{
	if (dec == NULL || rxbuf == NULL || pl == NULL || dec->geom.uncoded_bytes < 2U ||
	    pl_buf_size < dec->geom.uncoded_bytes) {
		return BR_PL_ERR_BUF;
	}

	enum br_pl_status st = br_pl_rx_dec_step(dec, rxbuf, rx_avail_bytes, rx_buf_size, pl,
						 pl_buf_size, dec->geom.uncoded_bytes);

	if (st != BR_PL_OK) {
		return st;
	}
	if (!dec->fec_ok) {
		return BR_PL_ERR_FEC;
	}

	/* CRC16 covers payload header || body/ciphertext [|| MIC]; FEC tail padding is excluded.
	 * Already accumulated incrementally across br_pl_rx_dec_step() calls.
	 */
	uint16_t crc_bytes = (uint16_t)(dec->geom.uncoded_bytes - 2U);
	uint16_t calc_crc = dec->crc_state;
	/* CRC16 is transmitted MSB-first; air bytes are LSB-first, so bit-reverse each octet. */
	uint16_t rcv_crc = ((uint16_t)rev_tab[pl[crc_bytes]] << 8) |
			   (uint16_t)rev_tab[pl[crc_bytes + 1U]];

	if (calc_crc_out != NULL) {
		*calc_crc_out = calc_crc;
	}
	if (rcv_crc_out != NULL) {
		*rcv_crc_out = rcv_crc;
	}
	if (calc_crc != rcv_crc) {
		return BR_PL_ERR_CRC;
	}
	return BR_PL_OK;
}

enum br_pl_status br_pl_decode_rx(uint8_t type, const uint8_t *rxbuf, size_t rx_avail_bytes,
				  size_t rx_buf_size, uint8_t wh_state, uint8_t uap,
				  bool encrypted, uint8_t *pl, size_t pl_buf_size,
				  struct br_pl_hdr *hdr_out, struct br_pl_geom *geom_out)
{
	struct br_pl_rx_dec dec = {0};
	enum br_pl_status st = br_pl_rx_dec_begin(&dec, type, rxbuf, rx_avail_bytes, rx_buf_size,
						  wh_state, uap, encrypted);

	if (hdr_out != NULL) {
		*hdr_out = dec.hdr;
	}
	if (geom_out != NULL) {
		*geom_out = dec.geom;
	}
	if (st != BR_PL_OK) {
		return st;
	}
	return br_pl_rx_dec_finish(&dec, rxbuf, rx_avail_bytes, rx_buf_size, pl, pl_buf_size, NULL,
				   NULL);
}
