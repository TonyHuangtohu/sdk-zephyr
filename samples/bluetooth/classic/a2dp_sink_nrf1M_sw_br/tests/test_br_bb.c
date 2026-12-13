/*
 * Offline baseband bitstream test suite for D2 (P1 Baseband).
 *
 * Links directly against production ../src/br_bb.c and verifies:
 *  - Independent fixed golden air bitstreams (tests/golden_vectors.h, not
 *    generated at runtime by the encoder under test)
 *  - Full-length encrypted DH3 = 202 B and DM3 = 206 B geometry & extraction
 *  - 1 B (DM1/DH1) vs 2 B LE (DM3/DH3) payload header parsing with 16-bit
 *    LENGTH validation before narrowing (including 256 != 0 check and RFU mask)
 *  - Section 7 length boundary matrix across all four packet types
 *  - DM3 2-byte header spanning 2 FEC codewords + exhaustive 1-bit correction
 *  - Whole-packet vs segmented decode (DM3 56-block midpoint = 70 B, next air
 *    bit = 922 with 922 % 8 == 2; DH3 66 B / 130 B midpoints)
 *  - Whitening continuity across multiple 127-bit periods
 *  - Uncorrectable FEC & Hamming-miscorrection/CRC rejection & CRC bit order
 *  - Last FEC codeword tail padding bits excluded from CRC16
 *  - Guard-zone and leading/trailing sentinel integrity
 */
#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#include "br_bb.h"
#include "golden_vectors.h"

#define CANARY_PRE  0xA5U
#define CANARY_POST 0x5AU
#define CANARY_LEN  16U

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

struct guarded_buf {
	uint8_t raw[CANARY_LEN + 256U + CANARY_LEN];
	size_t usable_len;
};

static void gbuf_init(struct guarded_buf *g, size_t usable_len, uint8_t fill)
{
	memset(g->raw, CANARY_POST, sizeof(g->raw));
	memset(g->raw, CANARY_PRE, CANARY_LEN);
	memset(g->raw + CANARY_LEN, fill, usable_len);
	g->usable_len = usable_len;
}

static uint8_t *gbuf_ptr(struct guarded_buf *g)
{
	return g->raw + CANARY_LEN;
}

static bool gbuf_canaries_ok(const struct guarded_buf *g)
{
	for (size_t i = 0; i < CANARY_LEN; i++) {
		if (g->raw[i] != CANARY_PRE) {
			return false;
		}
	}
	for (size_t i = CANARY_LEN + g->usable_len; i < sizeof(g->raw); i++) {
		if (g->raw[i] != CANARY_POST) {
			return false;
		}
	}
	return true;
}

static void flip_air_bit(uint8_t *buf, uint32_t bit_pos)
{
	buf[bit_pos >> 3] ^= (uint8_t)(1U << (bit_pos & 7U));
}

static void fill_pattern(uint8_t *dst, size_t len, uint32_t seed)
{
	uint32_t x = seed;

	for (size_t i = 0; i < len; i++) {
		x = x * 1664525U + 1013904223U;
		dst[i] = (uint8_t)((x >> 16) ^ (i * 29U));
	}
}

/*
 * Test-only air frame encoder (used for parametric sweeps & negative tests;
 * independent golden vectors live in golden_vectors.h and are never built here).
 * Supports injecting arbitrary raw_len (e.g. 256, 1023), LLID, RFU, wrong CRC
 * bit order, and non-zero FEC pad bits in the final codeword.
 */
struct enc_opts {
	uint8_t type;
	uint8_t llid;
	uint8_t flow;
	uint8_t rfu3;
	uint16_t hdr_len_field; /* value encoded into header LENGTH field */
	const uint8_t *body;
	uint16_t body_bytes;    /* actual body bytes emitted */
	const uint8_t *mic;     /* NULL if unencrypted, else 4 bytes */
	uint8_t uap;
	uint8_t wh_state;
	bool lsb_first_crc;     /* negative test: intentionally wrong CRC bit order */
	bool swap_crc_bytes;    /* negative test: byte-swapped CRC */
	uint8_t fec_tail_pad;   /* non-zero pad bits to place in final FEC codeword */
};

static size_t encode_test_packet(const struct enc_opts *o, uint8_t *rx_out, size_t rx_cap,
				 uint16_t *crc_out)
{
	uint8_t pl[256] = {0};
	uint8_t hdr_bytes = br_ptype_pl_hdr_bytes(o->type);
	bool fec23 = br_ptype_has_fec23(o->type);
	uint8_t mic_bytes = o->mic ? 4U : 0U;

	memset(rx_out, 0, rx_cap);
	/* Put recognizable 82-bit prefix pattern (remaining sync + trailer + hdr) */
	rx_out[0] = 0x96U;
	rx_out[1] = 0x3CU;
	rx_out[2] = 0x5AU;

	if (hdr_bytes == 1U) {
		pl[0] = (uint8_t)((o->llid & 3U) | ((o->flow & 1U) << 2) |
				  ((o->hdr_len_field & 0x1FU) << 3));
	} else {
		uint16_t h16 = (uint16_t)((o->llid & 3U) | ((o->flow & 1U) << 2) |
					  ((o->hdr_len_field & 0x03FFU) << 3) |
					  ((o->rfu3 & 0x7U) << 13));
		pl[0] = (uint8_t)(h16 & 0xFFU);
		pl[1] = (uint8_t)(h16 >> 8);
	}

	if (o->body_bytes > 0U && o->body != NULL) {
		memcpy(pl + hdr_bytes, o->body, o->body_bytes);
	}
	if (mic_bytes > 0U) {
		memcpy(pl + hdr_bytes + o->body_bytes, o->mic, 4U);
	}

	uint32_t data_bytes = (uint32_t)hdr_bytes + o->body_bytes + mic_bytes;
	uint16_t crc = br_crc16(pl, data_bytes * 8U, o->uap);

	if (crc_out != NULL) {
		*crc_out = crc;
	}
	if (o->swap_crc_bytes) {
		crc = (uint16_t)((crc >> 8) | (crc << 8));
	}

	uint32_t cp = data_bytes * 8U;

	if (o->lsb_first_crc) {
		for (int k = 0; k < 16; k++) {
			br_bits_put(pl, &cp, (crc >> k) & 1U, 1U);
		}
	} else {
		for (int k = 15; k >= 0; k--) {
			br_bits_put(pl, &cp, (crc >> k) & 1U, 1U);
		}
	}

	uint32_t uncoded_bits = (data_bytes + 2U) * 8U;

	br_whiten(pl, 0, uncoded_bits, o->wh_state, BR_PAYLOAD_WH_OFF);

	uint32_t pos = BR_RX_PAYLOAD_BIT_OFF;

	if (fec23) {
		if (o->fec_tail_pad != 0U && (uncoded_bits % 10U) != 0U) {
			/* Encode full blocks normally, then craft the final codeword with
			 * non-zero pad bits and valid Hamming parity for that 10-bit word.
			 */
			uint32_t rem = uncoded_bits % 10U;
			uint32_t full_bits = uncoded_bits - rem;
			uint8_t last_blk[4] = {0};
			uint32_t d = br_bits_get(pl, full_bits, rem);
			uint32_t pad_mask = ((1U << (10U - rem)) - 1U);

			d |= ((uint32_t)o->fec_tail_pad & pad_mask) << rem;
			if (full_bits > 0U) {
				br_fec23_put(rx_out, &pos, pl, full_bits);
			}
			uint32_t lp = 0;

			br_bits_put(last_blk, &lp, d, 10U);
			br_fec23_put(rx_out, &pos, last_blk, 10U);
		} else {
			br_fec23_put(rx_out, &pos, pl, uncoded_bits);
		}
	} else {
		br_bits_copy(rx_out, pos, pl, 0, uncoded_bits);
		pos += uncoded_bits;
	}

	return (size_t)((pos + 7U) / 8U);
}

/* ---------------- Test 1: Table 3.1 / 4.3 Geometry ---------------- */
static bool test_geometry_table(void)
{
	struct br_pl_geom g;

	/* DH3 plain 183 B -> 198 B DMA, 1622 us air */
	CHECK(br_pl_calc_geom(BR_DH3, 183U, false, &g), "DH3 plain 183 geom");
	CHECK(g.uncoded_bits == 1496U && g.fec_blocks == 0U && g.air_pl_bits == 1496U &&
	      g.dma_bits == 1578U && g.dma_bytes == 198U && g.bcc_end == 1586U &&
	      g.full_air_bits == 1622U,
	      "DH3 plain 183 mismatch: dma=%uB (%ub) air=%u", g.dma_bytes, g.dma_bits,
	      g.full_air_bits);

	/* DH3 encrypted 183 + 4 B -> 202 B DMA, 1654 us air */
	CHECK(br_pl_calc_geom(BR_DH3, 183U, true, &g), "DH3 enc 183 geom");
	CHECK(g.uncoded_bytes == 191U && g.uncoded_bits == 1528U && g.fec_blocks == 0U &&
	      g.air_pl_bits == 1528U && g.dma_bits == 1610U && g.dma_bytes == 202U &&
	      g.bcc_end == 1618U && g.full_air_bits == 1654U,
	      "DH3 enc 183 mismatch: dma=%uB (%ub) bcc=%u air=%u", g.dma_bytes, g.dma_bits,
	      g.bcc_end, g.full_air_bits);

	/* DM3 plain 121 B -> 198 B DMA, 100 blocks, 1626 us air */
	CHECK(br_pl_calc_geom(BR_DM3, 121U, false, &g), "DM3 plain 121 geom");
	CHECK(g.uncoded_bits == 1000U && g.fec_blocks == 100U && g.fec_out_bytes == 125U &&
	      g.air_pl_bits == 1500U && g.dma_bits == 1582U && g.dma_bytes == 198U &&
	      g.bcc_end == 1586U && g.full_air_bits == 1626U,
	      "DM3 plain 121 mismatch: dma=%uB (%ub) blk=%u", g.dma_bytes, g.dma_bits,
	      g.fec_blocks);

	/* DM3 encrypted 121 + 4 B -> 206 B DMA, 104 blocks, 1686 us air */
	CHECK(br_pl_calc_geom(BR_DM3, 121U, true, &g), "DM3 enc 121 geom");
	CHECK(g.uncoded_bytes == 129U && g.uncoded_bits == 1032U && g.fec_blocks == 104U &&
	      g.fec_out_bytes == 130U && g.air_pl_bits == 1560U && g.dma_bits == 1642U &&
	      g.dma_bytes == 206U && g.bcc_end == 1650U && g.full_air_bits == 1686U,
	      "DM3 enc 121 mismatch: dma=%uB (%ub) blk=%u bcc=%u air=%u", g.dma_bytes, g.dma_bits,
	      g.fec_blocks, g.bcc_end, g.full_air_bits);

	/* DH1 encrypted 27 + 4 B -> 45 B DMA, 398 us air */
	CHECK(br_pl_calc_geom(BR_DH1, 27U, true, &g), "DH1 enc 27 geom");
	CHECK(g.uncoded_bits == 272U && g.dma_bits == 354U && g.dma_bytes == 45U &&
	      g.bcc_end == 362U && g.full_air_bits == 398U,
	      "DH1 enc 27 mismatch");

	/* DM1 encrypted 17 + 4 B -> 48 B DMA, 20 blocks, 426 us air */
	CHECK(br_pl_calc_geom(BR_DM1, 17U, true, &g), "DM1 enc 17 geom");
	CHECK(g.uncoded_bits == 192U && g.fec_blocks == 20U && g.air_pl_bits == 300U &&
	      g.dma_bits == 382U && g.dma_bytes == 48U && g.bcc_end == 386U &&
	      g.full_air_bits == 426U,
	      "DM1 enc 17 mismatch");

	/* Invalid lengths & types rejected */
	CHECK(!br_pl_calc_geom(BR_DM1, 18U, false, &g), "DM1 18 must fail");
	CHECK(!br_pl_calc_geom(BR_DH1, 28U, false, &g), "DH1 28 must fail");
	CHECK(!br_pl_calc_geom(BR_DM3, 122U, false, &g), "DM3 122 must fail");
	CHECK(!br_pl_calc_geom(BR_DH3, 184U, false, &g), "DH3 184 must fail");
	CHECK(!br_pl_calc_geom(BR_DM3, 256U, false, &g), "DM3 256 must fail");
	CHECK(!br_pl_calc_geom(BR_DH3, 256U, true, &g), "DH3 256 must fail");
	CHECK(!br_pl_calc_geom(BR_DH3, 1023U, false, &g), "DH3 1023 must fail");
	CHECK(!br_pl_calc_geom(BR_NULL, 0U, false, &g), "NULL must fail");
	CHECK(!br_pl_calc_geom(BR_DM5, 10U, false, &g), "DM5 must fail");

	/* Midpoint constants and slot counts */
	CHECK(BR_DM3_MID_FEC_BLOCKS == 56U && BR_DM3_MID_BYTES == 70U &&
	      BR_DM3_MID_AIR_BIT == 922U && (BR_DM3_MID_AIR_BIT % 8U) == 2U,
	      "DM3 midpoint constants mismatch");
	CHECK(br_ptype_slots(BR_DM1) == 1U && br_ptype_slots(BR_DH1) == 1U &&
	      br_ptype_slots(BR_DM3) == 3U && br_ptype_slots(BR_DH3) == 3U &&
	      br_ptype_slots(BR_DM5) == 5U && br_ptype_slots(BR_DH5) == 5U,
	      "ptype slot count mismatch");

	printf("[PASS] test_geometry_table (DH3_enc=202B/1610b, DM3_enc=206B/1642b, mid=56blk/70B/bit922)\n");
	return true;
}

/* ---------------- Test 2: Independent Fixed Golden Vectors ---------------- */
static bool test_independent_golden_vectors(void)
{
	for (size_t i = 0; i < sizeof(golden_vectors) / sizeof(golden_vectors[0]); i++) {
		const struct golden_pkt_vec *v = &golden_vectors[i];
		struct br_pl_geom expected_g;

		CHECK(br_pl_calc_geom(v->ptype, v->body_len, v->encrypted, &expected_g),
		      "%s: geom failed", v->name);
		CHECK(expected_g.dma_bits == v->dma_bits && expected_g.dma_bytes == v->dma_len,
		      "%s: dma size mismatch (%u vs %zu)", v->name, expected_g.dma_bytes,
		      v->dma_len);
		CHECK(br_wh_state_clk(v->clk) == v->wh_state, "%s: wh_state mismatch", v->name);

		/* 2a. Whole-packet decode with tight guarded buffers + 208 B tail noise test */
		struct guarded_buf rx_g, pl_whole_g, pl_seg_g;
		size_t rx_use = v->dma_len + BR_BB_GUARD_BYTES;
		size_t pl_use = expected_g.fec_out_bytes + BR_BB_GUARD_BYTES;

		gbuf_init(&rx_g, rx_use, 0xCC);
		memcpy(gbuf_ptr(&rx_g), v->dma, v->dma_len);
		gbuf_init(&pl_whole_g, pl_use, 0xEE);

		struct br_pl_hdr hdr;
		struct br_pl_geom g;
		enum br_pl_status st = br_pl_decode_rx(v->ptype, gbuf_ptr(&rx_g), v->dma_len,
						       rx_use, v->wh_state, v->uap, v->encrypted,
						       gbuf_ptr(&pl_whole_g), pl_use, &hdr, &g);

		CHECK(st == BR_PL_OK, "%s: whole decode failed st=%d", v->name, st);
		CHECK(hdr.llid == v->llid && hdr.flow == v->pl_flow && hdr.len == v->body_len &&
		      hdr.raw_len == v->body_len && hdr.hdr_bytes == expected_g.hdr_bytes,
		      "%s: hdr mismatch", v->name);
		CHECK(memcmp(gbuf_ptr(&pl_whole_g) + hdr.hdr_bytes, v->body, v->body_len) == 0,
		      "%s: body/ciphertext mismatch", v->name);
		if (v->encrypted) {
			CHECK(memcmp(gbuf_ptr(&pl_whole_g) + hdr.hdr_bytes + v->body_len, v->mic,
				     4U) == 0,
			      "%s: MIC mismatch", v->name);
		}
		CHECK(gbuf_canaries_ok(&rx_g), "%s: rx canary corrupted", v->name);
		CHECK(gbuf_canaries_ok(&pl_whole_g), "%s: pl_whole canary corrupted", v->name);

		/* 2b. Verify 208 B RX window tail noise after dma_len does not disturb decode */
		struct guarded_buf rx_win_g;

		gbuf_init(&rx_win_g, 208U + BR_BB_GUARD_BYTES, 0xFF);
		memcpy(gbuf_ptr(&rx_win_g), v->dma, v->dma_len);
		/* Also corrupt unused top bits in the last partial DMA byte if dma_bits % 8 != 0 */
		if ((v->dma_bits & 7U) != 0U) {
			uint8_t top_mask = (uint8_t)(0xFFU << (v->dma_bits & 7U));

			gbuf_ptr(&rx_win_g)[v->dma_len - 1U] ^= top_mask;
		}
		struct br_pl_rx_dec dec_win;
		uint16_t calc_crc = 0, rcv_crc = 0;

		gbuf_init(&pl_seg_g, pl_use, 0xDD);
		st = br_pl_rx_dec_begin(&dec_win, v->ptype, gbuf_ptr(&rx_win_g), 208U,
					208U + BR_BB_GUARD_BYTES, v->wh_state, v->uap,
					v->encrypted);
		CHECK(st == BR_PL_OK, "%s: noisy-window begin failed st=%d", v->name, st);
		st = br_pl_rx_dec_finish(&dec_win, gbuf_ptr(&rx_win_g), 208U,
					 208U + BR_BB_GUARD_BYTES, gbuf_ptr(&pl_seg_g), pl_use,
					 &calc_crc, &rcv_crc);
		CHECK(st == BR_PL_OK, "%s: noisy-window finish failed st=%d", v->name, st);
		CHECK(calc_crc == v->crc && rcv_crc == v->crc,
		      "%s: CRC mismatch calc=0x%04X rcv=0x%04X exp=0x%04X", v->name, calc_crc,
		      rcv_crc, v->crc);
		CHECK(memcmp(gbuf_ptr(&pl_seg_g), gbuf_ptr(&pl_whole_g), g.uncoded_bytes) == 0,
		      "%s: noisy-window output differs", v->name);
		CHECK(gbuf_canaries_ok(&rx_win_g) && gbuf_canaries_ok(&pl_seg_g),
		      "%s: noisy-window canary corrupted", v->name);

		/* 2c. Segmented decode with progressive DMA prefix availability */
		struct br_pl_rx_dec dec;
		struct guarded_buf rx_prog_g;

		gbuf_init(&rx_prog_g, rx_use, 0xFF);
		gbuf_init(&pl_seg_g, pl_use, 0xBB);

		/* Stage 0: only header DMA bytes present (14 B for DM3, 13 B for DH3/DM1, 12 B for DH1) */
		size_t hdr_dma =
			(BR_RX_PAYLOAD_BIT_OFF +
			 (br_ptype_has_fec23(v->ptype) ? (size_t)expected_g.hdr_bytes * 15U
						       : (size_t)expected_g.hdr_bytes * 8U) +
			 7U) /
			8U;
		memcpy(gbuf_ptr(&rx_prog_g), v->dma, hdr_dma);
		st = br_pl_rx_dec_begin(&dec, v->ptype, gbuf_ptr(&rx_prog_g), hdr_dma, rx_use,
					v->wh_state, v->uap, v->encrypted);
		CHECK(st == BR_PL_OK, "%s: stage0 begin failed st=%d", v->name, st);

		if (v->ptype == BR_DM3 && expected_g.uncoded_bytes > BR_DM3_MID_BYTES) {
			/* Stage 1: DM3 midpoint = 56 FEC blocks = 70 B; air bits 82..921 -> 116 DMA B */
			size_t mid_dma = (BR_DM3_MID_AIR_BIT + 7U) / 8U; /* 116 B */

			CHECK(mid_dma == 116U, "%s: mid_dma expected 116 got %zu", v->name, mid_dma);
			memcpy(gbuf_ptr(&rx_prog_g), v->dma, mid_dma);
			/* Confirm 1 byte short (115 B = 920 bits < 922) is rejected */
			st = br_pl_rx_dec_step(&dec, gbuf_ptr(&rx_prog_g), mid_dma - 1U, rx_use,
					       gbuf_ptr(&pl_seg_g), pl_use, BR_DM3_MID_BYTES);
			CHECK(st == BR_PL_ERR_BUF, "%s: short mid_dma should fail", v->name);

			st = br_pl_rx_dec_step(&dec, gbuf_ptr(&rx_prog_g), mid_dma, rx_use,
					       gbuf_ptr(&pl_seg_g), pl_use, BR_DM3_MID_BYTES);
			CHECK(st == BR_PL_OK, "%s: DM3 midpoint step failed st=%d", v->name, st);
			CHECK(dec.dec_bytes == 70U && dec.fec_done == 56U &&
			      dec.next_air_bit == 922U && (dec.next_air_bit % 8U) == 2U,
			      "%s: DM3 midpoint state mismatch dec=%u fec=%u bit=%u", v->name,
			      dec.dec_bytes, dec.fec_done, dec.next_air_bit);
			/* Midpoint already exposes 2 B header + 68 B body/ciphertext */
			CHECK(memcmp(gbuf_ptr(&pl_seg_g) + 2U, v->body, 68U) == 0,
			      "%s: DM3 midpoint first 68 B body mismatch", v->name);
		} else if (v->ptype == BR_DH3 && expected_g.uncoded_bytes > 130U) {
			/* Stage 1a: 66 B (2 B hdr + 64 B ciphertext -> air bit 610, 77 DMA B) */
			size_t mid1_dma = (BR_RX_PAYLOAD_BIT_OFF + 66U * 8U + 7U) / 8U;

			memcpy(gbuf_ptr(&rx_prog_g), v->dma, mid1_dma);
			st = br_pl_rx_dec_step(&dec, gbuf_ptr(&rx_prog_g), mid1_dma, rx_use,
					       gbuf_ptr(&pl_seg_g), pl_use, 66U);
			CHECK(st == BR_PL_OK && dec.next_air_bit == 610U,
			      "%s: DH3 mid1 failed st=%d bit=%u", v->name, st, dec.next_air_bit);

			/* Stage 1b: 130 B (2 B hdr + 128 B ciphertext -> air bit 1122, 141 DMA B) */
			size_t mid2_dma = (BR_RX_PAYLOAD_BIT_OFF + 130U * 8U + 7U) / 8U;

			memcpy(gbuf_ptr(&rx_prog_g), v->dma, mid2_dma);
			st = br_pl_rx_dec_step(&dec, gbuf_ptr(&rx_prog_g), mid2_dma, rx_use,
					       gbuf_ptr(&pl_seg_g), pl_use, 130U);
			CHECK(st == BR_PL_OK && dec.next_air_bit == 1122U,
			      "%s: DH3 mid2 failed st=%d bit=%u", v->name, st, dec.next_air_bit);
			CHECK(memcmp(gbuf_ptr(&pl_seg_g) + 2U, v->body, 128U) == 0,
			      "%s: DH3 mid2 first 128 B body mismatch", v->name);
		} else {
			/* 1-slot midpoint split: 10 B for DM1, 16 B for DH1 */
			uint16_t mid_b = br_ptype_has_fec23(v->ptype) ? 10U : 16U;

			memcpy(gbuf_ptr(&rx_prog_g), v->dma, v->dma_len);
			st = br_pl_rx_dec_step(&dec, gbuf_ptr(&rx_prog_g), v->dma_len, rx_use,
					       gbuf_ptr(&pl_seg_g), pl_use, mid_b);
			CHECK(st == BR_PL_OK, "%s: 1-slot midpoint failed st=%d", v->name, st);
		}

		/* Final stage: copy remaining DMA bytes and finish */
		memcpy(gbuf_ptr(&rx_prog_g), v->dma, v->dma_len);
		calc_crc = 0;
		rcv_crc = 0;
		st = br_pl_rx_dec_finish(&dec, gbuf_ptr(&rx_prog_g), v->dma_len, rx_use,
					 gbuf_ptr(&pl_seg_g), pl_use, &calc_crc, &rcv_crc);
		CHECK(st == BR_PL_OK && calc_crc == v->crc && rcv_crc == v->crc,
		      "%s: segmented finish failed st=%d crc=0x%04X/0x%04X", v->name, st, calc_crc,
		      rcv_crc);
		CHECK(memcmp(gbuf_ptr(&pl_seg_g), gbuf_ptr(&pl_whole_g), g.uncoded_bytes) == 0,
		      "%s: segmented vs whole payload mismatch", v->name);
		CHECK(gbuf_canaries_ok(&rx_prog_g) && gbuf_canaries_ok(&pl_seg_g),
		      "%s: segmented canary corrupted", v->name);

		printf("  [GOLDEN] %-13s type=%2u L=%3u M=%u DMA=%3uB (%4ub) CRC=0x%04X whole==seg OK\n",
		       v->name, v->ptype, v->body_len, v->encrypted ? 4U : 0U, (unsigned)v->dma_len,
		       v->dma_bits, calc_crc);
	}

	printf("[PASS] test_independent_golden_vectors (5 fixed spec-derived bitstreams)\n");
	return true;
}

/* ---------------- Test 3: Header Parse & Section 7 Length Boundaries ---------------- */
static bool test_hdr_parse_and_length_matrix(void)
{
	static const uint16_t s7_lengths[] = {
		0,   1,   15,  16,  17,  18,  27,  28,  31,  32,  63,
		64,  65,  95,  96,  120, 121, 122, 127, 128, 129, 143,
		144, 150, 151, 182, 183, 184, 255, 256, 512, 1023,
	};
	static const uint8_t types[4] = {BR_DM1, BR_DH1, BR_DM3, BR_DH3};
	uint8_t dummy_body[4] = {0x11, 0x22, 0x33, 0x44};

	for (size_t ti = 0; ti < 4; ti++) {
		uint8_t type = types[ti];
		uint8_t hdr_bytes = br_ptype_pl_hdr_bytes(type);
		uint16_t max_len = br_ptype_max_len(type);

		for (size_t li = 0; li < sizeof(s7_lengths) / sizeof(s7_lengths[0]); li++) {
			uint16_t len = s7_lengths[li];

			if (hdr_bytes == 1U && len > 31U) {
				continue; /* 1-byte header only has 5-bit LENGTH (0..31) */
			}

			/* Direct br_pl_hdr_parse test (with all RFU combinations for 2 B headers) */
			uint8_t max_rfu = (hdr_bytes == 2U) ? 7U : 0U;

			for (uint8_t rfu = 0; rfu <= max_rfu; rfu++) {
				uint8_t raw[2] = {0};
				struct br_pl_hdr h;

				if (hdr_bytes == 1U) {
					raw[0] = (uint8_t)(BR_BB_LLID_START | (1U << 2) |
							   ((len & 0x1FU) << 3));
				} else {
					uint16_t h16 = (uint16_t)(BR_BB_LLID_START | (1U << 2) |
								  ((len & 0x03FFU) << 3) |
								  ((uint16_t)rfu << 13));
					raw[0] = (uint8_t)(h16 & 0xFFU);
					raw[1] = (uint8_t)(h16 >> 8);
				}

				enum br_pl_status st = br_pl_hdr_parse(type, raw, hdr_bytes, &h);

				CHECK(h.raw_len == len,
				      "type=%u len=%u rfu=%u raw_len=%u", type, len, rfu,
				      h.raw_len);
				if (len <= max_len) {
					CHECK(st == BR_PL_OK && h.len == len,
					      "type=%u len=%u expected OK got st=%d", type, len,
					      st);
				} else {
					CHECK(st == BR_PL_ERR_LEN && h.len == 0U,
					      "type=%u len=%u expected ERR_LEN got st=%d len=%u",
					      type, len, st, h.len);
				}
			}

			/* Over-limit air-encoded header rejection (especially 256 != 0!) */
			if (len > max_len) {
				struct guarded_buf rx_g, pl_g;
				struct enc_opts o = {
					.type = type,
					.llid = BR_BB_LLID_CONT,
					.flow = 1U,
					.rfu3 = (hdr_bytes == 2U) ? 5U : 0U,
					.hdr_len_field = len,
					.body = dummy_body,
					.body_bytes = 0U, /* would look like valid L=0 if truncated! */
					.mic = NULL,
					.uap = 0x47U,
					.wh_state = br_wh_state_clk(0x1234U),
				};

				gbuf_init(&rx_g, 64U, 0x00);
				gbuf_init(&pl_g, 64U, 0xEE);
				size_t dma_len = encode_test_packet(&o, gbuf_ptr(&rx_g), 64U, NULL);
				struct br_pl_hdr h;
				enum br_pl_status st =
					br_pl_decode_rx(type, gbuf_ptr(&rx_g), dma_len, 64U,
							o.wh_state, o.uap, false, gbuf_ptr(&pl_g),
							64U, &h, NULL);

				CHECK(st == BR_PL_ERR_LEN && h.raw_len == len && h.len == 0U,
				      "air type=%u len=%u expected ERR_LEN got st=%d raw=%u", type,
				      len, st, h.raw_len);
				CHECK(gbuf_canaries_ok(&rx_g) && gbuf_canaries_ok(&pl_g),
				      "canary corrupted on over-limit len=%u", len);
			}
		}

		/* LLID rules: 0 invalid on all; 3 (LMP) valid on 1-slot, rejected on 3-slot */
		for (uint8_t llid = 0; llid < 4U; llid++) {
			uint8_t raw[2] = {0};
			struct br_pl_hdr h;

			raw[0] = (uint8_t)(llid | (1U << 2) | (4U << 3));
			raw[1] = 0U;
			enum br_pl_status st = br_pl_hdr_parse(type, raw, hdr_bytes, &h);
			bool expect_ok = (llid == BR_BB_LLID_CONT || llid == BR_BB_LLID_START) ||
					 (hdr_bytes == 1U && llid == BR_BB_LLID_LMP);

			if (expect_ok) {
				CHECK(st == BR_PL_OK && h.llid == llid,
				      "type=%u llid=%u expected OK got %d", type, llid, st);
			} else {
				CHECK(st == BR_PL_ERR_LLID,
				      "type=%u llid=%u expected ERR_LLID got %d", type, llid, st);
			}
		}
	}

	/* Unsupported packet types */
	static const uint8_t bad_types[] = {BR_NULL, BR_POLL, BR_FHS, BR_AUX1, BR_DM5, BR_DH5};
	uint8_t raw2[2] = {0x0E, 0x00};
	struct br_pl_hdr h;

	for (size_t i = 0; i < sizeof(bad_types); i++) {
		CHECK(br_pl_hdr_parse(bad_types[i], raw2, 2U, &h) == BR_PL_ERR_TYPE,
		      "unsupported type %u must return ERR_TYPE", bad_types[i]);
	}

	printf("[PASS] test_hdr_parse_and_length_matrix (1B/2B hdr, 256!=0, RFU mask, LLID rules)\n");
	return true;
}

/* ---------------- Test 4: Full Matrix Roundtrip (Whole vs Segmented) ---------------- */
static bool test_length_matrix_roundtrip_and_segmented(void)
{
	/* All Section 7 valid lengths + 2,3,4,5 to hit every U%10 in {0,2,4,6,8} */
	static const uint16_t valid_lens[] = {
		0,   1,   2,   3,   4,   5,   15,  16,  17,  27,  31,  32,  63,
		64,  65,  95,  96,  120, 121, 127, 128, 129, 143, 144, 150, 151,
		182, 183,
	};
	static const uint8_t types[4] = {BR_DM1, BR_DH1, BR_DM3, BR_DH3};
	static const uint32_t clks[3] = {0x00000000U, 0x0000007EU, 0x0FFFFFFCU};
	uint8_t body[183];
	uint8_t mic[4] = {0xDE, 0xAD, 0xBE, 0xEF};
	unsigned int cases = 0;

	for (size_t ti = 0; ti < 4; ti++) {
		uint8_t type = types[ti];
		uint16_t max_len = br_ptype_max_len(type);
		bool fec23 = br_ptype_has_fec23(type);

		for (size_t li = 0; li < sizeof(valid_lens) / sizeof(valid_lens[0]); li++) {
			uint16_t len = valid_lens[li];

			if (len > max_len) {
				continue;
			}
			for (int enc = 0; enc <= 1; enc++) {
				bool encrypted = (enc == 1);
				uint32_t clk = clks[(ti + li + (size_t)enc) % 3U];
				uint8_t uap = (uint8_t)(0x31U + ti * 19U + li * 7U + enc * 5U);
				uint8_t wh = br_wh_state_clk(clk);

				fill_pattern(body, len, 0x1000U + (uint32_t)type * 997U + len * 13U +
								(uint32_t)enc);

				struct br_pl_geom g;

				CHECK(br_pl_calc_geom(type, len, encrypted, &g), "geom fail");

				struct guarded_buf rx_g, pl_whole_g, pl_seg_g;
				size_t rx_use = (size_t)g.dma_bytes + BR_BB_GUARD_BYTES;
				size_t pl_use = (size_t)g.fec_out_bytes + BR_BB_GUARD_BYTES;

				gbuf_init(&rx_g, rx_use, 0x00);
				gbuf_init(&pl_whole_g, pl_use, 0xEE);
				gbuf_init(&pl_seg_g, pl_use, 0xDD);

				struct enc_opts o = {
					.type = type,
					.llid = (len == 0U) ? BR_BB_LLID_CONT : BR_BB_LLID_START,
					.flow = (uint8_t)((li ^ enc) & 1U),
					.rfu3 = (g.hdr_bytes == 2U) ? (uint8_t)(li & 7U) : 0U,
					.hdr_len_field = len,
					.body = body,
					.body_bytes = len,
					.mic = encrypted ? mic : NULL,
					.uap = uap,
					.wh_state = wh,
				};
				uint16_t exp_crc = 0;
				size_t dma_len =
					encode_test_packet(&o, gbuf_ptr(&rx_g), rx_use, &exp_crc);

				CHECK(dma_len == g.dma_bytes, "dma_len %zu != %u", dma_len,
				      g.dma_bytes);

				/* Whole-packet decode */
				struct br_pl_hdr hdr;
				enum br_pl_status st = br_pl_decode_rx(
					type, gbuf_ptr(&rx_g), g.dma_bytes, rx_use, wh, uap,
					encrypted, gbuf_ptr(&pl_whole_g), pl_use, &hdr, NULL);

				CHECK(st == BR_PL_OK && hdr.len == len && hdr.llid == o.llid &&
				      hdr.flow == o.flow,
				      "whole fail type=%u len=%u enc=%d st=%d", type, len, enc, st);
				if (len > 0U) {
					CHECK(memcmp(gbuf_ptr(&pl_whole_g) + g.hdr_bytes, body,
						     len) == 0,
					      "whole body mismatch");
				}
				if (encrypted) {
					CHECK(memcmp(gbuf_ptr(&pl_whole_g) + g.hdr_bytes + len, mic,
						     4U) == 0,
					      "whole mic mismatch");
				}

				/* Multi-segment decode */
				struct br_pl_rx_dec dec;
				uint16_t calc_crc = 0, rcv_crc = 0;

				st = br_pl_rx_dec_begin(&dec, type, gbuf_ptr(&rx_g), g.dma_bytes,
							rx_use, wh, uap, encrypted);
				CHECK(st == BR_PL_OK, "seg begin fail");

				if (fec23) {
					/* Step through multiple 5-byte aligned checkpoints including 70 B */
					static const uint16_t dm_splits[] = {5, 20, 35, 70, 105};

					for (size_t si = 0;
					     si < sizeof(dm_splits) / sizeof(dm_splits[0]); si++) {
						if (dm_splits[si] < g.uncoded_bytes) {
							st = br_pl_rx_dec_step(&dec,
									       gbuf_ptr(&rx_g),
									       g.dma_bytes, rx_use,
									       gbuf_ptr(&pl_seg_g),
									       pl_use,
									       dm_splits[si]);
							CHECK(st == BR_PL_OK,
							      "DM step %u fail st=%d",
							      dm_splits[si], st);
							if (dm_splits[si] == 70U) {
								CHECK(dec.fec_done == 56U &&
								      dec.next_air_bit == 922U,
								      "DM 70B air_bit=%u",
								      dec.next_air_bit);
							}
						}
					}
				} else {
					/* Arbitrary non-5-multiple splits for DH1/DH3 including 66 B & 130 B */
					static const uint16_t dh_splits[] = {2, 17, 66, 130, 171};

					for (size_t si = 0;
					     si < sizeof(dh_splits) / sizeof(dh_splits[0]); si++) {
						if (dh_splits[si] < g.uncoded_bytes) {
							st = br_pl_rx_dec_step(&dec,
									       gbuf_ptr(&rx_g),
									       g.dma_bytes, rx_use,
									       gbuf_ptr(&pl_seg_g),
									       pl_use,
									       dh_splits[si]);
							CHECK(st == BR_PL_OK,
							      "DH step %u fail st=%d",
							      dh_splits[si], st);
						}
					}
				}

				st = br_pl_rx_dec_finish(&dec, gbuf_ptr(&rx_g), g.dma_bytes, rx_use,
							 gbuf_ptr(&pl_seg_g), pl_use, &calc_crc,
							 &rcv_crc);
				CHECK(st == BR_PL_OK && calc_crc == exp_crc && rcv_crc == exp_crc,
				      "seg finish fail type=%u len=%u enc=%d st=%d", type, len, enc,
				      st);
				CHECK(memcmp(gbuf_ptr(&pl_seg_g), gbuf_ptr(&pl_whole_g),
					     g.uncoded_bytes) == 0,
				      "whole!=seg type=%u len=%u enc=%d", type, len, enc);
				CHECK(gbuf_canaries_ok(&rx_g) && gbuf_canaries_ok(&pl_whole_g) &&
				      gbuf_canaries_ok(&pl_seg_g),
				      "canary fail type=%u len=%u", type, len);
				cases++;
			}
		}
	}

	printf("[PASS] test_length_matrix_roundtrip_and_segmented (%u valid pkt/enc combinations)\n",
	       cases);
	return true;
}

/* ---------------- Test 5: DM3 2-Codeword Header & Single-Bit FEC Correction ---------------- */
static bool test_dm3_fec_header_and_single_bit_correction(void)
{
	/* Use independent golden dm3_enc_121 (206 B, 104 FEC codewords) */
	const struct golden_pkt_vec *v = &golden_vectors[0];
	struct br_pl_geom g;

	CHECK(strcmp(v->name, "dm3_enc_121") == 0, "expected golden[0] == dm3_enc_121");
	CHECK(br_pl_calc_geom(v->ptype, v->body_len, v->encrypted, &g), "geom fail");
	CHECK(g.fec_blocks == 104U && g.dma_bytes == 206U, "expected 104 blocks / 206 B");

	/* Prove naive raw 16-bit copy at bit 82 (without FEC) does NOT yield the DM3 header */
	uint8_t naive_hdr[8] = {0};
	uint8_t rx_copy[224] = {0};

	memcpy(rx_copy, v->dma, v->dma_len);
	br_bits_copy(naive_hdr, 0, rx_copy, BR_RX_PAYLOAD_BIT_OFF, 16U);
	br_whiten(naive_hdr, 0, 16U, v->wh_state, BR_PAYLOAD_WH_OFF);
	struct br_pl_hdr naive_parsed;
	enum br_pl_status naive_st = br_pl_hdr_parse(BR_DM3, naive_hdr, 2U, &naive_parsed);

	CHECK(naive_st != BR_PL_OK || naive_parsed.raw_len != 121U,
	      "naive un-FEC'd DM3 header unexpectedly matched L=121");

	/* 5a. Flip EVERY bit (0..14) in codeword 0 (bits 82..96) and codeword 1 (bits 97..111) */
	for (uint32_t blk = 0; blk < 2U; blk++) {
		for (uint32_t bit = 0; bit < 15U; bit++) {
			struct guarded_buf rx_g, pl_g;
			size_t rx_use = v->dma_len + BR_BB_GUARD_BYTES;
			size_t pl_use = g.fec_out_bytes + BR_BB_GUARD_BYTES;

			gbuf_init(&rx_g, rx_use, 0x00);
			memcpy(gbuf_ptr(&rx_g), v->dma, v->dma_len);
			flip_air_bit(gbuf_ptr(&rx_g), BR_RX_PAYLOAD_BIT_OFF + blk * 15U + bit);
			gbuf_init(&pl_g, pl_use, 0xEE);

			struct br_pl_hdr hdr;
			enum br_pl_status st = br_pl_decode_rx(
				v->ptype, gbuf_ptr(&rx_g), v->dma_len, rx_use, v->wh_state, v->uap,
				v->encrypted, gbuf_ptr(&pl_g), pl_use, &hdr, NULL);

			CHECK(st == BR_PL_OK && hdr.len == 121U && hdr.llid == v->llid,
			      "hdr single-bit flip blk=%u bit=%u failed st=%d", blk, bit, st);
			CHECK(memcmp(gbuf_ptr(&pl_g) + 2U, v->body, 121U) == 0 &&
			      memcmp(gbuf_ptr(&pl_g) + 2U + 121U, v->mic, 4U) == 0,
			      "hdr single-bit flip blk=%u bit=%u payload mismatch", blk, bit);
			CHECK(gbuf_canaries_ok(&rx_g) && gbuf_canaries_ok(&pl_g), "canary fail");
		}
	}

	/* 5b. Simultaneous 1-bit error in BOTH codeword 0 AND codeword 1 */
	{
		struct guarded_buf rx_g, pl_g;
		size_t rx_use = v->dma_len + BR_BB_GUARD_BYTES;
		size_t pl_use = g.fec_out_bytes + BR_BB_GUARD_BYTES;

		gbuf_init(&rx_g, rx_use, 0x00);
		memcpy(gbuf_ptr(&rx_g), v->dma, v->dma_len);
		flip_air_bit(gbuf_ptr(&rx_g), BR_RX_PAYLOAD_BIT_OFF + 3U);       /* blk 0 data bit */
		flip_air_bit(gbuf_ptr(&rx_g), BR_RX_PAYLOAD_BIT_OFF + 15U + 2U); /* blk 1 data bit */
		gbuf_init(&pl_g, pl_use, 0xEE);

		struct br_pl_hdr hdr;
		enum br_pl_status st = br_pl_decode_rx(v->ptype, gbuf_ptr(&rx_g), v->dma_len,
						       rx_use, v->wh_state, v->uap, v->encrypted,
						       gbuf_ptr(&pl_g), pl_use, &hdr, NULL);
		CHECK(st == BR_PL_OK && hdr.len == 121U &&
		      memcmp(gbuf_ptr(&pl_g) + 2U, v->body, 121U) == 0,
		      "dual-header-codeword 1-bit flip failed st=%d", st);
	}

	/* 5c. Flip 1 bit in EVERY ONE of the 104 codewords (whole + 56-blk segmented decode) */
	for (uint32_t blk = 0; blk < g.fec_blocks; blk++) {
		struct guarded_buf rx_g, pl_whole_g, pl_seg_g;
		size_t rx_use = v->dma_len + BR_BB_GUARD_BYTES;
		size_t pl_use = g.fec_out_bytes + BR_BB_GUARD_BYTES;
		uint32_t bit = (blk * 7U) % 15U;

		gbuf_init(&rx_g, rx_use, 0x00);
		memcpy(gbuf_ptr(&rx_g), v->dma, v->dma_len);
		flip_air_bit(gbuf_ptr(&rx_g), BR_RX_PAYLOAD_BIT_OFF + blk * 15U + bit);
		gbuf_init(&pl_whole_g, pl_use, 0xEE);
		gbuf_init(&pl_seg_g, pl_use, 0xDD);

		enum br_pl_status st1 = br_pl_decode_rx(v->ptype, gbuf_ptr(&rx_g), v->dma_len,
							rx_use, v->wh_state, v->uap, v->encrypted,
							gbuf_ptr(&pl_whole_g), pl_use, NULL, NULL);
		CHECK(st1 == BR_PL_OK, "whole 1-bit corr blk=%u failed st=%d", blk, st1);

		struct br_pl_rx_dec dec;
		enum br_pl_status st2 = br_pl_rx_dec_begin(&dec, v->ptype, gbuf_ptr(&rx_g),
							   v->dma_len, rx_use, v->wh_state, v->uap,
							   v->encrypted);
		CHECK(st2 == BR_PL_OK, "seg begin 1-bit corr blk=%u failed st=%d", blk, st2);
		st2 = br_pl_rx_dec_step(&dec, gbuf_ptr(&rx_g), v->dma_len, rx_use,
					gbuf_ptr(&pl_seg_g), pl_use, BR_DM3_MID_BYTES);
		CHECK(st2 == BR_PL_OK && dec.next_air_bit == 922U,
		      "seg mid 1-bit corr blk=%u failed st=%d", blk, st2);
		st2 = br_pl_rx_dec_finish(&dec, gbuf_ptr(&rx_g), v->dma_len, rx_use,
					  gbuf_ptr(&pl_seg_g), pl_use, NULL, NULL);
		CHECK(st2 == BR_PL_OK, "seg fin 1-bit corr blk=%u failed st=%d", blk, st2);
		CHECK(memcmp(gbuf_ptr(&pl_whole_g), gbuf_ptr(&pl_seg_g), g.uncoded_bytes) == 0 &&
		      memcmp(gbuf_ptr(&pl_seg_g) + 2U, v->body, 121U) == 0 &&
		      memcmp(gbuf_ptr(&pl_seg_g) + 123U, v->mic, 4U) == 0,
		      "1-bit corr blk=%u mismatch", blk);
		CHECK(gbuf_canaries_ok(&rx_g) && gbuf_canaries_ok(&pl_whole_g) &&
		      gbuf_canaries_ok(&pl_seg_g),
		      "canary fail blk=%u", blk);
	}

	printf("[PASS] test_dm3_fec_header_and_single_bit_correction (30 hdr flips + all 104 blocks)\n");
	return true;
}

/* ---------------- Test 6: Error Rejection (FEC / CRC / Bit Order / Pad Bits) ---------------- */
static bool test_error_rejection_and_pad_bits(void)
{
	const struct golden_pkt_vec *dm3 = &golden_vectors[0]; /* dm3_enc_121 */
	const struct golden_pkt_vec *dh3 = &golden_vectors[1]; /* dh3_enc_183 */
	struct br_pl_geom g_dm3, g_dh3;

	CHECK(br_pl_calc_geom(dm3->ptype, dm3->body_len, dm3->encrypted, &g_dm3), "dm3 geom");
	CHECK(br_pl_calc_geom(dh3->ptype, dh3->body_len, dh3->encrypted, &g_dh3), "dh3 geom");

	/* Bluetooth FEC 2/3 uses g(D) = (D+1)(D^4+D+1) = D^5+D^4+D^2+1 (d_min = 4, SEC-DED):
	 *  - Every 2-bit error in one codeword (all 105 pairs) is detected as uncorrectable (BR_PL_ERR_FEC).
	 *  - A 3-bit error in one codeword can alias to a single-bit syndrome (Hamming miscorrection,
	 *    fec_ok == true) and must be caught by CRC16 (BR_PL_ERR_CRC).
	 */
	uint32_t uncorr_a = 0, uncorr_b = 1;
	unsigned int two_bit_detected = 0;

	for (uint32_t a = 0; a < 15U; a++) {
		for (uint32_t b = a + 1U; b < 15U; b++) {
			uint8_t src[8] = {0}, dst[8] = {0};

			flip_air_bit(src, a);
			flip_air_bit(src, b);
			CHECK(!br_fec23_get(dst, src, 0, 1U),
			      "2-bit error (%u,%u) should be detected by SEC-DED FEC 2/3", a, b);
			two_bit_detected++;
		}
	}
	CHECK(two_bit_detected == 105U, "expected all 105 2-bit pairs detected");

	uint32_t alias_a = 0, alias_b = 0, alias_c = 0;
	bool found_alias3 = false;

	for (uint32_t a = 0; a < 15U && !found_alias3; a++) {
		for (uint32_t b = a + 1U; b < 15U && !found_alias3; b++) {
			for (uint32_t c = b + 1U; c < 15U && !found_alias3; c++) {
				uint8_t src[8] = {0}, dst[8] = {0};

				flip_air_bit(src, a);
				flip_air_bit(src, b);
				flip_air_bit(src, c);
				if (br_fec23_get(dst, src, 0, 1U) && (dst[0] != 0 || dst[1] != 0)) {
					alias_a = a;
					alias_b = b;
					alias_c = c;
					found_alias3 = true;
				}
			}
		}
	}
	CHECK(found_alias3, "could not find 3-bit Hamming miscorrection triple");

	/* 6a. Uncorrectable 2-bit FEC errors in header (blk 0, 1), seg1 (blk 20),
	 *     seg2 start (blk 56 at bit 922), and final block (blk 103).
	 */
	static const uint32_t test_blks[] = {0U, 1U, 20U, 56U, 103U};

	for (size_t i = 0; i < sizeof(test_blks) / sizeof(test_blks[0]); i++) {
		uint32_t blk = test_blks[i];
		struct guarded_buf rx_g, pl_g;
		size_t rx_use = dm3->dma_len + BR_BB_GUARD_BYTES;
		size_t pl_use = g_dm3.fec_out_bytes + BR_BB_GUARD_BYTES;

		gbuf_init(&rx_g, rx_use, 0x00);
		memcpy(gbuf_ptr(&rx_g), dm3->dma, dm3->dma_len);
		flip_air_bit(gbuf_ptr(&rx_g), BR_RX_PAYLOAD_BIT_OFF + blk * 15U + uncorr_a);
		flip_air_bit(gbuf_ptr(&rx_g), BR_RX_PAYLOAD_BIT_OFF + blk * 15U + uncorr_b);
		gbuf_init(&pl_g, pl_use, 0xEE);

		enum br_pl_status st = br_pl_decode_rx(dm3->ptype, gbuf_ptr(&rx_g), dm3->dma_len,
						       rx_use, dm3->wh_state, dm3->uap,
						       dm3->encrypted, gbuf_ptr(&pl_g), pl_use,
						       NULL, NULL);
		CHECK(st == BR_PL_ERR_FEC, "blk=%u uncorrectable expected ERR_FEC got %d", blk, st);

		/* Also verify segmented path rejects with ERR_FEC */
		if (blk >= 2U) {
			struct br_pl_rx_dec dec;

			st = br_pl_rx_dec_begin(&dec, dm3->ptype, gbuf_ptr(&rx_g), dm3->dma_len,
						rx_use, dm3->wh_state, dm3->uap, dm3->encrypted);
			CHECK(st == BR_PL_OK, "blk=%u seg begin expected OK got %d", blk, st);
			st = br_pl_rx_dec_step(&dec, gbuf_ptr(&rx_g), dm3->dma_len, rx_use,
					       gbuf_ptr(&pl_g), pl_use, BR_DM3_MID_BYTES);
			if (blk < BR_DM3_MID_FEC_BLOCKS) {
				CHECK(st == BR_PL_ERR_FEC,
				      "blk=%u seg1 expected ERR_FEC got %d", blk, st);
			} else {
				CHECK(st == BR_PL_OK, "blk=%u seg1 expected OK got %d", blk, st);
			}
			st = br_pl_rx_dec_finish(&dec, gbuf_ptr(&rx_g), dm3->dma_len, rx_use,
						 gbuf_ptr(&pl_g), pl_use, NULL, NULL);
			CHECK(st == BR_PL_ERR_FEC, "blk=%u seg finish expected ERR_FEC got %d", blk,
			      st);
		}
		CHECK(gbuf_canaries_ok(&rx_g) && gbuf_canaries_ok(&pl_g), "canary fail");
	}

	/* 6b. Aliased 3-bit FEC error in body codeword (blk 60): Hamming miscorrects -> CRC rejects */
	{
		struct guarded_buf rx_g, pl_g;
		size_t rx_use = dm3->dma_len + BR_BB_GUARD_BYTES;
		size_t pl_use = g_dm3.fec_out_bytes + BR_BB_GUARD_BYTES;

		gbuf_init(&rx_g, rx_use, 0x00);
		memcpy(gbuf_ptr(&rx_g), dm3->dma, dm3->dma_len);
		flip_air_bit(gbuf_ptr(&rx_g), BR_RX_PAYLOAD_BIT_OFF + 60U * 15U + alias_a);
		flip_air_bit(gbuf_ptr(&rx_g), BR_RX_PAYLOAD_BIT_OFF + 60U * 15U + alias_b);
		flip_air_bit(gbuf_ptr(&rx_g), BR_RX_PAYLOAD_BIT_OFF + 60U * 15U + alias_c);
		gbuf_init(&pl_g, pl_use, 0xEE);

		enum br_pl_status st = br_pl_decode_rx(dm3->ptype, gbuf_ptr(&rx_g), dm3->dma_len,
						       rx_use, dm3->wh_state, dm3->uap,
						       dm3->encrypted, gbuf_ptr(&pl_g), pl_use,
						       NULL, NULL);
		CHECK(st == BR_PL_ERR_CRC, "aliased 3-bit error expected ERR_CRC got %d", st);
	}

	/* 6c. DH3 single-bit errors in body, MIC, and CRC rejected with BR_PL_ERR_CRC */
	static const uint32_t dh3_err_bits[] = {
		BR_RX_PAYLOAD_BIT_OFF + 16U,               /* first body bit */
		BR_RX_PAYLOAD_BIT_OFF + 16U + 128U * 8U,   /* post-midpoint body bit */
		BR_RX_PAYLOAD_BIT_OFF + (2U + 183U) * 8U,  /* MIC bit */
		BR_RX_PAYLOAD_BIT_OFF + (2U + 187U) * 8U,  /* CRC MSB bit */
		BR_RX_PAYLOAD_BIT_OFF + (2U + 189U) * 8U - 1U, /* CRC LSB bit */
	};

	for (size_t i = 0; i < sizeof(dh3_err_bits) / sizeof(dh3_err_bits[0]); i++) {
		struct guarded_buf rx_g, pl_g;
		size_t rx_use = dh3->dma_len + BR_BB_GUARD_BYTES;
		size_t pl_use = g_dh3.fec_out_bytes + BR_BB_GUARD_BYTES;

		gbuf_init(&rx_g, rx_use, 0x00);
		memcpy(gbuf_ptr(&rx_g), dh3->dma, dh3->dma_len);
		flip_air_bit(gbuf_ptr(&rx_g), dh3_err_bits[i]);
		gbuf_init(&pl_g, pl_use, 0xEE);

		enum br_pl_status st = br_pl_decode_rx(dh3->ptype, gbuf_ptr(&rx_g), dh3->dma_len,
						       rx_use, dh3->wh_state, dh3->uap,
						       dh3->encrypted, gbuf_ptr(&pl_g), pl_use,
						       NULL, NULL);
		CHECK(st == BR_PL_ERR_CRC, "DH3 bit flip %zu expected ERR_CRC got %d", i, st);
	}

	/* 6d. Wrong UAP & wrong whitening state rejected */
	{
		uint8_t rx_buf[216] = {0}, pl_buf[200] = {0};

		memcpy(rx_buf, dh3->dma, dh3->dma_len);
		CHECK(br_pl_decode_rx(dh3->ptype, rx_buf, dh3->dma_len, sizeof(rx_buf),
				      dh3->wh_state, (uint8_t)(dh3->uap ^ 1U), dh3->encrypted,
				      pl_buf, sizeof(pl_buf), NULL, NULL) == BR_PL_ERR_CRC,
		      "wrong UAP must fail CRC");
		CHECK(br_pl_decode_rx(dh3->ptype, rx_buf, dh3->dma_len, sizeof(rx_buf),
				      (uint8_t)(dh3->wh_state ^ 1U), dh3->uap, dh3->encrypted,
				      pl_buf, sizeof(pl_buf), NULL, NULL) != BR_PL_OK,
		      "wrong wh_state must fail");
	}

	/* 6e. Wrong CRC bit order (LSB-first) and byte-swapped CRC rejected */
	for (int mode = 0; mode < 2; mode++) {
		uint8_t body[32];
		uint8_t rx_buf[128] = {0}, pl_buf[64] = {0};

		fill_pattern(body, sizeof(body), 0x7777U + (uint32_t)mode);
		struct enc_opts o = {
			.type = BR_DH3,
			.llid = BR_BB_LLID_START,
			.flow = 1U,
			.hdr_len_field = sizeof(body),
			.body = body,
			.body_bytes = sizeof(body),
			.uap = 0x47U,
			.wh_state = br_wh_state_clk(0x2222U),
			.lsb_first_crc = (mode == 0),
			.swap_crc_bytes = (mode == 1),
		};
		size_t dma_len = encode_test_packet(&o, rx_buf, sizeof(rx_buf), NULL);
		enum br_pl_status st = br_pl_decode_rx(BR_DH3, rx_buf, dma_len, sizeof(rx_buf),
						       o.wh_state, o.uap, false, pl_buf,
						       sizeof(pl_buf), NULL, NULL);
		CHECK(st == BR_PL_ERR_CRC, "bad CRC order mode=%d expected ERR_CRC got %d", mode,
		      st);
	}

	/* 6f. Non-zero tail pad bits in final FEC codeword MUST NOT be included in CRC16 */
	static const struct {
		uint16_t len;
		bool enc;
		uint16_t exp_pad_bits;
	} pad_cases[] = {
		{2U, false, 2U},   /* U=48  -> 5 blk = 50 b  (2 pad bits) */
		{3U, false, 4U},   /* U=56  -> 6 blk = 60 b  (4 pad bits) */
		{4U, false, 6U},   /* U=64  -> 7 blk = 70 b  (6 pad bits) */
		{121U, true, 8U},  /* U=1032 -> 104 blk = 1040 b (8 pad bits) */
	};

	for (size_t i = 0; i < sizeof(pad_cases) / sizeof(pad_cases[0]); i++) {
		uint8_t body[121];
		uint8_t mic[4] = {0xAA, 0xBB, 0xCC, 0xDD};
		struct br_pl_geom g;

		fill_pattern(body, pad_cases[i].len, 0x9999U + (uint32_t)i);
		CHECK(br_pl_calc_geom(BR_DM3, pad_cases[i].len, pad_cases[i].enc, &g), "pad geom");
		CHECK((g.fec_blocks * 10U - g.uncoded_bits) == pad_cases[i].exp_pad_bits,
		      "pad bit count mismatch");

		struct guarded_buf rx_g, pl_g;
		size_t rx_use = (size_t)g.dma_bytes + BR_BB_GUARD_BYTES;
		size_t pl_use = (size_t)g.fec_out_bytes + BR_BB_GUARD_BYTES;

		gbuf_init(&rx_g, rx_use, 0x00);
		gbuf_init(&pl_g, pl_use, 0xEE);

		struct enc_opts o = {
			.type = BR_DM3,
			.llid = BR_BB_LLID_START,
			.flow = 1U,
			.hdr_len_field = pad_cases[i].len,
			.body = body,
			.body_bytes = pad_cases[i].len,
			.mic = pad_cases[i].enc ? mic : NULL,
			.uap = 0x5DU,
			.wh_state = br_wh_state_clk(0x4444U),
			.fec_tail_pad = 0xFFU, /* set ALL trailing pad bits to 1 */
		};
		uint16_t exp_crc = 0;
		size_t dma_len = encode_test_packet(&o, gbuf_ptr(&rx_g), rx_use, &exp_crc);

		CHECK(dma_len == g.dma_bytes, "pad dma_len mismatch");

		struct br_pl_rx_dec dec;
		uint16_t calc_crc = 0, rcv_crc = 0;
		enum br_pl_status st = br_pl_rx_dec_begin(&dec, BR_DM3, gbuf_ptr(&rx_g),
							  g.dma_bytes, rx_use, o.wh_state, o.uap,
							  pad_cases[i].enc);
		CHECK(st == BR_PL_OK, "pad begin fail");
		if (g.uncoded_bytes > BR_DM3_MID_BYTES) {
			st = br_pl_rx_dec_step(&dec, gbuf_ptr(&rx_g), g.dma_bytes, rx_use,
					       gbuf_ptr(&pl_g), pl_use, BR_DM3_MID_BYTES);
			CHECK(st == BR_PL_OK, "pad mid fail");
		}
		st = br_pl_rx_dec_finish(&dec, gbuf_ptr(&rx_g), g.dma_bytes, rx_use,
					 gbuf_ptr(&pl_g), pl_use, &calc_crc, &rcv_crc);
		CHECK(st == BR_PL_OK && calc_crc == exp_crc && rcv_crc == exp_crc,
		      "non-zero FEC pad bits (%u) corrupted CRC! st=%d", pad_cases[i].exp_pad_bits,
		      st);
		CHECK(gbuf_canaries_ok(&rx_g) && gbuf_canaries_ok(&pl_g), "pad canary fail");
	}

	printf("[PASS] test_error_rejection_and_pad_bits (FEC/CRC/order/pad exclusion)\n");
	return true;
}

/* ---------------- Test 7: Guard-Zone Rejection & Tight Sentinel Bounds ---------------- */
static bool test_buffer_guards_and_invalid_splits(void)
{
	const struct golden_pkt_vec *dm3 = &golden_vectors[0]; /* 206 B */
	const struct golden_pkt_vec *dh3 = &golden_vectors[1]; /* 202 B */
	struct br_pl_geom g_dm3, g_dh3;

	CHECK(br_pl_calc_geom(dm3->ptype, dm3->body_len, dm3->encrypted, &g_dm3), "dm3 geom");
	CHECK(br_pl_calc_geom(dh3->ptype, dh3->body_len, dh3->encrypted, &g_dh3), "dh3 geom");

	/* 7a. Under-sized rx_avail_bytes and rx_buf_size rejected cleanly without OOB */
	{
		struct guarded_buf rx_g, pl_g;

		gbuf_init(&rx_g, dm3->dma_len + BR_BB_GUARD_BYTES, 0x00);
		memcpy(gbuf_ptr(&rx_g), dm3->dma, dm3->dma_len);
		gbuf_init(&pl_g, g_dm3.fec_out_bytes + BR_BB_GUARD_BYTES, 0xEE);

		/* Header needs 14 B avail & 16 B buf for DM3 */
		struct br_pl_hdr h;

		CHECK(br_pl_hdr_decode_rx(BR_DM3, gbuf_ptr(&rx_g), 13U, 16U, dm3->wh_state, &h) ==
			      BR_PL_ERR_BUF,
		      "DM3 hdr avail=13 must fail");
		CHECK(br_pl_hdr_decode_rx(BR_DM3, gbuf_ptr(&rx_g), 14U, 15U, dm3->wh_state, &h) ==
			      BR_PL_ERR_BUF,
		      "DM3 hdr buf=15 must fail");
		CHECK(br_pl_hdr_decode_rx(BR_DM3, gbuf_ptr(&rx_g), 14U, 16U, dm3->wh_state, &h) ==
			      BR_PL_OK,
		      "DM3 hdr avail=14 buf=16 must succeed");

		/* Full DM3 decode 1 byte short in rx_avail_bytes (205 < 206) */
		CHECK(br_pl_decode_rx(BR_DM3, gbuf_ptr(&rx_g), 205U, dm3->dma_len + 4U,
				      dm3->wh_state, dm3->uap, true, gbuf_ptr(&pl_g),
				      g_dm3.fec_out_bytes + 4U, NULL, NULL) == BR_PL_ERR_BUF,
		      "DM3 avail=205 must fail");

		/* Full DM3 decode with pl_buf_size missing guard (130 < 132 needed for put24) */
		CHECK(br_pl_decode_rx(BR_DM3, gbuf_ptr(&rx_g), 206U, dm3->dma_len + 4U,
				      dm3->wh_state, dm3->uap, true, gbuf_ptr(&pl_g), 130U, NULL,
				      NULL) == BR_PL_ERR_BUF,
		      "DM3 pl_buf_size=130 must fail");

		/* Non-multiple-of-5 intermediate split on DM3 rejected */
		struct br_pl_rx_dec dec;

		CHECK(br_pl_rx_dec_begin(&dec, BR_DM3, gbuf_ptr(&rx_g), 206U, dm3->dma_len + 4U,
					 dm3->wh_state, dm3->uap, true) == BR_PL_OK,
		      "begin ok");
		CHECK(br_pl_rx_dec_step(&dec, gbuf_ptr(&rx_g), 206U, dm3->dma_len + 4U,
					gbuf_ptr(&pl_g), g_dm3.fec_out_bytes + 4U,
					68U) == BR_PL_ERR_BUF,
		      "DM3 non-5-byte split 68 must fail");
		CHECK(gbuf_canaries_ok(&rx_g) && gbuf_canaries_ok(&pl_g), "canary fail");
	}

	/* 7b. Exact guard byte preservation check on DH3 202 B & DM3 206 B */
	{
		struct guarded_buf rx_g, pl_g;
		size_t rx_use = dh3->dma_len + BR_BB_GUARD_BYTES;
		size_t pl_use = g_dh3.fec_out_bytes + BR_BB_GUARD_BYTES;

		gbuf_init(&rx_g, rx_use, 0x77);
		memcpy(gbuf_ptr(&rx_g), dh3->dma, dh3->dma_len);
		gbuf_init(&pl_g, pl_use, 0x33);

		CHECK(br_pl_decode_rx(BR_DH3, gbuf_ptr(&rx_g), dh3->dma_len, rx_use, dh3->wh_state,
				      dh3->uap, true, gbuf_ptr(&pl_g), pl_use, NULL, NULL) ==
			      BR_PL_OK,
		      "DH3 tight guard decode failed");
		/* All 4 tail guard bytes in pl must retain their 0x33 fill value! */
		for (size_t i = g_dh3.uncoded_bytes; i < pl_use; i++) {
			CHECK(gbuf_ptr(&pl_g)[i] == 0x33U,
			      "DH3 tail guard byte %zu mutated: 0x%02X", i, gbuf_ptr(&pl_g)[i]);
		}
		CHECK(gbuf_canaries_ok(&rx_g) && gbuf_canaries_ok(&pl_g), "DH3 canary fail");
	}
	{
		struct guarded_buf rx_g, pl_g;
		size_t rx_use = dm3->dma_len + BR_BB_GUARD_BYTES;
		size_t pl_use = g_dm3.fec_out_bytes + BR_BB_GUARD_BYTES;

		gbuf_init(&rx_g, rx_use, 0x77);
		memcpy(gbuf_ptr(&rx_g), dm3->dma, dm3->dma_len);
		gbuf_init(&pl_g, pl_use, 0x33);

		CHECK(br_pl_decode_rx(BR_DM3, gbuf_ptr(&rx_g), dm3->dma_len, rx_use, dm3->wh_state,
				      dm3->uap, true, gbuf_ptr(&pl_g), pl_use, NULL, NULL) ==
			      BR_PL_OK,
		      "DM3 tight guard decode failed");
		/* All 4 tail guard bytes beyond fec_out_bytes (130..133) must stay 0x33! */
		for (size_t i = g_dm3.fec_out_bytes; i < pl_use; i++) {
			CHECK(gbuf_ptr(&pl_g)[i] == 0x33U,
			      "DM3 tail guard byte %zu mutated: 0x%02X", i, gbuf_ptr(&pl_g)[i]);
		}
		CHECK(gbuf_canaries_ok(&rx_g) && gbuf_canaries_ok(&pl_g), "DM3 canary fail");
	}

	printf("[PASS] test_buffer_guards_and_invalid_splits (tight bounds + guard preservation)\n");
	return true;
}

int main(void)
{
	br_bb_init();

	bool ok = true;

	ok = test_geometry_table() && ok;
	ok = test_independent_golden_vectors() && ok;
	ok = test_hdr_parse_and_length_matrix() && ok;
	ok = test_length_matrix_roundtrip_and_segmented() && ok;
	ok = test_dm3_fec_header_and_single_bit_correction() && ok;
	ok = test_error_rejection_and_pad_bits() && ok;
	ok = test_buffer_guards_and_invalid_splits() && ok;

	printf("\nD2 OFFLINE BASEBAND TEST SUMMARY: %u checks, %u failures -> %s\n", g_checks,
	       g_failures, (ok && g_failures == 0U) ? "ALL PASS" : "FAILED");
	return (ok && g_failures == 0U) ? 0 : 1;
}
