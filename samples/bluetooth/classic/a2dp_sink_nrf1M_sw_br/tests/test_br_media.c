/*
 * Offline unit tests for D7 (P3) SBC A2DP media callback capacity, oversize/short
 * accounting, queue-full vs RTP-gap separation, and SBC frame bitpool parsing.
 *
 * Links directly against production ../src/br_media.c.
 */
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "br_media.h"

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

#define L2CAP_HDR_SIZE 4U
#define ACL_RX_SIZE 1021U
#define L2CAP_RX_MTU (ACL_RX_SIZE - L2CAP_HDR_SIZE)
#define CAP_54L15 BR_MEDIA_SBC_CAP_FROM_MTU(L2CAP_RX_MTU)
#define CAP_52840 1000U

struct fake_queue {
	uint8_t guard_before[16];
	uint8_t last_buf[CAP_54L15];
	uint8_t guard_after[16];
	uint16_t last_len;
	uint16_t last_seq;
	uint32_t last_ts;
	uint32_t enq_calls;
	uint32_t enq_ok;
	bool fail_next;
};

static void fake_q_init(struct fake_queue *q)
{
	memset(q, 0, sizeof(*q));
	memset(q->guard_before, 0xA5, sizeof(q->guard_before));
	memset(q->guard_after, 0x5A, sizeof(q->guard_after));
}

static bool fake_q_guards_intact(const struct fake_queue *q)
{
	for (size_t i = 0; i < sizeof(q->guard_before); i++) {
		if (q->guard_before[i] != 0xA5U || q->guard_after[i] != 0x5AU) {
			return false;
		}
	}
	return true;
}

static bool fake_enqueue(const uint8_t *data, uint16_t len, uint16_t seq_num, uint32_t ts,
			 void *ctx)
{
	struct fake_queue *q = (struct fake_queue *)ctx;

	q->enq_calls++;
	if (q->fail_next) {
		return false;
	}
	if (len > sizeof(q->last_buf)) {
		return false;
	}
	memcpy(q->last_buf, data, len);
	q->last_len = len;
	q->last_seq = seq_num;
	q->last_ts = ts;
	q->enq_ok++;
	return true;
}

static void fill_sbc_pkt(uint8_t *buf, size_t total_len, uint8_t nframes, uint8_t fs_code,
			 uint8_t ch_mode, uint8_t bitpool)
{
	memset(buf, 0x33, total_len);
	buf[0] = nframes & 0x0fU;
	if (total_len >= 5U) {
		/* blocks=16 (code 3), alloc=loudness (0), subbands=8 (1) */
		buf[1] = 0x9CU;
		buf[2] = (uint8_t)((fs_code << 6) | (3U << 4) | ((ch_mode & 3U) << 2) | 0x01U);
		buf[3] = bitpool;
		buf[4] = 0x00U;
	}
}

static bool test_mtu_derivation(void)
{
	CHECK(L2CAP_RX_MTU == 1017U, "expected L2CAP_RX_MTU=1017, got %u", L2CAP_RX_MTU);
	CHECK(CAP_54L15 == 1005U, "expected 54L15 SBC callback ceiling=1005, got %u", CAP_54L15);
	CHECK(1U + 13U * 77U == 1002U, "bitpool-32 13-frame SBC packet must be 1002 B");
	CHECK(1002U <= CAP_54L15 && 1002U > CAP_52840, "1002 B must fit 54L15 but exceed 1000");
	return true;
}

static bool test_zero_and_short_lengths(void)
{
	struct br_media_stats st;
	struct br_media_ingest_out out;
	struct fake_queue q;
	uint8_t one_byte[1] = {0x05U};

	br_media_init(&st);
	fake_q_init(&q);

	/* Length 0 with NULL pointer must NOT dereference data[0], must drop as SHORT */
	CHECK(br_media_ingest(&st, NULL, 0U, 100U, 1000U, CAP_54L15, fake_enqueue, &q, &out) ==
		      BR_MEDIA_DROP_SHORT,
	      "len=0 must return DROP_SHORT");
	CHECK(st.short_drop == 1U && st.oversize == 0U && st.pkts == 0U && st.bytes == 0U &&
		      st.frames == 0U && st.lost == 0U && q.enq_calls == 0U,
	      "len=0 must not count as delivered or call enqueue");

	/* Length 1 (header only, no SBC payload) must also drop as SHORT */
	CHECK(br_media_ingest(&st, one_byte, 1U, 101U, 2000U, CAP_54L15, fake_enqueue, &q, &out) ==
		      BR_MEDIA_DROP_SHORT,
	      "len=1 must return DROP_SHORT");
	CHECK(st.short_drop == 2U && st.oversize == 0U && st.pkts == 0U && st.frames == 0U &&
		      st.lost == 0U && q.enq_calls == 0U,
	      "len=1 must not count as delivered or report RTP loss");
	CHECK(fake_q_guards_intact(&q), "queue guards corrupted");
	return true;
}

static bool test_length_boundaries_and_oversize(void)
{
	struct br_media_stats st54, st52;
	struct br_media_ingest_out out;
	struct fake_queue q;
	uint8_t pkt[1030];

	br_media_init(&st54);
	fake_q_init(&q);

	/* 1) Length 1000: valid on 54L15 */
	fill_sbc_pkt(pkt, 1000U, 12U, 2U, 3U, 24U);
	CHECK(br_media_ingest(&st54, pkt, 1000U, 10U, 100U, CAP_54L15, fake_enqueue, &q, &out) ==
		      BR_MEDIA_OK,
	      "len=1000 must succeed on 54L15");
	CHECK(st54.pkts == 1U && st54.bytes == 999U && st54.frames == 12U && st54.oversize == 0U &&
		      st54.sbc_bp_last == 24U && st54.sbc_flen_last == 61U &&
		      st54.max_pkt_len == 1000U,
	      "len=1000 stats mismatch");

	/* 2) Length 1002 (bitpool 32, 1 + 13*77): valid on 54L15 */
	fill_sbc_pkt(pkt, 1002U, 13U, 3U, 3U, 32U);
	CHECK(br_media_ingest(&st54, pkt, 1002U, 11U, 200U, CAP_54L15, fake_enqueue, &q, &out) ==
		      BR_MEDIA_OK,
	      "len=1002 must succeed on 54L15");
	CHECK(st54.pkts == 2U && st54.bytes == 999U + 1001U && st54.frames == 25U &&
		      st54.oversize == 0U && st54.sbc_bp_min == 24U && st54.sbc_bp_max == 32U &&
		      st54.sbc_flen_last == 77U && st54.max_pkt_len == 1002U,
	      "len=1002 stats mismatch");

	/* 3) Length 1005 (exact 54L15 MTU ceiling): valid */
	fill_sbc_pkt(pkt, 1005U, 13U, 3U, 3U, 32U);
	CHECK(br_media_ingest(&st54, pkt, 1005U, 12U, 300U, CAP_54L15, fake_enqueue, &q, &out) ==
		      BR_MEDIA_OK,
	      "len=1005 must succeed on 54L15");
	CHECK(st54.pkts == 3U && st54.bytes == 999U + 1001U + 1004U && st54.frames == 38U &&
		      st54.oversize == 0U && st54.max_pkt_len == 1005U && q.last_len == 1005U,
	      "len=1005 stats mismatch");
	CHECK(fake_q_guards_intact(&q), "guards corrupted at exact cap=1005");

	/* 4) Length 1006, 1009, 1021 (> cap=1005): rejected as OVERSIZE, never counted as pkts/frames */
	uint32_t pkts_before = st54.pkts;
	uint32_t bytes_before = st54.bytes;
	uint32_t frames_before = st54.frames;
	uint32_t enq_before = q.enq_calls;

	fill_sbc_pkt(pkt, 1006U, 13U, 3U, 3U, 32U);
	CHECK(br_media_ingest(&st54, pkt, 1006U, 13U, 400U, CAP_54L15, fake_enqueue, &q, &out) ==
		      BR_MEDIA_DROP_OVERSIZE,
	      "len=1006 must return DROP_OVERSIZE");
	CHECK(br_media_ingest(&st54, pkt, 1009U, 14U, 500U, CAP_54L15, fake_enqueue, &q, &out) ==
		      BR_MEDIA_DROP_OVERSIZE,
	      "len=1009 must return DROP_OVERSIZE");
	CHECK(br_media_ingest(&st54, pkt, 1021U, 15U, 600U, CAP_54L15, fake_enqueue, &q, &out) ==
		      BR_MEDIA_DROP_OVERSIZE,
	      "len=1021 must return DROP_OVERSIZE");

	CHECK(st54.oversize == 3U && st54.max_drop_len == 1021U && st54.lost == 0U &&
		      st54.pkts == pkts_before && st54.bytes == bytes_before &&
		      st54.frames == frames_before && q.enq_calls == enq_before,
	      "oversize packets must not inflate pkts/bytes/frames or trigger enqueue or RTP lost");
	CHECK(fake_q_guards_intact(&q), "guards corrupted after oversize attempts");

	/* Next valid packet with seq 16 must NOT show false RTP loss */
	fill_sbc_pkt(pkt, 329U, 8U, 3U, 3U, 14U);
	CHECK(br_media_ingest(&st54, pkt, 329U, 16U, 700U, CAP_54L15, fake_enqueue, &q, &out) ==
		      BR_MEDIA_OK,
	      "valid packet after oversize must succeed");
	CHECK(st54.lost == 0U && st54.pkts == pkts_before + 1U && st54.sbc_bp_min == 14U &&
		      st54.sbc_bp_last == 14U && st54.sbc_flen_last == 41U,
	      "post-oversize continuity/bitpool mismatch");

	/* 5) Contrast old cap=1000 vs 1002 B: cap=1000 catches 1002 B as OVERSIZE */
	br_media_init(&st52);
	fill_sbc_pkt(pkt, 1002U, 13U, 3U, 3U, 32U);
	CHECK(br_media_ingest(&st52, pkt, 1002U, 1U, 10U, CAP_52840, fake_enqueue, &q, &out) ==
		      BR_MEDIA_DROP_OVERSIZE,
	      "len=1002 must be oversize under cap=1000");
	CHECK(st52.oversize == 1U && st52.pkts == 0U && st52.frames == 0U &&
		      st52.max_drop_len == 1002U,
	      "cap=1000 oversize accounting mismatch");

	return true;
}

static bool test_qfull_vs_rtp_gap_and_wrap(void)
{
	struct br_media_stats st;
	struct br_media_ingest_out out;
	struct fake_queue q;
	uint8_t pkt[361];

	br_media_init(&st);
	fake_q_init(&q);
	fill_sbc_pkt(pkt, sizeof(pkt), 8U, 3U, 3U, 16U);

	/* Start near uint16 wraparound */
	CHECK(br_media_ingest(&st, pkt, sizeof(pkt), 0xFFFEU, 100U, CAP_54L15, fake_enqueue, &q,
			      &out) == BR_MEDIA_OK,
	      "first pkt failed");
	CHECK(st.lost == 0U && !out.rtp_gap, "unexpected gap on first pkt");

	/* Queue full on 0xFFFF: qdrop increments, lost stays 0, pkts does not inflate */
	q.fail_next = true;
	CHECK(br_media_ingest(&st, pkt, sizeof(pkt), 0xFFFFU, 200U, CAP_54L15, fake_enqueue, &q,
			      &out) == BR_MEDIA_DROP_QFULL,
	      "expected DROP_QFULL");
	CHECK(st.qdrop == 1U && st.oversize == 0U && st.lost == 0U && st.pkts == 1U,
	      "qdrop must be isolated from lost/oversize and not count as delivered");

	/* Normal wraparound 0xFFFF -> 0x0000: no RTP loss */
	q.fail_next = false;
	CHECK(br_media_ingest(&st, pkt, sizeof(pkt), 0x0000U, 300U, CAP_54L15, fake_enqueue, &q,
			      &out) == BR_MEDIA_OK,
	      "wraparound 0x0000 failed");
	CHECK(st.lost == 0U && !out.rtp_gap && st.pkts == 2U, "false loss on wraparound");

	/* Air gap 0x0000 -> 0x0003: 2 packets lost over air, qdrop still 1 */
	CHECK(br_media_ingest(&st, pkt, sizeof(pkt), 0x0003U, 600U, CAP_54L15, fake_enqueue, &q,
			      &out) == BR_MEDIA_OK,
	      "post-gap pkt failed");
	CHECK(st.lost == 2U && out.rtp_gap && out.rtp_gap_cnt == 2U && st.qdrop == 1U &&
		      st.oversize == 0U,
	      "air RTP gap mismatch");

	/* Stream reset clears per-stream counters but preserves cumulative oversize/qdrop/short */
	uint8_t big[1010];
	fill_sbc_pkt(big, sizeof(big), 13U, 3U, 3U, 32U);
	CHECK(br_media_ingest(&st, big, sizeof(big), 0x0004U, 700U, CAP_54L15, fake_enqueue, &q,
			      &out) == BR_MEDIA_DROP_OVERSIZE,
	      "expected oversize before reset");
	br_media_reset_stream(&st);
	CHECK(st.pkts == 0U && st.lost == 0U && !st.have_seq && !st.sbc_seen &&
		      st.max_pkt_len == 0U,
	      "stream fields must reset");
	CHECK(st.oversize == 1U && st.qdrop == 1U, "cumulative error counters must persist");
	return true;
}

static bool test_sbc_frame_length_table(void)
{
	struct br_media_sbc_info info;
	uint8_t hdr[4];

	/* Joint Stereo, 8 subbands, 16 blocks: 13 + 2*bp */
	const uint8_t bps[] = {14U, 16U, 24U, 32U};
	const uint16_t exp[] = {41U, 45U, 61U, 77U};

	for (size_t i = 0; i < sizeof(bps) / sizeof(bps[0]); i++) {
		hdr[0] = 0x9CU;
		hdr[1] = (uint8_t)((3U << 6) | (3U << 4) | (3U << 2) | 0x01U);
		hdr[2] = bps[i];
		hdr[3] = 0x00U;
		CHECK(br_media_parse_sbc_hdr(hdr, sizeof(hdr), &info), "parse bp=%u failed",
		      bps[i]);
		CHECK(info.bitpool == bps[i] && info.frame_len == exp[i] && info.ch_mode == 3U &&
			      info.subbands == 8U && info.blocks == 16U,
		      "bp=%u expected flen=%u got %u", bps[i], exp[i], info.frame_len);
	}

	/* Stereo (mode 2), 8 subbands, 16 blocks, bp=32: 4 + 8 + 64 = 76 B */
	hdr[1] = (uint8_t)((2U << 6) | (3U << 4) | (2U << 2) | 0x01U);
	hdr[2] = 32U;
	CHECK(br_media_parse_sbc_hdr(hdr, sizeof(hdr), &info) && info.frame_len == 76U,
	      "stereo bp=32 expected 76 got %u", info.frame_len);

	/* Mono (mode 0), 8 subbands, 16 blocks, bp=14: 4 + 4 + 28 = 36 B */
	hdr[1] = (uint8_t)((2U << 6) | (3U << 4) | (0U << 2) | 0x01U);
	hdr[2] = 14U;
	CHECK(br_media_parse_sbc_hdr(hdr, sizeof(hdr), &info) && info.frame_len == 36U,
	      "mono bp=14 expected 36 got %u", info.frame_len);

	/* Bad syncword rejected */
	hdr[0] = 0x00U;
	CHECK(!br_media_parse_sbc_hdr(hdr, sizeof(hdr), &info), "bad syncword must fail");
	return true;
}

static bool test_dh3_fragmented_reassembly_to_media_cb(void)
{
	/* Verify 183 B DH3 START + CONT fragments + short tail reassemble cleanly into
	 * a 1002 B bitpool-32 media payload (after 4 B L2CAP + 12 B AVDTP RTP header = 1018 B
	 * total ACL payload -> 5 * 183 + 103 = 1018 B) and a single-fragment short SDU.
	 */
	const size_t total_acl = L2CAP_HDR_SIZE + BR_AVDTP_BASIC_MEDIA_HDR_LEN + 1002U;
	uint8_t acl_buf[1024];
	size_t off = 0U;
	size_t frags = 0U;

	CHECK(total_acl == 1018U && total_acl <= ACL_RX_SIZE, "expected 1018 B ACL PDU");
	memset(acl_buf, 0, sizeof(acl_buf));
	/* Write 4 B L2CAP header (len = 1014, CID = 0x0041) + 12 B RTP + 1002 B SBC */
	acl_buf[0] = (uint8_t)(1014U & 0xFFU);
	acl_buf[1] = (uint8_t)(1014U >> 8);
	acl_buf[2] = 0x41U;
	acl_buf[3] = 0x00U;
	fill_sbc_pkt(acl_buf + 16U, 1002U, 13U, 3U, 3U, 32U);

	/* Slice into 183 B DH3 air fragments and reassemble */
	uint8_t reasm[ACL_RX_SIZE];

	while (off < total_acl) {
		size_t chunk = (total_acl - off > 183U) ? 183U : (total_acl - off);

		memcpy(reasm + off, acl_buf + off, chunk);
		off += chunk;
		frags++;
	}
	CHECK(frags == 6U && off == 1018U, "expected 5x183 + 1x103 = 6 DH3 fragments");

	uint16_t l2cap_len = (uint16_t)reasm[0] | ((uint16_t)reasm[1] << 8);
	size_t media_len = l2cap_len - BR_AVDTP_BASIC_MEDIA_HDR_LEN;
	struct br_media_stats st;
	struct br_media_ingest_out out;
	struct fake_queue q;

	br_media_init(&st);
	fake_q_init(&q);
	CHECK(media_len == 1002U, "reassembled media_len mismatch");
	CHECK(br_media_ingest(&st, reasm + 16U, media_len, 1U, 128U, CAP_54L15, fake_enqueue, &q,
			      &out) == BR_MEDIA_OK,
	      "reassembled 1002 B media pkt failed");
	CHECK(st.pkts == 1U && st.frames == 13U && st.sbc_bp_last == 32U &&
		      st.sbc_flen_last == 77U && st.oversize == 0U,
	      "reassembled 1002 B stats mismatch");

	/* Short SDU (e.g. 1-frame bp=14 = 42 B media + 16 B hdrs = 58 B) completes in 1 DH3 frag */
	uint8_t short_pkt[42];
	fill_sbc_pkt(short_pkt, sizeof(short_pkt), 1U, 3U, 3U, 14U);
	CHECK(br_media_ingest(&st, short_pkt, sizeof(short_pkt), 2U, 256U, CAP_54L15, fake_enqueue,
			      &q, &out) == BR_MEDIA_OK,
	      "single-frag short SDU failed");
	CHECK(st.pkts == 2U && st.frames == 14U && st.sbc_bp_last == 14U &&
		      st.sbc_flen_last == 41U && st.lost == 0U,
	      "single-frag short SDU stats mismatch");
	return true;
}

int main(void)
{
	bool ok = true;

	ok &= test_mtu_derivation();
	ok &= test_zero_and_short_lengths();
	ok &= test_length_boundaries_and_oversize();
	ok &= test_qfull_vs_rtp_gap_and_wrap();
	ok &= test_sbc_frame_length_table();
	ok &= test_dh3_fragmented_reassembly_to_media_cb();

	printf("test_br_media: %s (%u checks, %u failures)\n", ok ? "PASS" : "FAIL", g_checks,
	       g_failures);
	return ok ? 0 : 1;
}
