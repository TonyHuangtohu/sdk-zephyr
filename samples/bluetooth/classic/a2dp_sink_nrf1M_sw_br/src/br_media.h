/*
 * SBC A2DP media callback validation, oversize/short accounting, and SBC frame
 * header inspection. Pure C with no Zephyr dependencies so production logic is
 * verified directly by offline host unit tests.
 */
#ifndef BR_MEDIA_H_
#define BR_MEDIA_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Basic AVDTP RTP media header stripped before A2DP stream recv callback. */
#define BR_AVDTP_BASIC_MEDIA_HDR_LEN 12U

/* Derive SBC media callback payload ceiling from L2CAP RX MTU. */
#define BR_MEDIA_SBC_CAP_FROM_MTU(l2cap_rx_mtu) ((l2cap_rx_mtu) - BR_AVDTP_BASIC_MEDIA_HDR_LEN)

enum br_media_status {
	BR_MEDIA_OK = 0,
	BR_MEDIA_DROP_SHORT,
	BR_MEDIA_DROP_OVERSIZE,
	BR_MEDIA_DROP_QFULL,
};

struct br_media_sbc_info {
	bool valid;
	uint8_t ch_mode;   /* 0=mono, 1=dual, 2=stereo, 3=joint */
	uint8_t subbands;  /* 4 or 8 */
	uint8_t blocks;    /* 4, 8, 12, or 16 */
	uint8_t bitpool;
	uint16_t frame_len;
};

struct br_media_stats {
	/* Per-stream media counters (reset on stream start) */
	uint32_t pkts;
	uint32_t bytes;
	uint32_t frames;
	uint32_t lost;
	uint16_t last_seq;
	bool have_seq;
	uint16_t max_pkt_len;
	bool sbc_seen;
	uint8_t sbc_bp_min;
	uint8_t sbc_bp_max;
	uint8_t sbc_bp_last;
	uint8_t sbc_ch_mode;
	uint16_t sbc_flen_last;

	/* Cumulative error counters (preserved across stream restarts) */
	uint32_t oversize;
	uint32_t short_drop;
	uint32_t qdrop;
	uint16_t max_drop_len;
};

struct br_media_ingest_out {
	enum br_media_status status;
	uint8_t nframes;
	bool rtp_gap;
	uint16_t rtp_gap_cnt;
};

typedef bool (*br_media_enqueue_fn)(const uint8_t *data, uint16_t len, uint16_t seq_num,
				    uint32_t ts, void *ctx);

void br_media_init(struct br_media_stats *st);
void br_media_reset_stream(struct br_media_stats *st);

bool br_media_parse_sbc_hdr(const uint8_t *frame, size_t len, struct br_media_sbc_info *out);

/*
 * Validate incoming A2DP SBC media callback buffer before reading its payload
 * header, track RTP sequence continuity separately from local drops, inspect
 * actual SBC frame bitpool, and invoke enqueue_fn only for valid lengths.
 *
 * Rejected (short / oversize) packets are NEVER counted in pkts/bytes/frames,
 * so received RTP packets cannot mask packets that were not sent to decoding.
 */
enum br_media_status br_media_ingest(struct br_media_stats *st, const uint8_t *data, size_t len,
				     uint16_t seq_num, uint32_t ts, size_t pkt_cap,
				     br_media_enqueue_fn enqueue_fn, void *ctx,
				     struct br_media_ingest_out *out);

#endif /* BR_MEDIA_H_ */
