/*
 * SBC A2DP media callback validation, oversize/short accounting, and SBC frame
 * header inspection.
 */
#include "br_media.h"

#include <string.h>

#define SBC_SYNCWORD 0x9CU

void br_media_init(struct br_media_stats *st)
{
	if (st == NULL) {
		return;
	}
	memset(st, 0, sizeof(*st));
}

void br_media_reset_stream(struct br_media_stats *st)
{
	if (st == NULL) {
		return;
	}
	st->pkts = 0U;
	st->bytes = 0U;
	st->frames = 0U;
	st->lost = 0U;
	st->last_seq = 0U;
	st->have_seq = false;
	st->max_pkt_len = 0U;
	st->sbc_seen = false;
	st->sbc_bp_min = 0U;
	st->sbc_bp_max = 0U;
	st->sbc_bp_last = 0U;
	st->sbc_ch_mode = 0U;
	st->sbc_flen_last = 0U;
}

bool br_media_parse_sbc_hdr(const uint8_t *frame, size_t len, struct br_media_sbc_info *out)
{
	if (frame == NULL || out == NULL || len < 4U) {
		return false;
	}
	if (frame[0] != SBC_SYNCWORD) {
		return false;
	}

	uint8_t b1 = frame[1];
	uint8_t bp = frame[2];
	uint8_t blk_code = (b1 >> 4) & 0x03U;
	uint8_t ch_mode = (b1 >> 2) & 0x03U;
	uint8_t subbands = (b1 & 0x01U) ? 8U : 4U;
	uint8_t blocks = (uint8_t)(4U * (blk_code + 1U));
	uint32_t nchannels = (ch_mode == 0U) ? 1U : 2U;
	uint32_t bits;

	if (bp < 2U || bp > 250U) {
		return false;
	}

	switch (ch_mode) {
	case 0U: /* MONO */
	case 2U: /* STEREO */
		bits = (uint32_t)blocks * (uint32_t)bp;
		break;
	case 1U: /* DUAL_CHANNEL */
		bits = (uint32_t)blocks * 2U * (uint32_t)bp;
		break;
	default: /* 3 = JOINT_STEREO */
		bits = (uint32_t)subbands + (uint32_t)blocks * (uint32_t)bp;
		break;
	}

	uint32_t flen = 4U + (4U * (uint32_t)subbands * nchannels) / 8U + ((bits + 7U) / 8U);

	out->valid = true;
	out->ch_mode = ch_mode;
	out->subbands = subbands;
	out->blocks = blocks;
	out->bitpool = bp;
	out->frame_len = (uint16_t)flen;
	return true;
}

enum br_media_status br_media_ingest(struct br_media_stats *st, const uint8_t *data, size_t len,
				     uint16_t seq_num, uint32_t ts, size_t pkt_cap,
				     br_media_enqueue_fn enqueue_fn, void *ctx,
				     struct br_media_ingest_out *out)
{
	struct br_media_ingest_out local_out;

	memset(&local_out, 0, sizeof(local_out));

	if (st == NULL) {
		local_out.status = BR_MEDIA_DROP_SHORT;
		if (out != NULL) {
			*out = local_out;
		}
		return local_out.status;
	}

	/* Track RTP sequence continuity independent of local length/queue drops. */
	if (st->have_seq) {
		uint16_t seq_delta = (uint16_t)(seq_num - st->last_seq);

		if (seq_delta != 1U) {
			st->lost += (uint32_t)(uint16_t)(seq_delta - 1U);
			if (seq_delta > 1U && seq_delta < 0x8000U) {
				local_out.rtp_gap = true;
				local_out.rtp_gap_cnt = (uint16_t)(seq_delta - 1U);
			}
		}
	}
	st->last_seq = seq_num;
	st->have_seq = true;

	/* Validate length BEFORE touching data[0] (fixes 0-byte read hazard). */
	if (data == NULL || len < 2U) {
		st->short_drop++;
		local_out.status = BR_MEDIA_DROP_SHORT;
		if (out != NULL) {
			*out = local_out;
		}
		return local_out.status;
	}

	if (len > pkt_cap || len > UINT16_MAX) {
		st->oversize++;
		if (len > st->max_drop_len) {
			st->max_drop_len = (len > UINT16_MAX) ? UINT16_MAX : (uint16_t)len;
		}
		local_out.status = BR_MEDIA_DROP_OVERSIZE;
		if (out != NULL) {
			*out = local_out;
		}
		return local_out.status;
	}

	/* Safe to read SBC payload header (byte 0) and first SBC frame header (bytes 1..4). */
	uint8_t nframes = data[0] & 0x0fU;

	local_out.nframes = nframes;
	if ((uint16_t)len > st->max_pkt_len) {
		st->max_pkt_len = (uint16_t)len;
	}

	if (len >= 5U) {
		struct br_media_sbc_info info;

		if (br_media_parse_sbc_hdr(data + 1, len - 1U, &info)) {
			if (!st->sbc_seen) {
				st->sbc_bp_min = info.bitpool;
				st->sbc_bp_max = info.bitpool;
				st->sbc_seen = true;
			} else {
				if (info.bitpool < st->sbc_bp_min) {
					st->sbc_bp_min = info.bitpool;
				}
				if (info.bitpool > st->sbc_bp_max) {
					st->sbc_bp_max = info.bitpool;
				}
			}
			st->sbc_bp_last = info.bitpool;
			st->sbc_ch_mode = info.ch_mode;
			st->sbc_flen_last = info.frame_len;
		}
	}

	bool queued = (enqueue_fn != NULL) ? enqueue_fn(data, (uint16_t)len, seq_num, ts, ctx) : true;

	if (!queued) {
		st->qdrop++;
		local_out.status = BR_MEDIA_DROP_QFULL;
		if (out != NULL) {
			*out = local_out;
		}
		return local_out.status;
	}

	/* Count only packets actually delivered to the decode queue. */
	st->pkts++;
	st->bytes += (uint32_t)(len - 1U);
	st->frames += nframes;
	local_out.status = BR_MEDIA_OK;
	if (out != NULL) {
		*out = local_out;
	}
	return local_out.status;
}
