/*
 * Bluetooth BR baseband primitives (sync word, hop selection, HEC/CRC,
 * whitening, FEC) for the software BR/EDR controller on nRF52840.
 */
#ifndef BR_BB_H_
#define BR_BB_H_

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#define BR_GIAC_LAP 0x9E8B33u

/* Air/DMA baseband layout constants (bits after the 40-bit HW address in rxbuf):
 * 24 remaining sync word bits + 4 trailer bits + 54 FEC 1/3 packet header bits = 82.
 */
#define BR_RX_PAYLOAD_BIT_OFF 82U
#define BR_PAYLOAD_WH_OFF     18U
#define BR_BB_GUARD_BYTES     4U

/* Candidate DM3 midpoint: 56 FEC 2/3 blocks = 840 air bits -> 560 data bits = 70 B
 * (2 B payload header + 68 B body/ciphertext). Next air bit is 82 + 840 = 922
 * (bit-addressed, 922 % 8 == 2).
 */
#define BR_DM3_MID_FEC_BLOCKS 56U
#define BR_DM3_MID_BYTES      70U
#define BR_DM3_MID_AIR_BIT    (BR_RX_PAYLOAD_BIT_OFF + BR_DM3_MID_FEC_BLOCKS * 15U)

/* High-load DM3 (112..121 B) midpoint: 80 FEC 2/3 blocks = 1200 air bits -> 800 data bits =
 * 100 B (2 B payload header + 98 B ciphertext -> 96 B = 6 AES blocks at midpoint, leaving only
 * <= 24 FEC blocks and <= 2 AES blocks at packet end). Next air bit is 82 + 1200 = 1282 (161 B
 * -> BCC 1290).
 */
#define BR_DM3_MID_HI_FEC_BLOCKS 80U
#define BR_DM3_MID_HI_BYTES      100U
#define BR_DM3_MID_HI_AIR_BIT    (BR_RX_PAYLOAD_BIT_OFF + BR_DM3_MID_HI_FEC_BLOCKS * 15U)

/* Payload header LLID values (Core Vol 2 Part B 6.6.2) */
#define BR_BB_LLID_UNDEF 0U
#define BR_BB_LLID_CONT  1U
#define BR_BB_LLID_START 2U
#define BR_BB_LLID_LMP   3U

/* bit stream helpers: LSB first inside each byte == radio air order */
void br_bits_put(uint8_t *buf, uint32_t *pos, uint32_t val, unsigned int n);
uint32_t br_bits_get(const uint8_t *buf, uint32_t pos, unsigned int n);

/* access code sync word, bit 0 is transmitted first */
uint64_t br_syncword(uint32_t lap);

/* hop selection kernel */
struct br_hop_ctx {
	uint8_t a, b, c, e;
	uint16_t d;
	/* AFH: afh_n == 79 means disabled */
	uint8_t afh_n;
	uint8_t afh_used[79];
	uint8_t afh_tab[79];
};
/* uap is only the lower 4 bits relevant (address bits 27..24) */
void br_hop_init(struct br_hop_ctx *h, uint32_t lap, uint8_t uap);
/* RF channel index (0..78 => 2402+k MHz) for scan/page/inquiry hopping */
uint8_t br_hop_basic(const struct br_hop_ctx *h, uint8_t x, uint8_t y1);
/* RF channel for the connection state, clk = CLK27-0 of the piconet */
uint8_t br_hop_conn(const struct br_hop_ctx *h, uint32_t clk);
/* map: 10 byte AFH channel map (bit set = used) */
void br_hop_set_afh(struct br_hop_ctx *h, const uint8_t *map10);

/* HEC / CRC16: computed over bits in air order */
uint8_t br_hec(uint32_t hdr10, uint8_t uap);
uint16_t br_crc16(const uint8_t *buf, uint32_t nbits, uint8_t uap);
/* whitening: st is the 7 bit LFSR state, see br_wh_state_*(); off = number of
 * bits already whitened earlier in the same packet. */
uint8_t br_wh_state_clk(uint32_t clk);
uint8_t br_wh_state_x(uint8_t x);
void br_whiten(uint8_t *buf, uint32_t pos, uint32_t nbits, uint8_t st, uint32_t off);
void br_fec13_put(uint8_t *dst, uint32_t *dpos, const uint8_t *src, uint32_t spos, uint32_t nbits);
void br_fec23_put(uint8_t *dst, uint32_t *dpos, const uint8_t *src, uint32_t nbits);
uint32_t br_fec13_get(const uint8_t *src, uint32_t spos, unsigned int nbits);

void br_bits_copy(uint8_t *dst, uint32_t dpos, const uint8_t *src, uint32_t spos, uint32_t nbits);
bool br_fec23_get(uint8_t *dst, const uint8_t *src, uint32_t spos, uint32_t nblocks);

enum br_ptype {
	BR_NULL = 0, BR_POLL = 1, BR_FHS = 2, BR_DM1 = 3, BR_DH1 = 4,
	BR_AUX1 = 9, BR_DM3 = 10, BR_DH3 = 11, BR_DM5 = 14, BR_DH5 = 15,
};

enum br_pl_status {
	BR_PL_OK = 0,
	BR_PL_ERR_TYPE, /* unsupported packet type (not DM1/DH1/DM3/DH3) */
	BR_PL_ERR_FEC,  /* uncorrectable FEC 2/3 codeword within packet bounds */
	BR_PL_ERR_LEN,  /* parsed 5-bit/10-bit LENGTH exceeds packet type limit */
	BR_PL_ERR_LLID, /* invalid LLID (0, or LMP LLID=3 on 3-slot DM3/DH3) */
	BR_PL_ERR_CRC,  /* CRC16 mismatch */
	BR_PL_ERR_BUF,  /* caller buffer too small or invalid split/arguments */
};

struct br_pl_hdr {
	uint8_t llid;      /* 2-bit LLID */
	uint8_t flow;      /* 1-bit FLOW */
	uint8_t hdr_bytes; /* 1 (DM1/DH1) or 2 (DM3/DH3) */
	uint8_t len;       /* validated body length (narrowed only after 16-bit check) */
	uint16_t raw_len;  /* unnarrowed 5-bit or 10-bit LENGTH from payload header */
};

struct br_pl_geom {
	uint8_t hdr_bytes;      /* 1 or 2 */
	uint8_t mic_bytes;      /* 0 or 4 */
	uint16_t body_len;      /* plaintext/ciphertext length L (excludes MIC) */
	uint16_t uncoded_bytes; /* hdr_bytes + body_len + mic_bytes + 2 (CRC16) */
	uint16_t uncoded_bits;  /* U = 8 * uncoded_bytes */
	uint16_t fec_blocks;    /* ceil(U / 10) for DM1/DM3, else 0 */
	uint16_t fec_out_bytes; /* ceil(fec_blocks * 10 / 8) for DM1/DM3, else uncoded_bytes */
	uint16_t air_pl_bits;   /* C = fec_blocks * 15 for DM1/DM3, else U */
	uint16_t dma_bits;      /* 82 + C */
	uint16_t dma_bytes;     /* ceil(dma_bits / 8) */
	uint16_t bcc_end;       /* dma_bytes * 8 + 2 */
	uint16_t full_air_bits; /* 126 + C (= full BR air duration in us) */
};

struct br_pl_rx_dec {
	uint8_t type;
	uint8_t wh_state;
	uint8_t uap;
	bool encrypted;
	bool fec_ok;
	struct br_pl_hdr hdr;
	struct br_pl_geom geom;
	uint16_t dec_bytes;    /* decoded & dewhitened complete bytes in pl[0..dec_bytes-1] */
	uint16_t fec_done;     /* FEC 2/3 codewords decoded so far (DM1/DM3) */
	uint32_t next_air_bit; /* next unread air bit offset in rxbuf (starts at 82) */
	uint16_t crc_state;    /* incremental CRC16 accumulator over pl[0..crc_done-1] */
	uint16_t crc_done;     /* number of CRC-covered bytes already folded into crc_state */
};

/* Packet type metadata for DM1/DH1/DM3/DH3 (0/false for unsupported types). */
uint8_t br_ptype_pl_hdr_bytes(uint8_t type);
uint16_t br_ptype_max_len(uint8_t type);
bool br_ptype_has_fec23(uint8_t type);
uint8_t br_ptype_slots(uint8_t type);

/* Compute air/DMA payload geometry for a valid (type, body_len, encrypted) tuple. */
bool br_pl_calc_geom(uint8_t type, uint16_t body_len, bool encrypted, struct br_pl_geom *g);

/* Parse an already-decoded, already-dewhitened 1 B (DM1/DH1) or 2 B LE (DM3/DH3)
 * payload header. Extracts LENGTH in uint16_t and checks 17/27/121/183 BEFORE narrowing.
 */
enum br_pl_status br_pl_hdr_parse(uint8_t type, const uint8_t *raw, size_t raw_bytes,
				  struct br_pl_hdr *out);

/* Decode and validate the payload header directly from rxbuf (starting at bit 82).
 * rx_avail_bytes: valid DMA bytes present in rxbuf.
 * rx_buf_size: total allocated rxbuf size including tail guard (must cover 32-bit reads).
 */
enum br_pl_status br_pl_hdr_decode_rx(uint8_t type, const uint8_t *rxbuf, size_t rx_avail_bytes,
				      size_t rx_buf_size, uint8_t wh_state,
				      struct br_pl_hdr *out);

/* Segmented (streaming) RX payload decoder usable from both midpoint and end-of-packet paths.
 * For DM1/DM3, intermediate target_bytes (< geom.uncoded_bytes) must be a multiple of 5 B
 * (4 FEC codewords = 60 air bits = 40 data bits = 5 decoded bytes).
 */
enum br_pl_status br_pl_rx_dec_begin(struct br_pl_rx_dec *dec, uint8_t type, const uint8_t *rxbuf,
				     size_t rx_avail_bytes, size_t rx_buf_size, uint8_t wh_state,
				     uint8_t uap, bool encrypted);
enum br_pl_status br_pl_rx_dec_step(struct br_pl_rx_dec *dec, const uint8_t *rxbuf,
				    size_t rx_avail_bytes, size_t rx_buf_size, uint8_t *pl,
				    size_t pl_buf_size, uint16_t target_bytes);
enum br_pl_status br_pl_rx_dec_finish(struct br_pl_rx_dec *dec, const uint8_t *rxbuf,
				      size_t rx_avail_bytes, size_t rx_buf_size, uint8_t *pl,
				      size_t pl_buf_size, uint16_t *calc_crc_out,
				      uint16_t *rcv_crc_out);

/* Whole-packet RX payload decode convenience wrapper built on begin + finish. */
enum br_pl_status br_pl_decode_rx(uint8_t type, const uint8_t *rxbuf, size_t rx_avail_bytes,
				  size_t rx_buf_size, uint8_t wh_state, uint8_t uap,
				  bool encrypted, uint8_t *pl, size_t pl_buf_size,
				  struct br_pl_hdr *hdr_out, struct br_pl_geom *geom_out);

struct br_fhs {
	uint32_t lap;
	uint8_t uap;
	uint16_t nap;
	uint32_t cod;
	uint8_t am_addr;
	uint32_t clk27_2;
	uint8_t page_scan_mode;
	uint8_t sr, sp;
	bool eir;
};

/*
 * Build the FHS transmit bit stream that follows the 40 bit hardware address
 * (remaining 24 access code bits, trailer, header, payload).
 * Returns number of bits written to out (out must hold >= 48 bytes).
 */
uint32_t br_build_fhs(uint8_t *out, const struct br_fhs *f, uint32_t ac_lap,
		      uint8_t hec_uap, uint8_t wh_state, uint8_t am_addr);
/* parse unwhitened/decoded 144 payload bits */
void br_parse_fhs(const uint8_t *b, struct br_fhs *f);

void br_bb_init(void);

#endif
