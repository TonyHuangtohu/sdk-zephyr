/*
 * Bluetooth BR baseband primitives (sync word, hop selection, HEC/CRC,
 * whitening, FEC) for the software BR/EDR controller on nRF52840.
 */
#ifndef BR_BB_H_
#define BR_BB_H_

#include <stdint.h>
#include <stdbool.h>

#define BR_GIAC_LAP 0x9E8B33u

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
