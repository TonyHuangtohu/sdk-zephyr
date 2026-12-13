#!/usr/bin/env python3
"""
Independent Bluetooth BR/EDR baseband bitstream generator from Core Spec Vol 2 Part B.

Implements CRC-16 (D^16+D^12+D^5+1), HEC (D^8+D^7+D^5+D^2+D+1), Whitening
(D^7+D^4+1), FEC 1/3, and shortened Hamming (15,10) FEC 2/3 (D^5+D^4+D^2+1)
purely bit-by-bit in Python without sharing any code or tables with src/br_bb.c.

Generates tests/golden_vectors.h containing fixed expected air bitstreams
(DMA byte layout starting after the 40-bit HW address, payload at bit 82)
for offline verification of production decode functions.
"""

from pathlib import Path


def bytes_to_bits_lsb(data: bytes) -> list[int]:
    bits: list[int] = []
    for b in data:
        for i in range(8):
            bits.append((b >> i) & 1)
    return bits


def bits_lsb_to_bytes(bits: list[int]) -> bytes:
    nbytes = (len(bits) + 7) // 8
    out = bytearray(nbytes)
    for idx, bit in enumerate(bits):
        if bit:
            out[idx >> 3] |= 1 << (idx & 7)
    return bytes(out)


def spec_hec(hdr10: int, uap: int) -> list[int]:
    """Core Vol 2 Part B 7.1.1: g(D) = D^8+D^7+D^5+D^2+D+1, MSB-first output."""
    r = uap & 0xFF
    for i in range(10):
        b = (hdr10 >> i) & 1
        fb = ((r >> 7) ^ b) & 1
        r = (r << 1) & 0xFF
        if fb:
            r ^= 0xA7
    return [(r >> k) & 1 for k in range(7, -1, -1)]


def spec_crc16(bits: list[int], uap: int) -> tuple[int, list[int]]:
    """Core Vol 2 Part B 7.1.2: g(D) = D^16+D^12+D^5+1, init=UAP, MSB-first output."""
    r = uap & 0xFF
    for b in bits:
        fb = ((r >> 15) ^ b) & 1
        r = (r << 1) & 0xFFFF
        if fb:
            r ^= 0x1021
    return r, [(r >> k) & 1 for k in range(15, -1, -1)]


def spec_whitening_seq(clk: int, total_bits: int) -> list[int]:
    """Core Vol 2 Part B 7.2: g(D) = D^7+D^4+1, X6=1, X5..X0=CLK6..CLK1."""
    st = 0x40 | ((clk >> 1) & 0x3F)
    reg = [(st >> i) & 1 for i in range(7)]
    seq: list[int] = []
    for _ in range(total_bits):
        out = reg[6]
        seq.append(out)
        reg = [out, reg[0], reg[1], reg[2], reg[3] ^ out, reg[4], reg[5]]
    return seq


def spec_fec13_encode(bits: list[int]) -> list[int]:
    """Core Vol 2 Part B 7.4.1: 1/3 rate repetition code."""
    out: list[int] = []
    for b in bits:
        out.extend([b, b, b])
    return out


def spec_fec23_encode(bits: list[int]) -> list[int]:
    """Core Vol 2 Part B 7.4.2: shortened Hamming (15,10), g(D)=D^5+D^4+D^2+1."""
    out: list[int] = []
    for off in range(0, len(bits), 10):
        chunk = bits[off : off + 10]
        if len(chunk) < 10:
            chunk = chunk + [0] * (10 - len(chunk))
        par = 0
        for b in chunk:
            fb = ((par >> 4) ^ b) & 1
            par = (par << 1) & 0x1F
            if fb:
                par ^= 0x15
        parity_bits = [(par >> k) & 1 for k in range(4, -1, -1)]
        out.extend(chunk)
        out.extend(parity_bits)
    return out


def build_air_packet(
    *,
    ptype: int,
    am_addr: int,
    pkt_flow: int,
    arqn: int,
    seqn: int,
    llid: int,
    pl_flow: int,
    rfu3: int,
    body: bytes,
    mic: bytes,
    uap: int,
    clk: int,
    sync_tail24: int = 0x5A3C96,
) -> dict:
    assert ptype in (3, 4, 10, 11)
    two_byte_hdr = ptype in (10, 11)
    fec23 = ptype in (3, 10)
    body_len = len(body)

    # 82-bit prefix after 40-bit HW address:
    # 24 remaining sync bits + 4 trailer bits + 54 FEC 1/3 header bits
    prefix_bits = [(sync_tail24 >> i) & 1 for i in range(24)]
    last_sw_bit = (sync_tail24 >> 23) & 1
    trailer = 0x5 if last_sw_bit else 0xA
    prefix_bits.extend([(trailer >> i) & 1 for i in range(4)])

    hdr10 = (
        (am_addr & 7)
        | ((ptype & 0xF) << 3)
        | ((pkt_flow & 1) << 7)
        | ((arqn & 1) << 8)
        | ((seqn & 1) << 9)
    )
    pkt_hdr_bits = [(hdr10 >> i) & 1 for i in range(10)] + spec_hec(hdr10, uap)
    assert len(pkt_hdr_bits) == 18

    # Payload header (1 B for DM1/DH1, 2 B LE for DM3/DH3)
    if two_byte_hdr:
        h16 = (
            (llid & 3)
            | ((pl_flow & 1) << 2)
            | ((body_len & 0x3FF) << 3)
            | ((rfu3 & 0x7) << 13)
        )
        pl_hdr_bytes = bytes([h16 & 0xFF, (h16 >> 8) & 0xFF])
    else:
        assert rfu3 == 0
        h8 = (llid & 3) | ((pl_flow & 1) << 2) | ((body_len & 0x1F) << 3)
        pl_hdr_bytes = bytes([h8])

    uncoded_no_crc = pl_hdr_bytes + body + mic
    uncoded_no_crc_bits = bytes_to_bits_lsb(uncoded_no_crc)
    crc_val, crc_bits = spec_crc16(uncoded_no_crc_bits, uap)
    uncoded_pl_bits = uncoded_no_crc_bits + crc_bits

    # Whitening spans header (0..17) and payload (18..)
    wh = spec_whitening_seq(clk, 18 + len(uncoded_pl_bits))
    wh_pkt_hdr = [a ^ b for a, b in zip(pkt_hdr_bits, wh[:18])]
    wh_pl_bits = [a ^ b for a, b in zip(uncoded_pl_bits, wh[18:])]

    air_hdr_bits = spec_fec13_encode(wh_pkt_hdr)
    assert len(prefix_bits) + len(air_hdr_bits) == 82

    air_pl_bits = spec_fec23_encode(wh_pl_bits) if fec23 else wh_pl_bits
    dma_bits = prefix_bits + air_hdr_bits + air_pl_bits
    dma_bytes = bits_lsb_to_bytes(dma_bits)

    return {
        "ptype": ptype,
        "uap": uap,
        "clk": clk,
        "wh_state": 0x40 | ((clk >> 1) & 0x3F),
        "llid": llid,
        "pl_flow": pl_flow,
        "rfu3": rfu3,
        "encrypted": len(mic) == 4,
        "body": body,
        "mic": mic,
        "pl_hdr": pl_hdr_bytes,
        "crc": crc_val,
        "uncoded_bits": len(uncoded_pl_bits),
        "air_pl_bits": len(air_pl_bits),
        "dma_bits": len(dma_bits),
        "dma_bytes": dma_bytes,
    }


def det_bytes(seed: int, length: int) -> bytes:
    """Deterministic non-trivial test pattern."""
    out = bytearray(length)
    x = seed & 0xFFFFFFFF
    for i in range(length):
        x = (x * 1664525 + 1013904223) & 0xFFFFFFFF
        out[i] = ((x >> 16) ^ (i * 37)) & 0xFF
    return bytes(out)


def fmt_c_array(name: str, data: bytes) -> str:
    lines = [f"static const uint8_t {name}[{len(data)}] = {{"]
    for i in range(0, len(data), 12):
        chunk = ", ".join(f"0x{b:02X}U" for b in data[i : i + 12])
        lines.append(f"\t{chunk},")
    lines.append("};")
    return "\n".join(lines)


def main() -> None:
    vectors = [
        (
            "dm3_enc_121",
            build_air_packet(
                ptype=10,  # BR_DM3
                am_addr=1,
                pkt_flow=1,
                arqn=1,
                seqn=1,
                llid=2,  # START
                pl_flow=1,
                rfu3=5,  # non-zero RFU high 3 bits to verify masking
                body=det_bytes(0x54150121, 121),
                mic=bytes([0xD4, 0xC3, 0xB2, 0xA1]),
                uap=0x47,
                clk=0x00123454,
            ),
        ),
        (
            "dh3_enc_183",
            build_air_packet(
                ptype=11,  # BR_DH3
                am_addr=2,
                pkt_flow=1,
                arqn=0,
                seqn=0,
                llid=1,  # CONT
                pl_flow=1,
                rfu3=7,  # all 3 RFU bits set
                body=det_bytes(0x54150183, 183),
                mic=bytes([0x9E, 0x8D, 0x7C, 0x6B]),
                uap=0x9A,
                clk=0x0ABCDEFC,
            ),
        ),
        (
            "dm3_plain_75",
            build_air_packet(
                ptype=10,  # BR_DM3 (crosses 70 B midpoint, 8*(2+75+2)=632 bits -> 64 blocks, 8 pad bits)
                am_addr=3,
                pkt_flow=1,
                arqn=1,
                seqn=0,
                llid=2,  # START
                pl_flow=0,
                rfu3=3,
                body=det_bytes(0x54150075, 75),
                mic=b"",
                uap=0x2B,
                clk=0x0000007E,
            ),
        ),
        (
            "dm1_enc_17",
            build_air_packet(
                ptype=3,  # BR_DM1 (full encrypted: 48 B DMA, 20 blocks, 8 pad bits)
                am_addr=1,
                pkt_flow=1,
                arqn=1,
                seqn=1,
                llid=3,  # LMP valid on 1-slot DM1
                pl_flow=1,
                rfu3=0,
                body=det_bytes(0x52840017, 17),
                mic=bytes([0x11, 0x22, 0x33, 0x44]),
                uap=0x47,
                clk=0x00000038,
            ),
        ),
        (
            "dh1_enc_27",
            build_air_packet(
                ptype=4,  # BR_DH1 (full encrypted: 45 B DMA)
                am_addr=1,
                pkt_flow=1,
                arqn=1,
                seqn=0,
                llid=2,  # START
                pl_flow=1,
                rfu3=0,
                body=det_bytes(0x52840027, 27),
                mic=bytes([0x55, 0x66, 0x77, 0x88]),
                uap=0x47,
                clk=0x00000064,
            ),
        ),
    ]

    # Sanity-check exact Table 3.1 DMA sizes
    by_name = dict(vectors)
    assert by_name["dm3_enc_121"]["dma_bits"] == 1642
    assert len(by_name["dm3_enc_121"]["dma_bytes"]) == 206
    assert by_name["dh3_enc_183"]["dma_bits"] == 1610
    assert len(by_name["dh3_enc_183"]["dma_bytes"]) == 202
    assert by_name["dm1_enc_17"]["dma_bits"] == 382
    assert len(by_name["dm1_enc_17"]["dma_bytes"]) == 48
    assert by_name["dh1_enc_27"]["dma_bits"] == 354
    assert len(by_name["dh1_enc_27"]["dma_bytes"]) == 45

    out_lines = [
        "/*",
        " * Independently derived Bluetooth BR/EDR golden air bitstreams.",
        " * Generated from Core Spec Vol 2 Part B bit-level equations by",
        " * tests/gen_golden_vectors.py (zero shared code with src/br_bb.c).",
        " */",
        "#ifndef GOLDEN_VECTORS_H_",
        "#define GOLDEN_VECTORS_H_",
        "",
        "#include <stdint.h>",
        "#include <stdbool.h>",
        "#include <stddef.h>",
        "",
        "struct golden_pkt_vec {",
        "\tconst char *name;",
        "\tuint8_t ptype;",
        "\tuint8_t uap;",
        "\tuint32_t clk;",
        "\tuint8_t wh_state;",
        "\tuint8_t llid;",
        "\tuint8_t pl_flow;",
        "\tbool encrypted;",
        "\tuint16_t body_len;",
        "\tuint16_t crc;",
        "\tuint16_t dma_bits;",
        "\tconst uint8_t *dma;",
        "\tsize_t dma_len;",
        "\tconst uint8_t *body;",
        "\tconst uint8_t *mic;",
        "};",
        "",
    ]

    for name, v in vectors:
        out_lines.append(fmt_c_array(f"gv_{name}_dma", v["dma_bytes"]))
        out_lines.append(fmt_c_array(f"gv_{name}_body", v["body"]))
        if v["mic"]:
            out_lines.append(fmt_c_array(f"gv_{name}_mic", v["mic"]))
        out_lines.append("")

    out_lines.append(f"static const struct golden_pkt_vec golden_vectors[{len(vectors)}] = {{")
    for name, v in vectors:
        mic_ptr = f"gv_{name}_mic" if v["mic"] else "NULL"
        out_lines.append(
            f'\t{{ "{name}", {v["ptype"]}U, 0x{v["uap"]:02X}U, 0x{v["clk"]:08X}U, '
            f'0x{v["wh_state"]:02X}U, {v["llid"]}U, {v["pl_flow"]}U, '
            f'{"true" if v["encrypted"] else "false"}, {len(v["body"])}U, '
            f'0x{v["crc"]:04X}U, {v["dma_bits"]}U, gv_{name}_dma, '
            f'sizeof(gv_{name}_dma), gv_{name}_body, {mic_ptr} }},'
        )
    out_lines.append("};")
    out_lines.append("")
    out_lines.append("#endif /* GOLDEN_VECTORS_H_ */")
    out_lines.append("")

    out_path = Path(__file__).resolve().parent / "golden_vectors.h"
    out_path.write_text("\n".join(out_lines), encoding="utf-8", newline="\n")
    print(f"Wrote {out_path} ({len(vectors)} independent golden vectors)")
    for name, v in vectors:
        print(
            f"  {name:14s}: type={v['ptype']:2d} L={len(v['body']):3d} M={len(v['mic'])} "
            f"U={v['uncoded_bits']:4d} C={v['air_pl_bits']:4d} "
            f"dma={v['dma_bits']:4d}b ({len(v['dma_bytes']):3d}B) crc=0x{v['crc']:04X}"
        )


if __name__ == "__main__":
    main()
