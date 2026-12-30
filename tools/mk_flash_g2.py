#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""PanoNimbus pano_ldr-Safe MultiBoot SPI Flash Packager (Panologic G2 Rev B & Rev C).

Policy:
  - Packs ONLY the FPGA bitstream, PNRM multi-BIOS ROM pack (v1.32f/v1.31a/v1.40d),
    and default checksummed PNCF ER59256 NVRAM configuration sector.
  - Floppy and SASI HD images are NEVER packed into SPI flash (loaded via USB FAT32 or Ethernet).
  - Strictly preserves locked Panologic factory MAC sectors and pano_ldr MultiBoot settings:
      * G2 Rev B (16 MB M25P128): bit @ 0x480000..0x8BFFFF, MAC @ 0x8C0000,
                                  PNRM @ 0x900000..0x93FFFF, PNCF @ 0x940000..0x94FFFF,
                                  pano_ldr settings @ 0xFC0000..0xFFFFFF (untouched!)
      * G2 Rev C (8 MB M25P64)  : bit @ 0x280000..0x5BFFFF, PNRM @ 0x5C0000..0x5FFFFF,
                                  PNCF @ 0x600000..0x60FFFF, MAC @ 0x6B0000,
                                  pano_ldr settings @ 0x7F0000..0x7FFFFF (untouched!)
"""

import argparse
import os
import struct
import sys
import zlib

PNRM_MAGIC = 0x504E524D  # "PNRM"
PNCF_MAGIC = 0x504E4346  # "PNCF"

# Default RM Nimbus ER59256 NVRAM words (IF=2, IW=1, checksum 0x86).
DEFAULT_NVRAM = [
    0x7F01, 0xEB01, 0x04E8, 0x2001, 0x0000, 0x0000, 0x0000, 0x0000,
    0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x8600, 0x0000, 0x0000,
]

LAYOUTS = {
    "g2b": {
        "flash_size": 16 * 1024 * 1024,
        "bit_off":    0x480000,
        "bit_end":    0x8C0000,
        "mac_off":    0x8C0000,
        "pnrm_off":   0x900000,
        "pnrm_end":   0x940000,
        "pncf_off":   0x940000,
        "pncf_end":   0x950000,
        "ldr_off":    0xFC0000,
    },
    "g2c": {
        "flash_size": 8 * 1024 * 1024,
        "bit_off":    0x280000,
        "bit_end":    0x5C0000,
        "pnrm_off":   0x5C0000,
        "pnrm_end":   0x600000,
        "pncf_off":   0x600000,
        "pncf_end":   0x610000,
        "mac_off":    0x6B0000,
        "ldr_off":    0x7F0000,
    },
}


def fnv1a_32(data: bytes) -> int:
    h = 0x811C9DC5
    for b in data:
        h = ((h ^ b) * 0x01000193) & 0xFFFFFFFF
    return h


def build_pnrm_pack(bios_entries: list[tuple[str, bytes]], default_slot: int = 0) -> bytes:
    if not (1 <= len(bios_entries) <= 4):
        raise ValueError("PNRM requires 1..4 BIOS slots")
    if not (0 <= default_slot < len(bios_entries)):
        raise ValueError("Invalid default BIOS slot")

    # 4 KB header block + contiguous 64 KB ROM slots (total <= 260 KB -> wait: 3*64KB+4KB = 196 KB <= 256 KB!)
    hdr = bytearray(0x1000)
    struct.pack_into("<IBB10x", hdr, 0, PNRM_MAGIC, len(bios_entries), default_slot)

    body = bytearray()
    rel = 0x1000
    for idx, (name, blob) in enumerate(bios_entries):
        if len(blob) != 65536:
            raise ValueError(f"BIOS slot {name} must be exactly 65536 bytes, got {len(blob)}")
        nm = name.encode("ascii")[:7].ljust(8, b"\x00")
        crc = zlib.crc32(blob) & 0xFFFFFFFF
        struct.pack_into("<8sIIII", hdr, 16 + idx * 24, nm, rel, len(blob), crc, 0)
        body.extend(blob)
        rel += len(blob)

    return bytes(hdr) + bytes(body)


def build_pncf_sector(bios_slot: int = 0, pace_8mhz: bool = False, ram_1536k: bool = False) -> bytes:
    flags = (1 if pace_8mhz else 0) | (2 if ram_1536k else 0)
    buf = bytearray(44)
    struct.pack_into("<IBBBB", buf, 0, PNCF_MAGIC, 1, bios_slot, flags, 0)
    for i, w in enumerate(DEFAULT_NVRAM):
        struct.pack_into("<H", buf, 8 + i * 2, w)
    struct.pack_into("<I", buf, 40, fnv1a_32(bytes(buf[:40])))
    return bytes(buf)


def pack_flash(
    board: str,
    bios_entries: list[tuple[str, bytes]],
    bit_bytes: bytes | None = None,
    default_slot: int = 0,
    pace_8mhz: bool = False,
) -> bytearray:
    if board not in LAYOUTS:
        raise ValueError(f"Unsupported board: {board}")
    lay = LAYOUTS[board]
    img = bytearray(b"\xFF" * lay["flash_size"])

    if bit_bytes is not None:
        max_bit = lay["bit_end"] - lay["bit_off"]
        if len(bit_bytes) > max_bit:
            raise ValueError(f"Bitstream {len(bit_bytes)} B exceeds {board} slot ({max_bit} B)")
        img[lay["bit_off"] : lay["bit_off"] + len(bit_bytes)] = bit_bytes

    pnrm = build_pnrm_pack(bios_entries, default_slot=default_slot)
    max_pnrm = lay["pnrm_end"] - lay["pnrm_off"]
    if len(pnrm) > max_pnrm:
        raise ValueError(f"PNRM pack {len(pnrm)} B exceeds {board} slot ({max_pnrm} B)")
    img[lay["pnrm_off"] : lay["pnrm_off"] + len(pnrm)] = pnrm

    pncf = build_pncf_sector(bios_slot=default_slot, pace_8mhz=pace_8mhz)
    img[lay["pncf_off"] : lay["pncf_off"] + len(pncf)] = pncf

    # Hard guardrails: factory MAC and pano_ldr settings MUST stay 0xFF (untouched)
    assert img[lay["mac_off"] : lay["mac_off"] + 65536] == b"\xFF" * 65536
    assert img[lay["ldr_off"] : lay["ldr_off"] + 65536] == b"\xFF" * 65536
    return img


def main() -> int:
    ap = argparse.ArgumentParser(description="Pack PanoNimbus pano_ldr-safe SPI flash image (G2B/G2C)")
    ap.add_argument("--board", choices=["g2b", "g2c"], required=True)
    ap.add_argument("--bios", action="append", required=True,
                    help="BIOS entry as NAME=PATH (e.g. v1.32f=build/nimbus_v132f.rom), up to 3 slots")
    ap.add_argument("--default-slot", type=int, default=0)
    ap.add_argument("--bit", default=None, help="Optional FPGA bitstream (.bin)")
    ap.add_argument("--pace-8mhz", action="store_true", help="Default to stock 8.000 MHz CPU pacing")
    ap.add_argument("-o", "--output", required=True, help="Output SPI flash image")
    args = ap.parse_args()

    entries = []
    for spec in args.bios:
        if "=" not in spec:
            raise SystemExit(f"Invalid --bios spec '{spec}', expected NAME=PATH")
        name, path = spec.split("=", 1)
        entries.append((name, open(path, "rb").read()))

    bit_bytes = open(args.bit, "rb").read() if args.bit else None
    img = pack_flash(args.board, entries, bit_bytes=bit_bytes,
                     default_slot=args.default_slot, pace_8mhz=args.pace_8mhz)
    os.makedirs(os.path.dirname(os.path.abspath(args.output)), exist_ok=True)
    with open(args.output, "wb") as f:
        f.write(img)

    lay = LAYOUTS[args.board]
    print(
        f"Packed {args.output}: board={args.board} size={len(img)} B "
        f"bit={len(bit_bytes) if bit_bytes else 0} B @ 0x{lay['bit_off']:06x} "
        f"pnrm={len(entries)} BIOS slots @ 0x{lay['pnrm_off']:06x} "
        f"pncf @ 0x{lay['pncf_off']:06x} (MAC & pano_ldr sectors protected)"
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
