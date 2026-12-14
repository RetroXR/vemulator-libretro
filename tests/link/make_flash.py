#!/usr/bin/env python3
"""Flash images for vmu_copy.scn.

make_flash.py OUT_DIR GAME.vms writes OUT_DIR/blank.bin, a formatted VMU
flash with nothing on it, and OUT_DIR/src.bin, the same with GAME.vms on it
as a game file. The core's own .vms loading writes a FAT the BIOS takes for
unformatted, so the test builds whole images instead.
"""

import sys

BLOCK = 512
ROOT, FAT, DIR = 255, 254, 253


def blank():
    d = bytearray(128 * 1024)
    fat = FAT * BLOCK
    root = ROOT * BLOCK
    for i in range(256):
        d[fat + 2 * i:fat + 2 * i + 2] = b"\xfc\xff"   # free
    for b in (ROOT, FAT):
        d[fat + 2 * b:fat + 2 * b + 2] = b"\xfa\xff"   # last in chain
    for b in range(DIR, DIR - 12, -1):                 # directory, 253..241
        d[fat + 2 * b:fat + 2 * b + 2] = (b - 1).to_bytes(2, "little")
    d[fat + 2 * (DIR - 12):fat + 2 * (DIR - 12) + 2] = b"\xfa\xff"
    d[root:root + 16] = b"\x55" * 16
    d[root + 0x10] = 1
    d[root + 0x44] = ROOT
    d[root + 0x46] = FAT
    d[root + 0x48] = 1
    d[root + 0x4a] = DIR
    d[root + 0x4c] = 13
    d[root + 0x50] = 200
    return d


def with_game(d, game, name):
    d = bytearray(d)
    blocks = (len(game) + BLOCK - 1) // BLOCK
    fat = FAT * BLOCK
    d[0:len(game)] = game                              # a game starts at block 0
    for b in range(blocks):
        nxt = b + 1 if b + 1 < blocks else 0xfffa
        d[fat + 2 * b:fat + 2 * b + 2] = nxt.to_bytes(2, "little")
    e = bytearray(32)
    e[0] = 0xcc                                        # game
    e[4:16] = name.encode("ascii").ljust(12, b"_")[:12]
    e[0x10:0x18] = bytes([0x19, 0x99, 0x12, 0x14, 0x12, 0x00, 0x00, 0x01])
    e[0x18:0x1a] = blocks.to_bytes(2, "little")
    e[0x1a:0x1c] = (1).to_bytes(2, "little")          # header in block 1
    d[DIR * BLOCK:DIR * BLOCK + 32] = e
    return d


def main():
    if len(sys.argv) != 3:
        sys.exit("usage: make_flash.py OUT_DIR GAME.vms")
    out, vms = sys.argv[1], sys.argv[2]
    b = blank()
    with open(vms, "rb") as f:
        game = f.read()
    with open(out + "/blank.bin", "wb") as f:
        f.write(b)
    with open(out + "/src.bin", "wb") as f:
        f.write(with_game(b, game, "ARROW"))


if __name__ == "__main__":
    main()
