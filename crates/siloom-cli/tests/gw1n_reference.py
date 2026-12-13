"""Check every GW1N frame against gowin_pack, including direct D inputs.

Apycula 0.36 programs OF->DI but misses the separate register input select.
Apply the vendor REGn_SD=0 requirement to the independently unpacked image.
This is idempotent on newer packers. No bits are masked in the comparison.
"""
import json
import re
import sys
from pathlib import Path

from apycula import attrids, bitmatrix, bslib, chipdb


database, pnr, packed, native, expected = map(Path, sys.argv[1:])
db = chipdb.load_chipdb(str(database))
bitmap, header, footer, slots = bslib.read_bitstream(packed)
tiles = chipdb.tile_bitmap(db, bitmap, empty=True)
module, = json.loads(pnr.read_text())["modules"].values()
for net in module["netnames"].values():
    for pip in net["attributes"]["ROUTING"].split(";")[1::3]:
        match = re.fullmatch(r"X(\d+)Y(\d+)/DI([0-5])/OF\3", pip)
        if not match:
            continue
        x, y, lane = map(int, match.groups())
        field = attrids.cls_attrids[f"REG{lane % 2}_SD"]
        feature = db.logicinfo["SLICE"][field, attrids.cls_attrvals["0"]]
        table = db.shortval[db.grid[y][x]][f"CLS{lane // 2}"]
        for row, col in table[feature, 0]:
            tiles[y, x][row][col] = 1

image = chipdb.fuse_bitmap(db, tiles)
words = bitmatrix.packbits(bitmatrix.fliplr(image))
checksum = (int(bitmatrix.bsum(words[::2])) * 256 + int(bitmatrix.bsum(words[1::2]))) % 65536
footer[1][-2:] = checksum.to_bytes(2, "big")
bslib.write_bitstream(expected, image, header, footer, False, slots)
bslib.read_bitstream(native)  # independently validate every CRC
if native.read_bytes() != expected.read_bytes():
    raise SystemExit(f"native GW1N image differs from {expected}")
