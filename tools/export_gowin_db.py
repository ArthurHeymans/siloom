#!/usr/bin/env python3
"""Offline exporter: Apycula Gowin chipdb (.msgpack.xz) -> Siloom .gwdb text DB.

Resolves exact `(package, variant, speed)` from `db.packages[part]` and merges
explicit `db.nodes` membership (including rim aliases) with `wire2global`.

Also exports `ALU0..ALU5` BELs (z = 30 + idx), the dedicated carry-chain nodes
(`COUT{i}`/`CIN{i+1}` intra-tile and `X{x-1}Y{y}/COUT5`/`X{x}Y{y}/CIN0`
inter-tile, merged as single wires exactly like nextpnr-himbaechel nodes, so
they carry no configurable PIP), and the global `VCC`/`VSS` constant sources
(as `VCC`/`GND` BELs driving the chip-wide constant wires, plus every
`<dst> <- VCC|VSS` fabric PIP) for `$PACKER_VCC`/`$PACKER_GND` routing.
"""
import argparse
import os
import sys
import apycula
import apycula.chipdb as cdb


class UnionFind:
    def __init__(self):
        self.parent = {}

    def find(self, x):
        if x not in self.parent:
            self.parent[x] = x
            return x
        while self.parent[x] != x:
            self.parent[x] = self.parent[self.parent[x]]
            x = self.parent[x]
        return x

    def union(self, a, b):
        ra, rb = self.find(a), self.find(b)
        if ra != rb:
            if ra < rb:
                self.parent[rb] = ra
            else:
                self.parent[ra] = rb


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--device", default="GW1N-9C", help="Apycula chipdb name (e.g. GW1N-9C)")
    ap.add_argument("--part", default="GW1NR-LV9QN88PC6/I5", help="Exact Gowin part number")
    ap.add_argument("--package", default=None, help="Optional package sanity check")
    ap.add_argument("--out", required=True, help="Output .gwdb path")
    args = ap.parse_args()

    db_path = os.path.join(os.path.dirname(apycula.__file__), f"{args.device}.msgpack.xz")
    db = cdb.load_chipdb(db_path)

    if args.part not in db.packages:
        sys.exit(f"part `{args.part}` not found in {args.device} db.packages")
    pkg, variant, speed = db.packages[args.part]
    if args.package is not None and args.package != pkg:
        sys.exit(
            f"package mismatch for `{args.part}`: requested `{args.package}`, db specifies `{pkg}`"
        )
    if variant not in db.pinout or pkg not in db.pinout[variant]:
        sys.exit(f"pinout for ({variant}, {pkg}) not found in {args.device}")

    # Build canonical node equivalence classes from BOTH `wire2global` and explicit `db.nodes`.
    uf = UnionFind()
    for _node_name, (_ntype, members) in db.nodes.items():
        if not members:
            continue
        it = iter(members)
        first_r, first_c, first_w = next(it)
        first_key = cdb.wire2global(first_r + 1, first_c + 1, db, first_w)
        uf.find(first_key)
        for r, c, w in it:
            key = cdb.wire2global(r + 1, c + 1, db, w)
            uf.union(first_key, key)

    def is_logic(r, c):
        return 0 <= c < db.cols and "ALU0" in db.tiles[db.grid[r][c]].bels

    # Dedicated ALU carry-chain nodes (mirrors nextpnr gowin_arch_gen.py).
    for r in range(db.rows):
        for c in range(db.cols):
            if not is_logic(r, c):
                continue
            for i in range(5):
                uf.union(
                    cdb.wire2global(r + 1, c + 1, db, f"COUT{i}"),
                    cdb.wire2global(r + 1, c + 1, db, f"CIN{i + 1}"),
                )
            if c > 1 and is_logic(r, c - 1):
                uf.union(
                    cdb.wire2global(r + 1, c, db, "COUT5"),
                    cdb.wire2global(r + 1, c + 1, db, "CIN0"),
                )

    node_id = {}
    wires = []  # (x, y, rep_local_name)

    def get_wire(row, col, wname):
        gname = cdb.wire2global(row + 1, col + 1, db, wname)
        canon = uf.find(gname)
        if canon in node_id:
            return node_id[canon]
        wid = len(wires)
        node_id[canon] = wid
        wires.append((col, row, f"X{col}Y{row}/{wname}"))
        return wid

    bels = []  # (x, y, z, kind, bel_name, [(pin, wid), ...])
    pips = []  # (src_wid, dst_wid, x, y, dst_local, src_local)
    io_loc_map = {}  # "IOT2A" -> (col, row, "IOBA")

    for r in range(db.rows):
        for c in range(db.cols):
            t = db.tiles[db.grid[r][c]]
            tbrl = cdb.rc2tbrl_0(db, r, c) if ("IOBA" in t.bels or "IOBB" in t.bels) else None
            seen_pips = set()
            for bname, bel in sorted(t.bels.items()):
                if bname.startswith("LUT") and bname[3:].isdigit():
                    idx = int(bname[3:])
                    z = idx * 2
                    pins = [(pn, get_wire(r, c, wn)) for pn, wn in sorted(bel.portmap.items())]
                    bels.append((c, r, z, "LUT4", bname, pins))
                elif bname.startswith("DFF") and bname[3:].isdigit():
                    idx = int(bname[3:])
                    z = idx * 2 + 1
                    cls_idx = idx // 2 if idx < 6 else 2
                    xd_w = get_wire(r, c, f"XD{idx}")
                    f_w = get_wire(r, c, f"F{idx}")
                    q_w = get_wire(r, c, f"Q{idx}")
                    clk_w = get_wire(r, c, f"CLK{cls_idx}")
                    ce_w = get_wire(r, c, f"CE{cls_idx}")
                    lsr_w = get_wire(r, c, f"LSR{cls_idx}")
                    pins = [
                        ("CE", ce_w),
                        ("CLEAR", lsr_w),
                        ("CLK", clk_w),
                        ("D", xd_w),
                        ("PRESET", lsr_w),
                        ("Q", q_w),
                        ("RESET", lsr_w),
                        ("SET", lsr_w),
                    ]
                    bels.append((c, r, z, "DFF", bname, pins))
                    if f_w != xd_w and (f_w, xd_w) not in seen_pips:
                        seen_pips.add((f_w, xd_w))
                        pips.append((f_w, xd_w, c, r, f"XD{idx}", f"F{idx}"))
                elif bname.startswith("ALU") and bname[3:].isdigit():
                    idx = int(bname[3:])
                    z = 30 + idx
                    pins = [
                        ("CIN", get_wire(r, c, f"CIN{idx}")),
                        ("COUT", get_wire(r, c, f"COUT{idx}")),
                        ("I0", get_wire(r, c, f"A{idx}")),
                        ("I1", get_wire(r, c, f"B{idx}")),
                        ("I2", get_wire(r, c, f"C{idx}")),
                        ("I3", get_wire(r, c, f"D{idx}")),
                        ("SUM", get_wire(r, c, f"F{idx}")),
                    ]
                    bels.append((c, r, z, "ALU", bname, pins))
                elif bname in ("IOBA", "IOBB"):
                    z = 0 if bname == "IOBA" else 1
                    pins = [(pn, get_wire(r, c, wn)) for pn, wn in sorted(bel.portmap.items())]
                    bels.append((c, r, z, "IOB", bname, pins))
                    suffix = bname[-1]
                    io_loc_map[f"{tbrl}{suffix}"] = (c, r, bname)

            for pip_map in (t.pips, t.clock_pips):
                for dst_w, srcs in sorted(pip_map.items()):
                    if dst_w in ("VCC", "VSS"):
                        continue
                    dst_id = get_wire(r, c, dst_w)
                    for src_w in sorted(srcs.keys()):
                        src_id = get_wire(r, c, src_w)
                        if src_id != dst_id and (src_id, dst_id) not in seen_pips:
                            seen_pips.add((src_id, dst_id))
                            pips.append((src_id, dst_id, c, r, dst_w, src_w))

    # Global constant drivers (chip-wide `VCC`/`VSS` wires) at tile (0, 0).
    bels.append((0, 0, 900, "VCC", "VCC", [("V", get_wire(0, 0, "VCC"))]))
    bels.append((0, 0, 901, "GND", "GND", [("G", get_wire(0, 0, "VSS"))]))

    pin_table = db.pinout[variant][pkg]
    pins_out = []
    for pin_num, (loc_name, _funcs) in sorted(pin_table.items()):
        if loc_name in io_loc_map:
            col, row, bname = io_loc_map[loc_name]
            pins_out.append((str(pin_num), col, row, bname))

    with open(args.out, "w") as f:
        f.write(
            f"DEVICE {args.device} {args.part} {pkg} {speed} {db.cols} {db.rows} {len(wires)} {len(bels)} {len(pips)}\n"
        )
        for x, y, rep in wires:
            f.write(f"W {x} {y} {rep}\n")
        for x, y, z, kind, bname, bpins in bels:
            pstr = " ".join(f"{pn}={wid}" for pn, wid in bpins)
            f.write(f"B {x} {y} {z} {kind} {bname} {pstr}\n")
        for pin_num, x, y, bname in pins_out:
            f.write(f"PIN {pin_num} {x} {y} {bname}\n")
        for src_id, dst_id, x, y, dst_w, src_w in pips:
            f.write(f"P {src_id} {dst_id} {x} {y} {dst_w} {src_w}\n")

    print(
        f"Exported {args.out}: part={args.part} variant={variant} pkg={pkg} speed={speed} "
        f"wires={len(wires)} bels={len(bels)} pips={len(pips)} pins={len(pins_out)}"
    )


if __name__ == "__main__":
    main()
