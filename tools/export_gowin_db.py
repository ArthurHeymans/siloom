#!/usr/bin/env python3
"""Offline exporter: Apycula Gowin chipdb (.msgpack.xz) -> Siloom .gwdb text DB."""
import argparse
import os
import sys
import apycula
import apycula.chipdb as cdb


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--device", default="GW1N-9C", help="Apycula chipdb name (e.g. GW1N-9C)")
    ap.add_argument("--part", default="GW1NR-LV9QN88PC6/I5", help="Part number")
    ap.add_argument("--package", default="QFN88", help="Package name (e.g. QFN88)")
    ap.add_argument("--out", required=True, help="Output .gwdb path")
    args = ap.parse_args()

    db_path = os.path.join(os.path.dirname(apycula.__file__), f"{args.device}.msgpack.xz")
    db = cdb.load_chipdb(db_path)

    # Canonical node interning: global_wire_name -> (wire_id, x, y, rep_name)
    node_id = {}
    wires = []  # (x, y, canonical_name, rep_local_name)

    def get_wire(row, col, wname):
        gname = cdb.wire2global(row + 1, col + 1, db, wname)
        if gname in node_id:
            return node_id[gname]
        wid = len(wires)
        node_id[gname] = wid
        wires.append((col, row, gname, f"X{col}Y{row}/{wname}"))
        return wid

    # Build BELs (LUT0..7, IOBA, IOBB) and PIPs across the grid.
    bels = []  # (x, y, z, kind, bel_name, [(pin, wid), ...])
    pips = []  # (src_wid, dst_wid, x, y, dst_local, src_local)
    io_loc_map = {}  # "IOL2A" -> (col, row, "IOBA")

    for r in range(db.rows):
        for c in range(db.cols):
            t = db.tiles[db.grid[r][c]]
            # Register IO location mapping (e.g. IOL2 + A -> (c, r, "IOBA"))
            tbrl = cdb.rc2tbrl_0(db, r, c) if ("IOBA" in t.bels or "IOBB" in t.bels) else None
            for bname, bel in sorted(t.bels.items()):
                if bname.startswith("LUT") and bname[3:].isdigit():
                    z = int(bname[3:])
                    pins = []
                    for pname, wname in sorted(bel.portmap.items()):
                        pins.append((pname, get_wire(r, c, wname)))
                    bels.append((c, r, z, "LUT4", bname, pins))
                elif bname in ("IOBA", "IOBB"):
                    z = 0 if bname == "IOBA" else 1
                    pins = []
                    for pname, wname in sorted(bel.portmap.items()):
                        pins.append((pname, get_wire(r, c, wname)))
                    bels.append((c, r, z, "IOB", bname, pins))
                    suffix = bname[-1]
                    io_loc_map[f"{tbrl}{suffix}"] = (c, r, bname)

            # Register regular routing PIPs (skip VCC/VSS global pseudo-wires for now).
            for dst_w, srcs in sorted(t.pips.items()):
                if dst_w in ("VCC", "VSS"):
                    continue
                dst_id = get_wire(r, c, dst_w)
                for src_w in sorted(srcs.keys()):
                    if src_w in ("VCC", "VSS"):
                        continue
                    src_id = get_wire(r, c, src_w)
                    if src_id != dst_id:
                        pips.append((src_id, dst_id, c, r, dst_w, src_w))

    # Resolve package pinout (e.g. GW1NR-9C or GW1N-9C -> QFN88).
    pin_table = None
    for fam_key in (args.device, args.device.replace("GW1N-", "GW1NR-")):
        if fam_key in db.pinout and args.package in db.pinout[fam_key]:
            pin_table = db.pinout[fam_key][args.package]
            break
    if pin_table is None:
        sys.exit(f"package {args.package} not found in {args.device} pinout")

    pins_out = []
    for pin_num, (loc_name, _funcs) in sorted(pin_table.items()):
        if loc_name in io_loc_map:
            col, row, bname = io_loc_map[loc_name]
            pins_out.append((str(pin_num), col, row, bname))

    with open(args.out, "w") as f:
        f.write(f"DEVICE {args.device} {args.part} {args.package} {db.cols} {db.rows} {len(wires)} {len(bels)} {len(pips)}\n")
        for x, y, _gname, rep in wires:
            f.write(f"W {x} {y} {rep}\n")
        for x, y, z, kind, bname, bpins in bels:
            pstr = " ".join(f"{pn}={wid}" for pn, wid in bpins)
            f.write(f"B {x} {y} {z} {kind} {bname} {pstr}\n")
        for pin_num, x, y, bname in pins_out:
            f.write(f"PIN {pin_num} {x} {y} {bname}\n")
        for src_id, dst_id, x, y, dst_w, src_w in pips:
            f.write(f"P {src_id} {dst_id} {x} {y} {dst_w} {src_w}\n")

    print(f"Exported {args.out}: {len(wires)} wires, {len(bels)} bels, {len(pips)} pips, {len(pins_out)} pins")


if __name__ == "__main__":
    main()
