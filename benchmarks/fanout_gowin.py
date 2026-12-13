"""Compare a shared clock enable at fixed sites and with placement freedom.

Uses the same Gowin and Siloom toolchain as calibrate_gowin.py. Every sink is
one stage of a shift register, so synthesis cannot collapse identical loads.
"""

import argparse
import csv
import json
import re
import sys
from pathlib import Path

from calibrate_gowin import implement


def site(i):
    # Serpentine order keeps consecutive shift stages adjacent. Row 19
    # is not a logic row. Leave the second slice free for the driver.
    row, col = divmod(i, 16)
    return 11 + row + (row >= 8), 10 + (col if row % 2 == 0 else 15 - col)


def design(work, n, placement):
    rtl = [
        "module top(input clk, input d, input enable, output q);",
        f"wire [{n}:0] x; wire ce; assign x[0]=d; assign q=x[{n}];",
        "DFF source (.CLK(clk),.D(enable),.Q(ce));",
    ]
    cst = ['IO_LOC "clk" 52;', 'IO_LOC "q" 10;', 'IO_LOC "d" 3;', 'IO_LOC "enable" 4;']
    if placement == "fixed":
        cst.append('INS_LOC "source" R18C18[1][A];')
    for i in range(n):
        rtl.append(f"DFFE sink{i} (.CLK(clk),.CE(ce),.D(x[{i}]),.Q(x[{i + 1}]));")
        if placement != "free":
            row, col = site(i)
            cst.append(f'INS_LOC "sink{i}" R{row}C{col}[0][A];')
    (work / "top.v").write_text("\n".join(rtl + ["endmodule", ""]))
    (work / "pins.cst").write_text("\n".join(cst) + "\n")


def siloom(work, n, placement):
    doc = json.loads((work / "out.json").read_text())
    module = next(iter(doc["modules"].values()))
    cells = module["cells"]
    driver = cells["source"]["attributes"]["NEXTPNR_BEL"]
    if placement == "fixed" and driver != "X17Y17/DFF2":
        raise ValueError(f"Unexpected Siloom source: {driver}")
    report = (work / "siloom.log").read_text().split("worst hold")[0]
    wires = {}
    for path in report.split("  #")[1:]:
        match = re.search(r"endpoint=sink(\d+)/CE ", path)
        if not match:
            continue
        i = int(match[1])
        if placement != "free":
            row, col = site(i)
            if (
                cells[f"sink{i}"]["attributes"]["NEXTPNR_BEL"]
                != f"X{col - 1}Y{row - 1}/DFF0"
            ):
                raise ValueError(f"Unexpected Siloom site for sink{i}")
        if "source (DFF) .Q" not in path:
            raise ValueError(f"Unexpected enable driver: {path}")
        wires[i] = int(re.search(rf"\+(\d+)ps wire\) sink{i} \(DFFE\) .CE", path)[1])
    if set(wires) != set(range(n)):
        raise ValueError(f"Expected {n} CE paths, got {len(wires)}")
    routing = module["netnames"]["ce"]["attributes"]["ROUTING"].split(";")
    pips = sum(bool(pip) for pip in routing[1::3])
    return (
        driver,
        pips,
        max(wires.values()),
        int(re.search(r"reg_fmax=(\d+)MHz", report)[1]),
    )


def vendor(work, n, placement):
    pnr = work / "impl/pnr"
    rpt = (pnr / "probe.rpt.txt").read_text()
    long_wire = bool(re.search(r"^\s*ce\s+\|\s*LW\s*\|", rpt, re.MULTILINE))
    text = " ".join(
        re.sub("<[^>]*>", " ", (pnr / "probe_tr_content.html").read_text()).split()
    )
    fmax = float(re.search(r"1 clk [\d.]+\(MHz\) ([\d.]+)\(MHz\)", text)[1])
    setup = text.split("Setup Analysis Report Report Command:report_timing", 1)[
        1
    ].split("Hold Analysis Report", 1)[0]
    wires = []
    for path in setup.split("Data Arrival Path:")[1:]:
        data = path.split("Data Required Path:", 1)[0]
        if "/CE " not in data:
            continue
        driver = re.search(r"tC2Q \w+ (\d+) (\S+) source/Q", data)
        sink = re.search(r"([\d.]+) tNET \w+ 1 (\S+) sink(\d+)/CE", data)
        if not driver or int(driver[1]) != n or not sink:
            raise ValueError(f"Unexpected vendor enable path: {data}")
        if placement == "fixed" and driver[2] != "R18C18[1][A]":
            raise ValueError(f"Unexpected vendor source: {driver[2]}")
        if placement != "free":
            row, col = site(int(sink[3]))
            if sink[2] != f"R{row}C{col}[0][A]":
                raise ValueError(f"Unexpected vendor sink: {sink[2]}")
        wires.append(round(float(sink[1]) * 1000))
    # Gowin reports only the 25 worst paths, sometimes all data paths.
    return long_wire, len(wires), max(wires, default=None), fmax


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--db", type=Path, required=True)
    parser.add_argument("--siloom", type=Path, default=Path("target/release/siloom"))
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument(
        "--fanout",
        type=int,
        nargs="+",
        choices=[32, 64, 128, 256, 512, 1024],
        default=[32, 64, 128, 256],
    )
    args = parser.parse_args()
    args.out.mkdir(parents=True)
    writer = csv.writer(sys.stdout)
    writer.writerow(
        [
            "fanout",
            "placement",
            "siloom_source",
            "siloom_ce_pips",
            "siloom_max_ce_ps",
            "siloom_mhz",
            "gowin_lw",
            "gowin_ce_paths",
            "gowin_max_reported_ce_ps",
            "gowin_mhz",
        ]
    )
    for n in args.fanout:
        # The fixed-site grid holds 16 rows of 16 registers.
        placements = ("fixed", "move-source", "free") if n <= 256 else ("free",)
        for placement in placements:
            work = args.out / f"{placement}-{n}"
            work.mkdir()
            design(work, n, placement)
            implement(
                work,
                args,
                2 * n + 8,
                (
                    "--auto-bufg",
                    "--verify",
                    "--archive",
                    args.out.resolve() / "device.slmar",
                ),
            )
            writer.writerow(
                [n, placement, *siloom(work, n, placement), *vendor(work, n, placement)]
            )


if __name__ == "__main__":
    main()
