"""Compare matched FF -> LUT4 -> FF setup and hold paths on the Tang Nano 9K.

Run from the repository root with gw_sh (Education 1.9.11.03), yosys and a
release Siloom build. Keep all intermediate files for checking routing and
physical pin assignments. Neither implementation programs a board.
"""

import argparse
import csv
import json
import re
import subprocess
import sys
from pathlib import Path

PART = "GW1NR-LV9QN88PC6/I5"
SITES = [(16, 11), (17, 14), (18, 18), (20, 26)]


def design(work, shared):
    # Keep the capture flops out of the IO cells with a final parity LUT.
    rtl = [
        "module top(input clk, input [3:0] d, output q);",
        "wire [3:0] a,b,c;",
        "LUT4 #(.INIT(16'h6996)) combine (.I0(c[0]),.I1(c[1]),.I2(c[2]),.I3(c[3]),.F(q));",
    ]
    cst = ['IO_LOC "clk" 52;', 'IO_LOC "q" 10;']
    for i, (row, col) in enumerate(SITES):
        cst.append(f'IO_LOC "d[{i}]" {[3, 4, 18, 17][i]};')
        if not shared or i == 0:
            rtl.append(f"DFF source{i} (.D(d[{i}]),.CLK(clk),.Q(a[{i}]));")
            cst.append(f'INS_LOC "source{i}" R{row}C10[0][A];')
        # Distinct functions prevent the four shared-source gates from merging.
        init = ["6996", "8000", "fffe", "b428"][i] if shared else "6996"
        start = int(shared)
        rtl.append(
            f"LUT4 #(.INIT(16'h{init})) gate{i} (.I0(a[{0 if shared else i}]),"
            f".I1(d[{start}]),.I2(d[{start + 1}]),.I3(d[{start + 2}]),.F(b[{i}]));"
        )
        rtl.append(f"DFF sink{i} (.D(b[{i}]),.CLK(clk),.Q(c[{i}]));")
        cst.append(f'INS_LOC "gate{i}" R{row}C{col}[0][A];')
    (work / "top.v").write_text("\n".join(rtl + ["endmodule", ""]))
    (work / "pins.cst").write_text("\n".join(cst) + "\n")
    (work / "clk.sdc").write_text(
        "create_clock -name clk -period 37.037 [get_ports {clk}]\n"
    )
    (work / "build.tcl").write_text(f"""set_device -name GW1NR-9C {PART}
add_file top.v
add_file pins.cst
add_file clk.sdc
set_option -top_module top
set_option -verilog_std v2001
set_option -output_base_name probe
run syn
run pnr
""")


def vendor(work, shared, check):
    report = (work / "impl/pnr/probe_tr_content.html").read_text()
    text = " ".join(re.sub("<[^>]*>", " ", report).split())
    section = text.split(
        f"{check.title()} Analysis Report Report Command:report_timing", 1
    )[1].split("Analysis Report Report Command:", 1)[0]
    result = {}
    for path in section.split("Data Arrival Path:")[1:]:
        data, rest = path.split("Data Required Path:", 1)
        required = rest.split("Path Statistics:", 1)[0]
        # The report names logical LUT inputs, not post-swap physical pins.
        arcs = re.findall(
            r"([\d.]+) t(?:C2Q|NET|INS) \w+ \d+ (R\d+C\d+\[\d+\]\[\w\]) ((?:source|gate|sink)\d+/\w+)",
            data,
        )
        chain = [
            (round(float(d) * 1000), site, pin)
            for d, site, pin in arcs
            if not pin.endswith("/CLK")
        ]
        if len(chain) != 4:
            raise ValueError(f"Unexpected Gowin stages: {data}")
        i = int(chain[-1][2].split("/")[0].removeprefix("sink"))
        row, col = SITES[i]
        src = 0 if shared else i
        launch = f"R{SITES[src][0]}C10[0][A]"
        capture = f"R{row}C{col}[0][A]"
        expected = [
            (launch, f"source{src}/Q"),
            (capture, f"gate{i}/I0"),
            (capture, f"gate{i}/F"),
            (capture, f"sink{i}/D"),
        ]
        if [(loc, pin) for _, loc, pin in chain] != expected or i in result:
            raise ValueError(f"Unexpected Gowin placement or path: {chain}")
        arc = "tSu" if check == "setup" else "tHld"
        # Signed contribution to the minimum period or hold slack.
        adjust = round(-1000 * float(re.search(rf"(-?[\d.]+) {arc} ", required)[1]))
        if "Clock Skew 0.000 " not in rest:
            raise ValueError(f"Expected a common clock without skew: {data}")
        result[i] = [d for d, _, _ in chain] + [adjust]
    return result


def siloom(work, shared, check):
    doc = json.loads((work / "out.json").read_text())
    cells = next(iter(doc["modules"].values()))["cells"]
    text = (
        (work / "siloom.log")
        .read_text()
        .split(f"worst {check} path(s):", 1)[1]
        .split("siloom ", 1)[0]
    )
    result = {}
    for path in text.split("  #")[1:]:
        i = int(re.search(r"endpoint=sink(\d+)/D", path)[1])
        row, col = SITES[i]
        src = 0 if shared else i
        sites = {
            f"source{src}": f"X9Y{SITES[src][0] - 1}/DFF0",
            f"gate{i}": f"X{col - 1}Y{row - 1}/LUT0",
            f"sink{i}": f"X{col - 1}Y{row - 1}/DFF0",
        }
        stages = re.findall(r"\(\+(\d+)ps cell, \+(\d+)ps wire\) (\w+)", path)
        if (
            [s[2] for s in stages] != list(sites)
            or i in result
            or any(
                cells[name]["attributes"]["NEXTPNR_BEL"] != site
                for name, site in sites.items()
            )
        ):
            raise ValueError(f"Unexpected Siloom placement or path: {path}")
        edge = 37037 if check == "setup" else 0
        adjust = edge - int(re.search(r"required=(-?\d+)ps", path)[1])
        result[i] = [
            int(stages[0][0]),
            int(stages[1][1]),
            int(stages[1][0]),
            int(stages[2][1]),
            adjust,
        ]
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--db", type=Path, required=True)
    parser.add_argument("--siloom", type=Path, default=Path("target/release/siloom"))
    parser.add_argument(
        "--out", type=Path, required=True, help="new directory for reports"
    )
    args = parser.parse_args()
    args.out.mkdir(parents=True)
    writer = csv.writer(sys.stdout)
    writer.writerow(
        [
            "check",
            "fanout",
            "endpoint",
            "tool",
            "clk_q_ps",
            "wire_ps",
            "lut_ps",
            "local_ps",
            "adjust_ps",
            "total_ps",
        ]
    )
    for shared in (False, True):
        fanout = 4 if shared else 1
        work = args.out / f"fanout{fanout}"
        work.mkdir()
        design(work, shared)
        for tool, cmd in [
            ("gowin", ["gw_sh", "build.tcl"]),
            ("yosys", ["yosys", "-p", "synth_gowin -top top -json top.json", "top.v"]),
            (
                "siloom",
                [
                    args.siloom.resolve(),
                    "gowin",
                    "--part",
                    PART,
                    "--db",
                    args.db.resolve(),
                    "--json",
                    "top.json",
                    "--cst",
                    "pins.cst",
                    "--sdc",
                    "clk.sdc",
                    "--pnr-json",
                    "out.json",
                    "--report-timing",
                    "4",
                ],
            ),
        ]:
            with (work / f"{tool}.log").open("w") as log:
                subprocess.run(
                    cmd, cwd=work, stdout=log, stderr=subprocess.STDOUT, check=True
                )
        for check in ("setup", "hold"):
            for tool, parser_fn in [("gowin", vendor), ("siloom", siloom)]:
                paths = parser_fn(work, shared, check)
                if set(paths) != set(range(4)):
                    raise ValueError(f"Missing {tool} {check} paths: {paths.keys()}")
                for i, parts in sorted(paths.items()):
                    writer.writerow(
                        [check, fanout, f"sink{i}", tool, *parts, sum(parts)]
                    )


if __name__ == "__main__":
    main()
