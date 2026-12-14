"""Generate and compare fixed GW2A-18C enable banks. Never program a board."""

import argparse
import subprocess
from pathlib import Path

from fanout_gowin import site


def fixture(work, n, column, hardware):
    work.mkdir(parents=True, exist_ok=True)
    pins = [
        'IO_LOC "clk" H11;',
        'IO_PORT "clk" IO_TYPE=LVCMOS33 PULL_MODE=NONE;',
        f'INS_LOC "source" R27C{column}[1][A];',
    ]
    if hardware:
        # 256-stage Johnson counter: one shift every other clock. CE is
        # registered, so the final stage tracks phase[9] delayed one cycle.
        # A stuck-high CE shifts twice as fast and latches a failure too.
        rtl = [
            """module top(input clk, output uart_tx);
wire [256:0] x;
wire ce;
reg [9:0] phase = 0;
reg expected = 0, failed = 0;
always @(posedge clk) begin
    phase <= phase + 1'b1;
    expected <= phase[9];
    failed <= failed | (expected ^ x[256]);
end
DFF source (.CLK(clk), .D(phase[0]), .Q(ce));
assign x[0] = ~x[256];
// Hold TX idle for six extra bit times between 115200 8N1 frames.
// A receiver attached mid-stream can otherwise lock onto a data edge.
reg [7:0] divider = 0;
reg [3:0] bit_index = 0;
reg [9:0] frame = 10'h3ff;
always @(posedge clk) begin
    if (divider == 233) begin
        divider <= 0;
        if (bit_index == 15) begin
            bit_index <= 0;
            frame <= {1'b1, failed ? 8'h45 : 8'h4c, 1'b0};
        end else begin
            bit_index <= bit_index + 1'b1;
            frame <= {1'b1, frame[9:1]};
        end
    end else divider <= divider + 1'b1;
end
assign uart_tx = frame[0];"""
        ]
        pins.extend(
            [
                'IO_LOC "uart_tx" M11;',
                'IO_PORT "uart_tx" IO_TYPE=LVCMOS33 PULL_MODE=NONE DRIVE=8;',
            ]
        )
    else:
        rtl = [
            "module top(input clk, input d, input enable, output q);",
            f"wire [{n}:0] x; wire ce; assign x[0]=d; assign q=x[{n}];",
            "DFF source (.CLK(clk),.D(enable),.Q(ce));",
        ]
        pins.extend(['IO_LOC "q" N16;', 'IO_LOC "d" T13;', 'IO_LOC "enable" T2;'])
    for i in range(n):
        row, col = site(i)
        rtl.append(f"DFFE sink{i} (.CLK(clk),.CE(ce),.D(x[{i}]),.Q(x[{i + 1}]));")
        pins.append(f'INS_LOC "sink{i}" R{row}C{col}[0][A];')
    (work / "top.v").write_text("\n".join(rtl + ["endmodule", ""]))
    (work / "pins.cst").write_text("\n".join(pins) + "\n")
    (work / "clk.sdc").write_text(
        "create_clock -name clk -period 37.037 [get_ports {clk}]\n"
    )
    (work / "build.tcl").write_text("""set_device -name GW2A-18C GW2A-LV18PG256C8/I7
add_file top.v
add_file pins.cst
add_file clk.sdc
set_option -top_module top
set_option -verilog_std v2001
set_option -output_base_name probe
run syn
run pnr
""")


def compare_switches(db, work, n, column, native_path):
    from apycula import bslib, chipdb

    channel = int(column == 28)

    def bitmap(path):
        return chipdb.tile_bitmap(db, bslib.read_bitstream(str(path))[0], empty=True)

    vendor = bitmap(work / "impl/pnr/probe.fs")
    native = bitmap(native_path)
    groups = set()

    def check(x, y, dest, src, enabled=True):
        tile = db.tiles[db.grid[y][x]]
        mux = next(
            table[dest]
            for table in (tile.clock_pips, tile.pips)
            if src in table.get(dest, {})
        )
        bits = set().union(*mux.values())
        expected = set(mux[src]) if enabled else set()
        for name, image in [("vendor", vendor), ("native", native)]:
            actual = {(r, c) for r, c in bits if image[y, x][r][c]}
            if actual != expected:
                raise ValueError(
                    f"{work}: {name} X{x}Y{y}/{dest}/{src}: {actual} != {expected}"
                )
        groups.add((x, y, dest))

    spine = f"LWT{channel}"
    check(27, 27, spine, "UNK157" if channel else "UNK164")
    check(27, 0, f"LWSPINEBL{channel}", spine)
    check(27, 0, f"LWSPINETR{channel}", spine, False)
    check(27, 17, f"UNK{1049 + channel}", spine)
    check(27, 17, f"LWSPINEB1R{channel}", spine, n <= 128)
    for i in range(n):
        row, col = site(i)
        x, y = col - 1, row - 1
        tap = ((x - 1) // 4) * 4 + 2 if channel else ((x + 2) // 4) * 4 - 1
        check(tap, 0 if y < 18 else 18, "LT02" if y < 18 else "LT00", "SS00")
        check(tap, y, "LBO0", "LT01")
        check(x, y, "CE0", f"LB{channel}1")
    print(f"{work}: {len(groups)} matching switch groups on LW{channel}", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=["sweep", "check", "auto", "hardware"])
    parser.add_argument("db", type=Path)
    parser.add_argument("work", type=Path)
    args = parser.parse_args()
    cases = [(n, c) for n in (64, 128, 256) for c in (12, 28)]
    if args.mode in ("check", "auto"):
        from apycula import chipdb

        db = chipdb.load_chipdb(str(args.db))
        for n, column in cases:
            work = args.work / f"{n}-{column}"
            if args.mode == "check":
                compare_switches(
                    db, work, n, column, work / f"pair/LW{int(column == 28)}.fs"
                )
                continue
            # Check production selection separately: it retains placement and
            # considers direct clocks, unlike the forced characterization runs.
            output = work / "automatic.fs"
            result = subprocess.run(
                [
                    "target/release/siloom",
                    "gowin",
                    "--part",
                    "GW2A-LV18PG256C8/I7",
                    "--db",
                    args.db,
                    "--json",
                    work / "top.json",
                    "--cst",
                    work / "pins.cst",
                    "--sdc",
                    work / "clk.sdc",
                    "--verify",
                    "--fs",
                    output,
                ],
                check=False,
                text=True,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
            )
            expected = "LW1" if column == 28 else "LW0" if n == 256 else "fabric"
            if (
                result.returncode
                or f"selected {expected} for {n} enable sinks" not in result.stdout
            ):
                raise ValueError(f"{work}: expected {expected}\n{result.stdout}")
            if expected != "fabric":
                compare_switches(db, work, n, column, output)
            else:
                print(f"{work}: retained fabric", flush=True)
        return
    if args.mode == "hardware":
        cases = [(256, 28)]
    for n, column in cases:
        work = args.work / ("uart" if args.mode == "hardware" else f"{n}-{column}")
        fixture(work, n, column, args.mode == "hardware")
        # Keep the status counter in LUTs so the independent verifier can
        # prove it without relying on Yosys-specific RAW_ALU_LUT modes.
        synth = (
            "synth_gowin -family gw2a -noalu -nowidelut"
            if args.mode == "hardware"
            else "synth_gowin"
        )
        subprocess.run(
            ["yosys", "-qp", f"{synth} -top top -json top.json", "top.v"],
            cwd=work,
            check=True,
        )
        if args.mode == "sweep":
            subprocess.run(["gw_sh", "build.tcl"], cwd=work, check=True)
        subprocess.run(
            [
                "target/release/xtask",
                "gowin-long-wire",
                args.db,
                work / "top.json",
                work / "pins.cst",
                work / "pair",
            ],
            check=True,
        )


if __name__ == "__main__":
    main()
