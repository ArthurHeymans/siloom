//! `siloom synth`: the emitted Xilinx netlist against the RTL it came from.

use siloom_testkit::devices::{require_real_db, skip_or_fail, tool_in_path};
use std::path::{Path, PathBuf};
use std::process::Command;

/// Carry chains that span more than one carry primitive (add, subtract,
/// selectable add/subtract, unsigned and signed compare, a counter), every
/// kind of flip-flop (enable, synchronous reset and set, asynchronous clear
/// and preset, falling edge), and a 15-input function for wide LUTs.
const DUT: &str = r#"
module dut(input clk, input rst, input arst, input en, input sel,
           input [11:0] a, input [11:0] b,
           output reg [11:0] sum, output reg [11:0] diff, output reg [11:0] addsub,
           output reg [7:0] cnt,
           output reg neg_q, output reg set_q, output reg clr_q, output reg pre_q,
           output wire lt, output wire slt, output wire par);
  always @(posedge clk) begin
    if (rst) begin
      sum <= 12'd0; diff <= 12'd0; addsub <= 12'd0; cnt <= 8'd0;
    end else if (en) begin
      sum <= a + b;
      diff <= a - b;
      addsub <= sel ? (a + b) : (a - b);
      cnt <= cnt + 8'd1;
    end
  end
  always @(negedge clk) neg_q <= a[0] ^ b[1];
  always @(posedge clk) if (rst) set_q <= 1'b1; else if (en) set_q <= a[2];
  always @(posedge clk or posedge arst) if (arst) clr_q <= 1'b0; else if (en) clr_q <= a[4];
  always @(posedge clk or posedge arst) if (arst) pre_q <= 1'b1; else pre_q <= b[3];
  assign lt = a < b;
  assign slt = $signed(a) < $signed(b);
  assign par = ^{a, b[5:0]} ^ (a[0] & b[7]);
endmodule
"#;

/// A registered tri-state pad. The equivalence oracle does not handle inout
/// ports, so this design is simulated without `--verify-opt`.
const PAD_DUT: &str = r#"
module dut(input clk, input rst, input arst, input en, input sel,
           input [11:0] a, input [11:0] b,
           inout wire pad, output reg seen);
  assign pad = en ? (a[5] ^ sel) : 1'bz;
  always @(posedge clk) if (rst) seen <= 1'b0; else seen <= pad ^ b[0] ^ arst;
endmodule
"#;

/// Drives `dut` with a fixed pseudo-random sequence and prints its outputs
/// once per cycle. With `PAD` defined it is the pad design: the pad is
/// driven from outside whenever the design releases it.
const TESTBENCH: &str = r#"
`timescale 1 ps / 1 ps
module tb;
  reg clk = 0, rst = 1, arst = 1, en = 0, sel = 0, ext = 0;
  reg [11:0] a = 0, b = 0;
  reg [31:0] lfsr = 32'hace1_2026;
  integer i;
`ifdef PAD
  wire pad, seen;
  assign pad = en ? 1'bz : ext;
  dut u(.clk(clk), .rst(rst), .arst(arst), .en(en), .sel(sel), .a(a), .b(b),
        .pad(pad), .seen(seen));
`else
  wire [11:0] sum, diff, addsub;
  wire [7:0] cnt;
  wire neg_q, set_q, clr_q, pre_q, lt, slt, par;
  dut u(.clk(clk), .rst(rst), .arst(arst), .en(en), .sel(sel), .a(a), .b(b),
        .sum(sum), .diff(diff), .addsub(addsub), .cnt(cnt),
        .neg_q(neg_q), .set_q(set_q), .clr_q(clr_q), .pre_q(pre_q),
        .lt(lt), .slt(slt), .par(par));
`endif
  initial begin
    for (i = 0; i < 600; i = i + 1) begin
      repeat (5) lfsr = {lfsr[30:0], lfsr[31] ^ lfsr[21] ^ lfsr[1] ^ lfsr[0]};
      a = lfsr[11:0];
      b = lfsr[23:12];
      en = lfsr[24] | lfsr[25];
      sel = lfsr[26];
      ext = lfsr[27];
      rst = (i < 2) || (lfsr[31:28] == 4'd0);
      arst = (i < 2) || (lfsr[10:7] == 4'd0 && lfsr[30]);
      #5 clk = 1;
      #5 clk = 0;
`ifdef PAD
      #1 $display("%0d %b %b", i, pad, seen);
`else
      #1 $display("%0d %h %h %h %h %b%b%b%b %b%b%b", i, sum, diff, addsub, cnt,
                  neg_q, set_q, clr_q, pre_q, lt, slt, par);
`endif
    end
    $finish;
  end
endmodule
"#;

/// Behavioural models of the primitives the netlist may use.
const UNISIM_MODELS: &str = r#"
`timescale 1 ps / 1 ps
module LUT1 #(parameter [1:0] INIT = 0) (input I0, output O);
  assign O = INIT[I0];
endmodule
module LUT2 #(parameter [3:0] INIT = 0) (input I0, I1, output O);
  assign O = INIT[{I1, I0}];
endmodule
module LUT3 #(parameter [7:0] INIT = 0) (input I0, I1, I2, output O);
  assign O = INIT[{I2, I1, I0}];
endmodule
module LUT4 #(parameter [15:0] INIT = 0) (input I0, I1, I2, I3, output O);
  assign O = INIT[{I3, I2, I1, I0}];
endmodule
module LUT5 #(parameter [31:0] INIT = 0) (input I0, I1, I2, I3, I4, output O);
  assign O = INIT[{I4, I3, I2, I1, I0}];
endmodule
module LUT6 #(parameter [63:0] INIT = 0) (input I0, I1, I2, I3, I4, I5, output O);
  assign O = INIT[{I5, I4, I3, I2, I1, I0}];
endmodule
module FDRE #(parameter INIT = 1'b0, parameter IS_C_INVERTED = 1'b0)
    (input C, CE, D, R, output reg Q);
  wire c = C ^ IS_C_INVERTED;
  initial Q = INIT;
  always @(posedge c) if (R) Q <= 1'b0; else if (CE) Q <= D;
endmodule
module FDSE #(parameter INIT = 1'b1, parameter IS_C_INVERTED = 1'b0)
    (input C, CE, D, S, output reg Q);
  wire c = C ^ IS_C_INVERTED;
  initial Q = INIT;
  always @(posedge c) if (S) Q <= 1'b1; else if (CE) Q <= D;
endmodule
module FDCE #(parameter INIT = 1'b0, parameter IS_C_INVERTED = 1'b0)
    (input C, CE, D, CLR, output reg Q);
  wire c = C ^ IS_C_INVERTED;
  initial Q = INIT;
  always @(posedge c or posedge CLR) if (CLR) Q <= 1'b0; else if (CE) Q <= D;
endmodule
module FDPE #(parameter INIT = 1'b1, parameter IS_C_INVERTED = 1'b0)
    (input C, CE, D, PRE, output reg Q);
  wire c = C ^ IS_C_INVERTED;
  initial Q = INIT;
  always @(posedge c or posedge PRE) if (PRE) Q <= 1'b1; else if (CE) Q <= D;
endmodule
module IOBUF (input I, input T, output O, inout IO);
  assign IO = T ? 1'bz : I;
  assign O = IO;
endmodule
module IBUF (input I, output O); assign O = I; endmodule
module OBUF (input I, output O); assign O = I; endmodule
module CARRY4 (input CI, CYINIT, input [3:0] DI, S, output [3:0] O, CO);
  wire [4:0] c;
  assign c[0] = CI | CYINIT;
  genvar i;
  generate for (i = 0; i < 4; i = i + 1) begin : stage
    assign O[i] = S[i] ^ c[i];
    assign c[i + 1] = S[i] ? c[i] : DI[i];
    assign CO[i] = c[i + 1];
  end endgenerate
endmodule
module CARRY8 #(parameter CARRY_TYPE = "SINGLE_CY8")
    (input CI, CI_TOP, input [7:0] DI, S, output [7:0] O, CO);
  wire [8:0] c;
  assign c[0] = CI;
  genvar i;
  generate for (i = 0; i < 8; i = i + 1) begin : stage
    assign O[i] = S[i] ^ c[i];
    assign c[i + 1] = S[i] ? c[i] : DI[i];
    assign CO[i] = c[i + 1];
  end endgenerate
endmodule
module VCC (output P); assign P = 1'b1; endmodule
module GND (output G); assign G = 1'b0; endmodule
"#;

struct Scratch(PathBuf);

impl Scratch {
    fn new(name: &str) -> Self {
        let dir = std::env::temp_dir().join(format!("siloom_{name}_{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        Self(dir)
    }

    fn write(&self, name: &str, text: &str) -> PathBuf {
        let path = self.0.join(name);
        std::fs::write(&path, text).unwrap();
        path
    }
}

impl Drop for Scratch {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

/// Run `siloom synth` on `dut.sv` and return the path of the netlist.
fn synth(dir: &Scratch, dut: &Path, name: &str, extra: &[&str]) -> (PathBuf, String) {
    let out = dir.0.join(name);
    let run = Command::new(env!("CARGO_BIN_EXE_siloom"))
        .args(["synth", "--top", "dut", "--sv"])
        .arg(dut)
        .arg("-o")
        .arg(&out)
        .args(extra)
        .output()
        .expect("run siloom synth");
    assert!(
        run.status.success(),
        "siloom synth {extra:?} failed: {}",
        String::from_utf8_lossy(&run.stderr)
    );
    (out, String::from_utf8_lossy(&run.stdout).into_owned())
}

/// Simulate the testbench with `sources` and return what it prints.
fn simulate(dir: &Scratch, name: &str, defines: &[&str], sources: &[&Path]) -> String {
    let vvp = dir.0.join(format!("{name}.vvp"));
    let compile = Command::new("iverilog")
        .args(["-g2012", "-s", "tb", "-o"])
        .arg(&vvp)
        .args(defines.iter().map(|d| format!("-D{d}")))
        .args(sources)
        .output()
        .expect("run iverilog");
    assert!(
        compile.status.success(),
        "iverilog failed on {name}: {}",
        String::from_utf8_lossy(&compile.stderr)
    );
    let sim = Command::new("vvp").arg(&vvp).output().expect("run vvp");
    assert!(sim.status.success(), "vvp failed on {name}");
    // Keep the testbench's own lines; vvp adds one about `$finish`.
    String::from_utf8_lossy(&sim.stdout)
        .lines()
        .filter(|line| line.starts_with(|c: char| c.is_ascii_digit()))
        .map(|line| format!("{line}\n"))
        .collect()
}

#[test]
fn synth_emits_xilinx_primitives_and_reports_them() {
    let dir = Scratch::new("synth_xilinx_cells");
    let dut = dir.write("dut.sv", DUT);

    let (netlist, report) = synth(&dir, &dut, "carry8.v", &["--verify-opt"]);
    assert!(report.contains("equivalence verified"), "{report}");
    let text = std::fs::read_to_string(netlist).unwrap();
    for needle in [
        "module dut (",
        "CARRY8 #(",
        "FDRE #(",
        "FDSE #(",
        "FDCE #(",
        "FDPE #(",
        ".IS_C_INVERTED(1'b1)",
    ] {
        assert!(text.contains(needle), "missing `{needle}`");
    }
    assert!(!text.contains("CARRY4"));
    // The mapper uses LUTs wider than the generic four inputs.
    assert!(
        text.contains("LUT5 #(.INIT(32'h") || text.contains("LUT6 #(.INIT(64'h"),
        "{report}"
    );

    let (netlist, _) = synth(&dir, &dut, "carry4.v", &["--carry", "carry4"]);
    let text = std::fs::read_to_string(netlist).unwrap();
    assert!(text.contains("CARRY4 ") && !text.contains("CARRY8"));

    let (netlist, report) = synth(&dir, &dut, "luts.v", &["--carry", "none", "--opt"]);
    let text = std::fs::read_to_string(netlist).unwrap();
    assert!(!text.contains("CARRY"), "{report}");

    // An undriven signal is an error unless it is asked for.
    let floating = dir.write(
        "floating.sv",
        "module dut(output y); wire nothing; assign y = nothing; endmodule\n",
    );
    let run = |extra: &[&str]| {
        Command::new(env!("CARGO_BIN_EXE_siloom"))
            .args(["synth", "--top", "dut", "--sv"])
            .arg(&floating)
            .args(extra)
            .output()
            .unwrap()
    };
    let failed = run(&[]);
    assert!(!failed.status.success());
    assert!(String::from_utf8_lossy(&failed.stderr).contains("undriven signal"));
    assert!(run(&["--undriven-zero"]).status.success());
}

/// Run `siloom synth` with `args` and return whether it succeeded and what
/// it printed on stdout and stderr.
fn synth_raw(args: &[&str]) -> (bool, String, String) {
    let out = Command::new(env!("CARGO_BIN_EXE_siloom"))
        .arg("synth")
        .args(args)
        .output()
        .expect("run siloom synth");
    (
        out.status.success(),
        String::from_utf8_lossy(&out.stdout).into_owned(),
        String::from_utf8_lossy(&out.stderr).into_owned(),
    )
}

#[test]
fn synth_keeps_black_boxes_and_refuses_what_it_cannot_lower() {
    let dir = Scratch::new("synth_xilinx_boxes");
    // A kept memory wrapper with a string and a numeric parameter.
    let boxed = dir.write(
        "boxed.sv",
        r#"
        module my_ram #(parameter NOTE = "x", parameter DEPTH = 16)
            (input clk, input [3:0] addr, input [7:0] d, output [7:0] q);
            reg [7:0] mem [0:DEPTH-1];
            always @(posedge clk) mem[addr] <= d;
            assign q = mem[addr];
        endmodule
        module dut(input clk, input [3:0] addr, input [7:0] d, output [7:0] q, output y);
            wire [7:0] raw;
            my_ram #(.NOTE("don't"), .DEPTH(16)) u_ram(.clk(clk), .addr(addr), .d(d), .q(raw));
            assign q = raw ^ {8{addr[0]}};
            assign y = ^raw;
        endmodule
    "#,
    );
    let boxed = boxed.to_str().unwrap();
    let netlist = dir.0.join("boxed.v");
    let (ok, stdout, stderr) = synth_raw(&[
        "--top",
        "dut",
        "--sv",
        boxed,
        "--blackbox",
        "my_ram",
        "--verify-opt",
        "-o",
        netlist.to_str().unwrap(),
    ]);
    assert!(ok, "{stderr}");
    assert!(stdout.contains("equivalence verified"), "{stdout}");
    assert!(stdout.contains("my_ram"), "{stdout}");
    let text = std::fs::read_to_string(&netlist).unwrap();
    assert!(text.contains("my_ram #("), "{text}");
    assert!(text.contains(".NOTE(\"don't\")"), "{text}");
    assert!(!text.contains("FDRE"), "the memory must not be flattened");

    // A name that matches no module is an error, not a flattened memory.
    let (ok, _, stderr) = synth_raw(&["--top", "dut", "--sv", boxed, "--blackbox", "my_rom"]);
    assert!(
        !ok && stderr.contains("`my_rom` is not instantiated"),
        "{stderr}"
    );

    // Yosys JSON whose cells are neither generic nor Xilinx primitives.
    let json = dir.write(
        "ice40.json",
        r#"{"modules": {"dut": {"attributes": {"top": 1},
            "ports": {"a": {"direction": "input", "bits": [2]},
                      "y": {"direction": "output", "bits": [3]}},
            "cells": {"u": {"type": "SB_LUT4", "parameters": {"LUT_INIT": "0000000000000001"},
                "port_directions": {"I0": "input", "O": "output"},
                "connections": {"I0": [2], "O": [3]}}},
            "netnames": {}}}}"#,
    );
    let json = json.to_str().unwrap();
    let (ok, _, stderr) = synth_raw(&["--json", json]);
    assert!(
        !ok && stderr.contains("not Xilinx primitives: SB_LUT4 (1)"),
        "{stderr}"
    );
    // Options that only mean something for SystemVerilog sources.
    let (ok, _, stderr) = synth_raw(&["--json", json, "--blackbox", "x"]);
    assert!(
        !ok && stderr.contains("--blackbox only applies to SystemVerilog"),
        "{stderr}"
    );
}

#[test]
fn synthesized_xilinx_netlists_simulate_like_the_rtl() {
    if let Some(tool) = ["iverilog", "vvp"].into_iter().find(|t| !tool_in_path(t)) {
        skip_or_fail(require_real_db(), tool);
        return;
    }
    let dir = Scratch::new("synth_xilinx_sim");
    let dut = dir.write("dut.sv", DUT);
    let tb = dir.write("tb.v", TESTBENCH);
    let models = dir.write("unisim_models.v", UNISIM_MODELS);

    let expected = simulate(&dir, "rtl", &[], &[&tb, &dut]);
    assert_eq!(expected.lines().count(), 600);
    // The stimulus exercises the logic: the outputs take many values.
    let distinct: std::collections::BTreeSet<&str> = expected
        .lines()
        .filter_map(|l| l.split_once(' ').map(|(_, rest)| rest))
        .collect();
    assert!(
        distinct.len() > 400,
        "only {} distinct outputs",
        distinct.len()
    );

    for (name, extra) in [
        ("carry8", &[][..]),
        ("carry8_opt", &["--verify-opt"][..]),
        ("carry4", &["--carry", "carry4"][..]),
        ("carry4_opt", &["--carry", "carry4", "--opt"][..]),
        ("luts_opt", &["--carry", "none", "--opt"][..]),
    ] {
        let (netlist, _) = synth(&dir, &dut, &format!("{name}.v"), extra);
        let got = simulate(&dir, name, &[], &[&tb, &netlist, &models]);
        assert_eq!(got, expected, "{name}: netlist and RTL differ");
    }

    // The tri-state pad: the design drives it, or the testbench does.
    let pad_dut = dir.write("pad_dut.sv", PAD_DUT);
    let expected = simulate(&dir, "pad_rtl", &["PAD"], &[&tb, &pad_dut]);
    assert_eq!(expected.lines().count(), 600);
    for value in ["0", "1"] {
        assert!(
            expected.lines().any(|l| l.ends_with(&format!(" {value}"))),
            "`seen` is never {value}"
        );
    }
    for (name, extra) in [("pad", &[][..]), ("pad_opt", &["--opt"][..])] {
        let (netlist, _) = synth(&dir, &pad_dut, &format!("{name}.v"), extra);
        let text = std::fs::read_to_string(&netlist).unwrap();
        assert!(
            text.contains("IOBUF ") && text.contains(".IO(pad)"),
            "{text}"
        );
        let got = simulate(&dir, name, &["PAD"], &[&tb, &netlist, &models]);
        assert_eq!(got, expected, "{name}: netlist and RTL differ");
    }
}
