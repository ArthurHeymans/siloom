//! `siloom synth`: the emitted Xilinx netlist against the RTL it came from.

use siloom_testkit::devices::{require_real_db, skip_or_fail, tool_in_path};
use std::path::{Path, PathBuf};
use std::process::Command;

/// Registered adder and counter (carry chains, enable, synchronous reset)
/// and a 15-input function (wide LUTs).
const DUT: &str = r#"
module dut(input clk, input rst, input en, input [7:0] a, input [7:0] b,
           output reg [7:0] sum, output reg [7:0] cnt, output wire par);
  always @(posedge clk) begin
    if (rst) begin sum <= 8'd0; cnt <= 8'd0; end
    else if (en) begin sum <= a + b; cnt <= cnt + 8'd1; end
  end
  assign par = ^{a, b[5:0]} ^ (a[0] & b[7]);
endmodule
"#;

/// Drives `dut` with a fixed pseudo-random sequence and prints its outputs
/// after every clock edge.
const TESTBENCH: &str = r#"
`timescale 1 ps / 1 ps
module tb;
  reg clk = 0, rst = 1, en = 0;
  reg [7:0] a = 0, b = 0;
  wire [7:0] sum, cnt;
  wire par;
  reg [31:0] lfsr = 32'hace1_2026;
  integer i;
  dut u(.clk(clk), .rst(rst), .en(en), .a(a), .b(b), .sum(sum), .cnt(cnt), .par(par));
  initial begin
    for (i = 0; i < 400; i = i + 1) begin
      lfsr = {lfsr[30:0], lfsr[31] ^ lfsr[21] ^ lfsr[1] ^ lfsr[0]};
      a = lfsr[7:0];
      b = lfsr[15:8];
      en = lfsr[16] | lfsr[17];
      rst = (i < 2) || (lfsr[23:19] == 5'd0);
      #5 clk = 1;
      #5 clk = 0;
      $display("%0d %h %h %b", i, sum, cnt, par);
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
module FDRE #(parameter INIT = 1'b0) (input C, CE, D, R, output reg Q);
  initial Q = INIT;
  always @(posedge C) if (R) Q <= 1'b0; else if (CE) Q <= D;
endmodule
module FDSE #(parameter INIT = 1'b1) (input C, CE, D, S, output reg Q);
  initial Q = INIT;
  always @(posedge C) if (S) Q <= 1'b1; else if (CE) Q <= D;
endmodule
module FDCE #(parameter INIT = 1'b0) (input C, CE, D, CLR, output reg Q);
  initial Q = INIT;
  always @(posedge C or posedge CLR) if (CLR) Q <= 1'b0; else if (CE) Q <= D;
endmodule
module FDPE #(parameter INIT = 1'b1) (input C, CE, D, PRE, output reg Q);
  initial Q = INIT;
  always @(posedge C or posedge PRE) if (PRE) Q <= 1'b1; else if (CE) Q <= D;
endmodule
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
fn simulate(dir: &Scratch, name: &str, sources: &[&Path]) -> String {
    let vvp = dir.0.join(format!("{name}.vvp"));
    let compile = Command::new("iverilog")
        .args(["-g2012", "-s", "tb", "-o"])
        .arg(&vvp)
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
    for needle in ["module dut (", "CARRY8 #(", "FDRE #(", "LUT6 #(.INIT(64'h"] {
        assert!(text.contains(needle), "missing `{needle}`");
    }
    assert!(!text.contains("CARRY4"));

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

    let expected = simulate(&dir, "rtl", &[&tb, &dut]);
    assert_eq!(expected.lines().count(), 400);
    // The stimulus exercises the logic: the outputs take many values.
    let distinct: std::collections::BTreeSet<&str> = expected
        .lines()
        .filter_map(|l| l.split_once(' ').map(|(_, rest)| rest))
        .collect();
    assert!(
        distinct.len() > 200,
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
        let got = simulate(&dir, name, &[&tb, &netlist, &models]);
        assert_eq!(got, expected, "{name}: netlist and RTL differ");
    }
}
