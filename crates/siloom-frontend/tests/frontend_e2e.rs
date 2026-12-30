use siloom_frontend::{
    Budget, DspBudget, FrontendError, FrontendOptions, TargetCapabilities, elaborate_sv_source,
};
use siloom_synth::{
    AigLutMapper, ConeEquivOracle, EquivalenceResult, FlopSchema, LutSpec, TechLibrary,
};

#[test]
fn sv_comb_struct_case_and_signed_comparisons_verify_with_oracle() {
    let sv = r#"
        package alu_pkg;
            typedef enum logic [1:0] { OP_ADD = 2'd0, OP_SUB = 2'd1, OP_XOR = 2'd2, OP_CMP = 2'd3 } op_e;
            typedef struct packed {
                logic [3:0] a;
                logic [3:0] b;
                op_e op;
            } req_t;
        endpackage

        module alu_top (
            input  alu_pkg::req_t req,
            output logic [3:0] y,
            output logic s_lt,
            output logic u_eq4,
            output logic sum_eq0
        );
            import alu_pkg::*;
            always_comb begin
                unique case (req.op)
                    OP_ADD:  y = req.a + req.b;
                    OP_SUB:  y = req.a - req.b;
                    OP_XOR:  y = req.a ^ req.b;
                    default: y = {3'b0, (req.a < req.b)};
                endcase
            end
            // Signed & unsized edge cases verified by IEEE 1800-2023 semantics:
            assign s_lt    = (4'shf < 4'sh0);           // -1 < 0 => 1
            assign u_eq4   = (req.a[1:0] == 4);         // 2-bit unsigned == 4 => 0
            assign sum_eq0 = ((1 + 1) == 0);            // 32-bit (1+1) == 0 => 0
        endmodule
    "#;

    let raw = elaborate_sv_source("alu_top.sv", sv, &FrontendOptions::default())
        .expect("elaborate SV with packages/structs/enums/always_comb");
    let mut mapped = raw.clone();
    AigLutMapper::default().run(&mut mapped).expect("map LUTs");
    assert_eq!(
        ConeEquivOracle::default().check_combinational(&raw, &mapped),
        EquivalenceResult::Verified
    );

    // Independently check the signed & unsized constants against explicit constant reference.
    let const_sv = r#"
        module ccheck(input logic [1:0] a, output logic s_lt, output logic u_eq4, output logic sum_eq0);
            assign s_lt    = (4'shf < 4'sh0);
            assign u_eq4   = (a == 4);
            assign sum_eq0 = ((1 + 1) == 0);
        endmodule
    "#;
    let ref_sv = r#"
        module ccheck(input logic [1:0] a, output logic s_lt, output logic u_eq4, output logic sum_eq0);
            assign s_lt    = 1'b1;
            assign u_eq4   = 1'b0;
            assign sum_eq0 = 1'b0;
        endmodule
    "#;
    let got = elaborate_sv_source("ccheck.sv", const_sv, &FrontendOptions::default()).unwrap();
    let exp = elaborate_sv_source("ref.sv", ref_sv, &FrontendOptions::default()).unwrap();
    assert_eq!(
        ConeEquivOracle::default().check_combinational(&got, &exp),
        EquivalenceResult::Verified
    );
}

#[test]
fn sv_counter_with_sync_reset_and_io_buffers_maps_and_verifies() {
    let sv = r#"
        module blinker (
            input  logic clk,
            input  logic rst,
            output logic [5:0] led
        );
            logic [7:0] cnt;
            always_ff @(posedge clk) begin
                if (rst) cnt <= 8'd0;
                else     cnt <= cnt + 8'd1;
            end
            assign led = ~cnt[7:2];
        endmodule
    "#;

    let opts = FrontendOptions {
        io_buffers: Some(("IBUF".into(), "OBUF".into())),
        ..FrontendOptions::default()
    };
    let raw = elaborate_sv_source("blinker.sv", sv, &opts).expect("elaborate blinker");
    let dff_count = raw.cells_of_kind("DFF").count();
    let ibuf_count = raw.cells_of_kind("IBUF").count();
    let obuf_count = raw.cells_of_kind("OBUF").count();
    assert_eq!(dff_count, 8);
    assert_eq!(ibuf_count, 2);
    assert_eq!(obuf_count, 6);

    let mut mapped = raw.clone();
    AigLutMapper::default()
        .run(&mut mapped)
        .expect("map blinker");
    assert_eq!(
        ConeEquivOracle::default().check_combinational(&raw, &mapped),
        EquivalenceResult::Verified
    );
}

#[test]
fn custom_tech_library_and_fail_closed_diagnostics() {
    let custom_lib = TechLibrary {
        luts: vec![LutSpec {
            kind: "MY_LUT4",
            arity: 4,
            output_port: "Y",
            init_param: "TABLE",
            family: "custom",
        }],
        flops: vec![FlopSchema {
            kind_prefix: "MY_FF",
            suffixes: &[""],
            allow_neg_prefix: false,
            clk_port: "CK",
        }],
        comb_cells: Vec::new(),
        boxes: Vec::new(),
        ..TechLibrary::generic()
    };
    let sv = r#"
        module m(input logic clk, input logic [2:0] a, b, output logic [2:0] y);
            always_ff @(posedge clk) y <= a + b;
        endmodule
    "#;
    let opts = FrontendOptions {
        lib: custom_lib.clone(),
        ..FrontendOptions::default()
    };
    let raw = elaborate_sv_source("m.sv", sv, &opts).expect("custom lib");
    assert!(
        raw.cells
            .iter()
            .all(|c| matches!(raw.interner.resolve(c.kind), "MY_LUT4" | "MY_FF"))
    );
    let mut mapped = raw.clone();
    AigLutMapper::with_library(custom_lib.clone())
        .run(&mut mapped)
        .expect("map custom");
    assert_eq!(
        ConeEquivOracle::default()
            .with_library(custom_lib)
            .check_combinational(&raw, &mapped),
        EquivalenceResult::Verified
    );

    // Async reset fails closed cleanly instead of silently dropping reset.
    let async_sv = r#"
        module bad(input logic clk, rst_n, d, output logic q);
            always_ff @(posedge clk or negedge rst_n)
                if (!rst_n) q <= 1'b0;
                else q <= d;
        endmodule
    "#;
    let err = elaborate_sv_source("bad.sv", async_sv, &FrontendOptions::default()).unwrap_err();
    assert!(matches!(err, FrontendError::Unsupported(_)), "got {err:?}");
}

#[test]
fn gowin_blackbox_rpll_inout_iobuf_and_async_negedge_dffs() {
    let sv = r#"
        module top(
            input wire clk_in,
            input wire rst_hi,
            input wire oe,
            input wire [1:0] d_out,
            output wire [1:0] q_out,
            inout wire [1:0] dq
        );
            wire clk_fast, locked;
            rPLL #(
                .FCLKIN("27"),
                .IDIV_SEL(8),
                .FBDIV_SEL(43),
                .ODIV_SEL(4),
                .DYN_IDIV_SEL("false"),
                .DEVICE("GW2AR-18C")
            ) u_pll (
                .CLKIN(clk_in),
                .CLKFB(1'b0),
                .RESET(1'b0),
                .RESET_P(1'b0),
                .FBDSEL(6'b0),
                .IDSEL(6'b0),
                .ODSEL(6'b0),
                .PSDA(4'b0),
                .DUTYDA(4'b0),
                .FDLY(4'b0),
                .CLKOUT(clk_fast),
                .LOCK(locked),
                .CLKOUTP(),
                .CLKOUTD(),
                .CLKOUTD3()
            );
            assign dq[0] = oe ? d_out[0] : 1'bz;
            assign dq[1] = oe ? d_out[1] : 1'bz;
            reg r0, r1;
            always @(posedge clk_fast or posedge rst_hi) begin
                if (rst_hi) r0 <= 1'b0;
                else r0 <= dq[0];
            end
            always @(negedge clk_fast) begin
                r1 <= dq[1] & locked;
            end
            assign q_out = {r1, r0};
        endmodule
    "#;
    const RPLL_STUB: &str = r#"module rPLL #(
        parameter FCLKIN = "100.0",
        parameter DYN_IDIV_SEL = "false",
        parameter IDIV_SEL = 0,
        parameter FBDIV_SEL = 0,
        parameter ODIV_SEL = 8,
        parameter DEVICE = "GW1N-1"
    ) (
        output wire CLKOUT,
        output wire LOCK,
        output wire CLKOUTP,
        output wire CLKOUTD,
        output wire CLKOUTD3,
        input wire RESET,
        input wire RESET_P,
        input wire CLKIN,
        input wire CLKFB,
        input wire [5:0] FBDSEL,
        input wire [5:0] IDSEL,
        input wire [5:0] ODSEL,
        input wire [3:0] PSDA,
        input wire [3:0] DUTYDA,
        input wire [3:0] FDLY
    );
    endmodule"#;
    let opts = FrontendOptions {
        top: Some("top".into()),
        io_buffers: Some(("IBUF".into(), "OBUF".into())),
        iobuf_kind: Some("IOBUF".into()),
        target: TargetCapabilities::all(),
        black_box_stubs: vec![("rPLL".into(), RPLL_STUB.into())],
        clock_output_ports: vec![("rPLL".into(), "CLKOUT".into())],
        ..FrontendOptions::default()
    };
    let nl = elaborate_sv_source("top.v", sv, &opts).expect("elaborate gowin features");
    let count = |kind: &str| nl.cells_of_kind(kind).count();
    assert_eq!(count("rPLL"), 1);
    assert_eq!(count("IOBUF"), 2);
    assert_eq!(count("DFFC"), 1);
    assert_eq!(count("DFFN"), 1);
    let pll = nl
        .cells
        .iter()
        .find(|c| nl.interner.resolve(c.kind) == "rPLL")
        .unwrap();
    assert_eq!(pll.params["FCLKIN"], "27");
    assert_eq!(pll.params["DEVICE"], "GW2AR-18C");
    assert_eq!(pll.params["DYN_IDIV_SEL"], "false");
    assert!(
        nl.top_ports
            .iter()
            .any(|p| p.name == "dq" && p.dir == siloom_ir::PortDir::Inout && p.bits.len() == 2)
    );
}

#[test]
fn gowin_infers_sdpb_bsram_for_sync_fifo_memory() {
    let sv = r#"
        module fifo_ram(
            input wire clk,
            input wire rst,
            input wire wr_en,
            input wire [7:0] wr_addr,
            input wire [7:0] wr_data,
            input wire [7:0] rd_addr,
            output reg [7:0] rd_data
        );
            reg [7:0] mem [0:255];
            always @(posedge clk) begin
                if (!rst) begin
                    if (wr_en)
                        mem[wr_addr] <= wr_data;
                    rd_data <= mem[rd_addr];
                end
            end
        endmodule
    "#;
    let opts = FrontendOptions {
        top: Some("fifo_ram".into()),
        io_buffers: Some(("IBUF".into(), "OBUF".into())),
        blast_memories_up_to: 256,
        target: TargetCapabilities::all(),
        ..FrontendOptions::default()
    };
    let nl = elaborate_sv_source("fifo_ram.v", sv, &opts).expect("infer SDPB");
    let sdpb_cells: Vec<_> = nl
        .cells_of_kind(siloom_synth::generic::GENERIC_SDP_RAM)
        .collect();
    assert_eq!(
        sdpb_cells.len(),
        1,
        "expected 1 inferred $siloom_sdp_ram cell"
    );
    assert_eq!(sdpb_cells[0].params["BIT_WIDTH"], "8");
    assert_eq!(sdpb_cells[0].params["READ_MODE"], "0");
    // Data array and read register were absorbed into the BSRAM — zero DFFs remain.
    let dffs = nl
        .cells
        .iter()
        .filter(|c| nl.interner.resolve(c.kind).starts_with("DFF"))
        .count();
    assert_eq!(dffs, 0, "expected 0 DFFs after BSRAM inference, got {dffs}");
}

#[test]
fn gowin_extracts_dffe_dffre_and_sweeps_dead_registers() {
    let sv = r#"
        module ctrl_ffs(
            input wire clk,
            input wire rst,
            input wire en,
            input wire [3:0] d,
            output reg [3:0] q_re,
            output reg [3:0] q_e
        );
            reg [7:0] dead_reg;
            always @(posedge clk) begin
                dead_reg <= dead_reg + 8'd1;
                if (rst)
                    q_re <= 4'd0;
                else if (en)
                    q_re <= d;
                if (en)
                    q_e <= d;
            end
        endmodule
    "#;
    let opts = FrontendOptions {
        top: Some("ctrl_ffs".into()),
        io_buffers: Some(("IBUF".into(), "OBUF".into())),
        target: TargetCapabilities::all(),
        ..FrontendOptions::default()
    };
    let nl = elaborate_sv_source("ctrl_ffs.v", sv, &opts).expect("elaborate ctrl_ffs");
    let count = |kind: &str| nl.cells_of_kind(kind).count();
    assert_eq!(count("DFFRE"), 4, "expected 4 DFFREs");
    assert_eq!(count("DFFE"), 4, "expected 4 DFFEs");
    assert_eq!(count("DFF"), 0, "dead_reg should be swept");
}

#[test]
fn gowin_plla_stub_and_hierarchical_inout_passthrough() {
    let sv = r#"
        module child_io(
            input wire clk,
            input wire oe,
            input wire [1:0] tx,
            output reg [1:0] rx,
            inout wire [1:0] dq_io
        );
            assign dq_io = oe ? tx : 2'bzz;
            always @(posedge clk) begin
                rx <= dq_io;
            end
        endmodule

        module top(
            input wire clkin,
            input wire oe,
            input wire [1:0] tx,
            output wire [1:0] rx,
            inout wire [1:0] pad_dq
        );
            wire clk_out;
            wire lock;
            PLLA #(
                .FCLKIN("50"),
                .IDIV_SEL(1),
                .MDIV_SEL(12),
                .ODIV0_SEL(5),
                .CLKOUT0_EN("TRUE")
            ) u_pll (
                .CLKIN(clkin),
                .CLKFB(1'b0),
                .RESET(1'b0),
                .PLLPWD(1'b0),
                .RESET_I(1'b0),
                .RESET_O(1'b0),
                .PSSEL(3'b0),
                .PSDIR(1'b0),
                .PSPULSE(1'b0),
                .SSCPOL(1'b0),
                .SSCON(1'b0),
                .SSCMDSEL(7'b0),
                .SSCMDSEL_FRAC(3'b0),
                .MDCLK(1'b0),
                .MDOPC(2'b0),
                .MDAINC(1'b0),
                .MDWDI(8'b0),
                .CLKOUT0(clk_out),
                .CLKOUT1(),
                .CLKOUT2(),
                .CLKOUT3(),
                .CLKOUT4(),
                .CLKOUT5(),
                .CLKOUT6(),
                .CLKFBOUT(),
                .MDRDO(),
                .LOCK(lock)
            );
            child_io u_child (
                .clk(clk_out),
                .oe(oe & lock),
                .tx(tx),
                .rx(rx),
                .dq_io(pad_dq)
            );
        endmodule
    "#;
    const PLLA_STUB: &str = r#"module PLLA #(
        parameter FCLKIN = "100.0",
        parameter IDIV_SEL = 1,
        parameter FBDIV_SEL = 1,
        parameter MDIV_SEL = 8,
        parameter ODIV0_SEL = 8,
        parameter CLKOUT0_EN = "TRUE"
    ) (
        output wire LOCK,
        output wire CLKOUT0,
        output wire CLKOUT1,
        output wire CLKOUT2,
        output wire CLKOUT3,
        output wire CLKOUT4,
        output wire CLKOUT5,
        output wire CLKOUT6,
        output wire CLKFBOUT,
        output wire [7:0] MDRDO,
        input wire CLKIN,
        input wire CLKFB,
        input wire RESET,
        input wire PLLPWD,
        input wire RESET_I,
        input wire RESET_O,
        input wire [2:0] PSSEL,
        input wire PSDIR,
        input wire PSPULSE,
        input wire SSCPOL,
        input wire SSCON,
        input wire [6:0] SSCMDSEL,
        input wire [2:0] SSCMDSEL_FRAC,
        input wire MDCLK,
        input wire [1:0] MDOPC,
        input wire MDAINC,
        input wire [7:0] MDWDI
    );
    endmodule"#;
    let opts = FrontendOptions {
        top: Some("top".into()),
        io_buffers: Some(("IBUF".into(), "OBUF".into())),
        iobuf_kind: Some("IOBUF".into()),
        target: TargetCapabilities::all(),
        black_box_stubs: vec![("PLLA".into(), PLLA_STUB.into())],
        clock_output_ports: vec![("PLLA".into(), "CLKOUT".into())],
        ..FrontendOptions::default()
    };
    let nl = elaborate_sv_source("top.v", sv, &opts).expect("elaborate PLLA + hier inout");
    let count = |kind: &str| nl.cells_of_kind(kind).count();
    assert_eq!(count("PLLA"), 1);
    assert_eq!(count("IOBUF"), 2);
    assert!(
        nl.top_ports
            .iter()
            .any(|p| p.name == "pad_dq" && p.dir == siloom_ir::PortDir::Inout && p.bits.len() == 2)
    );
}

#[test]
fn gowin_use_before_declare_wide_bsram_slice_and_init_rom() {
    let sv = r#"
        module top(
            input wire clk,
            input wire we,
            input wire [4:0] waddr,
            input wire [49:0] wdata,
            input wire [4:0] raddr,
            output reg [49:0] rdata,
            input wire [5:0] rom_addr,
            output reg [35:0] rom_data,
            output wire forward_ref_out
        );
            assign forward_ref_out = later_sig;
            wire later_sig = we;

            reg [49:0] wide_ram [0:31];
            always @(posedge clk) begin
                if (we) wide_ram[waddr] <= wdata;
                rdata <= wide_ram[raddr];
            end

            reg [35:0] init_rom [0:63];
            integer i;
            initial for (i = 0; i < 64; i = i + 1)
                init_rom[i] = {18'h12345, 18'h2aaaa} ^ i[35:0];
            always @(posedge clk) begin
                rom_data <= init_rom[rom_addr];
            end
        endmodule
    "#;
    let opts = FrontendOptions {
        top: Some("top".into()),
        target: TargetCapabilities::all(),
        ..FrontendOptions::default()
    };
    let nl = elaborate_sv_source("top.v", sv, &opts).expect("elaborate wide BSRAM + ROM");
    let bsrams: Vec<_> = nl
        .cells
        .iter()
        .filter(|c| {
            let k = nl.interner.resolve(c.kind);
            k == siloom_synth::generic::GENERIC_SDP_RAM
        })
        .collect();
    // 50-bit RAM slices into 2 BSRAMs (36 + 16), 36-bit initialized ROM slices into 2x 18-bit SDPX9B.
    assert_eq!(
        bsrams.len(),
        4,
        "expected 2 wide-RAM + 2 init-ROM BSRAM slices"
    );
    let init_bsrams = bsrams
        .iter()
        .filter(|c| c.params.keys().any(|k| k.starts_with("INIT_RAM_")))
        .count();
    assert_eq!(
        init_bsrams, 2,
        "initialized ROM slices must emit INIT_RAM_*"
    );
}

#[test]
fn affine_indexed_part_select_avoids_barrel_shifter() {
    let sv = r#"
        module top(
            input wire clk,
            input wire we,
            input wire [2:0] idx,
            input wire [8:0] rdata,
            output reg [71:0] burst
        );
            always @(posedge clk) begin
                if (we) burst[idx*9 +: 9] <= rdata;
            end
        endmodule
    "#;
    let opts = FrontendOptions {
        top: Some("top".into()),
        target: TargetCapabilities::all(),
        ..FrontendOptions::default()
    };
    let mut nl = elaborate_sv_source("top.v", sv, &opts).expect("elaborate indexed part-select");
    siloom_synth::AigLutMapper::with_library(opts.lib.clone())
        .run(&mut nl)
        .expect("map indexed part-select");
    let lut_count = nl
        .cells
        .iter()
        .filter(|c| nl.interner.resolve(c.kind).starts_with("LUT"))
        .count();
    let alu_count = nl.cells_of_kind("ALU").count();
    // Without affine-shift lowering, `burst[idx*9 +: 9] <= rdata` emits >5,000 LUTs and >200 ALUs.
    assert!(
        lut_count < 160,
        "expected compact one-hot lowering (<160 LUTs post-map), got {lut_count} LUTs"
    );
    assert_eq!(
        alu_count, 0,
        "expected zero ALUs after dead-cell sweep of affine shift index"
    );
}

#[test]
fn affine_edge_cases_sub_wrap_signed_1bit_and_mux_shared_idx() {
    // Regression tests for:
    // 1. Sub modular wraparound (`x - (-3'sd1)` at x=7 must wrap to 0, not 8)
    // 2. Signed 1-bit comparison (`x < 1'sb0` at x=1 must be 1, not folded to 0)
    // 3. Mux-absorbed index (`i = c ? a : b; y = d ? 2'b00 : i; z = 16'h1 << (i * 4)`)
    let sv = r#"
        module top(
            input wire [2:0] x,
            input wire signed s1,
            input wire c,
            input wire d,
            input wire [1:0] a,
            input wire [1:0] b,
            output wire [15:0] y_sub,
            output wire y_s1,
            output wire [1:0] y_mux,
            output wire [15:0] z_mux
        );
            wire signed [2:0] sh = x - (-3'sd1);
            assign y_sub = 16'h0001 << sh;
            assign y_s1 = s1 < 1'sb0;
            wire [1:0] i = c ? a : b;
            assign y_mux = d ? 2'b00 : i;
            assign z_mux = 16'h0001 << (i * 4);
        endmodule
    "#;
    let opts = FrontendOptions {
        top: Some("top".into()),
        target: TargetCapabilities::all(),
        ..FrontendOptions::default()
    };
    let nl = elaborate_sv_source("top.v", sv, &opts).expect("elaborate affine edge cases");
    // Evaluate combinational netlist by simulating LUTs for a concrete input vector:
    // x = 3'b111 (sh wraps to 0 -> y_sub = 16'h0001), s1 = 1 (y_s1 = 1),
    // c = 1, d = 0, a = 2'b01, b = 2'b00 (i = 1 -> y_mux = 1, z_mux = 16'h0010).
    let mut vals: std::collections::BTreeMap<siloom_ir::NetId, bool> =
        std::collections::BTreeMap::new();
    let set_port =
        |vals: &mut std::collections::BTreeMap<siloom_ir::NetId, bool>, name: &str, v: u32| {
            let p = nl.top_ports.iter().find(|p| p.name == name).unwrap();
            for (bit, sig) in p.bits.iter().enumerate() {
                if let siloom_ir::Signal::Net(nid) = *sig {
                    vals.insert(nid, ((v >> bit) & 1) != 0);
                }
            }
        };
    set_port(&mut vals, "x", 7);
    set_port(&mut vals, "s1", 1);
    set_port(&mut vals, "c", 1);
    set_port(&mut vals, "d", 0);
    set_port(&mut vals, "a", 1);
    set_port(&mut vals, "b", 0);
    let eval_sig = |vals: &std::collections::BTreeMap<siloom_ir::NetId, bool>,
                    sig: siloom_ir::Signal| match sig {
        siloom_ir::Signal::Const(siloom_ir::ConstBit::One) => Some(true),
        siloom_ir::Signal::Const(_) => Some(false),
        siloom_ir::Signal::Net(nid) => vals.get(&nid).copied(),
    };
    for _ in 0..nl.cells.len() + 2 {
        let mut changed = false;
        for cell in &nl.cells {
            let kind = nl.interner.resolve(cell.kind);
            if !kind.starts_with("LUT") {
                continue;
            }
            let out_sig = cell
                .ports
                .iter()
                .find(|p| p.dir == siloom_ir::PortDir::Output)
                .unwrap()
                .signal;
            let siloom_ir::Signal::Net(out_nid) = out_sig else {
                continue;
            };
            if vals.contains_key(&out_nid) {
                continue;
            }
            let mut idx = 0usize;
            let mut ready = true;
            for p in &cell.ports {
                if p.dir == siloom_ir::PortDir::Input {
                    let pname = nl.interner.resolve(p.port);
                    let pos: usize = pname.strip_prefix('I').unwrap().parse().unwrap();
                    if let Some(bit) = eval_sig(&vals, p.signal) {
                        if bit {
                            idx |= 1 << pos;
                        }
                    } else {
                        ready = false;
                        break;
                    }
                }
            }
            if ready {
                let init = cell.params.get("INIT").unwrap();
                let bit = init.as_bytes()[init.len() - 1 - idx] == b'1';
                vals.insert(out_nid, bit);
                changed = true;
            }
        }
        if !changed {
            break;
        }
    }
    let read_port = |name: &str| -> u32 {
        let p = nl.top_ports.iter().find(|p| p.name == name).unwrap();
        let mut acc = 0u32;
        for (bit, &sig) in p.bits.iter().enumerate() {
            if eval_sig(&vals, sig).expect("output evaluated") {
                acc |= 1 << bit;
            }
        }
        acc
    };
    assert_eq!(read_port("y_sub"), 0x0001, "3-bit Sub wraparound failed");
    assert_eq!(read_port("y_s1"), 1, "signed 1-bit `< 1'sb0` failed");
    assert_eq!(read_port("y_mux"), 1, "y_mux failed");
    assert_eq!(read_port("z_mux"), 0x0010, "mux-shared affine shift failed");
}

#[test]
fn nested_and_lane_ce_compose_with_sync_reset_and_priority_mux_verifies() {
    let sv = r#"
module top (
    input  logic        clk,
    input  logic        rst,
    input  logic        en,
    input  logic        lo_we,
    input  logic        hi_we,
    input  logic [7:0]  d_lo,
    input  logic [7:0]  d_hi,
    input  logic [4:0]  sel,
    input  logic [3:0]  a0, a1, a2, a3, a4, def_v,
    output logic [15:0] q,
    output logic [3:0]  pmux
);
    always_ff @(posedge clk) begin
        if (rst) begin
            q <= 16'h0000;
        end else if (en) begin
            if (lo_we) q[7:0]  <= d_lo;
            if (hi_we) q[15:8] <= d_hi;
        end
    end

    always_comb begin
        if (sel[0])      pmux = a0;
        else if (sel[1]) pmux = a1;
        else if (sel[2]) pmux = a2;
        else if (sel[3]) pmux = a3;
        else if (sel[4]) pmux = a4;
        else             pmux = def_v;
    end
endmodule
"#;
    let opts = FrontendOptions {
        top: Some("top".into()),
        target: TargetCapabilities::all(),
        ..FrontendOptions::default()
    };
    let nl = elaborate_sv_source("lane_ce.sv", sv, &opts).expect("elaborate lane_ce");
    let mut mapped = nl.clone();
    AigLutMapper::with_library(opts.lib.clone())
        .run(&mut mapped)
        .expect("map lane_ce");
    assert_eq!(
        ConeEquivOracle::default()
            .with_library(opts.lib.clone())
            .check_combinational(&nl, &mapped),
        EquivalenceResult::Verified
    );

    let mut dffre_count = 0usize;
    let mut ce_nets = std::collections::BTreeSet::new();
    for cell in &mapped.cells {
        if mapped.interner.resolve(cell.kind) == "DFFRE" {
            dffre_count += 1;
            let ce = cell
                .ports
                .iter()
                .find(|p| mapped.interner.resolve(p.port) == "CE")
                .expect("DFFRE has CE")
                .signal;
            if let siloom_ir::Signal::Net(nid) = ce {
                ce_nets.insert(nid);
            }
        }
    }
    assert_eq!(dffre_count, 16, "all 16 bits should emit DFFRE");
    assert_eq!(
        ce_nets.len(),
        2,
        "byte lanes should share exactly 2 composed CE nets"
    );

    // Independently evaluate `pmux` with overlapping `sel` bits (`sel = 5'b10110`
    // must pick `a1`, and `sel = 5'b00000` must pick `def_v`) and verify the
    // composed lane `CE` signals evaluate to `en & lo_we` and `en & hi_we`.
    let eval_mapped = |inputs: &[(&str, u32)]| -> rustc_hash::FxHashMap<siloom_ir::NetId, bool> {
        let mut vals = rustc_hash::FxHashMap::default();
        for &(name, val) in inputs {
            let port = mapped.top_ports.iter().find(|p| p.name == name).unwrap();
            for (bit, &sig) in port.bits.iter().enumerate() {
                if let siloom_ir::Signal::Net(nid) = sig {
                    vals.insert(nid, ((val >> bit) & 1) != 0);
                }
            }
        }
        let eval_sig = |vals: &rustc_hash::FxHashMap<siloom_ir::NetId, bool>,
                        sig: siloom_ir::Signal| match sig {
            siloom_ir::Signal::Const(siloom_ir::ConstBit::One) => Some(true),
            siloom_ir::Signal::Const(_) => Some(false),
            siloom_ir::Signal::Net(n) => vals.get(&n).copied(),
        };
        loop {
            let mut changed = false;
            for cell in &mapped.cells {
                let kind = mapped.interner.resolve(cell.kind);
                if !kind.starts_with("LUT") {
                    continue;
                }
                let out_nid = match cell
                    .ports
                    .iter()
                    .find(|p| p.dir == siloom_ir::PortDir::Output)
                    .unwrap()
                    .signal
                {
                    siloom_ir::Signal::Net(n) => n,
                    _ => continue,
                };
                if vals.contains_key(&out_nid) {
                    continue;
                }
                let mut idx = 0usize;
                let mut ready = true;
                for p in &cell.ports {
                    if p.dir == siloom_ir::PortDir::Input {
                        let pos: usize = mapped
                            .interner
                            .resolve(p.port)
                            .strip_prefix('I')
                            .unwrap()
                            .parse()
                            .unwrap();
                        if let Some(bit) = eval_sig(&vals, p.signal) {
                            if bit {
                                idx |= 1 << pos;
                            }
                        } else {
                            ready = false;
                            break;
                        }
                    }
                }
                if ready {
                    let init = cell.params.get("INIT").unwrap();
                    let bit = init.as_bytes()[init.len() - 1 - idx] == b'1';
                    vals.insert(out_nid, bit);
                    changed = true;
                }
            }
            if !changed {
                break;
            }
        }
        vals
    };

    let read_pmux = |vals: &rustc_hash::FxHashMap<siloom_ir::NetId, bool>| -> u32 {
        let p = mapped.top_ports.iter().find(|p| p.name == "pmux").unwrap();
        let mut acc = 0u32;
        for (bit, &sig) in p.bits.iter().enumerate() {
            let siloom_ir::Signal::Net(n) = sig else {
                continue;
            };
            if vals[&n] {
                acc |= 1 << bit;
            }
        }
        acc
    };

    let base_inputs = [
        ("a0", 0xA),
        ("a1", 0x5),
        ("a2", 0x3),
        ("a3", 0xC),
        ("a4", 0x9),
        ("def_v", 0x7),
    ];
    let v_overlap = eval_mapped(&[
        ("sel", 0b10110),
        ("en", 1),
        ("lo_we", 1),
        ("hi_we", 0),
        base_inputs[0],
        base_inputs[1],
        base_inputs[2],
        base_inputs[3],
        base_inputs[4],
        base_inputs[5],
    ]);
    assert_eq!(
        read_pmux(&v_overlap),
        0x5,
        "overlapping sel=10110 must pick a1"
    );
    let active_ces = ce_nets.iter().filter(|n| v_overlap[n]).count();
    assert_eq!(
        active_ces, 1,
        "only lo lane CE should be high when lo_we=1, hi_we=0"
    );

    let v_def = eval_mapped(&[
        ("sel", 0b00000),
        ("en", 0),
        ("lo_we", 1),
        ("hi_we", 1),
        base_inputs[0],
        base_inputs[1],
        base_inputs[2],
        base_inputs[3],
        base_inputs[4],
        base_inputs[5],
    ]);
    assert_eq!(read_pmux(&v_def), 0x7, "sel=00000 must pick def_v");
    let active_ces_off = ce_nets.iter().filter(|n| v_def[n]).count();
    assert_eq!(active_ces_off, 0, "both lane CEs must be low when en=0");
}

#[test]
fn mux_tree_flattening_hold_pruning_const_cmp_and_wide_alu_verify() {
    let sv = r#"
module top (
    input  logic        clk,
    input  logic        rst,
    input  logic        s1,
    input  logic        s2,
    input  logic        s3,
    input  logic [7:0]  a,
    input  logic [7:0]  b,
    input  logic [15:0] x,
    input  logic [31:0] add_a,
    input  logic [31:0] add_b,
    output logic [7:0]  q,
    output logic        lt256,
    output logic        le256,
    output logic        lt0,
    output logic        le_max,
    output logic [31:0] sum32
);
    always_ff @(posedge clk) begin
        if (rst) begin
            q <= 8'h5A;
        end else if (s1) begin
            if (s2) q <= a;
            // else hold (sibling-hold branch for s2)
        end else if (s3) begin
            q <= b;
            // else hold
        end
    end

    assign lt256  = (x < 16'd256);
    assign le256  = (x <= 16'd256);
    assign lt0    = (x < 16'd0);
    assign le_max = (x <= 16'hFFFF);
    assign sum32  = add_a + add_b;
endmodule
"#;
    let opts = FrontendOptions {
        top: Some("top".into()),
        target: TargetCapabilities::all(),
        ..FrontendOptions::default()
    };
    let nl = elaborate_sv_source("flat_and_arith.sv", sv, &opts).expect("elaborate");
    let mut mapped = nl.clone();
    AigLutMapper::with_library(opts.lib.clone())
        .run(&mut mapped)
        .expect("map");

    // 32-bit addition should use hard ALU carry chains (not the old <=24-bit LUT fallback).
    let alu_count = mapped.cells_of_kind("ALU").count();
    assert_eq!(alu_count, 32, "32-bit adder should emit 32 ALU cells");

    // Exhaustively check next-state semantics of `q` across all 16 `(rst, s1, s2, s3)`
    // combinations and boundary cases of `x < 256`, `x <= 256`, `x < 0`, `x <= 0xFFFF`.
    let eval_all = |inputs: &[(&str, u32)], q_cur: u8| {
        let mut vals = rustc_hash::FxHashMap::default();
        for &(name, val) in inputs {
            let port = mapped.top_ports.iter().find(|p| p.name == name).unwrap();
            for (bit, &sig) in port.bits.iter().enumerate() {
                if let siloom_ir::Signal::Net(nid) = sig {
                    vals.insert(nid, ((val >> bit) & 1) != 0);
                }
            }
        }
        // Seed current `q` state on DFF Q nets.
        let q_port = mapped.top_ports.iter().find(|p| p.name == "q").unwrap();
        for (bit, &sig) in q_port.bits.iter().enumerate() {
            if let siloom_ir::Signal::Net(nid) = sig {
                vals.insert(nid, ((q_cur >> bit) & 1) != 0);
            }
        }
        let eval_sig = |vals: &rustc_hash::FxHashMap<siloom_ir::NetId, bool>,
                        sig: siloom_ir::Signal| match sig {
            siloom_ir::Signal::Const(siloom_ir::ConstBit::One) => Some(true),
            siloom_ir::Signal::Const(_) => Some(false),
            siloom_ir::Signal::Net(n) => vals.get(&n).copied(),
        };
        loop {
            let mut changed = false;
            for cell in &mapped.cells {
                let kind = mapped.interner.resolve(cell.kind);
                if kind == "ALU" && cell.params.get("ALU_MODE").map(String::as_str) == Some("0") {
                    let pin = |name: &str| {
                        cell.ports
                            .iter()
                            .find(|p| mapped.interner.resolve(p.port) == name)
                            .map(|p| p.signal)
                    };
                    let (Some(siloom_ir::Signal::Net(sum_n)), Some(siloom_ir::Signal::Net(co_n))) =
                        (pin("SUM"), pin("COUT"))
                    else {
                        continue;
                    };
                    if vals.contains_key(&sum_n) && vals.contains_key(&co_n) {
                        continue;
                    }
                    if let (Some(i0), Some(i1), Some(cin)) = (
                        pin("I0").and_then(|s| eval_sig(&vals, s)),
                        pin("I1").and_then(|s| eval_sig(&vals, s)),
                        pin("CIN").and_then(|s| eval_sig(&vals, s)),
                    ) {
                        let sum = i0 ^ i1 ^ cin;
                        let cout = (i0 & i1) | (cin & (i0 ^ i1));
                        vals.insert(sum_n, sum);
                        vals.insert(co_n, cout);
                        changed = true;
                    }
                    continue;
                }
                if !kind.starts_with("LUT") {
                    continue;
                }
                let out_nid = match cell
                    .ports
                    .iter()
                    .find(|p| p.dir == siloom_ir::PortDir::Output)
                    .unwrap()
                    .signal
                {
                    siloom_ir::Signal::Net(n) => n,
                    _ => continue,
                };
                if vals.contains_key(&out_nid) {
                    continue;
                }
                let mut idx = 0usize;
                let mut ready = true;
                for p in &cell.ports {
                    if p.dir == siloom_ir::PortDir::Input {
                        let pos: usize = mapped
                            .interner
                            .resolve(p.port)
                            .strip_prefix('I')
                            .unwrap()
                            .parse()
                            .unwrap();
                        if let Some(bit) = eval_sig(&vals, p.signal) {
                            if bit {
                                idx |= 1 << pos;
                            }
                        } else {
                            ready = false;
                            break;
                        }
                    }
                }
                if ready {
                    let init = cell.params.get("INIT").unwrap();
                    let bit = init.as_bytes()[init.len() - 1 - idx] == b'1';
                    vals.insert(out_nid, bit);
                    changed = true;
                }
            }
            if !changed {
                break;
            }
        }
        vals
    };

    let q_cur = 0x3Cu8;
    let a_val = 0xA5u8;
    let b_val = 0x91u8;
    for bits in 0..16u32 {
        let rst = (bits & 1) != 0;
        let s1 = ((bits >> 1) & 1) != 0;
        let s2 = ((bits >> 2) & 1) != 0;
        let s3 = ((bits >> 3) & 1) != 0;
        let vals = eval_all(
            &[
                ("rst", u32::from(rst)),
                ("s1", u32::from(s1)),
                ("s2", u32::from(s2)),
                ("s3", u32::from(s3)),
                ("a", u32::from(a_val)),
                ("b", u32::from(b_val)),
                ("x", 256),
            ],
            q_cur,
        );
        let q_port = mapped.top_ports.iter().find(|p| p.name == "q").unwrap();
        let mut q_next = 0u8;
        for (bit, &sig) in q_port.bits.iter().enumerate() {
            let siloom_ir::Signal::Net(qnid) = sig else {
                panic!("q bit not a net");
            };
            let dff = mapped
                .cells
                .iter()
                .find(|c| {
                    c.ports.iter().any(|p| {
                        p.dir == siloom_ir::PortDir::Output
                            && p.signal == siloom_ir::Signal::Net(qnid)
                    })
                })
                .expect("q bit driven by DFF");
            let kind = mapped.interner.resolve(dff.kind);
            let read_pin = |name: &str| -> Option<bool> {
                dff.ports
                    .iter()
                    .find(|p| mapped.interner.resolve(p.port) == name)
                    .map(|p| match p.signal {
                        siloom_ir::Signal::Const(siloom_ir::ConstBit::One) => true,
                        siloom_ir::Signal::Const(_) => false,
                        siloom_ir::Signal::Net(n) => vals[&n],
                    })
            };
            let bit_next = if kind == "DFFRE" && read_pin("RESET") == Some(true) {
                false
            } else if kind == "DFFSE" && read_pin("SET") == Some(true) {
                true
            } else if read_pin("CE").unwrap_or(true) {
                read_pin("D").unwrap()
            } else {
                ((q_cur >> bit) & 1) != 0
            };
            if bit_next {
                q_next |= 1 << bit;
            }
        }
        let expected = if rst {
            0x5A
        } else if s1 {
            if s2 { a_val } else { q_cur }
        } else if s3 {
            b_val
        } else {
            q_cur
        };
        assert_eq!(
            q_next, expected,
            "next-state mismatch for rst={rst} s1={s1} s2={s2} s3={s3}"
        );
    }

    for &xv in &[0u32, 1, 255, 256, 257, 0xFFFF] {
        let vals = eval_all(&[("x", xv)], 0);
        let read_bit = |name: &str| -> bool {
            let p = mapped.top_ports.iter().find(|p| p.name == name).unwrap();
            match p.bits[0] {
                siloom_ir::Signal::Const(siloom_ir::ConstBit::One) => true,
                siloom_ir::Signal::Const(_) => false,
                siloom_ir::Signal::Net(n) => vals[&n],
            }
        };
        assert_eq!(read_bit("lt256"), xv < 256, "lt256 failed at x={xv}");
        assert_eq!(read_bit("le256"), xv <= 256, "le256 failed at x={xv}");
        assert!(!read_bit("lt0"), "lt0 failed at x={xv}");
        assert!(read_bit("le_max"), "le_max failed at x={xv}");
    }

    for &(aa, bb) in &[(0xFFFF_FFFFu32, 1u32), (0x1234_5678, 0x9ABC_DEF0)] {
        let vals = eval_all(&[("add_a", aa), ("add_b", bb)], 0);
        let p = mapped.top_ports.iter().find(|p| p.name == "sum32").unwrap();
        let mut got = 0u32;
        for (bit, &sig) in p.bits.iter().enumerate() {
            if let siloom_ir::Signal::Net(n) = sig
                && vals[&n]
            {
                got |= 1 << bit;
            }
        }
        assert_eq!(
            got,
            aa.wrapping_add(bb),
            "sum32 failed for {aa:#x} + {bb:#x}"
        );
    }
}

#[test]
fn shared_hold_free_decoder_does_not_duplicate_logic_and_const_left_cmp_verifies() {
    // Regression: a hold-free mux tree shared between a top output `d` and `q <= d`
    // must not be flattened into a duplicate data cone.
    let sv = r#"
module top (
    input  logic       clk,
    input  logic [2:0] sel,
    input  logic [7:0] a0, a1, a2, a3, a4, a5, a6, a7,
    input  logic [7:0] x,
    output logic [7:0] d,
    output logic [7:0] q,
    output logic       const_lt_x
);
    always_comb begin
        if (sel == 3'd0)      d = a0;
        else if (sel == 3'd1) d = a1;
        else if (sel == 3'd2) d = a2;
        else if (sel == 3'd3) d = a3;
        else if (sel == 3'd4) d = a4;
        else if (sel == 3'd5) d = a5;
        else if (sel == 3'd6) d = a6;
        else                  d = a7;
    end
    always_ff @(posedge clk) q <= d;
    assign const_lt_x = (8'd42 < x);
endmodule
"#;
    let opts = FrontendOptions {
        top: Some("top".into()),
        target: TargetCapabilities::all(),
        ..FrontendOptions::default()
    };
    let nl = elaborate_sv_source("shared_root.sv", sv, &opts).expect("elaborate");
    let mut mapped = nl.clone();
    AigLutMapper::with_library(opts.lib.clone())
        .run(&mut mapped)
        .expect("map");
    assert_eq!(
        ConeEquivOracle::default()
            .with_library(opts.lib.clone())
            .check_combinational(&nl, &mapped),
        EquivalenceResult::Verified
    );
    let luts = mapped
        .cells
        .iter()
        .filter(|c| mapped.interner.resolve(c.kind).starts_with("LUT"))
        .count();
    // 8-bit 8:1 mux is ~40 LUTs plus ~4 LUTs for `42 < x`; duplicating the mux would be >80.
    assert!(
        luts <= 65,
        "shared hold-free decoder should not duplicate LUTs (got {luts})"
    );
}

#[test]
fn vector_inout_replicates_scalar_oe_across_all_iobuf_bits() {
    let sv = r#"
module top (
    input  logic        oe,
    input  logic [15:0] d_out,
    inout  wire  [15:0] dq,
    output logic [15:0] d_in
);
    assign dq = oe ? d_out : 16'bz;
    assign d_in = dq;
endmodule
"#;
    let opts = FrontendOptions {
        top: Some("top".into()),
        io_buffers: Some(("IBUF".into(), "OBUF".into())),
        iobuf_kind: Some("IOBUF".into()),
        target: TargetCapabilities::all(),
        ..FrontendOptions::default()
    };
    let nl = elaborate_sv_source("vec_inout.sv", sv, &opts).expect("elaborate vec_inout");
    let mut mapped = nl.clone();
    AigLutMapper::with_library(opts.lib.clone())
        .run(&mut mapped)
        .expect("map vec_inout");

    let mut iobufs = 0usize;
    let mut oen_nets = std::collections::BTreeSet::new();
    for cell in &mapped.cells {
        if mapped.interner.resolve(cell.kind) == "IOBUF" {
            iobufs += 1;
            let oen = cell
                .ports
                .iter()
                .find(|p| mapped.interner.resolve(p.port) == "OEN")
                .expect("IOBUF has OEN")
                .signal;
            match oen {
                siloom_ir::Signal::Net(n) => {
                    // Must not be driven by a constant LUT!
                    let drv = mapped.nets[n].driver.as_ref().expect("OEN driven");
                    let drv_cell = &mapped.cells[drv.cell];
                    let init = drv_cell
                        .params
                        .get("INIT")
                        .map(String::as_str)
                        .unwrap_or("");
                    assert!(
                        !init.chars().all(|c| c == '0') && !init.chars().all(|c| c == '1'),
                        "IOBUF OEN must not fold to constant (got INIT={init})"
                    );
                    oen_nets.insert(n);
                }
                other => panic!("expected non-constant net on IOBUF OEN, got {other:?}"),
            }
        }
    }
    assert_eq!(iobufs, 16, "expected 16 IOBUFs for 16-bit inout");
    assert_eq!(
        oen_nets.len(),
        1,
        "all 16 IOBUFs should share the same inverted scalar OE net"
    );
}

#[test]
fn gowin_infers_mult9x9_and_mult18x18_dsp_blocks() {
    let sv = r#"
module top(
    input  wire [7:0]  a8,
    input  wire [7:0]  b8,
    input  wire [11:0] a12,
    input  wire [11:0] b12,
    input  wire [3:0]  a4,
    input  wire [3:0]  b4,
    output wire [15:0] p8,
    output wire [23:0] p12,
    output wire [15:0] p_const,
    output wire [7:0]  p4
);
    assign p8      = a8 * b8;
    assign p12     = a12 * b12;
    assign p_const = a8 * 8'd13;
    assign p4      = a4 * b4;
endmodule
"#;
    let opts = FrontendOptions {
        lib: TechLibrary::generic(),
        target: TargetCapabilities::all(),
        ..FrontendOptions::default()
    };
    let mut nl = elaborate_sv_source("dsp_infer.sv", sv, &opts).expect("elaborate DSP");
    AigLutMapper::with_library(opts.lib.clone())
        .run(&mut nl)
        .expect("map DSP");

    let muls: Vec<_> = nl
        .cells_of_kind(siloom_synth::generic::GENERIC_MUL)
        .collect();
    let mult9: Vec<_> = muls
        .iter()
        .copied()
        .filter(|c| c.params.get("A_WIDTH").map(String::as_str) == Some("9"))
        .collect();
    let mult18: Vec<_> = muls
        .iter()
        .copied()
        .filter(|c| c.params.get("A_WIDTH").map(String::as_str) == Some("18"))
        .collect();
    assert_eq!(
        mult9.len(),
        1,
        "8x8 non-const mul should infer 1 9x9 $siloom_mul"
    );
    assert_eq!(
        mult18.len(),
        1,
        "12x12 non-const mul should infer 1 18x18 $siloom_mul (const and 4x4 stay in fabric)"
    );
    assert_eq!(
        mult9[0].params.get("OUT_WIDTH").map(String::as_str),
        Some("18")
    );
    assert_eq!(
        mult18[0].params.get("OUT_WIDTH").map(String::as_str),
        Some("36")
    );

    // Verify `p8` top port bits are directly driven by the 9x9 $siloom_mul DOUT outputs.
    let p8_port = nl.top_ports.iter().find(|p| p.name == "p8").unwrap();
    assert_eq!(p8_port.bits.len(), 16);
    for (i, &sig) in p8_port.bits.iter().enumerate() {
        let siloom_ir::Signal::Net(nid) = sig else {
            panic!("expected net for p8[{i}]");
        };
        let drv = nl.nets[nid].driver.as_ref().unwrap();
        assert_eq!(drv.cell, mult9[0].id);
        assert_eq!(nl.interner.resolve(drv.port), format!("DOUT[{i}]"));
    }

    // Disabling DSP budgets falls back cleanly to fabric multipliers.
    let no_dsp_opts = FrontendOptions {
        target: TargetCapabilities {
            dsp: DspBudget::default(),
            ..TargetCapabilities::all()
        },
        ..opts.clone()
    };
    let no_dsp = elaborate_sv_source("dsp_off.sv", sv, &no_dsp_opts).expect("elaborate no-DSP");
    assert_eq!(
        no_dsp
            .cells_of_kind(siloom_synth::generic::GENERIC_MUL)
            .count(),
        0,
        "zero DSP budgets must emit no $siloom_mul cells"
    );

    // Budgeted DSP inference: 0 small + 1 wide uses at most 1 18x18 $siloom_mul
    // and leaves excess multiplies in fabric.
    let budgeted_opts = FrontendOptions {
        target: TargetCapabilities {
            dsp: DspBudget::Separate {
                mult9x9: Budget::Off,
                mult18x18: Budget::at_most(1),
            },
            ..TargetCapabilities::all()
        },
        ..opts
    };
    let budgeted =
        elaborate_sv_source("dsp_budget.sv", sv, &budgeted_opts).expect("elaborate budgeted DSP");
    assert_eq!(
        budgeted
            .cells_of_kind(siloom_synth::generic::GENERIC_MUL)
            .filter(|c| c.params.get("A_WIDTH").map(String::as_str) == Some("9"))
            .count(),
        0,
        "an Off 9x9 budget must emit no 9x9 $siloom_mul"
    );
    assert_eq!(
        budgeted
            .cells_of_kind(siloom_synth::generic::GENERIC_MUL)
            .filter(|c| c.params.get("A_WIDTH").map(String::as_str) == Some("18"))
            .count(),
        1,
        "an 18x18 budget of 1 must cap 18x18 $siloom_mul at 1"
    );
}

#[test]
fn gowin_infers_ram16sdp4_distributed_ram_and_init() {
    let sv = r#"
module top(
    input  wire       clk,
    input  wire       we_a,
    input  wire [3:0] wa_a,
    input  wire [7:0] wd_a,
    input  wire [3:0] ra_a,
    output wire [7:0] rd_a,
    input  wire       we_s,
    input  wire [2:0] wa_s,
    input  wire [7:0] wd_s,
    input  wire [2:0] ra_s,
    output reg  [7:0] rd_s
);
    // 16x8 async-read distributed RAM with initial contents.
    reg [7:0] mem_async [0:15];
    initial begin
        mem_async[0]  = 8'hA5; // bit0=1, bit1=0, bit2=1, bit3=0 | bit4=0, bit5=1, bit6=0, bit7=1
        mem_async[15] = 8'h3C; // bit0=0, bit1=0, bit2=1, bit3=1 | bit4=1, bit5=1, bit6=0, bit7=0
    end
    always @(posedge clk) begin
        if (we_a)
            mem_async[wa_a] <= wd_a;
    end
    assign rd_a = mem_async[ra_a];

    // 8x8 sync-read distributed RAM (64 bits < 512-bit BSRAM threshold).
    reg [7:0] mem_sync [0:7];
    always @(posedge clk) begin
        if (we_s)
            mem_sync[wa_s] <= wd_s;
        rd_s <= mem_sync[ra_s];
    end
endmodule
"#;
    let opts = FrontendOptions {
        lib: TechLibrary::generic(),
        target: TargetCapabilities::all(),
        ..FrontendOptions::default()
    };
    let mut nl = elaborate_sv_source("ram16_infer.sv", sv, &opts).expect("elaborate RAM16");
    AigLutMapper::with_library(opts.lib.clone())
        .run(&mut nl)
        .expect("map RAM16");

    let ram16s: Vec<_> = nl
        .cells_of_kind(siloom_synth::generic::GENERIC_DIST_RAM)
        .collect();
    // 16x8 -> 2 slices; 8x8 -> 2 slices = 4 total.
    assert_eq!(ram16s.len(), 4, "expected 4 $siloom_dist_ram cells");

    // Only the 8-bit `rd_s` output register should be DFFs (not 16*8 + 8*8 = 192 storage DFFs).
    let dff_count = nl
        .cells
        .iter()
        .filter(|c| nl.interner.resolve(c.kind).starts_with("DFF"))
        .count();
    assert_eq!(dff_count, 8, "expected only 8 DFFs for registered rd_s");

    // Verify MSB-first `INIT_0..INIT_3` encoding for `mem_async` low slice (bits 0..4).
    let lo_slice = ram16s
        .iter()
        .find(|c| c.hier_name.contains("mem_async") && c.hier_name.ends_with("$ram16_s0"))
        .expect("mem_async low slice");
    // bit 0: addr 0 = 1, addr 15 = 0 -> "0000000000000001"
    assert_eq!(
        lo_slice.params.get("INIT_0").map(String::as_str),
        Some("0000000000000001")
    );
    // bit 1: addr 0 = 0, addr 15 = 0 -> "0000000000000000"
    assert_eq!(
        lo_slice.params.get("INIT_1").map(String::as_str),
        Some("0000000000000000")
    );
    // bit 2: addr 0 = 1, addr 15 = 1 -> "1000000000000001"
    assert_eq!(
        lo_slice.params.get("INIT_2").map(String::as_str),
        Some("1000000000000001")
    );
    // bit 3: addr 0 = 0, addr 15 = 1 -> "1000000000000000"
    assert_eq!(
        lo_slice.params.get("INIT_3").map(String::as_str),
        Some("1000000000000000")
    );

    // Disabling `infer_ram16` blasts both small memories to registers cleanly.
    let no_ram16_opts = FrontendOptions {
        target: TargetCapabilities {
            infer_ram16: false,
            ..TargetCapabilities::all()
        },
        ..opts
    };
    let no_ram16 =
        elaborate_sv_source("ram16_off.sv", sv, &no_ram16_opts).expect("elaborate no-RAM16");
    assert!(
        !no_ram16
            .cells
            .iter()
            .any(|c| no_ram16.interner.resolve(c.kind) == siloom_synth::generic::GENERIC_DIST_RAM),
        "infer_ram16=false must emit no $siloom_dist_ram cells"
    );
}

#[test]
fn ram16_handles_colliding_names_and_skips_dead_reads() {
    // 1. Two distinct memories whose flattened names both become `top.u.m`
    //    (submodule `u` RAM `m` + top-level escaped `\u.m` RAM) must get unique
    //    cell names and both drive their outputs.
    let sv_dup = r#"
module sub(
    input  wire       clk,
    input  wire       we,
    input  wire [3:0] wa,
    input  wire [3:0] wd,
    input  wire [3:0] ra,
    output wire [3:0] rd
);
    reg [3:0] m [0:15];
    always @(posedge clk) if (we) m[wa] <= wd;
    assign rd = m[ra];
endmodule

module top(
    input  wire       clk,
    input  wire       we,
    input  wire [3:0] wa,
    input  wire [3:0] wd,
    input  wire [3:0] ra,
    output wire [3:0] rd0,
    output wire [3:0] rd1
);
    sub u(.clk(clk), .we(we), .wa(wa), .wd(wd), .ra(ra), .rd(rd0));
    reg [3:0] \u.m [0:15];
    always @(posedge clk) if (we) \u.m [wa] <= ~wd;
    assign rd1 = \u.m [ra];
endmodule
"#;
    let opts = FrontendOptions {
        lib: TechLibrary::generic(),
        target: TargetCapabilities::all(),
        ..FrontendOptions::default()
    };
    let nl = elaborate_sv_source("dup_ram16.sv", sv_dup, &opts).expect("elaborate colliding RAM16");
    let ram_names: rustc_hash::FxHashSet<&str> = nl
        .cells_of_kind(siloom_synth::generic::GENERIC_DIST_RAM)
        .map(|c| c.hier_name.as_str())
        .collect();
    assert_eq!(
        ram_names.len(),
        2,
        "colliding flattened memory names must produce 2 distinct RAM16SDP4 cell names"
    );

    // 2. A RAM whose only read is dead must not allocate any RAM16SDP4.
    let sv_dead = r#"
module top(
    input  wire       clk,
    input  wire       we,
    input  wire [3:0] wa,
    input  wire [7:0] wd,
    input  wire [3:0] ra,
    input  wire       x,
    output wire       y
);
    reg [7:0] dead_mem [0:15];
    always @(posedge clk) if (we) dead_mem[wa] <= wd;
    wire [7:0] unused_rd = dead_mem[ra];
    assign y = x;
endmodule
"#;
    let dead_nl = elaborate_sv_source("dead_ram16.sv", sv_dead, &opts).expect("elaborate dead RAM");
    assert_eq!(
        dead_nl
            .cells_of_kind(siloom_synth::generic::GENERIC_DIST_RAM)
            .count(),
        0,
        "dead RAM read must not allocate physical RAM16SDP4"
    );
}

#[test]
fn elaborates_verilog_escaped_identifiers() {
    let sv = r#"
        module esc_top(
            input wire clk,
            input wire a,
            input wire b,
            output reg y
        );
            // comment with \$not_an_ident should stay untouched
            wire \$111 ;
            wire \type ;
            reg \$auto$verilog_backend.cc:2083:dump_module$1 ;
            assign \$111 = a & b;
            assign \type = ~ \$111 ;
            always @(posedge clk) begin
                \$auto$verilog_backend.cc:2083:dump_module$1 <= \type ;
                y <= \$auto$verilog_backend.cc:2083:dump_module$1 ;
            end
        endmodule
    "#;
    let opts = FrontendOptions {
        top: Some("esc_top".into()),
        io_buffers: Some(("IBUF".into(), "OBUF".into())),
        target: TargetCapabilities::all(),
        ..FrontendOptions::default()
    };
    let nl = elaborate_sv_source("esc_top.v", sv, &opts).expect("elaborate escaped identifiers");
    let dffs = nl
        .cells
        .iter()
        .filter(|c| nl.interner.resolve(c.kind).starts_with("DFF"))
        .count();
    assert_eq!(dffs, 2, "expected 2 DFFs from escaped-identifier pipeline");
}

#[test]
fn gowin_infers_sdpb_for_registered_read_addr_and_zero_init_ram() {
    let sv = r#"
        module reg_addr_ram(
            input wire clk,
            input wire wr_en,
            input wire [8:0] wr_addr,
            input wire [7:0] wr_data,
            input wire [8:0] rd_addr,
            output wire [7:0] rd_data
        );
            reg [7:0] mem [511:0];
            integer i;
            initial begin
                mem[0] = 8'h00;
                mem[1] = 8'h00;
            end
            always @(posedge clk) begin
                if (wr_en)
                    mem[wr_addr] <= wr_data;
            end
            reg [8:0] addr_q;
            always @(posedge clk) begin
                addr_q <= rd_addr;
            end
            assign rd_data = mem[addr_q];
        endmodule
    "#;
    let opts = FrontendOptions {
        top: Some("reg_addr_ram".into()),
        io_buffers: Some(("IBUF".into(), "OBUF".into())),
        blast_memories_up_to: 256,
        target: TargetCapabilities::all(),
        ..FrontendOptions::default()
    };
    let nl = elaborate_sv_source("reg_addr_ram.v", sv, &opts)
        .expect("infer SDPB for registered read address");
    let sdpb_cells: Vec<_> = nl
        .cells
        .iter()
        .filter(|c| nl.interner.resolve(c.kind) == siloom_synth::generic::GENERIC_SDP_RAM)
        .collect();
    assert_eq!(
        sdpb_cells.len(),
        1,
        "expected 1 inferred $siloom_sdp_ram cell"
    );
    assert_eq!(sdpb_cells[0].params["BIT_WIDTH"], "8");
    let dffs = nl
        .cells
        .iter()
        .filter(|c| nl.interner.resolve(c.kind).starts_with("DFF"))
        .count();
    assert_eq!(dffs, 0, "dead read-address register should be eliminated");
}

#[test]
fn gowin_absorbs_inverted_clock_into_dffn() {
    let sv = r#"
        module inv_clk_top(
            input wire clk,
            input wire d,
            output reg q
        );
            wire int_clk = ~clk;
            always @(posedge int_clk) begin
                q <= d;
            end
        endmodule
    "#;
    let opts = FrontendOptions {
        top: Some("inv_clk_top".into()),
        io_buffers: Some(("IBUF".into(), "OBUF".into())),
        target: TargetCapabilities::all(),
        ..FrontendOptions::default()
    };
    let nl = elaborate_sv_source("inv_clk_top.v", sv, &opts).expect("absorb inverted clock");
    let dffns: Vec<_> = nl
        .cells
        .iter()
        .filter(|c| nl.interner.resolve(c.kind) == "DFFN")
        .collect();
    assert_eq!(dffns.len(), 1, "expected 1 DFFN cell");
    let luts = nl
        .cells
        .iter()
        .filter(|c| nl.interner.resolve(c.kind).starts_with("LUT"))
        .count();
    assert_eq!(
        luts, 0,
        "expected 0 LUT inverters on clock path, got {luts}"
    );
}

#[test]
fn per_slice_ce_extracts_dffre_for_mixed_partial_and_full_word_writes() {
    let sv = r#"
        module slice_ce_top(
            input  wire       clk,
            input  wire       rst,
            input  wire       en_lo,
            input  wire       en_full,
            input  wire [7:0] din,
            output reg  [7:0] q
        );
            always @(posedge clk) begin
                if (rst) begin
                    q <= 8'd0;
                end else begin
                    if (en_lo)   q[3:0] <= din[3:0];
                    if (en_full) q      <= din;
                end
            end
        endmodule
    "#;
    let opts = FrontendOptions {
        top: Some("slice_ce_top".into()),
        target: TargetCapabilities::all(),
        ..FrontendOptions::default()
    };
    let nl = elaborate_sv_source("slice_ce_top.v", sv, &opts).expect("elaborate slice_ce_top");
    let dffres = nl
        .cells
        .iter()
        .filter(|c| nl.interner.resolve(c.kind) == "DFFRE")
        .count();
    assert_eq!(
        dffres, 8,
        "both lower partial-write lane and upper lane should extract DFFRE"
    );
}

#[test]
fn sv_lowers_to_a_library_whose_only_lut_has_six_inputs() {
    let lib = TechLibrary {
        luts: vec![LutSpec {
            kind: "LUT6",
            arity: 6,
            output_port: "F",
            init_param: "INIT",
            family: "six",
        }],
        ..TechLibrary::generic()
    };
    let sv = r#"
        module top(input wire [3:0] a, input wire [3:0] b, output wire [3:0] y, output wire z);
            assign y = a ^ b;
            assign z = &a | ^b;
        endmodule
    "#;
    let opts = FrontendOptions {
        lib: lib.clone(),
        ..FrontendOptions::default()
    };
    let raw = elaborate_sv_source("top.sv", sv, &opts).expect("elaborate with a LUT6 library");
    for cell in &raw.cells {
        assert_eq!(raw.interner.resolve(cell.kind), "LUT6");
        assert_eq!(cell.params["INIT"].len(), 64);
        // All six inputs and the output are connected.
        assert_eq!(cell.ports.len(), 7, "{}", cell.hier_name);
    }
    let mut mapped = raw.clone();
    AigLutMapper::with_library(lib.clone())
        .run(&mut mapped)
        .expect("map LUT6 cells");
    assert_eq!(
        ConeEquivOracle::default()
            .with_library(lib)
            .check_combinational(&raw, &mapped),
        EquivalenceResult::Verified
    );
}

/// A register stage `stage {header}; {body} ... endmodule` with ports `clk`,
/// `din` and `dout`, and a 16-bit `top` whose body is `top_body`.
fn sized_stage_design(header: &str, body: &str, top_body: &str) -> String {
    format!(
        r#"
        package stage_pkg;
            localparam WIDTH = 16;
            typedef logic [15:0] word_t;
        endpackage
        module stage {header};
            {body}
            always @(posedge clk) dout <= din;
        endmodule
        module top(input clk, input [15:0] a, output [15:0] y);
            {top_body}
        endmodule
    "#
    )
}

const ANSI_PORTS: &str = "(input clk, input [WIDTH-1:0] din, output reg [WIDTH-1:0] dout)";
const WIDE: &str = "stage #(.WIDTH(16)) s(.clk(clk), .din(a), .dout(y));";
/// Connects the low byte only, for a stage that keeps its 8-bit default.
const NARROW: &str = "stage s(.clk(clk), .din(a[7:0]), .dout(y[7:0])); assign y[15:8] = 0;";

fn elaborate_top(sv: &str) -> Result<siloom_ir::Netlist, FrontendError> {
    let opts = FrontendOptions {
        top: Some("top".into()),
        ..FrontendOptions::default()
    };
    elaborate_sv_source("stage.v", sv, &opts)
}

/// Number of flip-flops: one per bit that survives from `a` to `y`.
fn stage_bits(nl: &siloom_ir::Netlist) -> usize {
    nl.cells
        .iter()
        .filter(|c| nl.interner.resolve(c.kind).starts_with("DFF"))
        .count()
}

#[test]
fn sv_headers_that_refer_to_the_module_body_fail_closed() {
    // siloom issue #56: svlang evaluates a header before the body, so what
    // the header sees of a body declaration can be stale. In the overridden
    // cases below `din`/`dout` would silently be 8 bits wide around a 16-bit
    // body; the others are refused because that cannot be ruled out.
    let two_sizes = "stage #(.BYTES(1)) s1(.clk(clk), .din(a[7:0]), .dout(y[7:0]));
                     stage #(.BYTES(2)) s2(.clk(clk), .din(a), .dout());";
    let derived_ports = "(input clk, input [WIDTH-1:0] din, output reg [WIDTH-1:0] dout)";
    let cases: &[(&str, &str, &str, &str, &str)] = &[
        (
            "named override",
            ANSI_PORTS,
            "parameter WIDTH = 8;",
            WIDE,
            "`WIDTH`",
        ),
        (
            "positional override",
            ANSI_PORTS,
            "parameter UNUSED = 1, WIDTH = 8;",
            "stage #(1, 16) s(.clk(clk), .din(a), .dout(y));",
            "`WIDTH`",
        ),
        (
            "defparam",
            ANSI_PORTS,
            "parameter WIDTH = 8;",
            "stage s(.clk(clk), .din(a), .dout(y)); defparam s.WIDTH = 16;",
            "`WIDTH`",
        ),
        (
            "derived parameter",
            ANSI_PORTS,
            "parameter BYTES = 1; localparam WIDTH = BYTES * 8;",
            "stage #(.BYTES(2)) s(.clk(clk), .din(a), .dout(y));",
            "`WIDTH`",
        ),
        (
            "attribute",
            ANSI_PORTS,
            "(* keep *) parameter WIDTH = 8;",
            WIDE,
            "`WIDTH`",
        ),
        (
            "generate region",
            ANSI_PORTS,
            "generate parameter WIDTH = 8; endgenerate",
            WIDE,
            "`WIDTH`",
        ),
        (
            "typedef",
            "(input clk, input word_t din, output word_t dout)",
            "parameter WIDTH = 8; typedef logic [WIDTH-1:0] word_t;",
            WIDE,
            "`word_t`",
        ),
        (
            "net type",
            "(input clk, input word_t din, output reg [7:0] dout)",
            "parameter WIDTH = 8; nettype logic [WIDTH-1:0] word_t;",
            WIDE,
            "`word_t`",
        ),
        (
            "type parameter",
            "(input clk, input T din, output T dout)",
            "parameter WIDTH = 8; parameter type T = logic [WIDTH-1:0];",
            WIDE,
            "`T`",
        ),
        (
            "enum member",
            "(input clk, input [W-1:0] din, output reg [W-1:0] dout)",
            "parameter WIDTH = 8; typedef enum int { W = WIDTH } e_t;",
            WIDE,
            "`W`",
        ),
        (
            "ranged enum member",
            "(input clk, input [W0-1:0] din, output reg [W0-1:0] dout)",
            "parameter WIDTH = 8; typedef enum int { W[2] = WIDTH } e_t;",
            WIDE,
            "`W0`",
        ),
        (
            "constant function",
            "(input clk, input [calc(1)-1:0] din, output reg [calc(1)-1:0] dout)",
            "parameter WIDTH = 8;
             function integer calc(input integer x); calc = WIDTH * x; endfunction",
            WIDE,
            "`calc`",
        ),
        (
            "typedef in a class of the body",
            "(input clk, input C::word_t din, output C::word_t dout)",
            "parameter WIDTH = 8; class C; typedef logic [WIDTH-1:0] word_t; endclass",
            WIDE,
            "`C`",
        ),
        (
            "bit select of a typed parameter",
            "(input clk, input [P[0] ? 15 : 7 : 0] din, output reg [P[0] ? 15 : 7 : 0] dout)",
            "parameter MSB = 7; parameter LSB = 0; localparam logic [MSB:LSB] P = 8'b1;",
            "stage #(.MSB(0), .LSB(7)) s(.clk(clk), .din(a[7:0]), .dout(y[7:0]));",
            "`P`",
        ),
        // With header parameters, the first instance sizes the ports of all.
        (
            "body localparam of a header parameter",
            &format!("#(parameter BYTES = 1) {derived_ports}"),
            "localparam WIDTH = BYTES * 8;",
            two_sizes,
            "`WIDTH`",
        ),
        // A struct member in a header parameter's type is not a header
        // parameter, and does not hide the body `WIDTH`.
        (
            "header type parameter with a member of the same name",
            &format!(
                "#(parameter BYTES = 1, parameter type T = struct packed {{ logic [7:0] WIDTH; }})
                 {derived_ports}"
            ),
            "localparam WIDTH = BYTES * 8;",
            two_sizes,
            "`WIDTH`",
        ),
        // The header parameter list is evaluated before the body as well.
        (
            "header parameter defaulting to a body constant",
            "#(parameter BYTES = 1, parameter P = WIDTH)
             (input clk, input [P-1:0] din, output reg [P-1:0] dout)",
            "localparam WIDTH = BYTES * 8;",
            two_sizes,
            "`WIDTH`",
        ),
        (
            "non-ANSI ports behind a header parameter of a body constant",
            "#(parameter BYTES = 1, parameter P = WIDTH) (clk, din, dout)",
            "localparam WIDTH = BYTES * 8;
             input clk; input [P-1:0] din; output reg [P-1:0] dout;",
            two_sizes,
            "`WIDTH`",
        ),
        // Not provably wrong, but which value the header saw depends on
        // svlang's caches, so these are refused too.
        (
            "no override",
            ANSI_PORTS,
            "parameter WIDTH = 8;",
            NARROW,
            "`WIDTH`",
        ),
        (
            "body localparam",
            "(input clk, input [W-1:0] din, output reg [W-1:0] dout)",
            "localparam W = 16;",
            "stage s(.clk(clk), .din(a), .dout(y));",
            "`W`",
        ),
        (
            "body function of a header parameter",
            "#(parameter BYTES = 2)
             (input clk, input [bits(BYTES)-1:0] din, output reg [bits(BYTES)-1:0] dout)",
            "function automatic int bits(input int n); return n * 8; endfunction",
            "stage s(.clk(clk), .din(a), .dout(y));",
            "`bits`",
        ),
    ];
    for &(what, header, body, top_body, name) in cases {
        let err = elaborate_top(&sized_stage_design(header, body, top_body))
            .expect_err("a header that refers to the body must be rejected");
        let FrontendError::Unsupported(msg) = &err else {
            panic!("{what}: expected Unsupported, got {err:?}");
        };
        assert!(
            msg.contains(&format!(
                "stage.v:6: the header of `stage` refers to {name}, declared in its body"
            )),
            "{what}: {msg}"
        );
    }

    // Bound instances and interfaces are elaborated the same way.
    let bound = r#"
        module stage(input clk, input [WIDTH-1:0] din, output reg [WIDTH-1:0] dout);
            parameter WIDTH = 8;
            always @(posedge clk) dout <= din;
        endmodule
        module top(input clk, input [15:0] a, output [15:0] y);
        endmodule
        bind top stage #(.WIDTH(16)) s(.clk(clk), .din(a), .dout(y));
    "#;
    let interface = r#"
        interface bus_if(input clk, input [WIDTH-1:0] d);
            parameter WIDTH = 8;
            logic [WIDTH-1:0] q;
            always @(posedge clk) q <= d;
        endinterface
        module top(input clk, input [15:0] a, output [15:0] y);
            bus_if #(.WIDTH(16)) b(.clk(clk), .d(a));
            assign y = b.q;
        endmodule
    "#;
    for (what, sv, definition) in [("bind", bound, "stage"), ("interface", interface, "bus_if")] {
        let err = elaborate_top(sv).expect_err("a header that refers to the body must be rejected");
        assert!(
            err.to_string()
                .contains(&format!("the header of `{definition}` refers to `WIDTH`")),
            "{what}: {err}"
        );
    }
}

#[test]
fn sv_headers_that_do_not_refer_to_the_module_body_are_accepted() {
    let two_modes = "wire [15:0] w;
                     stage #(.MODE(0)) s1(.clk(clk), .din(a), .dout(w));
                     stage #(.MODE(1)) s2(.clk(clk), .din(w), .dout(y));";
    let unused_module = format!(
        "{}
         generate if (0) begin : unused
             wire [15:0] w;
             forward #(.WIDTH(16)) f(.clk(clk), .din(a), .dout(w));
         end endgenerate",
        "stage s(.clk(clk), .din(a), .dout(y));"
    );
    let cases: &[(&str, &str, &str, &str, usize)] = &[
        (
            "header parameter",
            "#(parameter WIDTH = 8) (input clk, input [WIDTH-1:0] din, output reg [WIDTH-1:0] dout)",
            "",
            WIDE,
            16,
        ),
        (
            "header parameter derived from another one",
            "#(parameter BYTES = 1, parameter WIDTH = BYTES * 8)
             (input clk, input [WIDTH-1:0] din, output reg [WIDTH-1:0] dout)",
            "",
            "stage #(.BYTES(2)) s(.clk(clk), .din(a), .dout(y));",
            16,
        ),
        (
            "header type parameter",
            "#(parameter type T = logic [7:0]) (input clk, input T din, output T dout)",
            "",
            "stage #(.T(logic [15:0])) s(.clk(clk), .din(a), .dout(y));",
            16,
        ),
        (
            "non-ANSI ports",
            "(clk, din, dout)",
            "parameter WIDTH = 8; input clk; input [WIDTH-1:0] din; output reg [WIDTH-1:0] dout;",
            WIDE,
            16,
        ),
        (
            "explicit non-ANSI ports",
            "(.clk(clk), .din(din), .dout(dout))",
            "parameter WIDTH = 8; input clk; input [WIDTH-1:0] din; output reg [WIDTH-1:0] dout;",
            WIDE,
            16,
        ),
        // A body declaration with the name of something the header gets
        // from elsewhere, or that a header cannot refer to at all.
        (
            "same name in an attribute, a package and a struct member",
            "((* WIDTH = 1 *) input clk, input [stage_pkg::WIDTH-1:0] din,
              output struct packed { logic [15:0] WIDTH; } dout)",
            "parameter WIDTH = 8;",
            WIDE,
            16,
        ),
        (
            "package type with the name of a body signal",
            "#(parameter MODE = 0) (input clk, input stage_pkg::word_t din,
              output stage_pkg::word_t dout)",
            "logic [15:0] word_t; assign word_t = MODE ? ~din : din;",
            two_modes,
            32,
        ),
        (
            "function argument with the name of a package constant",
            "import stage_pkg::*; #(parameter MODE = 0)
             (input clk, input [WIDTH-1:0] din, output reg [WIDTH-1:0] dout)",
            "function automatic int f(input int WIDTH); return WIDTH + MODE; endfunction
             wire [f(1):0] unused;",
            two_modes,
            32,
        ),
        // A module that is never elaborated is not checked.
        (
            "forward reference in dead code",
            "#(parameter WIDTH = 16) (input clk, input [WIDTH-1:0] din, output reg [WIDTH-1:0] dout)",
            "",
            &unused_module,
            16,
        ),
    ];
    for &(what, header, body, top_body, bits) in cases {
        let sv = format!(
            "{}
             module forward(input clk, input [WIDTH-1:0] din, output reg [WIDTH-1:0] dout);
                 parameter WIDTH = 8;
                 always @(posedge clk) dout <= din;
             endmodule",
            sized_stage_design(header, body, top_body)
        );
        let nl = elaborate_top(&sv).unwrap_or_else(|e| panic!("{what}: {e}"));
        assert_eq!(stage_bits(&nl), bits, "{what}");
    }
}

/// A scratch directory for one test, removed when dropped.
struct ScratchDir(std::path::PathBuf);

impl ScratchDir {
    fn new(test: &str) -> Self {
        let dir = std::env::temp_dir().join(format!("siloom_fe_{test}_{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        Self(dir)
    }

    fn write(&self, name: &str, text: &str) -> String {
        let path = self.0.join(name);
        std::fs::create_dir_all(path.parent().unwrap()).unwrap();
        std::fs::write(&path, text).unwrap();
        path.to_string_lossy().into_owned()
    }
}

impl Drop for ScratchDir {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

fn cell_kinds(nl: &siloom_ir::Netlist) -> std::collections::BTreeMap<String, usize> {
    let mut kinds = std::collections::BTreeMap::new();
    for cell in &nl.cells {
        *kinds
            .entry(nl.interner.resolve(cell.kind).to_owned())
            .or_default() += 1;
    }
    kinds
}

#[test]
fn sv_sources_in_filelists_are_treated_like_sources_named_directly() {
    // `pad` needs the tri-state rewrite and `esc` the escaped-identifier
    // rewrite; both only happened for files given on the command line.
    let dir = ScratchDir::new("filelists");
    let top = dir.write(
        "rtl/top.v",
        r#"
        module top(input clk, input oe, input d, inout pad, output q);
            wire seen;
            wire gated;
            pad_cell u_pad(.oe(oe), .d(d), .pad(pad), .seen(seen));
            gate u_gate(.a(seen), .b(oe), .y(gated));
            esc u_esc(.clk(clk), .d(gated), .q(q));
        endmodule
    "#,
    );
    let pad = dir.write(
        "rtl/pad_cell.v",
        r#"
        module pad_cell(input oe, input d, inout pad, output seen);
            assign pad = oe ? d : 1'bz;
            assign seen = pad;
        endmodule
    "#,
    );
    let esc = dir.write(
        "rtl/esc.v",
        r#"
        module esc(input clk, input d, output reg q);
            reg \stage.one ;
            always @(posedge clk) begin \stage.one <= d; q <= \stage.one ; end
        endmodule
    "#,
    );
    let gate = dir.write(
        "rtl/gate.v",
        "module gate(input a, input b, output y); assign y = ~(a & b); endmodule\n",
    );
    // A list that includes another one relative to itself through `-F`, with
    // comments, and names one source through an environment variable: cargo
    // sets `CARGO_MANIFEST_DIR`, and enough `..` lead from there to the root.
    dir.write(
        "rtl/leaf.f",
        "// leaf cells\npad_cell.v\n# and the rest\nesc.v\n",
    );
    let up = "../".repeat(
        std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .components()
            .count(),
    );
    let list = dir.write(
        "all.f",
        &format!(
            "-F \"{}/rtl/leaf.f\"\n\"${{CARGO_MANIFEST_DIR}}/{up}{}\"\n\"{top}\"\n",
            dir.0.display(),
            gate.trim_start_matches('/'),
        ),
    );

    let opts = FrontendOptions {
        top: Some("top".into()),
        iobuf_kind: Some("IOBUF".into()),
        io_buffers: Some(("IBUF".into(), "OBUF".into())),
        ..FrontendOptions::default()
    };
    let direct = siloom_frontend::elaborate_sv_args([&pad, &esc, &gate, &top], &opts)
        .expect("sources named directly");
    let listed = siloom_frontend::elaborate_sv_args(["-f", list.as_str()], &opts)
        .expect("the same sources through filelists");
    assert_eq!(cell_kinds(&listed), cell_kinds(&direct));
    assert_eq!(cell_kinds(&direct).get("IOBUF"), Some(&1));
    assert_eq!(listed.top_ports, direct.top_ports);

    // A missing file in a list is an error, not a skipped source.
    // A missing file or an unset variable in a list is an error that names
    // the list and the line.
    for (name, text) in [
        ("missing.f", "\nrtl/does_not_exist.v\n"),
        ("unset.f", "\n$SILOOM_TEST_UNSET_VARIABLE/top.v\n"),
    ] {
        let broken = dir.write(name, text);
        let err = siloom_frontend::elaborate_sv_args(["-f", broken.as_str()], &opts).unwrap_err();
        assert!(matches!(err, FrontendError::Driver(_)), "{name}: {err:?}");
        assert!(err.to_string().contains(&format!("{name}:2")), "{err}");
    }
}

#[test]
fn sv_driver_options_keep_their_values() {
    // Defines, include directories and parameter overrides are read once;
    // values with a `+` or a `$` in them must arrive unchanged.
    let dir = ScratchDir::new("options");
    dir.write("inc+1/width.vh", "`define FROM_HEADER 4'd2\n");
    let top = dir.write(
        "top.v",
        r#"
        `include "width.vh"
        module top #(parameter P = 0) (output [3:0] sum, output [3:0] hdr, output [3:0] par);
            assign sum = `VAL;
            assign hdr = `FROM_HEADER;
            assign par = P;
        endmodule
    "#,
    );
    let include = format!("{}/inc+1", dir.0.display());
    let args = [
        "-DVAL=4'd1+4'd2",
        "-I",
        include.as_str(),
        "-G",
        "P=4'd5",
        "-timescale=1ns/1ps",
        top.as_str(),
    ];
    // In a filelist a `'` starts a quoted string, so write the values plainly.
    let options = dir.write(
        "options.f",
        &format!("-DVAL=1+2\n-I \"{include}\"\n-G P=5\n-timescale=1ns/1ps\n\"{top}\"\n"),
    );
    let opts = FrontendOptions {
        top: Some("top".into()),
        ..FrontendOptions::default()
    };
    let constant = |nl: &siloom_ir::Netlist, port: &str| -> u8 {
        let port = nl.top_ports.iter().find(|p| p.name == port).unwrap();
        port.bits.iter().enumerate().fold(0, |value, (i, &bit)| {
            let one = match bit {
                siloom_ir::Signal::Const(c) => c == siloom_ir::ConstBit::One,
                siloom_ir::Signal::Net(net) => {
                    let driver = nl.nets[net].driver.as_ref().expect("constant driver");
                    nl.cells[driver.cell].params["INIT"].contains('1')
                }
            };
            value | (u8::from(one) << i)
        })
    };
    for (what, nl) in [
        ("arguments", siloom_frontend::elaborate_sv_args(args, &opts)),
        (
            "filelist",
            siloom_frontend::elaborate_sv_args(["-f", options.as_str()], &opts),
        ),
    ] {
        let nl = nl.unwrap_or_else(|e| panic!("{what}: {e}"));
        assert_eq!(constant(&nl, "sum"), 3, "{what}");
        assert_eq!(constant(&nl, "hdr"), 2, "{what}");
        assert_eq!(constant(&nl, "par"), 5, "{what}");
    }
    let err =
        siloom_frontend::elaborate_sv_args(["--no-such-option", top.as_str()], &opts).unwrap_err();
    assert!(err.to_string().contains("--no-such-option"), "{err}");
}

#[test]
fn sv_black_boxes_nest_and_must_exist() {
    // A kept module that instantiates a vendor primitive, alone or next to
    // another instance of that primitive at the top.
    let wrapped = |extra: &str| {
        format!(
            r#"
            module PRIM(input a, output y); endmodule
            module wrap(input a, output y);
                PRIM u_prim(.a(a), .y(y));
            endmodule
            module top(input a, output y, output z);
                wrap u_wrap(.a(a), .y(y));
                {extra}
            endmodule
        "#
        )
    };
    let opts = |modules: &[&str]| FrontendOptions {
        top: Some("top".into()),
        black_box_modules: modules.iter().map(|m| (*m).to_owned()).collect(),
        black_box_stubs: vec![("PRIM".into(), String::new())],
        ..FrontendOptions::default()
    };
    let cells = |nl: &siloom_ir::Netlist| -> Vec<(String, String, usize)> {
        let mut cells: Vec<_> = nl
            .cells
            .iter()
            .map(|c| {
                (
                    c.hier_name.clone(),
                    nl.interner.resolve(c.kind).to_owned(),
                    c.ports.len(),
                )
            })
            .filter(|(_, kind, _)| kind == "PRIM" || kind == "wrap")
            .collect();
        cells.sort();
        cells
    };

    let only_inside = elaborate_sv_source("top.v", &wrapped("assign z = a;"), &opts(&["wrap"]))
        .expect("primitive only inside the kept module");
    assert_eq!(
        cells(&only_inside),
        [("top.u_wrap".to_owned(), "wrap".to_owned(), 2)]
    );
    let also_outside = elaborate_sv_source(
        "top.v",
        &wrapped("PRIM u_top(.a(a), .y(z));"),
        &opts(&["wrap"]),
    )
    .expect("primitive inside and outside the kept module");
    assert_eq!(
        cells(&also_outside),
        [
            ("top.u_top".to_owned(), "PRIM".to_owned(), 2),
            ("top.u_wrap".to_owned(), "wrap".to_owned(), 2)
        ]
    );
    // Without the option the wrapper is flattened and the primitive kept.
    let flat = elaborate_sv_source("top.v", &wrapped("assign z = a;"), &opts(&[])).unwrap();
    assert_eq!(
        cells(&flat),
        [("top.u_wrap.u_prim".to_owned(), "PRIM".to_owned(), 2)]
    );

    // A name that matches nothing would silently flatten the module.
    let err =
        elaborate_sv_source("top.v", &wrapped("assign z = a;"), &opts(&["warp"])).unwrap_err();
    assert!(
        err.to_string()
            .contains("black-box module `warp` is not instantiated"),
        "{err}"
    );

    // An inout port cannot be kept on a black box.
    let pad = r#"
        module pad_cell(input oe, input d, inout pad);
            assign pad = oe ? d : 1'bz;
        endmodule
        module top(input oe, input d, inout pad);
            pad_cell u(.oe(oe), .d(d), .pad(pad));
        endmodule
    "#;
    let err = elaborate_sv_source(
        "top.v",
        pad,
        &FrontendOptions {
            top: Some("top".into()),
            black_box_modules: vec!["pad_cell".into()],
            ..FrontendOptions::default()
        },
    )
    .unwrap_err();
    assert!(
        err.to_string()
            .contains("black-box module `pad_cell` has the inout port `pad`"),
        "{err}"
    );
}

#[test]
fn sv_black_box_modules_and_undriven_signals_follow_the_options() {
    let sv = r#"
        module mem_wrapper #(parameter DEPTH = 16)
            (input clk, input [3:0] addr, input [7:0] wdata, output [7:0] rdata);
            reg [7:0] mem [0:DEPTH-1];
            always @(posedge clk) mem[addr] <= wdata;
            assign rdata = mem[addr];
        endmodule
        module top(input clk, input [3:0] addr, input [7:0] wdata, output [7:0] rdata, output spare);
            wire floating;
            mem_wrapper #(.DEPTH(16)) u_mem(.clk(clk), .addr(addr), .wdata(wdata), .rdata(rdata));
            assign spare = floating;
        endmodule
    "#;
    let opts = |black_box: bool, undriven_as_zero: bool| FrontendOptions {
        top: Some("top".into()),
        black_box_modules: if black_box {
            vec!["mem_wrapper".into()]
        } else {
            Vec::new()
        },
        undriven_as_zero,
        ..FrontendOptions::default()
    };

    // Nothing drives `floating`: an error unless the caller asks for zero.
    let err = elaborate_sv_source("top.v", sv, &opts(true, false)).unwrap_err();
    assert!(
        err.to_string().contains("undriven signal `top.floating`"),
        "{err}"
    );

    let boxed = elaborate_sv_source("top.v", sv, &opts(true, true)).expect("black-boxed memory");
    let kinds = cell_kinds(&boxed);
    assert_eq!(kinds.get("mem_wrapper"), Some(&1), "{kinds:?}");
    assert!(!kinds.keys().any(|k| k.starts_with("DFF")), "{kinds:?}");
    let wrapper = boxed
        .cells
        .iter()
        .find(|c| boxed.interner.resolve(c.kind) == "mem_wrapper")
        .unwrap();
    // 1 clock + 4 address + 8 write-data inputs and 8 read-data outputs.
    let outputs = wrapper
        .ports
        .iter()
        .filter(|p| p.dir == siloom_ir::PortDir::Output)
        .count();
    assert_eq!((wrapper.ports.len() - outputs, outputs), (13, 8));
    let spare = boxed.top_ports.iter().find(|p| p.name == "spare").unwrap();
    let driver = match spare.bits[0] {
        siloom_ir::Signal::Net(net) => boxed.nets[net].driver.clone().expect("spare is driven"),
        siloom_ir::Signal::Const(_) => panic!("spare should be a net"),
    };
    let init = &boxed.cells[driver.cell].params["INIT"];
    assert!(
        init.chars().all(|c| c == '0'),
        "spare is tied to 0, got INIT {init}"
    );

    // Only signals nothing drives are tied off: a formal free variable is
    // still refused.
    let free = sv.replace("wire floating;", "(* anyseq *) wire floating;");
    let err = elaborate_sv_source("top.v", &free, &opts(true, true)).unwrap_err();
    assert!(err.to_string().contains("AnySeq"), "{err}");

    // Without the option the memory is flattened into registers.
    let flat = elaborate_sv_source("top.v", sv, &opts(false, true)).expect("flattened memory");
    let kinds = cell_kinds(&flat);
    assert_eq!(kinds.get("mem_wrapper"), None);
    assert!(
        kinds.iter().any(|(k, &n)| k.starts_with("DFF") && n >= 128),
        "{kinds:?}"
    );
}

/// Fold `DFFE`/`DFFR`/`DFFRE` control pins (`CE`, `RESET`) into combinational
/// muxes on a plain `DFF` so `ConeEquivOracle` can prove sequential equivalence
/// across differing flop primitive decompositions.
fn fold_extended_dffs_to_plain(nl: &siloom_ir::Netlist) -> siloom_ir::Netlist {
    use siloom_ir::{ConstBit, PortDir, Signal};
    let mut out = nl.clone();
    let mut next_id = 0usize;
    let dff_ids: Vec<siloom_ir::CellId> = out
        .cells
        .iter()
        .filter(|c| matches!(out.interner.resolve(c.kind), "DFFE" | "DFFR" | "DFFRE"))
        .map(|c| c.id)
        .collect();
    for cid in dff_ids {
        let kind = out.interner.resolve(out.cells[cid].kind).to_owned();
        let port_sig = |nl: &siloom_ir::Netlist, name: &str| -> Option<Signal> {
            nl.cells[cid]
                .ports
                .iter()
                .find(|p| nl.interner.resolve(p.port) == name)
                .map(|p| p.signal)
        };
        let mut d = port_sig(&out, "D").expect("DFF D");
        let q = port_sig(&out, "Q").expect("DFF Q");
        if matches!(kind.as_str(), "DFFE" | "DFFRE") {
            let ce = port_sig(&out, "CE").expect("DFF CE");
            let mux_net = out.add_net(format!("$fold_ce_{next_id}"));
            let mux_cell = out.add_cell(format!("$fold_ce_lut_{next_id}"), "LUT3");
            next_id += 1;
            out.cells[mux_cell]
                .params
                .insert("INIT".into(), "11001010".into()); // I2 ? I1 : I0
            out.connect_signal(mux_cell, "I0", PortDir::Input, q)
                .unwrap();
            out.connect_signal(mux_cell, "I1", PortDir::Input, d)
                .unwrap();
            out.connect_signal(mux_cell, "I2", PortDir::Input, ce)
                .unwrap();
            out.connect_signal(mux_cell, "F", PortDir::Output, Signal::Net(mux_net))
                .unwrap();
            d = Signal::Net(mux_net);
            out.disconnect_port(cid, "CE");
        }
        if matches!(kind.as_str(), "DFFR" | "DFFRE") {
            let rst = port_sig(&out, "RESET").expect("DFF RESET");
            let mux_net = out.add_net(format!("$fold_rst_{next_id}"));
            let mux_cell = out.add_cell(format!("$fold_rst_lut_{next_id}"), "LUT2");
            next_id += 1;
            out.cells[mux_cell]
                .params
                .insert("INIT".into(), "0010".into()); // !I1 & I0
            out.connect_signal(mux_cell, "I0", PortDir::Input, d)
                .unwrap();
            out.connect_signal(mux_cell, "I1", PortDir::Input, rst)
                .unwrap();
            out.connect_signal(mux_cell, "F", PortDir::Output, Signal::Net(mux_net))
                .unwrap();
            d = Signal::Net(mux_net);
            out.disconnect_port(cid, "RESET");
        }
        out.disconnect_port(cid, "D");
        out.connect_signal(cid, "D", PortDir::Input, d).unwrap();
        out.cells[cid].kind = out.interner.intern("DFF");
        let _ = ConstBit::Zero;
    }
    out
}

#[test]
fn dag_guarded_update_flattening_and_nested_clear_verify_with_oracle() {
    let sv = r#"
        module dag_reg (
            input  logic        clk,
            input  logic [1:0]  st,
            input  logic        go,
            input  logic        clr,
            input  logic [15:0] a,
            input  logic [15:0] b,
            output logic [15:0] q
        );
            always_ff @(posedge clk) begin
                case (st)
                    2'd1: q <= a + b;
                    2'd2: q <= a ^ b;
                    default: ;
                endcase
                if (go) begin
                    q <= a;
                end
                if (clr) begin
                    q <= 16'd0;
                end
            end
        endmodule
    "#;
    let ext_opts = FrontendOptions {
        target: TargetCapabilities {
            extended_dffs: true,
            ..TargetCapabilities::default()
        },
        ..FrontendOptions::default()
    };
    let base_opts = FrontendOptions {
        target: TargetCapabilities {
            extended_dffs: false,
            ..TargetCapabilities::default()
        },
        ..FrontendOptions::default()
    };
    let ext = elaborate_sv_source("dag_reg.sv", sv, &ext_opts).expect("elaborate extended");
    let base = elaborate_sv_source("dag_reg.sv", sv, &base_opts).expect("elaborate base");
    let dffre_count = ext.cells_of_kind("DFFRE").count();
    assert_eq!(
        dffre_count, 16,
        "expected 16 DFFREs from DAG flatten + clear"
    );
    let folded = fold_extended_dffs_to_plain(&ext);
    assert_eq!(
        ConeEquivOracle::default().check_combinational(&base, &folded),
        EquivalenceResult::Verified
    );
}

#[test]
fn lane_ce_peel_indexed_partial_write_verifies_with_oracle() {
    let sv = r#"
        module part_write (
            input  logic        clk,
            input  logic        we,
            input  logic [1:0]  idx,
            input  logic [7:0]  wd,
            output logic [31:0] q
        );
            always_ff @(posedge clk) begin
                if (we) begin
                    q[idx * 8 +: 8] <= wd;
                end
            end
        endmodule
    "#;
    let ext_opts = FrontendOptions {
        target: TargetCapabilities {
            extended_dffs: true,
            ..TargetCapabilities::default()
        },
        ..FrontendOptions::default()
    };
    let base_opts = FrontendOptions {
        target: TargetCapabilities {
            extended_dffs: false,
            ..TargetCapabilities::default()
        },
        ..FrontendOptions::default()
    };
    let ext = elaborate_sv_source("part_write.sv", sv, &ext_opts).expect("elaborate extended");
    let base = elaborate_sv_source("part_write.sv", sv, &base_opts).expect("elaborate base");
    let dffe_count = ext.cells_of_kind("DFFE").count();
    assert_eq!(dffe_count, 32, "expected 32 DFFEs from AND-OR lane CE peel");
    let folded = fold_extended_dffs_to_plain(&ext);
    assert_eq!(
        ConeEquivOracle::default().check_combinational(&base, &folded),
        EquivalenceResult::Verified
    );
}

#[test]
fn dense_affine_shift_and_sparse_case_verify_with_oracle() {
    let sv = r#"
        module mux_opts (
            input  logic [127:0] data,
            input  logic [3:0]   idx,
            input  logic [7:0]   cmd,
            input  logic [7:0]   a, b, c, d, e, f,
            output logic [7:0]   slice_out,
            output logic [7:0]   case_out
        );
            assign slice_out = data[idx * 8 +: 8];
            always_comb begin
                case (cmd)
                    8'h03: case_out = a;
                    8'h17: case_out = b;
                    8'h42: case_out = c;
                    8'h89: case_out = d;
                    8'hC5: case_out = e;
                    8'hF1: case_out = f;
                    default: case_out = 8'h00;
                endcase
            end
        endmodule
    "#;
    let ref_sv = r#"
        module mux_opts (
            input  logic [127:0] data,
            input  logic [3:0]   idx,
            input  logic [7:0]   cmd,
            input  logic [7:0]   a, b, c, d, e, f,
            output logic [7:0]   slice_out,
            output logic [7:0]   case_out
        );
            always_comb begin
                case (idx)
                    4'd0:  slice_out = data[7:0];
                    4'd1:  slice_out = data[15:8];
                    4'd2:  slice_out = data[23:16];
                    4'd3:  slice_out = data[31:24];
                    4'd4:  slice_out = data[39:32];
                    4'd5:  slice_out = data[47:40];
                    4'd6:  slice_out = data[55:48];
                    4'd7:  slice_out = data[63:56];
                    4'd8:  slice_out = data[71:64];
                    4'd9:  slice_out = data[79:72];
                    4'd10: slice_out = data[87:80];
                    4'd11: slice_out = data[95:88];
                    4'd12: slice_out = data[103:96];
                    4'd13: slice_out = data[111:104];
                    4'd14: slice_out = data[119:112];
                    default: slice_out = data[127:120];
                endcase
                if (cmd == 8'h03)      case_out = a;
                else if (cmd == 8'h17) case_out = b;
                else if (cmd == 8'h42) case_out = c;
                else if (cmd == 8'h89) case_out = d;
                else if (cmd == 8'hC5) case_out = e;
                else if (cmd == 8'hF1) case_out = f;
                else                   case_out = 8'h00;
            end
        endmodule
    "#;
    let got = elaborate_sv_source("mux_opts.sv", sv, &FrontendOptions::default()).unwrap();
    let exp = elaborate_sv_source("ref.sv", ref_sv, &FrontendOptions::default()).unwrap();
    assert_eq!(
        ConeEquivOracle::default().check_combinational(&got, &exp),
        EquivalenceResult::Verified
    );
}

#[test]
fn bidirectional_shifter_sharing_verifies_with_oracle() {
    let sv = r#"
        module alu_shift (
            input  logic [2:0]  funct3,
            input  logic        is_sra,
            input  logic [15:0] rs1,
            input  logic [3:0]  shamt,
            output logic [15:0] y
        );
            wire signed [15:0] sra = $signed(rs1) >>> shamt;
            always_comb begin
                case (funct3)
                    3'b001: y = rs1 << shamt;
                    3'b101: y = is_sra ? sra : (rs1 >> shamt);
                    3'b100: y = ~rs1;
                    default: y = rs1;
                endcase
            end
        endmodule
    "#;
    let ref_sv = r#"
        module alu_shift (
            input  logic [2:0]  funct3,
            input  logic        is_sra,
            input  logic [15:0] rs1,
            input  logic [3:0]  shamt,
            output logic [15:0] y
        );
            wire [15:0] sll = rs1 << shamt;
            wire [15:0] srl = rs1 >> shamt;
            wire signed [15:0] sra = $signed(rs1) >>> shamt;
            assign y = (funct3 == 3'b001) ? sll :
                       (funct3 == 3'b101) ? (is_sra ? sra : srl) :
                       (funct3 == 3'b100) ? ~rs1 : rs1;
        endmodule
    "#;
    let got = elaborate_sv_source("alu_shift.sv", sv, &FrontendOptions::default()).unwrap();
    let exp = elaborate_sv_source("ref.sv", ref_sv, &FrontendOptions::default()).unwrap();
    assert_eq!(
        ConeEquivOracle::default().check_combinational(&got, &exp),
        EquivalenceResult::Verified
    );
}

#[test]
fn shared_right_shift_with_affine_amount_matches_reference() {
    // Regression test: `sh = 2 * idx` has a dead raw shift amount under affine
    // shift lowering. Shared right-shift lowering must not read an empty
    // `val_bits` and fold the shift amount to zero.
    let sv = r#"
        module affine_rshift (
            input  logic        is_sra,
            input  logic [15:0] data,
            input  logic [2:0]  idx,
            output logic [15:0] y
        );
            wire [3:0] sh = {idx, 1'b0};
            wire [15:0] lshr = data >> sh;
            wire signed [15:0] ashr = $signed(data) >>> sh;
            assign y = is_sra ? ashr : lshr;
        endmodule
    "#;
    let ref_sv = r#"
        module affine_rshift (
            input  logic        is_sra,
            input  logic [15:0] data,
            input  logic [2:0]  idx,
            output logic [15:0] y
        );
            always_comb begin
                case ({is_sra, idx})
                    4'b0_000: y = data;
                    4'b0_001: y = {2'b0, data[15:2]};
                    4'b0_010: y = {4'b0, data[15:4]};
                    4'b0_011: y = {6'b0, data[15:6]};
                    4'b0_100: y = {8'b0, data[15:8]};
                    4'b0_101: y = {10'b0, data[15:10]};
                    4'b0_110: y = {12'b0, data[15:12]};
                    4'b0_111: y = {14'b0, data[15:14]};
                    4'b1_000: y = data;
                    4'b1_001: y = {{2{data[15]}}, data[15:2]};
                    4'b1_010: y = {{4{data[15]}}, data[15:4]};
                    4'b1_011: y = {{6{data[15]}}, data[15:6]};
                    4'b1_100: y = {{8{data[15]}}, data[15:8]};
                    4'b1_101: y = {{10{data[15]}}, data[15:10]};
                    4'b1_110: y = {{12{data[15]}}, data[15:12]};
                    4'b1_111: y = {{14{data[15]}}, data[15:14]};
                endcase
            end
        endmodule
    "#;
    let got = elaborate_sv_source("affine_rshift.sv", sv, &FrontendOptions::default()).unwrap();
    let exp = elaborate_sv_source("ref.sv", ref_sv, &FrontendOptions::default()).unwrap();
    assert_eq!(
        ConeEquivOracle::default().check_combinational(&got, &exp),
        EquivalenceResult::Verified
    );
}

#[test]
fn shared_shifters_preserve_absorbed_affine_amount_and_nested_casts() {
    // 1. Affine shift amount also used in a shared-add mux (`z = p ? (base+1) : (base+2)`):
    //    shared shift lowering must decline affine amounts so `sh` is never read as empty.
    let sv_affine = r#"
        module affine_arith_shift (
            input  logic        p,
            input  logic        c0,
            input  logic        c1,
            input  logic [15:0] d,
            input  logic [2:0]  idx,
            output logic [15:0] y,
            output logic [4:0]  z
        );
            wire [4:0] base = {2'b0, idx};
            wire [4:0] sh = base + 5'd1;
            assign z = p ? sh : (base + 5'd2);
            assign y = c0 ? (d << sh) : c1 ? (d >> sh) : d;
        endmodule
    "#;
    let ref_affine = r#"
        module affine_arith_shift (
            input  logic        p,
            input  logic        c0,
            input  logic        c1,
            input  logic [15:0] d,
            input  logic [2:0]  idx,
            output logic [15:0] y,
            output logic [4:0]  z
        );
            wire [4:0] sh = {2'b0, idx} + 5'd1;
            assign z = p ? sh : ({2'b0, idx} + 5'd2);
            always_comb begin
                if (c0) begin
                    case (idx)
                        3'd0: y = d << 1;
                        3'd1: y = d << 2;
                        3'd2: y = d << 3;
                        3'd3: y = d << 4;
                        3'd4: y = d << 5;
                        3'd5: y = d << 6;
                        3'd6: y = d << 7;
                        3'd7: y = d << 8;
                    endcase
                end else if (c1) begin
                    case (idx)
                        3'd0: y = d >> 1;
                        3'd1: y = d >> 2;
                        3'd2: y = d >> 3;
                        3'd3: y = d >> 4;
                        3'd4: y = d >> 5;
                        3'd5: y = d >> 6;
                        3'd6: y = d >> 7;
                        3'd7: y = d >> 8;
                    endcase
                end else begin
                    y = d;
                end
            end
        endmodule
    "#;
    let opts_alu = FrontendOptions {
        target: TargetCapabilities {
            alu_carry_chains: std::num::NonZeroUsize::new(4),
            ..TargetCapabilities::default()
        },
        ..FrontendOptions::default()
    };
    let got_a = elaborate_sv_source("affine_arith.sv", sv_affine, &opts_alu).unwrap();
    let exp_a =
        elaborate_sv_source("ref_affine.sv", ref_affine, &FrontendOptions::default()).unwrap();
    assert_eq!(
        ConeEquivOracle::default().check_combinational(&got_a, &exp_a),
        EquivalenceResult::Verified
    );

    // 2. Nested `$signed` / `$unsigned` casts on a bidirectional shift arm must not panic.
    let sv_casts = r#"
        module nested_cast_bidir (
            input  logic        c0,
            input  logic        c1,
            input  logic [15:0] d,
            input  logic [3:0]  idx,
            output logic [15:0] y
        );
            wire [15:0] l0 = d << idx;
            wire signed [15:0] l1 = $signed(l0);
            wire [15:0] l2 = $unsigned(l1);
            assign y = c0 ? l2 : c1 ? (d >> idx) : d;
        endmodule
    "#;
    let ref_casts = r#"
        module nested_cast_bidir (
            input  logic        c0,
            input  logic        c1,
            input  logic [15:0] d,
            input  logic [3:0]  idx,
            output logic [15:0] y
        );
            wire [15:0] l = d << idx;
            wire [15:0] r = d >> idx;
            assign y = c0 ? l : c1 ? r : d;
        endmodule
    "#;
    let got_c =
        elaborate_sv_source("nested_cast.sv", sv_casts, &FrontendOptions::default()).unwrap();
    let exp_c = elaborate_sv_source("ref_cast.sv", ref_casts, &FrontendOptions::default()).unwrap();
    assert_eq!(
        ConeEquivOracle::default().check_combinational(&got_c, &exp_c),
        EquivalenceResult::Verified
    );
}

/// Only a declared `inout` is a pad, whatever other ports are called.
#[test]
fn sv_pads_come_from_declared_inout_ports() {
    let opts = FrontendOptions::default();
    let kinds = |src: &str| -> Result<usize, String> {
        let nl = elaborate_sv_source("top.v", src, &opts).map_err(|e| e.to_string())?;
        Ok(nl.cells_of_kind("IOBUF").count())
    };
    let halves = "module top(input en, input d, input p$in, output p$out, output p$oe);
                    assign p$out = en ? d : 1'b0; assign p$oe = en;
                  endmodule";
    assert_eq!(kinds(halves), Ok(0));

    let clash = "module top(input en, input d, input p$in, inout p, output q);
                   assign p = en ? d : 1'bz; assign q = p ^ p$in;
                 endmodule";
    assert!(kinds(clash).unwrap_err().contains("`p$in`"));

    let joined = "module top(inout wire a, inout wire b, output y); alias a = b; assign y = b;
                  endmodule";
    assert!(kinds(joined).unwrap_err().contains("alias"));
    let joined_bits = "module top(inout wire [1:0] p, output y); alias p[0] = p[1];
                         assign y = p[1];
                       endmodule";
    assert!(kinds(joined_bits).unwrap_err().contains("alias"));
}

/// DDR strobes and data have an enable per lane, and their input cells only
/// take a pin directly.
#[test]
fn inout_bits_with_their_own_enable_read_the_pad_directly() {
    let opts = FrontendOptions {
        top: Some("top".into()),
        io_buffers: Some(("IBUF".into(), "OBUF".into())),
        iobuf_kind: Some("IOBUF".into()),
        target: TargetCapabilities::all(),
        ..FrontendOptions::default()
    };
    // Whether each pin, by its bit in `p`, is driven and read without logic.
    let direct = |drivers: &str| -> Vec<(bool, bool)> {
        let sv = format!(
            "module lane (inout wire p, input wire oe, input wire d);
               assign p = oe ? d : 1'bz;
             endmodule
             module top (input wire [3:0] oe, d, inout wire [3:0] p, output wire [3:0] q);
               {drivers}
               assign q = p;
             endmodule"
        );
        let nl = elaborate_sv_source("lanes.sv", &sv, &opts).expect("elaborate lanes");
        // Bit by bit, whether a `driver` cell feeds `I` of the `kind` cells.
        let fed_by = |kind: &str, driver: &str| -> Vec<bool> {
            let mut cells: Vec<_> = nl.cells_of_kind(kind).collect();
            cells.sort_by_key(|cell| &cell.hier_name);
            let nets = cells.iter().map(|cell| nl.port_net(cell.id, "I"));
            nets.map(|net| nl.nets[net.expect("connected")].driver.as_ref())
                .map(|pin| nl.cell_kind(pin.expect("driven").cell) == driver)
                .collect()
        };
        let (driven, read) = (fed_by("IOBUF", "IBUF"), fed_by("OBUF", "IOBUF"));
        assert_eq!((driven.len(), read.len()), (4, 4));
        driven.into_iter().zip(read).collect()
    };
    let bits = "assign p[0] = oe[0] ? d[0] : 1'bz;
                assign p[1] = oe[1] ? d[1] : 1'bz;
                lane lane_2 (.p(p[2]), .oe(oe[2]), .d(d[2]));
                lane lane_3 (.p(p[3]), .oe(oe[3]), .d(d[3]));";
    assert_eq!(direct(bits), [(true, true); 4]);

    let lanes = "assign p[1:0] = oe[0] ? d[1:0] : 2'bz;
                 assign p[3:2] = oe[1] ? d[3:2] : 2'bz;";
    assert_eq!(direct(lanes), [(true, true); 4]);

    // Two drivers need logic, and leave the other pins alone.
    let shared = "assign p[0] = oe[0] ? d[0] : 1'bz;
                  assign p[1] = oe[1] ? d[1] : 1'bz;
                  assign p[1] = oe[2] ? d[2] : 1'bz;
                  assign p[3:2] = oe[3] ? d[3:2] : 2'bz;";
    let one_shared = [(true, true), (false, false), (true, true), (true, true)];
    assert_eq!(direct(shared), one_shared);
}
