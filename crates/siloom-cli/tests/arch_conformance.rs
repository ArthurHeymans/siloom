//! Cross-architecture SystemVerilog synthesis conformance & equivalence suite.
//!
//! Modeled after Yosys's `tests/arch/common/` matrix: exercises canonical RTL
//! kernels (`logic`, `add_sub`, `dffs`, `adffs`, `counter`, `fsm`, `mux`,
//! `shifter`, `mul`, `bram`, `lutram`, `tribuf`, and the Tang Nano 9K hardware
//! self-test) through `siloom-frontend` + `siloom-synth`, asserting both
//! expected primitive inference and combinational/cone functional equivalence.

use siloom_arch_gowin::{gowin_primitive_stub_list, gowin_tech_library};
use siloom_arch_ice40::ice40_tech_library;
use siloom_frontend::{
    FrontendOptions, TargetCapabilities, elaborate_sv_args, elaborate_sv_source,
};
use siloom_ir::Netlist;
use siloom_synth::{
    AigLutMapper, ConeEquivOracle, EquivalenceOracle, EquivalenceResult, LogicPass, TechLibrary,
};
use std::path::PathBuf;

fn repo_root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .and_then(|p| p.parent())
        .expect("siloom-cli lives under crates/siloom-cli")
        .to_path_buf()
}

fn count_kind(nl: &Netlist, kind: &str) -> usize {
    nl.cells
        .iter()
        .filter(|c| nl.interner.resolve(c.kind) == kind)
        .count()
}

fn count_kind_prefix(nl: &Netlist, prefix: &str) -> usize {
    nl.cells
        .iter()
        .filter(|c| nl.interner.resolve(c.kind).starts_with(prefix))
        .count()
}

fn gowin_opts() -> FrontendOptions {
    FrontendOptions {
        lib: gowin_tech_library(),
        io_buffers: Some(("IBUF".into(), "OBUF".into())),
        iobuf_kind: Some("IOBUF".into()),
        blast_memories_up_to: 256,
        target: TargetCapabilities {
            max_dsp_mult9x9: 8,
            max_dsp_mult18x18: 4,
            infer_ram16: true,
            ..TargetCapabilities::all()
        },
        black_box_stubs: gowin_primitive_stub_list()
            .iter()
            .map(|&(n, s)| (n.to_owned(), s.to_owned()))
            .collect(),
        single_unit: true,
        ..FrontendOptions::default()
    }
}

fn generic_opts() -> FrontendOptions {
    FrontendOptions {
        lib: TechLibrary::generic(),
        target: TargetCapabilities::default(),
        single_unit: true,
        ..FrontendOptions::default()
    }
}

fn map_and_verify(raw: &Netlist, lib: &TechLibrary) -> Netlist {
    let mut mapped = raw.clone();
    AigLutMapper::with_library(lib.clone())
        .run(&mut mapped)
        .expect("AIG LUT mapping should succeed");
    assert_eq!(
        ConeEquivOracle::default()
            .with_library(lib.clone())
            .check_combinational(raw, &mapped),
        EquivalenceResult::Verified,
        "AIG LUT mapping changed combinational semantics"
    );
    mapped
}

#[test]
fn conformance_logic_ops_verify_generic_and_gowin() {
    let sv = r#"
        module logic_ops (
            input  logic [3:0] a,
            input  logic [3:0] b,
            input  logic       sel,
            output logic [3:0] y_and,
            output logic [3:0] y_or,
            output logic [3:0] y_xor,
            output logic [3:0] y_mux
        );
            assign y_and = a & ~b;
            assign y_or  = a | b;
            assign y_xor = a ^ b;
            assign y_mux = sel ? (a & b) : ~(a ^ b);
        endmodule
    "#;

    let raw_gen = elaborate_sv_source("logic_ops.sv", sv, &generic_opts()).unwrap();
    let mapped_gen = map_and_verify(&raw_gen, &TechLibrary::generic());
    assert!(count_kind_prefix(&mapped_gen, "LUT") > 0);

    let raw_gw = elaborate_sv_source("logic_ops.sv", sv, &gowin_opts()).unwrap();
    let mapped_gw = map_and_verify(&raw_gw, &gowin_tech_library());
    assert_eq!(count_kind(&mapped_gw, "IBUF"), 9);
    assert_eq!(count_kind(&mapped_gw, "OBUF"), 16);
    assert!(count_kind_prefix(&mapped_gw, "LUT") > 0);
}

#[test]
fn conformance_add_sub_infers_carry_alu_and_verifies() {
    // 6-bit add+sub (12 inputs): exhaustive equivalence proof through AIG LUT mapping.
    let sv_equiv = r#"
        module add_sub6 (
            input  logic [5:0] a,
            input  logic [5:0] b,
            output logic [5:0] sum,
            output logic [5:0] diff
        );
            assign sum  = a + b;
            assign diff = a - b;
        endmodule
    "#;
    let raw_gen = elaborate_sv_source("add_sub6.sv", sv_equiv, &generic_opts()).unwrap();
    let _ = map_and_verify(&raw_gen, &TechLibrary::generic());

    // 8-bit add+sub targeting Gowin carry ALU inference.
    let sv_alu = r#"
        module add_sub8 (
            input  logic [7:0] a,
            input  logic [7:0] b,
            output logic [7:0] sum,
            output logic [7:0] diff
        );
            assign sum  = a + b;
            assign diff = a - b;
        endmodule
    "#;
    let raw_gw = elaborate_sv_source("add_sub8.sv", sv_alu, &gowin_opts()).unwrap();
    let mut mapped_gw = raw_gw.clone();
    AigLutMapper::with_library(gowin_tech_library())
        .run(&mut mapped_gw)
        .unwrap();
    assert!(
        count_kind(&mapped_gw, "ALU") >= 16,
        "expected >=16 ALU cells for 8-bit add+sub, got {}",
        count_kind(&mapped_gw, "ALU")
    );
}

#[test]
fn conformance_dffs_sync_reset_enable_and_negedge() {
    let sv = r#"
        module dffs (
            input  logic clk,
            input  logic en,
            input  logic rst,
            input  logic d,
            output logic q_plain,
            output logic q_en,
            output logic q_rst,
            output logic q_en_rst,
            output logic q_neg
        );
            always_ff @(posedge clk) q_plain <= d;
            always_ff @(posedge clk) if (en) q_en <= d;
            always_ff @(posedge clk) begin
                if (rst) q_rst <= 1'b0;
                else     q_rst <= d;
            end
            always_ff @(posedge clk) begin
                if (rst)     q_en_rst <= 1'b0;
                else if (en) q_en_rst <= d;
            end
            always_ff @(negedge clk) q_neg <= d;
        endmodule
    "#;

    let raw_gw = elaborate_sv_source("dffs.sv", sv, &gowin_opts()).unwrap();
    let mapped_gw = map_and_verify(&raw_gw, &gowin_tech_library());
    assert_eq!(count_kind(&mapped_gw, "DFF"), 1);
    assert_eq!(count_kind(&mapped_gw, "DFFE"), 1);
    assert_eq!(count_kind(&mapped_gw, "DFFR"), 1);
    assert_eq!(count_kind(&mapped_gw, "DFFRE"), 1);
    assert_eq!(count_kind(&mapped_gw, "DFFN"), 1);
}

#[test]
fn conformance_adffs_async_clear_and_preset() {
    let sv = r#"
        module adffs (
            input  logic clk,
            input  logic arst,
            input  logic aset,
            input  logic d,
            output logic q_clear,
            output logic q_preset
        );
            always_ff @(posedge clk or posedge arst) begin
                if (arst) q_clear <= 1'b0;
                else      q_clear <= d;
            end
            always_ff @(posedge clk or posedge aset) begin
                if (aset) q_preset <= 1'b1;
                else      q_preset <= d;
            end
        endmodule
    "#;

    let raw_gw = elaborate_sv_source("adffs.sv", sv, &gowin_opts()).unwrap();
    let mapped_gw = map_and_verify(&raw_gw, &gowin_tech_library());
    assert_eq!(count_kind(&mapped_gw, "DFFC"), 1);
    assert_eq!(count_kind(&mapped_gw, "DFFP"), 1);
}

#[test]
fn conformance_counter12_infers_dffs_and_carry_chain() {
    let sv = r#"
        module counter12 (
            input  logic        clk,
            input  logic        rst,
            input  logic        en,
            output logic [11:0] q
        );
            always_ff @(posedge clk) begin
                if (rst)     q <= 12'd0;
                else if (en) q <= q + 12'd1;
            end
        endmodule
    "#;

    // Generic lowering: verify combinational next-state cone equivalence.
    let raw_gen = elaborate_sv_source("counter12.sv", sv, &generic_opts()).unwrap();
    let mapped_gen = map_and_verify(&raw_gen, &TechLibrary::generic());
    assert_eq!(count_kind_prefix(&mapped_gen, "DFF"), 12);

    // Gowin lowering: verify DFF + ALU carry chain inference.
    let raw_gw = elaborate_sv_source("counter12.sv", sv, &gowin_opts()).unwrap();
    let mut mapped_gw = raw_gw.clone();
    AigLutMapper::with_library(gowin_tech_library())
        .run(&mut mapped_gw)
        .unwrap();
    assert_eq!(count_kind_prefix(&mapped_gw, "DFF"), 12);
    assert!(
        count_kind(&mapped_gw, "ALU") >= 12,
        "expected >=12 ALU cells for 12-bit counter, got {}",
        count_kind(&mapped_gw, "ALU")
    );
}

#[test]
fn conformance_fsm_moore_mealy_verifies() {
    let sv = r#"
        module fsm (
            input  logic clk,
            input  logic rst,
            input  logic go,
            input  logic done,
            output logic busy,
            output logic valid
        );
            typedef enum logic [1:0] { IDLE = 2'd0, RUN = 2'd1, WAIT = 2'd2, FIN = 2'd3 } state_t;
            state_t st, nxt;
            always_comb begin
                nxt = st;
                unique case (st)
                    IDLE: if (go) nxt = RUN;
                    RUN:  nxt = WAIT;
                    WAIT: if (done) nxt = FIN;
                    FIN:  nxt = IDLE;
                endcase
            end
            always_ff @(posedge clk) begin
                if (rst) st <= IDLE;
                else     st <= nxt;
            end
            assign busy  = (st == RUN) || (st == WAIT);
            assign valid = (st == FIN);
        endmodule
    "#;

    let raw_gw = elaborate_sv_source("fsm.sv", sv, &gowin_opts()).unwrap();
    let mapped_gw = map_and_verify(&raw_gw, &gowin_tech_library());
    assert_eq!(count_kind_prefix(&mapped_gw, "DFF"), 2);
}

#[test]
fn conformance_wide_mux_and_barrel_shifter_verify() {
    let sv = r#"
        module mux_shift (
            input  logic [7:0] d,
            input  logic [2:0] sel,
            input  logic [1:0] shamt,
            input  logic [3:0] s_in,
            output logic       m_out,
            output logic [3:0] s_out
        );
            assign m_out = d[sel];
            assign s_out = s_in >> shamt;
        endmodule
    "#;

    let raw_gen = elaborate_sv_source("mux_shift.sv", sv, &generic_opts()).unwrap();
    let _ = map_and_verify(&raw_gen, &TechLibrary::generic());

    let raw_gw = elaborate_sv_source("mux_shift.sv", sv, &gowin_opts()).unwrap();
    let mapped_gw = map_and_verify(&raw_gw, &gowin_tech_library());
    assert!(count_kind_prefix(&mapped_gw, "LUT") > 0);
}

#[test]
fn conformance_multiplier_comb_and_dsp_inference() {
    // 4x4 combinational multiply: small enough for exhaustive ConeEquivOracle proof.
    let sv4 = r#"
        module mul4 (
            input  logic [3:0] a,
            input  logic [3:0] b,
            output logic [7:0] p
        );
            assign p = a * b;
        endmodule
    "#;
    let raw4 = elaborate_sv_source("mul4.sv", sv4, &generic_opts()).unwrap();
    let _ = map_and_verify(&raw4, &TechLibrary::generic());

    // 9x9 multiply targeting Gowin DSP inference.
    let sv9 = r#"
        module mul9 (
            input  logic [8:0]  a,
            input  logic [8:0]  b,
            output logic [17:0] p
        );
            assign p = a * b;
        endmodule
    "#;
    let raw9 = elaborate_sv_source("mul9.sv", sv9, &gowin_opts()).unwrap();
    let dsp_count = count_kind(&raw9, "MULT9X9") + count_kind(&raw9, "MULT18X18");
    assert!(
        dsp_count >= 1,
        "expected Gowin DSP inference (MULT9X9/MULT18X18) for 9x9 multiply"
    );
}

#[test]
fn conformance_bram_and_lutram_inference() {
    let bram_sv = r#"
        module sdp_bram (
            input  logic       clk,
            input  logic       we,
            input  logic [8:0] waddr,
            input  logic [7:0] wdata,
            input  logic [8:0] raddr,
            output logic [7:0] rdata
        );
            logic [7:0] mem [0:511];
            always_ff @(posedge clk) begin
                if (we) mem[waddr] <= wdata;
                rdata <= mem[raddr];
            end
        endmodule
    "#;
    let raw_bram = elaborate_sv_source("sdp_bram.sv", bram_sv, &gowin_opts()).unwrap();
    assert_eq!(
        count_kind(&raw_bram, "SDPB"),
        1,
        "expected 512x8 synchronous RAM to infer 1 SDPB"
    );

    let lutram_sv = r#"
        module dist_ram (
            input  logic       clk,
            input  logic       we,
            input  logic [3:0] waddr,
            input  logic [3:0] wdata,
            input  logic [3:0] raddr,
            output logic [3:0] rdata
        );
            logic [3:0] mem [0:15];
            always_ff @(posedge clk) begin
                if (we) mem[waddr] <= wdata;
            end
            assign rdata = mem[raddr];
        endmodule
    "#;
    let raw_lutram = elaborate_sv_source("dist_ram.sv", lutram_sv, &gowin_opts()).unwrap();
    assert!(
        count_kind(&raw_lutram, "RAM16SDP4") >= 1,
        "expected 16x4 async-read RAM to infer RAM16SDP4"
    );
}

#[test]
fn conformance_tribuf_inout_infers_iobuf() {
    let sv = r#"
        module tribuf_top (
            input  logic oe,
            input  logic tx,
            output logic rx,
            inout  wire  pad
        );
            assign pad = oe ? tx : 1'bz;
            assign rx  = pad;
        endmodule
    "#;
    let raw = elaborate_sv_source("tribuf_top.sv", sv, &gowin_opts()).unwrap();
    assert_eq!(count_kind(&raw, "IOBUF"), 1);
}

#[test]
fn conformance_ice40_tech_library_maps_comb_and_verifies() {
    let sv = r#"
        module ice40_comb (
            input  logic [3:0] a,
            input  logic [3:0] b,
            output logic [3:0] y
        );
            assign y = (a & b) ^ (~a | b);
        endmodule
    "#;
    let lib = ice40_tech_library();
    let opts = FrontendOptions {
        lib: lib.clone(),
        target: TargetCapabilities::default(),
        single_unit: true,
        ..FrontendOptions::default()
    };
    let raw = elaborate_sv_source("ice40_comb.sv", sv, &opts).unwrap();
    let mapped = map_and_verify(&raw, &lib);
    assert!(count_kind_prefix(&mapped, "LUT") > 0 || count_kind(&mapped, "SB_LUT4") > 0);
}

#[test]
fn conformance_tangnano9k_hw_selftest_elaborates_and_maps_bsram() {
    let sv_path = repo_root().join("benchmarks/hw_selftest/tangnano9k_selftest.sv");
    let opts = gowin_opts();
    let raw = elaborate_sv_args(&[sv_path.to_string_lossy().into_owned()], &opts)
        .expect("tangnano9k_selftest.sv must elaborate cleanly");
    assert!(
        count_kind(&raw, "SDPB") >= 1,
        "expected tangnano9k_selftest.sv to infer >=1 SDPB BSRAM"
    );
    assert!(count_kind(&raw, "IBUF") >= 3);
    assert!(count_kind(&raw, "OBUF") >= 7);

    let mut mapped = raw.clone();
    AigLutMapper::with_library(gowin_tech_library())
        .run(&mut mapped)
        .expect("AIG LUT mapping of tangnano9k_selftest.sv must succeed");
    assert!(
        count_kind_prefix(&mapped, "LUT") < count_kind_prefix(&raw, "LUT"),
        "expected AIG optimization to reduce LUT count on tangnano9k_selftest"
    );
}
