use siloom_frontend::{
    ElaborateConfig, FrontendError, elaborate_module, elaborate_verilog,
    elaborate_verilog_with_library, lexer::tokenize, parse_module,
};
use siloom_ir::{PortDir, Signal};
use siloom_synth::{
    AigLutMapper, ConeEquivOracle, EquivalenceOracle, EquivalenceResult, FlopSchema, LogicPass,
    LutSpec, TechLibrary,
};

#[test]
fn lexer_handles_comments_literals_and_operators() {
    let src = r#"
        // line comment
        /* block
           comment */
        module m (input wire [7:0] a, output wire [7:0] y);
            localparam K = 8'hFF;
            assign y = (a == 8'b1010_0101) ? 8'd1 : (~a ^ K);
        endmodule
    "#;
    let tokens = tokenize(src).expect("tokenize");
    assert!(tokens.len() > 20);
    let m = parse_module(src).expect("parse");
    assert_eq!(m.name, "m");
    assert_eq!(m.ports.len(), 2);
}

#[test]
fn fail_closed_on_unsupported_constructs_with_line_numbers() {
    // 1. negedge
    let err = elaborate_verilog(
        "module t(input clk, input d, output reg q);\n\
         always @(negedge clk)\n\
             q <= d;\n\
         endmodule\n",
    )
    .unwrap_err();
    match err {
        FrontendError::Unsupported { line, .. } => assert_eq!(line, 2),
        other => panic!("expected Unsupported at line 2, got {other:?}"),
    }

    // 2. async reset
    let err = elaborate_verilog(
        "module t(input clk, input rst, input d, output reg q);\n\
         always @(posedge clk or posedge rst)\n\
             if (rst) q <= 1'b0; else q <= d;\n\
         endmodule\n",
    )
    .unwrap_err();
    match err {
        FrontendError::Unsupported { line, .. } => assert_eq!(line, 2),
        other => panic!("expected Unsupported at line 2, got {other:?}"),
    }

    // 3. combinational always / latch
    let err = elaborate_verilog(
        "module t(input en, input d, output reg q);\n\
         always @* begin\n\
             if (en) q = d;\n\
         end\n\
         endmodule\n",
    )
    .unwrap_err();
    match err {
        FrontendError::Unsupported { line, .. } => assert_eq!(line, 2),
        other => panic!("expected Unsupported at line 2, got {other:?}"),
    }

    // 4. blocking assignment in sequential always
    let err = elaborate_verilog(
        "module t(input clk, input d, output reg q);\n\
         always @(posedge clk)\n\
             q = d;\n\
         endmodule\n",
    )
    .unwrap_err();
    match err {
        FrontendError::Unsupported { line, .. } => assert_eq!(line, 3),
        other => panic!("expected Unsupported at line 3, got {other:?}"),
    }

    // 5. undeclared signal
    let err = elaborate_verilog(
        "module t(input a, output y);\n\
         assign y = a & ghost;\n\
         endmodule\n",
    )
    .unwrap_err();
    match err {
        FrontendError::UndeclaredSignal { name, line, .. } => {
            assert_eq!(name, "ghost");
            assert_eq!(line, 2);
        }
        other => panic!("expected UndeclaredSignal at line 2, got {other:?}"),
    }

    // 6. width mismatch
    let err = elaborate_verilog(
        "module t(input [3:0] a, output [7:0] y);\n\
         assign y = a;\n\
         endmodule\n",
    )
    .unwrap_err();
    match err {
        FrontendError::WidthMismatch {
            expected: 8,
            found: 4,
            line: 2,
            ..
        } => {}
        other => panic!("expected WidthMismatch(8, 4) at line 2, got {other:?}"),
    }

    // 7. undriven output
    let err = elaborate_verilog(
        "module t(input a, output y);\n\
         endmodule\n",
    )
    .unwrap_err();
    assert!(matches!(err, FrontendError::UndrivenSignal { ref name } if name == "y"));
}

#[test]
fn combinational_mux_adder_bitwise_elaborates_maps_and_verifies() {
    let rtl = r#"
        module alu4 #(parameter MASK = 4'hA) (
            input  wire [3:0] a,
            input  wire [3:0] b,
            input  wire [1:0] op,
            output wire [3:0] y,
            output wire       eq,
            output wire       neq
        );
            wire [3:0] sum = a + b;
            wire [3:0] diff = a - b;
            wire [3:0] bit_mix = (a & b) | (~a ^ (b & MASK));
            wire [3:0] rep_hi = {2{a[3:2]}};

            assign y = (op == 2'd0) ? sum :
                       (op == 2'd1) ? diff :
                       (op == 2'd2) ? bit_mix :
                                      rep_hi;
            assign eq  = (a == b);
            assign neq = (a != b);
        endmodule
    "#;

    let raw = elaborate_verilog(rtl).expect("elaborate combinational ALU");
    assert_eq!(raw.top_module, "alu4");
    assert_eq!(raw.top_ports.len(), 6);
    assert!(!raw.cells.is_empty());

    let mut mapped = raw.clone();
    let mapper = AigLutMapper::default();
    mapper.run(&mut mapped).expect("AigLutMapper");

    let oracle = ConeEquivOracle::default();
    assert_eq!(
        oracle.check_combinational(&raw, &mapped),
        EquivalenceResult::Verified
    );
    assert!(
        mapped.cells.len() <= raw.cells.len(),
        "expected K-LUT mapper to compact or match cell count ({} vs {})",
        mapped.cells.len(),
        raw.cells.len()
    );
}

#[test]
fn sequential_8bit_counter_blinker_elaborates_maps_and_verifies() {
    let rtl = r#"
        module blinker (
            input  wire       clk,
            output wire [5:0] led
        );
            reg [7:0] cnt;
            always @(posedge clk) begin
                cnt <= cnt + 8'd1;
            end
            assign led = ~cnt[7:2];
        endmodule
    "#;

    let raw = elaborate_verilog(rtl).expect("elaborate blinker");
    assert_eq!(raw.top_module, "blinker");

    let dff_count_raw = raw
        .cells
        .iter()
        .filter(|c| raw.interner.resolve(c.kind) == "DFF")
        .count();
    assert_eq!(dff_count_raw, 8, "expected 8 DFFs for 8-bit counter");

    // Verify clk net is flagged as clock.
    let clk_port = raw.top_ports.iter().find(|p| p.name == "clk").unwrap();
    let Signal::Net(clk_net) = clk_port.bits[0] else {
        panic!("clk must be a net");
    };
    assert!(raw.nets[clk_net.0 as usize].is_clock);

    // Verify led top port has 6 output bits.
    let led_port = raw.top_ports.iter().find(|p| p.name == "led").unwrap();
    assert_eq!(led_port.dir, PortDir::Output);
    assert_eq!(led_port.bits.len(), 6);

    let mut mapped = raw.clone();
    AigLutMapper::default()
        .run(&mut mapped)
        .expect("AigLutMapper on blinker");

    let dff_count_mapped = mapped
        .cells
        .iter()
        .filter(|c| mapped.interner.resolve(c.kind) == "DFF")
        .count();
    assert_eq!(dff_count_mapped, 8);

    assert_eq!(
        ConeEquivOracle::default().check_combinational(&raw, &mapped),
        EquivalenceResult::Verified
    );
}

#[test]
fn sequential_sync_reset_enable_non_ansi_ports_verifies() {
    let rtl = r#"
        module counter_rst_en (clk, rst, en, q);
            input clk;
            input rst;
            input en;
            output [7:0] q;
            reg [7:0] q;

            always @(posedge clk) begin
                if (rst)
                    q <= 8'd0;
                else if (en)
                    q <= q + 8'd1;
            end
        endmodule
    "#;

    let raw = elaborate_verilog(rtl).expect("elaborate non-ANSI counter");
    let dffs = raw
        .cells
        .iter()
        .filter(|c| raw.interner.resolve(c.kind) == "DFF")
        .count();
    assert_eq!(dffs, 8);

    let mut mapped = raw.clone();
    AigLutMapper::default().run(&mut mapped).expect("map");
    assert_eq!(
        ConeEquivOracle::default().check_combinational(&raw, &mapped),
        EquivalenceResult::Verified
    );
}

#[test]
fn structural_primitive_instantiation_passes_through_and_verifies() {
    let rtl = r#"
        module mixed_struct (
            input  wire clk,
            input  wire a,
            input  wire b,
            output wire y
        );
            wire w_and;
            wire w_reg;

            LUT2 #(.INIT(4'b1000)) u_and (
                .I0(a),
                .I1(b),
                .F(w_and)
            );

            DFF u_ff (
                .CLK(clk),
                .D(w_and),
                .Q(w_reg)
            );

            assign y = ~w_reg;
        endmodule
    "#;

    let raw = elaborate_verilog(rtl).expect("elaborate mixed structural + RTL");
    assert!(raw.cells.iter().any(|c| c.hier_name == "u_and"));
    assert!(raw.cells.iter().any(|c| c.hier_name == "u_ff"));

    let mut mapped = raw.clone();
    AigLutMapper::default().run(&mut mapped).expect("map");
    assert_eq!(
        ConeEquivOracle::default().check_combinational(&raw, &mapped),
        EquivalenceResult::Verified
    );
}

#[test]
fn custom_tech_library_emits_library_specific_primitives() {
    let custom_lib = TechLibrary {
        luts: vec![LutSpec {
            kind: "MY_LUT4",
            arity: 4,
            output_port: "O",
            init_param: "LUT_INIT",
            family: "custom",
        }],
        flops: vec![FlopSchema {
            kind_prefix: "MY_FF",
            suffixes: &[""],
            allow_neg_prefix: false,
            clk_port: "C",
        }],
        comb_cells: vec![],
    };

    let rtl = r#"
        module custom_cnt (
            input  wire       clk,
            output wire [3:0] q
        );
            reg [3:0] cnt;
            always @(posedge clk)
                cnt <= cnt + 4'd1;
            assign q = cnt;
        endmodule
    "#;

    let raw = elaborate_verilog_with_library(rtl, custom_lib.clone()).expect("elaborate custom");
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

    // Also exercise `elaborate_module` directly with custom provenance filename.
    let parsed = parse_module(rtl).unwrap();
    let cfg = ElaborateConfig {
        source_name: "custom_cnt.v".to_owned(),
        ..ElaborateConfig::default()
    };
    let nl = elaborate_module(&parsed, &cfg).unwrap();
    let first_span = nl.provenance.cell_spans(nl.cells[0].id)[0];
    assert_eq!(
        nl.provenance.file_path(nl.provenance.span(first_span).file),
        "custom_cnt.v"
    );
}

#[test]
fn unsized_comparisons_signed_literals_and_binary_instance_params() {
    // 1. Unsized literal widening: `a == 4` on 2-bit `a` must be constant 0, and `(1 + 1) == 0` must be constant 0.
    let rtl_cmp = r#"
        module cmp_check(input [1:0] a, output y_eq4, output y_lt5, output y_sum);
            assign y_eq4 = (a == 4);
            assign y_lt5 = (a < 5);
            assign y_sum = ((1 + 1) == 0);
        endmodule
    "#;
    let raw = elaborate_verilog(rtl_cmp).expect("elaborate cmp_check");
    let ref_rtl = r#"
        module cmp_check(input [1:0] a, output y_eq4, output y_lt5, output y_sum);
            assign y_eq4 = 1'b0;
            assign y_lt5 = 1'b1;
            assign y_sum = 1'b0;
        endmodule
    "#;
    let expected = elaborate_verilog(ref_rtl).expect("elaborate ref");
    assert_eq!(
        ConeEquivOracle::default().check_combinational(&raw, &expected),
        EquivalenceResult::Verified
    );

    // 2. Signed literals fail closed with Unsupported instead of silently dropping `'s`.
    let err = elaborate_verilog("module s(output y); assign y = (4'shf < 4'sh0); endmodule")
        .unwrap_err();
    assert!(
        matches!(err, FrontendError::Unsupported { .. }),
        "expected Unsupported for signed literal, got {err:?}"
    );

    // 3. Unsized integer instance parameters emit 32-bit binary strings (avoiding decimal/binary ambiguity).
    let inst_rtl = r#"
        module p(input wire a, output wire y);
            MY_CELL #(.FREQ_DIV(10)) u0 (.I(a), .O(y));
        endmodule
    "#;
    let inst_nl = elaborate_verilog(inst_rtl).expect("elaborate instance");
    let cell = inst_nl.cells.iter().find(|c| c.hier_name == "u0").unwrap();
    assert_eq!(
        cell.params.get("FREQ_DIV").map(String::as_str),
        Some("00000000000000000000000000001010")
    );
}
