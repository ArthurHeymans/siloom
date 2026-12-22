//! Fast, deterministic in-memory `--sv` elaboration & `AigLutMapper` QoR/primitive
//! regression suite for CI.
//!
//! Exercises pure-Rust SystemVerilog elaboration through `AigLutMapper` with strict
//! primitive-inventory, datapath-connectivity, LUT-count, structural-LUT-depth, and
//! formal-equivalence budgets so frontend or synthesis regressions fail CI immediately.

use siloom_cli::targets::{gowin_frontend_options, ice40_frontend_options};
use siloom_testkit::netlist::{count_cells, count_kind, max_lut_depth};
use std::collections::BTreeSet;

use siloom_arch_gowin::gowin_tech_library;
use siloom_arch_ice40::ice40_tech_library;
use siloom_flow::LutOpt;
use siloom_frontend::{
    FrontendOptions, TargetCapabilities, elaborate_sv_args, elaborate_sv_source,
};
use siloom_ir::{Netlist, Signal};
use siloom_synth::{
    AigLutMapper, ConeEquivOracle, EquivalenceResult, ProtectedCells, RegisterMap,
    scorr_dffs_with_protected,
};

#[test]
fn gowin_sv_minisoc_qor_and_primitive_budget() {
    let sv = r#"
module sync_fifo (
    input  logic        clk,
    input  logic        we,
    input  logic [5:0]  waddr,
    input  logic [15:0] wdata,
    input  logic [5:0]  raddr,
    output logic [15:0] rdata
);
    reg [15:0] mem [0:63];
    always_ff @(posedge clk) begin
        if (we) mem[waddr] <= wdata;
        rdata <= mem[raddr];
    end
endmodule

module top (
    input  logic        clk_in,
    input  logic        rst,
    input  logic [2:0]  cmd,
    input  logic        we,
    input  logic [5:0]  waddr,
    input  logic [5:0]  raddr,
    input  logic [15:0] host_din,
    inout  wire  [15:0] sdram_dq,
    output logic        sdram_clk,
    output logic [15:0] fifo_dout,
    output logic [31:0] addr_out,
    output logic        lt_256
);
    wire clk;
    wire lock;
    PLLA #(
        .FCLKIN("50"),
        .IDIV_SEL(1),
        .FBDIV_SEL(1),
        .MDIV_SEL(24),
        .ODIV0_SEL(10),
        .ODIV1_SEL(10),
        .CLKOUT0_EN("TRUE"),
        .CLKOUT1_EN("TRUE")
    ) u_pll (
        .CLKOUT0(clk),
        .CLKOUT1(sdram_clk),
        .LOCK(lock),
        .CLKIN(clk_in),
        .CLKFB(1'b0),
        .RESET(1'b0),
        .PLLPWD(1'b0),
        .RESET_I(1'b0),
        .RESET_O(1'b0),
        .PSSEL(3'd0),
        .PSDIR(1'b0),
        .PSPULSE(1'b0),
        .SSCPOL(1'b0),
        .SSCON(1'b0),
        .SSCMDSEL(7'd0),
        .SSCMDSEL_FRAC(3'd0),
        .MDCLK(1'b0),
        .MDOPC(2'd0),
        .MDAINC(1'b0),
        .MDWDI(8'd0)
    );

    reg [15:0] dq_o;
    reg        dq_oe;
    reg [31:0] addr;

    assign sdram_dq = dq_oe ? dq_o : 16'bz;

    sync_fifo u_fifo (
        .clk(clk),
        .we(we),
        .waddr(waddr),
        .wdata(sdram_dq),
        .raddr(raddr),
        .rdata(fifo_dout)
    );

    always_ff @(posedge clk) begin
        if (rst) begin
            addr  <= 32'd0;
            dq_o  <= 16'h0000;
            dq_oe <= 1'b0;
        end else if (cmd == 3'd1) begin
            addr  <= addr + 32'd1;
            dq_oe <= 1'b0;
        end else if (cmd == 3'd2) begin
            dq_o  <= host_din;
            dq_oe <= 1'b1;
        end else if (cmd == 3'd3) begin
            dq_o  <= fifo_dout;
            dq_oe <= 1'b1;
        end else if (cmd == 3'd4) begin
            addr  <= {16'd0, host_din};
        end
    end

    assign addr_out = addr;
    assign lt_256   = (addr < 32'd256);
endmodule
"#;
    let lib = gowin_tech_library();
    let opts = FrontendOptions {
        top: Some("top".into()),
        ..gowin_frontend_options(None)
    };
    let mut nl = elaborate_sv_source("minisoc.sv", sv, &opts).expect("elaborate Gowin mini-SoC");
    AigLutMapper::with_library(lib.clone())
        .run(&mut nl)
        .expect("map Gowin mini-SoC");

    assert_eq!(count_kind(&nl, "PLLA"), 1, "expected 1 PLLA");
    assert_eq!(count_kind(&nl, "IOBUF"), 16, "expected 16 IOBUFs");
    assert_eq!(
        count_kind(&nl, "DFFRE"),
        49,
        "expected 49 DFFREs (32 addr + 16 dq_o + 1 dq_oe)"
    );
    assert_eq!(
        count_kind(&nl, siloom_synth::generic::GENERIC_SDP_RAM),
        1,
        "expected 64x16 sync FIFO to infer 1 $siloom_sdp_ram"
    );

    // Trace all 16 `fifo_dout` top outputs through `OBUF` directly back to `SDPB.DO[*]`.
    let fifo_port = nl
        .top_ports
        .iter()
        .find(|p| p.name == "fifo_dout")
        .expect("fifo_dout top port");
    assert_eq!(fifo_port.bits.len(), 16);
    for (bit, &sig) in fifo_port.bits.iter().enumerate() {
        let Signal::Net(pad_net) = sig else {
            panic!("fifo_dout[{bit}] is not a net");
        };
        let obuf = &nl.cells[nl.nets[pad_net]
            .driver
            .as_ref()
            .expect("OBUF driver")
            .cell
            .0 as usize];
        assert_eq!(nl.interner.resolve(obuf.kind), "OBUF");
        let Signal::Net(in_net) = obuf
            .ports
            .iter()
            .find(|p| nl.interner.resolve(p.port) == "I")
            .expect("OBUF I")
            .signal
        else {
            panic!("fifo_dout[{bit}] OBUF input is constant");
        };
        let sdpb_drv = nl.nets[in_net].driver.as_ref().expect("SDPB driver");
        let sdpb = &nl.cells[sdpb_drv.cell];
        assert_eq!(
            nl.interner.resolve(sdpb.kind),
            siloom_synth::generic::GENERIC_SDP_RAM,
            "fifo_dout[{bit}] must be driven directly by $siloom_sdp_ram"
        );
    }

    // Verify a connected 32-bit ADD (`ALU_MODE == "0"`) carry chain exists for `addr + 1`.
    let add_alus: Vec<usize> = nl
        .cells
        .iter()
        .enumerate()
        .filter(|(_, c)| {
            nl.interner.resolve(c.kind) == "ALU"
                && c.params.get("ALU_MODE").map(String::as_str) == Some("0")
        })
        .map(|(idx, _)| idx)
        .collect();
    assert_eq!(
        add_alus.len(),
        32,
        "expected 32 ADD ALU cells for 32-bit addr increment"
    );
    let mut chained_links = 0usize;
    for &idx in &add_alus {
        let cin = nl.cells[idx]
            .ports
            .iter()
            .find(|p| nl.interner.resolve(p.port) == "CIN")
            .expect("ALU CIN")
            .signal;
        if let Signal::Net(cin_net) = cin
            && let Some(drv) = &nl.nets[cin_net].driver
            && nl.cell_kind(drv.cell) == "ALU"
        {
            chained_links += 1;
        }
    }
    assert_eq!(
        chained_links, 31,
        "32-bit ADD carry chain must have 31 contiguous COUT->CIN links"
    );

    // Every IOBUF OEN pin must share the same net driven by a LUT inverting `dq_oe`'s DFFRE Q.
    let mut oen_nets = BTreeSet::new();
    for cell in &nl.cells {
        if nl.interner.resolve(cell.kind) == "IOBUF" {
            let sig = cell
                .ports
                .iter()
                .find(|p| nl.interner.resolve(p.port) == "OEN")
                .expect("IOBUF OEN")
                .signal;
            let Signal::Net(n) = sig else {
                panic!("IOBUF OEN folded to constant");
            };
            oen_nets.insert(n);
        }
    }
    assert_eq!(oen_nets.len(), 1, "all 16 IOBUFs must share 1 OEN net");
    let oen_net = *oen_nets.iter().next().unwrap();
    let oen_drv = &nl.cells[nl.nets[oen_net]
        .driver
        .as_ref()
        .expect("OEN net driven")
        .cell
        .0 as usize];
    assert!(
        lib.is_lut_kind(nl.interner.resolve(oen_drv.kind)),
        "expected inverter LUT driving OEN"
    );
    let oen_init = oen_drv.params.get("INIT").expect("OEN LUT INIT");
    assert_eq!(
        oen_init, "01",
        "expected 1-input inverter LUT (INIT=01) driving OEN, got `{oen_init}`"
    );
    let Signal::Net(dq_oe_net) = oen_drv
        .ports
        .iter()
        .find(|p| nl.interner.resolve(p.port) == "I0")
        .expect("OEN LUT I0")
        .signal
    else {
        panic!("OEN inverter input is constant");
    };
    let dq_oe_cell = &nl.cells[nl.nets[dq_oe_net]
        .driver
        .as_ref()
        .expect("dq_oe driven")
        .cell
        .0 as usize];
    assert_eq!(
        nl.interner.resolve(dq_oe_cell.kind),
        "DFFRE",
        "OEN inverter must be driven by dq_oe DFFRE"
    );
    assert!(
        dq_oe_cell.hier_name.contains("dq_oe"),
        "expected dq_oe register driving OEN, got `{}`",
        dq_oe_cell.hier_name
    );

    let luts = count_cells(&nl, |k| lib.is_lut_kind(k));
    let depth = max_lut_depth(&nl, |k| lib.is_lut_kind(k));
    assert!(
        luts <= 80,
        "Gowin mini-SoC LUT regression: got {luts} (budget <= 80, baseline 64)"
    );
    assert!(
        depth <= 4,
        "Gowin mini-SoC structural LUT depth regression: got {depth} (budget <= 4, baseline 3)"
    );
}

#[test]
fn generic_uart_tx_sv_elaboration_mapping_and_equiv_budget() {
    let sv = r#"
module baud_gen (
    input  logic       clk,
    input  logic       rst,
    output logic       tick
);
    reg [7:0] cnt;
    always_ff @(posedge clk) begin
        if (rst) begin
            cnt <= 8'd0;
        end else if (cnt == 8'd103) begin
            cnt <= 8'd0;
        end else begin
            cnt <= cnt + 8'd1;
        end
    end
    assign tick = (cnt == 8'd103);
endmodule

module top (
    input  logic       clk,
    input  logic       rst,
    input  logic       start,
    input  logic [7:0] data,
    output logic       tx,
    output logic       busy
);
    wire tick;
    baud_gen u_baud (.clk(clk), .rst(rst), .tick(tick));

    reg [9:0] shreg;
    reg [3:0] rem;

    always_ff @(posedge clk) begin
        if (rst) begin
            shreg <= 10'h3FF;
            rem   <= 4'd0;
        end else if (rem == 4'd0) begin
            if (start) begin
                shreg <= {1'b1, data, 1'b0};
                rem   <= 4'd10;
            end
        end else if (tick) begin
            shreg <= {1'b1, shreg[9:1]};
            rem   <= rem - 4'd1;
        end
    end

    assign tx   = shreg[0];
    assign busy = (rem != 4'd0);
endmodule
"#;
    let lib = ice40_tech_library();
    // Generic lowering (no `ALU` carry chains) so the cone oracle can check it.
    let opts = FrontendOptions {
        top: Some("top".into()),
        target: TargetCapabilities::default(),
        ..ice40_frontend_options()
    };
    let raw = elaborate_sv_source("uart_tx.sv", sv, &opts).expect("elaborate UART TX");
    let mut mapped = raw.clone();
    AigLutMapper::with_library(lib.clone())
        .run(&mut mapped)
        .expect("map UART TX");

    assert_eq!(
        ConeEquivOracle::default()
            .with_library(lib.clone())
            .check_combinational(&raw, &mapped),
        EquivalenceResult::Verified
    );

    assert_eq!(
        count_kind(&mapped, "DFF"),
        22,
        "expected 22 generic DFFs (8 cnt + 10 shreg + 4 rem)"
    );
    let luts = count_cells(&mapped, |k| lib.is_lut_kind(k));
    let depth = max_lut_depth(&mapped, |k| lib.is_lut_kind(k));
    assert!(
        luts <= 65,
        "UART TX LUT regression: got {luts} (budget <= 65, baseline 55)"
    );
    assert!(
        depth <= 5,
        "UART TX structural LUT depth regression: got {depth} (budget <= 5, baseline 4)"
    );
}

/// `--verify` must check the design that a build without it produces.
#[test]
fn verified_optimization_yields_the_same_netlist() {
    let bench = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../benchmarks");
    for (design, opts) in [
        (
            "hw_selftest/tangnano9k_selftest.sv",
            gowin_frontend_options(None),
        ),
        ("ice40_smoke/counter12.v", ice40_frontend_options()),
    ] {
        let path = bench.join(design).to_string_lossy().into_owned();
        let raw = elaborate_sv_args([path], &opts).expect(design);
        let run = |mode: LutOpt| {
            let out = mode.optimize(raw.clone(), &opts.lib).expect(design);
            serde_json::to_string(&out.netlist).expect("serialize netlist")
        };
        assert!(
            run(LutOpt::On) == run(LutOpt::OnVerified),
            "{design}: verification changed the netlist"
        );
    }
}

/// `a` never leaves 0 but drives a pad, so it stays; `b` copies it and goes.
/// The proof of `b` needs the fact about `a`.
fn retained_constant(b_next: &str) -> String {
    format!(
        "module top(input clk, input x, output a_o, output y);
           reg a, b;
           always @(posedge clk) begin a <= a & x; b <= {b_next}; end
           assign a_o = a;
           assign y = b ^ x;
         endmodule"
    )
}

#[test]
fn register_removal_is_proven_against_the_original_design() {
    let opts = gowin_frontend_options(None);
    let elaborate =
        |b_next: &str| elaborate_sv_source("top.sv", &retained_constant(b_next), &opts).unwrap();
    let original = elaborate("a");

    let mut optimized = original.clone();
    let mut facts = RegisterMap::default();
    let removed = scorr_dffs_with_protected(
        &mut optimized,
        &opts.lib,
        &ProtectedCells::default(),
        &mut facts,
    );
    assert_eq!(removed, (1, 0), "only `b` can go");

    let oracle = ConeEquivOracle::default().with_library(opts.lib.clone());
    let check =
        |reference: &Netlist, facts: &_| oracle.check_sequential(reference, &optimized, facts);
    assert_eq!(check(&original, &facts), EquivalenceResult::Verified);
    // Removing `b` is wrong if it is not constant, or if nobody says why.
    assert!(matches!(
        check(&elaborate("x"), &facts),
        EquivalenceResult::Counterexample(_)
    ));
    assert!(matches!(
        check(&original, &RegisterMap::default()),
        EquivalenceResult::NotVerified(_)
    ));
}
