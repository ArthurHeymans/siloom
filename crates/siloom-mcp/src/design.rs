//! Immutable placed-and-routed design snapshot served by [`crate::McpServer`].

use siloom_ir::{IrError, Netlist, PortDir, Signal, TopPort};
use siloom_pack::{MockPacker, PackError, Packer};
use siloom_physdb::{
    Arch, ArchCheckError, ChipDb, DeviceView, MockArch, PackedDesign, PlacedRouted, archcheck,
};
use siloom_place::{BaselinePlacer, PlaceError, Placer};
use siloom_route::{RouteError, RouterCtx};
use siloom_sta::{SdcConstraints, SdcError, StaEngine, StaError, TimingEngine, TimingReport};
use std::collections::BTreeMap;
use std::sync::Arc;
use thiserror::Error;

/// Errors returned when constructing or validating a [`Design`].
#[derive(Debug, Error)]
pub enum DesignError {
    #[error("IR error: {0}")]
    Ir(#[from] IrError),
    #[error("SDC error: {0}")]
    Sdc(#[from] SdcError),
    #[error("pack error: {0}")]
    Pack(#[from] PackError),
    #[error("placement error: {0}")]
    Place(#[from] PlaceError),
    #[error("routing error: {0}")]
    Route(#[from] RouteError),
    #[error("architecture legality check failed: {0}")]
    ArchCheck(#[from] ArchCheckError),
    #[error("STA error: {0}")]
    Sta(#[from] StaError),
}

/// Immutable, validated, placed-and-routed design snapshot.
///
/// Every MCP tool borrows `&Design`, guaranteeing at compile time that
/// read-only queries and speculative what-if runs never mutate the base state.
pub struct Design {
    pub db: Arc<dyn DeviceView>,
    pub arch: Arc<dyn Arch>,
    pub packed: PackedDesign,
    pub pr: PlacedRouted,
    pub sdc: SdcConstraints,
    pub report: TimingReport,
}

impl Design {
    /// Validate a placed-and-routed design with [`archcheck`] and run full STA.
    pub fn new(
        db: Arc<dyn DeviceView>,
        arch: Arc<dyn Arch>,
        packed: PackedDesign,
        pr: PlacedRouted,
        sdc: SdcConstraints,
    ) -> Result<Self, DesignError> {
        archcheck(&*db, &*arch, &packed, &pr)?;
        let mut sta = StaEngine::default();
        let report = sta.full_analyze(&*db, &*arch, &packed, &pr, &sdc)?;
        Ok(Self {
            db,
            arch,
            packed,
            pr,
            sdc,
            report,
        })
    }
}

/// Build the deterministic synthetic mock design used by the standalone
/// `siloom-mcp` binary and unit tests.
///
/// Contains an 8x8 mock grid with a clock-constrained 6-LUT pipeline plus a
/// branching side path sharing the upstream logic cone, with HDL source
/// provenance spans attached.
pub fn mock_design() -> Result<Design, DesignError> {
    mock_design_with_period_ns(10.0)
}

/// Build the deterministic mock design with a custom clock period in nanoseconds.
pub fn mock_design_with_period_ns(period_ns: f64) -> Result<Design, DesignError> {
    let db = Arc::new(ChipDb::mock_grid(8, 8));
    let arch: Arc<dyn Arch> = Arc::new(MockArch);

    let mut nl = Netlist::new("mock_pipeline");
    let clk_net = nl.add_net("clk");
    nl.nets[clk_net.0 as usize].is_clock = true;
    nl.top_ports.push(TopPort {
        name: "clk".to_owned(),
        dir: PortDir::Input,
        bits: vec![Signal::Net(clk_net)],
    });

    let clk_iob = nl.add_cell("u_clk_iob", "IOB");
    nl.connect(clk_iob, "O", PortDir::Output, clk_net)?;
    for span in nl.provenance.parse_yosys_src("rtl/pipeline.sv:4.10-4.24") {
        nl.provenance.attach_cell_span(clk_iob, span);
        nl.provenance.attach_net_span(clk_net, span);
    }

    let src_dff = nl.add_cell("u_src_dff", "DFF");
    nl.connect(src_dff, "CLK", PortDir::Input, clk_net)?;
    let mut prev_net = nl.add_net("n_stage_0");
    nl.connect(src_dff, "Q", PortDir::Output, prev_net)?;
    for span in nl.provenance.parse_yosys_src("rtl/pipeline.sv:12.5-12.32") {
        nl.provenance.attach_cell_span(src_dff, span);
        nl.provenance.attach_net_span(prev_net, span);
    }

    let mut tap_net = prev_net;
    for i in 0..6usize {
        let lut = nl.add_cell(format!("u_lut_{i}"), "LUT4");
        let next_net = nl.add_net(format!("n_stage_{}", i + 1));
        nl.connect(lut, "I0", PortDir::Input, prev_net)?;
        nl.connect(lut, "F", PortDir::Output, next_net)?;
        let line = 20 + i * 3;
        let src_str = format!("rtl/pipeline.sv:{line}.5-{line}.40");
        for span in nl.provenance.parse_yosys_src(&src_str) {
            nl.provenance.attach_cell_span(lut, span);
            nl.provenance.attach_net_span(next_net, span);
        }
        if i == 2 {
            tap_net = next_net;
        }
        prev_net = next_net;
    }

    let dst_main = nl.add_cell("u_dst_main_dff", "DFF");
    nl.connect(dst_main, "CLK", PortDir::Input, clk_net)?;
    nl.connect(dst_main, "D", PortDir::Input, prev_net)?;
    for span in nl.provenance.parse_yosys_src("rtl/pipeline.sv:44.5-44.36") {
        nl.provenance.attach_cell_span(dst_main, span);
    }

    // Side branch sharing the first 3 LUTs so two capture endpoints exist.
    let side_lut = nl.add_cell("u_lut_side", "LUT4");
    let side_net = nl.add_net("n_side_out");
    nl.connect(side_lut, "I0", PortDir::Input, tap_net)?;
    nl.connect(side_lut, "F", PortDir::Output, side_net)?;
    for span in nl.provenance.parse_yosys_src("rtl/pipeline.sv:50.5-50.34") {
        nl.provenance.attach_cell_span(side_lut, span);
        nl.provenance.attach_net_span(side_net, span);
    }

    let dst_side = nl.add_cell("u_dst_side_dff", "DFF");
    nl.connect(dst_side, "CLK", PortDir::Input, clk_net)?;
    nl.connect(dst_side, "D", PortDir::Input, side_net)?;
    for span in nl.provenance.parse_yosys_src("rtl/pipeline.sv:54.5-54.36") {
        nl.provenance.attach_cell_span(dst_side, span);
    }

    let packed = MockPacker.pack(&nl, &*db)?;
    let state = BaselinePlacer.place(&*db, &*arch, &packed, 42)?;
    let mut pr = state.to_placed_routed();
    let mut router = RouterCtx::new(&*db, 1);
    router.route_with_sink_criticality(
        &*db,
        &*arch,
        &packed,
        &mut pr,
        &BTreeMap::new(),
        &BTreeMap::new(),
        64,
        false,
    )?;

    let sdc = SdcConstraints::parse_subset(&format!("create_clock -period {period_ns} clk"))?;
    Design::new(db, arch, packed, pr, sdc)
}
