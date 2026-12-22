//! `siloom mock`: end-to-end smoke flow on the synthetic mock grid.

use crate::CliResult;
use siloom_ir::{Netlist, PortDir};
use siloom_pack::{MockPacker, Packer};
use siloom_physdb::{ChipDb, MockArch, archcheck};
use siloom_place::{BaselinePlacer, Placer};
use siloom_route::{Criticality, RouteTarget, route_once};
use siloom_sta::{SdcConstraints, StaEngine};

/// `DFF -> LUT4 -> LUT4 -> DFF` pipeline.
fn demo_netlist() -> CliResult<Netlist> {
    let mut nl = Netlist::new("demo_pipe");
    let n_in = nl.add_net("in_q");
    let n_mid = nl.add_net("lut_mid");
    let n_out = nl.add_net("lut_out");

    let dff_in = nl.add_cell("u_dff_in", "DFF");
    let lut0 = nl.add_cell("u_lut0", "LUT4");
    let lut1 = nl.add_cell("u_lut1", "LUT4");
    let dff_out = nl.add_cell("u_dff_out", "DFF");

    nl.connect(dff_in, "Q", PortDir::Output, n_in)?;
    nl.connect(lut0, "I0", PortDir::Input, n_in)?;
    nl.connect(lut0, "F", PortDir::Output, n_mid)?;
    nl.connect(lut1, "I0", PortDir::Input, n_mid)?;
    nl.connect(lut1, "F", PortDir::Output, n_out)?;
    nl.connect(dff_out, "D", PortDir::Input, n_out)?;
    Ok(nl)
}

pub(crate) fn run() -> CliResult<()> {
    let db = ChipDb::mock_grid(6, 6);
    let arch = MockArch;
    let packed = MockPacker.pack(&demo_netlist()?, &db)?;
    let state = BaselinePlacer.place(&db, &arch, &packed, 1)?;
    let mut pr = state.to_placed_routed();
    route_once(
        RouteTarget::new(&db, &arch, &packed),
        &mut pr,
        Criticality::NONE,
        1,
    )?;
    archcheck(&db, &arch, &packed, &pr)?;

    let sdc = SdcConstraints::parse_subset("create_clock -period 10.0 clk")?;
    let report = StaEngine::default().full_analyze(&db, &arch, &packed, &pr, &sdc)?;

    println!(
        "siloom mock flow OK: cells={} nets={} hpwl={} wns={}ps fmax={}MHz",
        packed.netlist.cells.len(),
        packed.netlist.nets.len(),
        state.hpwl(&db, &packed.netlist),
        report.wns_ps,
        report.fmax_mhz
    );
    Ok(())
}
