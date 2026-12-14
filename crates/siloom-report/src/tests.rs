//! Focused unit tests for `siloom-report` covering design summaries, TNS/path
//! reconstruction, and XSS-safe offline HTML report generation.

use crate::analysis::{congestion_map, design_summary, timing_report};
use crate::design::Design;
use crate::html::{render_html_report, sha256_base64};
use serde_json::Value;
use siloom_ir::{Netlist, PortDir, Signal, TopPort};
use siloom_pack::{MockPacker, Packer};
use siloom_physdb::{
    Arch, BelId, BelInfo, ChipDb, DelayPair, DeviceMeta, MockArch, PackedDesign, PipId, PipInfo,
    PlacedRouted, TileCoord, WireId, WireInfo,
};
use siloom_place::{BaselinePlacer, Placer};
use siloom_route::{Criticality, RouteOptions, RouteTarget, RouterCtx};
use siloom_sta::SdcConstraints;
use std::collections::BTreeMap;
use std::error::Error;
use std::sync::Arc;

/// Build the deterministic synthetic mock design used by unit tests.
///
/// Contains an 8x8 mock grid with a clock-constrained 6-LUT pipeline plus a
/// branching side path sharing the upstream logic cone, with HDL source
/// provenance spans attached.
fn mock_design() -> Result<Design, Box<dyn Error>> {
    mock_design_with_period_ns(10.0)
}

/// Build the deterministic mock design with a custom clock period in nanoseconds.
fn mock_design_with_period_ns(period_ns: f64) -> Result<Design, Box<dyn Error>> {
    let db = Arc::new(ChipDb::mock_grid(8, 8));
    let arch: Arc<dyn Arch> = Arc::new(MockArch);

    let mut nl = Netlist::new("mock_pipeline");
    let clk_net = nl.add_net("clk");
    nl.nets[clk_net].is_clock = true;
    nl.top_ports.push(TopPort {
        name: "clk".to_owned(),
        dir: PortDir::Input,
        bits: vec![Signal::Net(clk_net)],
        range: Default::default(),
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
    let mut router = RouterCtx::new(&*db, &*arch, 1);
    router.route(
        RouteTarget::new(&*db, &*arch, &packed),
        &mut pr,
        Criticality::NONE,
        RouteOptions::new(64),
    )?;

    let sdc = SdcConstraints::parse_subset(&format!("create_clock -period {period_ns} clk"))?;
    Ok(Design::new(db, arch, packed, pr, sdc)?)
}

#[test]
fn summary_hpwl_matches_phys_state_hpwl() {
    let design = mock_design().expect("mock design");
    let state = BaselinePlacer
        .place(&*design.db, &*design.arch, &design.packed, 42)
        .expect("baseline place");
    let expected_hpwl = state.hpwl(&*design.db, &design.packed.netlist);
    let summary = design_summary(&design);

    assert_eq!(summary.hpwl, expected_hpwl);
    assert_eq!(
        design.pr.hpwl(&*design.db, &design.packed.netlist),
        expected_hpwl
    );
    assert_eq!(summary.device.width, 8);
    assert_eq!(summary.device.height, 8);
    assert_eq!(summary.cells.placed, summary.cells.total);
    assert_eq!(summary.nets.clock, 1);
}

#[test]
fn timing_report_counts_endpoint_tns_without_double_counting_shared_cone() {
    // 1.0 ns clock forces both capture endpoints (which share u_lut_0..2) to violate setup.
    let design = mock_design_with_period_ns(1.0).expect("tight clock mock design");
    let report = timing_report(&design, 10);

    assert!(report.wns_ps < 0, "expected negative WNS with 1ns clock");
    assert_eq!(report.paths.len(), 2, "expected 2 capture endpoints");
    assert_eq!(report.paths[0].slack_ps, report.wns_ps);
    assert!(report.paths[1].slack_ps < 0);

    // TNS must equal the sum of the two violating endpoints, NOT internal shared pins.
    let expected_tns = i64::from(report.paths[0].slack_ps) + i64::from(report.paths[1].slack_ps);
    assert_eq!(report.tns_ps, expected_tns);

    // Path step delays must sum to the endpoint arrival time and carry provenance.
    for path in &report.paths {
        assert_eq!(path.logic_delay_ps + path.route_delay_ps, path.arrival_ps);
        assert!(
            path.steps.iter().any(|s| !s.spans.is_empty()),
            "expected provenance spans on path steps"
        );
    }

    // Truncating top_n to 1 must NOT change TNS.
    let truncated = timing_report(&design, 1);
    assert_eq!(truncated.paths.len(), 1);
    assert_eq!(truncated.tns_ps, expected_tns);
}

#[test]
fn timing_report_handles_mixed_io_reg_launch_and_unconstrained_endpoints() {
    let db = Arc::new(ChipDb::mock_grid(6, 6));
    let arch: Arc<dyn siloom_physdb::Arch> = Arc::new(MockArch);

    let mut nl = Netlist::new("mixed_launch");
    let clk_net = nl.add_net("clk");
    nl.nets[clk_net].is_clock = true;
    nl.top_ports.push(TopPort {
        name: "clk".to_owned(),
        dir: PortDir::Input,
        bits: vec![Signal::Net(clk_net)],
        range: Default::default(),
    });
    let clk_iob = nl.add_cell("u_clk_iob", "IOB");
    nl.connect(clk_iob, "O", PortDir::Output, clk_net).unwrap();

    // Slower I/O launch (500 ps) + faster DFF launch (200 ps) feeding the same LUT4.
    let io_src = nl.add_cell("u_io_src", "IOB");
    let n_io = nl.add_net("n_io");
    nl.connect(io_src, "O", PortDir::Output, n_io).unwrap();

    let dff_src = nl.add_cell("u_dff_src", "DFF");
    nl.connect(dff_src, "CLK", PortDir::Input, clk_net).unwrap();
    let n_reg = nl.add_net("n_reg");
    nl.connect(dff_src, "Q", PortDir::Output, n_reg).unwrap();

    let lut = nl.add_cell("u_mix_lut", "LUT4");
    nl.connect(lut, "I0", PortDir::Input, n_io).unwrap();
    nl.connect(lut, "I1", PortDir::Input, n_reg).unwrap();
    let n_out = nl.add_net("n_out");
    nl.connect(lut, "F", PortDir::Output, n_out).unwrap();

    // Constrained capture DFF.
    let dst_constrained = nl.add_cell("u_dst_constrained", "DFF");
    nl.connect(dst_constrained, "CLK", PortDir::Input, clk_net)
        .unwrap();
    nl.connect(dst_constrained, "D", PortDir::Input, n_out)
        .unwrap();

    // Unconstrained capture DFF (clocked by unconstrained net `unconst_clk`).
    let unconst_clk = nl.add_net("unconst_clk");
    let unconst_clk_iob = nl.add_cell("u_unconst_clk_iob", "IOB");
    nl.connect(unconst_clk_iob, "O", PortDir::Output, unconst_clk)
        .unwrap();
    let dst_unconstrained = nl.add_cell("u_dst_unconstrained", "DFF");
    nl.connect(dst_unconstrained, "CLK", PortDir::Input, unconst_clk)
        .unwrap();
    nl.connect(dst_unconstrained, "D", PortDir::Input, n_out)
        .unwrap();

    let packed = MockPacker.pack(&nl, &*db).unwrap();
    let state = BaselinePlacer.place(&*db, &*arch, &packed, 1).unwrap();
    let mut pr = state.to_placed_routed();
    let mut router = RouterCtx::new(&*db, &*arch, 1);
    router
        .route(
            RouteTarget::new(&*db, &*arch, &packed),
            &mut pr,
            Criticality::NONE,
            RouteOptions::new(64),
        )
        .unwrap();
    let sdc = SdcConstraints::parse_subset("create_clock -period 5.0 clk").unwrap();
    let design = Design::new(db, arch, packed, pr, sdc).unwrap();

    let report = timing_report(&design, 10);
    assert_eq!(report.unconstrained_endpoints, 1);
    // Only the constrained reg-to-reg endpoint should be ranked.
    assert_eq!(report.paths.len(), 1);
    let p = &report.paths[0];
    assert_eq!(p.endpoint.cell, "u_dst_constrained");
    // Must trace back to the register launch, NOT the slower I/O launch.
    assert_eq!(p.startpoint.cell, "u_dff_src");
    assert_eq!(p.slack_ps, report.wns_ps);
    assert_eq!(p.logic_delay_ps + p.route_delay_ps, p.arrival_ps);
    assert_eq!(p.required_ps - p.arrival_ps, p.slack_ps);
}

#[test]
fn timing_report_fallback_without_reg_to_reg_matches_wns() {
    let db = Arc::new(ChipDb::mock_grid(6, 6));
    let arch: Arc<dyn siloom_physdb::Arch> = Arc::new(MockArch);

    let mut nl = Netlist::new("io_only_launch");
    let clk_net = nl.add_net("clk");
    nl.nets[clk_net].is_clock = true;
    nl.top_ports.push(TopPort {
        name: "clk".to_owned(),
        dir: PortDir::Input,
        bits: vec![Signal::Net(clk_net)],
        range: Default::default(),
    });
    let clk_iob = nl.add_cell("u_clk_iob", "IOB");
    nl.connect(clk_iob, "O", PortDir::Output, clk_net).unwrap();

    // Only an I/O launch -> LUT4 -> constrained DFF (no reg-to-reg endpoints).
    let io_in = nl.add_cell("u_io_in", "IOB");
    let n0 = nl.add_net("n_in");
    nl.connect(io_in, "O", PortDir::Output, n0).unwrap();

    let lut = nl.add_cell("u_lut", "LUT4");
    let n1 = nl.add_net("n_mid");
    nl.connect(lut, "I0", PortDir::Input, n0).unwrap();
    nl.connect(lut, "F", PortDir::Output, n1).unwrap();

    let dst = nl.add_cell("u_dst", "DFF");
    nl.connect(dst, "CLK", PortDir::Input, clk_net).unwrap();
    nl.connect(dst, "D", PortDir::Input, n1).unwrap();

    let packed = MockPacker.pack(&nl, &*db).unwrap();
    let state = BaselinePlacer.place(&*db, &*arch, &packed, 1).unwrap();
    let mut pr = state.to_placed_routed();
    let mut router = RouterCtx::new(&*db, &*arch, 1);
    router
        .route(
            RouteTarget::new(&*db, &*arch, &packed),
            &mut pr,
            Criticality::NONE,
            RouteOptions::new(64),
        )
        .unwrap();
    let sdc = SdcConstraints::parse_subset("create_clock -period 1.0 clk").unwrap();
    let design = Design::new(db, arch, packed, pr, sdc).unwrap();

    let report = timing_report(&design, 10);
    assert_eq!(report.reg_to_reg_fmax_mhz, 0);
    assert_eq!(report.paths.len(), 1);
    let p = &report.paths[0];
    assert_eq!(p.startpoint.cell, "u_io_in");
    assert_eq!(p.endpoint.cell, "u_dst");
    assert_eq!(p.slack_ps, report.wns_ps);
    assert_eq!(report.tns_ps, i64::from(p.slack_ps.min(0)));
    assert_eq!(p.logic_delay_ps + p.route_delay_ps, p.arrival_ps);
}

#[test]
fn congestion_map_counts_both_pip_endpoints_direct_links_and_excludes_clock_pips() {
    // Minimal 2x1 custom ChipDb with:
    // - Wire 0 (tile 0,0): direct zero-PIP wire shared by LUT0.F and LUT1.I0
    // - Wire 1 (tile 0,0) -> Wire 2 (tile 1,0): non-clock fabric PIP 0
    // - Wire 3 (tile 0,0) -> Wire 4 (tile 1,0): clock PIP 1 (is_clock = true, excluded)
    let mut db = ChipDb {
        meta: DeviceMeta {
            family: "test".into(),
            part: "T2x1".into(),
            package: "P".into(),
            speed_grade: "1".into(),
            source_version: "test".into(),
            width: 2,
            height: 1,
        },
        bels: vec![
            BelInfo {
                id: BelId(0),
                name: "B0".into(),
                kind: "LUT4".into(),
                coord: TileCoord { x: 0, y: 0 },
                z: 0,
                pins: BTreeMap::from([("F".into(), WireId(0))]),
            },
            BelInfo {
                id: BelId(1),
                name: "B1".into(),
                kind: "LUT4".into(),
                coord: TileCoord { x: 0, y: 0 },
                z: 1,
                pins: BTreeMap::from([("I0".into(), WireId(0)), ("F".into(), WireId(1))]),
            },
            BelInfo {
                id: BelId(2),
                name: "B2".into(),
                kind: "DFF".into(),
                coord: TileCoord { x: 1, y: 0 },
                z: 0,
                pins: BTreeMap::from([("D".into(), WireId(2)), ("CLK".into(), WireId(4))]),
            },
            BelInfo {
                id: BelId(3),
                name: "B3".into(),
                kind: "IOB".into(),
                coord: TileCoord { x: 0, y: 0 },
                z: 2,
                pins: BTreeMap::from([("O".into(), WireId(3))]),
            },
        ],
        wires: vec![
            WireInfo {
                id: WireId(0),
                name: "w_direct".into(),
                coord: TileCoord { x: 0, y: 0 },
                uphill: vec![],
                downhill: vec![],
            },
            WireInfo {
                id: WireId(1),
                name: "w_src".into(),
                coord: TileCoord { x: 0, y: 0 },
                uphill: vec![],
                downhill: vec![PipId(0)],
            },
            WireInfo {
                id: WireId(2),
                name: "w_dst".into(),
                coord: TileCoord { x: 1, y: 0 },
                uphill: vec![PipId(0)],
                downhill: vec![],
            },
            WireInfo {
                id: WireId(3),
                name: "w_clk_src".into(),
                coord: TileCoord { x: 0, y: 0 },
                uphill: vec![],
                downhill: vec![PipId(1)],
            },
            WireInfo {
                id: WireId(4),
                name: "w_clk_dst".into(),
                coord: TileCoord { x: 1, y: 0 },
                uphill: vec![PipId(1)],
                downhill: vec![],
            },
        ],
        pips: vec![
            PipInfo {
                id: PipId(0),
                src: WireId(1),
                dst: WireId(2),
                delay: DelayPair::uniform(100),
                is_clock: false,
            },
            PipInfo {
                id: PipId(1),
                src: WireId(3),
                dst: WireId(4),
                delay: DelayPair::uniform(50),
                is_clock: true,
            },
        ],
    };
    let _ = &mut db;

    let mut nl = Netlist::new("cong_fixture");
    let c0 = nl.add_cell("u0", "LUT4");
    let c1 = nl.add_cell("u1", "LUT4");
    let c2 = nl.add_cell("u2", "DFF");
    let c3 = nl.add_cell("u_clk", "IOB");

    let n_direct = nl.add_net("n_direct");
    nl.connect(c0, "F", PortDir::Output, n_direct).unwrap();
    nl.connect(c1, "I0", PortDir::Input, n_direct).unwrap();

    let n_fabric = nl.add_net("n_fabric");
    nl.connect(c1, "F", PortDir::Output, n_fabric).unwrap();
    nl.connect(c2, "D", PortDir::Input, n_fabric).unwrap();

    let n_clk = nl.add_net("clk");
    nl.nets[n_clk].is_clock = true;
    nl.connect(c3, "O", PortDir::Output, n_clk).unwrap();
    nl.connect(c2, "CLK", PortDir::Input, n_clk).unwrap();

    let packed = PackedDesign::from_netlist(nl);
    let mut pr = PlacedRouted::default();
    pr.cell_to_bel.insert(c0, BelId(0));
    pr.cell_to_bel.insert(c1, BelId(1));
    pr.cell_to_bel.insert(c2, BelId(2));
    pr.cell_to_bel.insert(c3, BelId(3));
    // n_direct has zero PIPs (direct wire 0); n_fabric uses PIP 0; n_clk uses clock PIP 1.
    pr.net_pips.insert(n_fabric, vec![PipId(0)]);
    pr.net_pips.insert(n_clk, vec![PipId(1)]);

    let design = Design::new(
        Arc::new(db),
        Arc::new(MockArch),
        packed,
        pr,
        SdcConstraints::default(),
    )
    .unwrap();

    let cmap = congestion_map(&design, 10, true);
    // Occupied fabric wires: WireId(0) [direct], WireId(1) [pip src], WireId(2) [pip dst].
    // WireId(3) and WireId(4) are clock-PIP-only and must be excluded.
    assert_eq!(cmap.used_wires, 3);
    assert_eq!(cmap.overused_wires, 0);
    // Tile (0,0) has 2 used wires (0 and 1) out of 3 total wires; tile (1,0) has 1 used wire (2) out of 2.
    let t00 = cmap
        .top_tiles
        .iter()
        .find(|t| (t.x, t.y) == (0, 0))
        .unwrap();
    let t10 = cmap
        .top_tiles
        .iter()
        .find(|t| (t.x, t.y) == (1, 0))
        .unwrap();
    assert_eq!(t00.used_wires, 2);
    assert_eq!(t00.total_wires, 3);
    assert_eq!(t10.used_wires, 1);
    assert_eq!(t10.total_wires, 2);
}

#[test]
fn congestion_map_is_legal_and_deterministic() {
    let design = mock_design().expect("mock design");
    let c1 = congestion_map(&design, 5, false);
    let c2 = congestion_map(&design, 5, true);

    assert_eq!(c1.overused_wires, 0);
    assert!(c1.used_wires > 0);
    assert!(c1.grid.is_none());
    let grid = c2.grid.as_ref().expect("grid requested");
    assert_eq!(grid.len(), 8);
    assert!(grid.iter().all(|row| row.len() == 8));
    assert_eq!(c1.top_tiles, c2.top_tiles);
    assert_eq!(c1.top_nets, c2.top_nets);
}

#[test]
fn html_report_is_self_contained_xss_safe_and_uses_strict_csp_hashes() {
    // Verify SHA-256 + Base64 helper against standard FIPS 180-4 test vectors.
    assert_eq!(
        sha256_base64(b""),
        "47DEQpj8HBSa+/TImW+5JCeuQeRkm5NMpJWZG3hSuFU="
    );
    assert_eq!(
        sha256_base64(b"abc"),
        "ungWv48Bz+pBQUDeXa4iI7ADYaOWF3qctBD/YfIAFa0="
    );

    let db = Arc::new(ChipDb::mock_grid(6, 6));
    let arch: Arc<dyn siloom_physdb::Arch> = Arc::new(MockArch);

    let mut nl = Netlist::new("</script><script>alert(1)</script>");
    let clk_net = nl.add_net("clk");
    nl.nets[clk_net].is_clock = true;
    nl.top_ports.push(TopPort {
        name: "clk".to_owned(),
        dir: PortDir::Input,
        bits: vec![Signal::Net(clk_net)],
        range: Default::default(),
    });

    let clk_iob = nl.add_cell("u_clk", "IOB");
    nl.connect(clk_iob, "O", PortDir::Output, clk_net).unwrap();

    let src = nl.add_cell(r#"""><img src=x onerror=alert(1)>"#, "DFF");
    nl.connect(src, "CLK", PortDir::Input, clk_net).unwrap();
    let n0 = nl.add_net("n_hostile&<>\"'");
    nl.connect(src, "Q", PortDir::Output, n0).unwrap();

    let lut = nl.add_cell("u_lut_<script>", "LUT4");
    let n1 = nl.add_net("n_1");
    nl.connect(lut, "I0", PortDir::Input, n0).unwrap();
    nl.connect(lut, "F", PortDir::Output, n1).unwrap();
    for sp in nl
        .provenance
        .parse_yosys_src(r#"evil"><script>alert(2)</script>.sv:7.1-7.9"#)
    {
        nl.provenance.attach_cell_span(lut, sp);
    }

    let dst = nl.add_cell("u_dst", "DFF");
    nl.connect(dst, "CLK", PortDir::Input, clk_net).unwrap();
    nl.connect(dst, "D", PortDir::Input, n1).unwrap();

    let packed = MockPacker.pack(&nl, &*db).unwrap();
    let state = BaselinePlacer.place(&*db, &*arch, &packed, 7).unwrap();
    let mut pr = state.to_placed_routed();
    let mut router = RouterCtx::new(&*db, &*arch, 1);
    router
        .route(
            RouteTarget::new(&*db, &*arch, &packed),
            &mut pr,
            Criticality::NONE,
            RouteOptions::new(64),
        )
        .unwrap();
    let sdc = SdcConstraints::parse_subset("create_clock -period 10.0 clk").unwrap();
    let design = Design::new(db, arch, packed, pr, sdc).unwrap();

    let html = render_html_report(&design, 10);

    // Exactly two <script tags (application/json data + static vanilla JS).
    assert_eq!(html.matches("<script").count(), 2);
    // No unescaped hostile markup, no inline style attributes, no unsafe-inline, no external URLs.
    assert!(!html.contains("<img"));
    assert!(!html.contains("alert(1)</script>"));
    assert!(!html.contains("alert(2)</script>"));
    assert!(!html.contains("unsafe-inline"));
    assert!(!html.contains(" style=\""));
    assert!(!html.contains("http://"));
    assert!(!html.contains("https://"));

    // Verify CSP hashes match the exact <style> and executable <script> blocks.
    let style_start = html.find("<style>").unwrap() + "<style>".len();
    let style_end = html[style_start..].find("</style>").unwrap() + style_start;
    let expected_style_hash = sha256_base64(&html.as_bytes()[style_start..style_end]);
    assert!(html.contains(&format!("style-src 'sha256-{expected_style_hash}'")));

    let exec_script_start = html.rfind("<script>").unwrap() + "<script>".len();
    let exec_script_end = html[exec_script_start..].find("</script>").unwrap() + exec_script_start;
    let expected_script_hash = sha256_base64(&html.as_bytes()[exec_script_start..exec_script_end]);
    assert!(html.contains(&format!("script-src 'sha256-{expected_script_hash}'")));

    // Extract and parse the embedded JSON blob to verify round-trip integrity.
    let marker = r#"<script type="application/json" id="siloom-data">"#;
    let start = html.find(marker).expect("data script start") + marker.len();
    let end = html[start..].find("</script>").expect("data script end") + start;
    let parsed: Value = serde_json::from_str(&html[start..end]).expect("valid embedded JSON");
    assert_eq!(parsed["paths"].as_array().unwrap().len(), 1);
}

#[test]
fn timing_report_honors_sdc_exceptions_and_matches_sta_engine() {
    let db = Arc::new(ChipDb::mock_grid(6, 6));
    let arch: Arc<dyn siloom_physdb::Arch> = Arc::new(MockArch);

    let mut nl = Netlist::new("sdc_exc_report");
    let clk = nl.add_net("clk");
    nl.nets[clk].is_clock = true;
    nl.top_ports.push(TopPort {
        name: "clk".to_owned(),
        dir: PortDir::Input,
        bits: vec![Signal::Net(clk)],
        range: Default::default(),
    });
    let clk_iob = nl.add_cell("u_clk_iob", "IOB");
    nl.connect(clk_iob, "O", PortDir::Output, clk).unwrap();
    let q0 = nl.add_net("q0");
    let mid = nl.add_net("mid");
    let d_src = nl.add_cell("u_src", "DFF");
    let lut = nl.add_cell("u_lut", "LUT4");
    let d_fast = nl.add_cell("u_fast", "DFF");
    let d_false = nl.add_cell("u_false", "DFF");
    nl.connect(d_src, "CLK", PortDir::Input, clk).unwrap();
    nl.connect(d_src, "Q", PortDir::Output, q0).unwrap();
    nl.connect(lut, "I0", PortDir::Input, q0).unwrap();
    nl.connect(lut, "F", PortDir::Output, mid).unwrap();
    nl.connect(d_fast, "CLK", PortDir::Input, clk).unwrap();
    nl.connect(d_fast, "D", PortDir::Input, q0).unwrap();
    nl.connect(d_false, "CLK", PortDir::Input, clk).unwrap();
    nl.connect(d_false, "D", PortDir::Input, mid).unwrap();

    let packed = MockPacker.pack(&nl, &*db).unwrap();
    let state = BaselinePlacer.place(&*db, &*arch, &packed, 1).unwrap();
    let mut pr = state.to_placed_routed();
    let mut router = RouterCtx::new(&*db, &*arch, 1);
    router
        .route(
            RouteTarget::new(&*db, &*arch, &packed),
            &mut pr,
            Criticality::NONE,
            RouteOptions::new(64),
        )
        .unwrap();

    let sdc = SdcConstraints::parse_subset(
        "create_clock -period 0.5 clk\n\
         set_false_path -from [get_cells u_src] -to [get_cells u_false]\n",
    )
    .unwrap();
    let design = Design::new(db, arch, packed, pr, sdc).unwrap();
    let summary = design_summary(&design);
    let rep = timing_report(&design, 10);

    // `u_false` is excluded by `set_false_path`, so only `u_fast` remains.
    assert_eq!(rep.paths.len(), 1);
    assert_eq!(rep.paths[0].endpoint.cell, "u_fast");
    assert_eq!(rep.wns_ps, design.report.wns_ps);
    assert_eq!(rep.tns_ps, design.details.setup_tns_ps);
    assert_eq!(summary.timing.tns_ps, design.details.setup_tns_ps);
}
