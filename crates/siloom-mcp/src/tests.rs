//! Focused unit tests for `siloom-mcp` covering JSON-RPC framing, all 5 MCP
//! tools, TNS/path reconstruction, transactional what-if moves, and XSS-safe
//! offline HTML report generation.

use crate::analysis::{compute_hpwl, congestion_map, design_summary, timing_report};
use crate::design::{Design, mock_design, mock_design_with_period_ns};
use crate::html::{render_html_report, sha256_base64};
use crate::rpc::{MAX_LINE_BYTES, McpServer};
use crate::whatif::{MoveSpec, ToolError, WhatIfMoveArgs, what_if_move};
use serde_json::{Value, json};
use siloom_ir::{Netlist, PortDir, Signal, TopPort};
use siloom_pack::{MockPacker, Packer};
use siloom_physdb::{
    BelId, BelInfo, ChipDb, DelayPair, DeviceMeta, MockArch, PackedDesign, PipId, PipInfo,
    PlacedRouted, RelativeCluster, TileCoord, WireId, WireInfo,
};
use siloom_place::{BaselinePlacer, Placer};
use siloom_route::RouterCtx;
use siloom_sta::SdcConstraints;
use std::collections::BTreeMap;
use std::io::Cursor;
use std::sync::Arc;

fn run_rpc_session(server: &McpServer, lines: &[&str]) -> Vec<Value> {
    let mut input = String::new();
    for line in lines {
        input.push_str(line);
        input.push('\n');
    }
    let mut output = Vec::new();
    server
        .serve(Cursor::new(input.as_bytes()), &mut output)
        .expect("serve succeeds");
    let text = String::from_utf8(output).expect("valid UTF-8 output");
    text.lines()
        .map(|l| serde_json::from_str(l).expect("valid JSON response line"))
        .collect()
}

#[test]
fn rpc_lifecycle_tools_and_error_codes() {
    let server = McpServer::new(mock_design().expect("mock design"));
    let responses = run_rpc_session(
        &server,
        &[
            // Blank line ignored
            "   ",
            // initialize (exact supported version)
            r#"{"jsonrpc":"2.0","id":1,"method":"initialize","params":{"protocolVersion":"2025-06-18","clientInfo":{"name":"test","version":"1.0"},"capabilities":{}}}"#,
            // initialize with unsupported version -> negotiates 2025-06-18
            r#"{"jsonrpc":"2.0","id":11,"method":"initialize","params":{"protocolVersion":"2025-03-26","clientInfo":{"name":"old","version":"1.0"},"capabilities":{}}}"#,
            // notification: must produce NO response
            r#"{"jsonrpc":"2.0","method":"notifications/initialized"}"#,
            // ping
            r#"{"jsonrpc":"2.0","id":"p1","method":"ping"}"#,
            // tools/list
            r#"{"jsonrpc":"2.0","id":2,"method":"tools/list"}"#,
            // tools/call: design summary
            r#"{"jsonrpc":"2.0","id":3,"method":"tools/call","params":{"name":"siloom_design_summary","arguments":{}}}"#,
            // tools/call: timing report
            r#"{"jsonrpc":"2.0","id":4,"method":"tools/call","params":{"name":"siloom_timing_report","arguments":{"top_n":5}}}"#,
            // tools/call: congestion map
            r#"{"jsonrpc":"2.0","id":5,"method":"tools/call","params":{"name":"siloom_congestion_map","arguments":{"top_n":5,"include_grid":true}}}"#,
            // tools/call: render html report
            r#"{"jsonrpc":"2.0","id":6,"method":"tools/call","params":{"name":"siloom_render_html_report","arguments":{"top_n":5}}}"#,
            // parse error (-32700)
            r#"{not valid json"#,
            // batch array -> invalid request (-32600)
            r#"[{"jsonrpc":"2.0","id":7,"method":"ping"}]"#,
            // null id -> invalid request (-32600)
            r#"{"jsonrpc":"2.0","id":null,"method":"ping"}"#,
            // malformed initialize params -> invalid params (-32602)
            r#"{"jsonrpc":"2.0","id":12,"method":"initialize","params":false}"#,
            // missing clientInfo -> invalid params (-32602)
            r#"{"jsonrpc":"2.0","id":13,"method":"initialize","params":{"protocolVersion":"2025-06-18","capabilities":{}}}"#,
            // missing clientInfo.version -> invalid params (-32602)
            r#"{"jsonrpc":"2.0","id":15,"method":"initialize","params":{"protocolVersion":"2025-06-18","clientInfo":{"name":"test"},"capabilities":{}}}"#,
            // explicit arguments: null -> invalid params (-32602)
            r#"{"jsonrpc":"2.0","id":14,"method":"tools/call","params":{"name":"siloom_design_summary","arguments":null}}"#,
            // unknown method (-32601)
            r#"{"jsonrpc":"2.0","id":8,"method":"resources/list"}"#,
            // unknown tool (-32602)
            r#"{"jsonrpc":"2.0","id":9,"method":"tools/call","params":{"name":"siloom_nonexistent"}}"#,
            // invalid tool arguments -> isError: true, no structuredContent
            r#"{"jsonrpc":"2.0","id":10,"method":"tools/call","params":{"name":"siloom_timing_report","arguments":{"top_n":0}}}"#,
        ],
    );

    // 20 input lines minus 1 blank and 1 notification = 18 responses.
    assert_eq!(responses.len(), 18);

    // initialize (exact & negotiated)
    assert_eq!(responses[0]["id"], 1);
    assert_eq!(responses[0]["result"]["protocolVersion"], "2025-06-18");
    assert_eq!(responses[0]["result"]["serverInfo"]["name"], "siloom-mcp");
    assert_eq!(responses[1]["id"], 11);
    assert_eq!(responses[1]["result"]["protocolVersion"], "2025-06-18");

    // ping
    assert_eq!(responses[2]["id"], "p1");
    assert_eq!(responses[2]["result"], json!({}));

    // tools/list
    let tools = responses[3]["result"]["tools"]
        .as_array()
        .expect("tools array");
    assert_eq!(tools.len(), 5);
    for tool in tools {
        assert!(tool["name"].is_string());
        assert!(tool["description"].is_string());
        assert!(tool["inputSchema"].is_object());
        assert!(tool["outputSchema"].is_object());
    }

    // tools/call: summary, timing, congestion, html
    assert_eq!(responses[4]["result"]["isError"], false);
    assert_eq!(
        responses[4]["result"]["structuredContent"]["design"],
        "mock_pipeline"
    );
    assert_eq!(responses[5]["result"]["isError"], false);
    assert!(
        !responses[5]["result"]["structuredContent"]["paths"]
            .as_array()
            .unwrap()
            .is_empty()
    );
    assert_eq!(responses[6]["result"]["isError"], false);
    assert!(responses[6]["result"]["structuredContent"]["grid"].is_array());
    assert_eq!(responses[7]["result"]["isError"], false);
    assert_eq!(
        responses[7]["result"]["structuredContent"]["mime_type"],
        "text/html"
    );

    // negative protocol error codes
    assert_eq!(responses[8]["error"]["code"], -32700);
    assert_eq!(responses[9]["error"]["code"], -32600);
    assert_eq!(responses[10]["error"]["code"], -32600);
    assert_eq!(responses[11]["error"]["code"], -32602);
    assert_eq!(responses[12]["error"]["code"], -32602);
    assert_eq!(responses[13]["error"]["code"], -32602);
    assert_eq!(responses[14]["error"]["code"], -32602);
    assert_eq!(responses[15]["error"]["code"], -32601);
    assert_eq!(responses[16]["error"]["code"], -32602);

    // tool validation error: isError true, structuredContent omitted, machine-readable error in text
    assert_eq!(responses[17]["result"]["isError"], true);
    assert!(responses[17]["result"].get("structuredContent").is_none());
    let err_json: Value = serde_json::from_str(
        responses[17]["result"]["content"][0]["text"]
            .as_str()
            .unwrap(),
    )
    .expect("error text is JSON");
    assert_eq!(err_json["error"]["code"], "invalid_arguments");
}

#[test]
fn rpc_rejects_oversized_line_and_recovers() {
    let server = McpServer::new(mock_design().expect("mock design"));
    let mut big_line = "x".repeat(MAX_LINE_BYTES + 64);
    big_line.push('\n');
    big_line.push_str(r#"{"jsonrpc":"2.0","id":42,"method":"ping"}"#);
    big_line.push('\n');

    let mut out = Vec::new();
    server
        .serve(Cursor::new(big_line.as_bytes()), &mut out)
        .expect("serve succeeds");
    let lines: Vec<Value> = String::from_utf8(out)
        .unwrap()
        .lines()
        .map(|l| serde_json::from_str(l).unwrap())
        .collect();
    assert_eq!(lines.len(), 2);
    assert_eq!(lines[0]["error"]["code"], -32600);
    assert_eq!(lines[1]["id"], 42);
    assert_eq!(lines[1]["result"], json!({}));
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
        compute_hpwl(&*design.db, &design.packed.netlist, &design.pr),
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
    nl.nets[clk_net.0 as usize].is_clock = true;
    nl.top_ports.push(TopPort {
        name: "clk".to_owned(),
        dir: PortDir::Input,
        bits: vec![Signal::Net(clk_net)],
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
    let mut router = RouterCtx::new(&*db, 1);
    router
        .route_with_sink_criticality(
            &*db,
            &*arch,
            &packed,
            &mut pr,
            &BTreeMap::new(),
            &BTreeMap::new(),
            64,
            false,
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
    assert_eq!(5000 - (p.arrival_ps + p.setup_ps), p.slack_ps);
}

#[test]
fn timing_report_fallback_without_reg_to_reg_matches_wns() {
    let db = Arc::new(ChipDb::mock_grid(6, 6));
    let arch: Arc<dyn siloom_physdb::Arch> = Arc::new(MockArch);

    let mut nl = Netlist::new("io_only_launch");
    let clk_net = nl.add_net("clk");
    nl.nets[clk_net.0 as usize].is_clock = true;
    nl.top_ports.push(TopPort {
        name: "clk".to_owned(),
        dir: PortDir::Input,
        bits: vec![Signal::Net(clk_net)],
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
    let mut router = RouterCtx::new(&*db, 1);
    router
        .route_with_sink_criticality(
            &*db,
            &*arch,
            &packed,
            &mut pr,
            &BTreeMap::new(),
            &BTreeMap::new(),
            64,
            false,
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
    nl.nets[n_clk.0 as usize].is_clock = true;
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
fn what_if_move_is_transactional_and_never_mutates_base() {
    let design = mock_design().expect("mock design");
    let orig_cell_to_bel = design.pr.cell_to_bel.clone();
    let orig_net_pips = design.pr.net_pips.clone();

    // 1. No-op move to current BEL -> zero deltas.
    let lut0_id = design
        .packed
        .netlist
        .cells
        .iter()
        .find(|c| c.hier_name == "u_lut_0")
        .unwrap()
        .id;
    let lut0_bel = design.pr.cell_to_bel[&lut0_id];
    let noop = what_if_move(
        &design,
        &WhatIfMoveArgs {
            moves: vec![MoveSpec {
                cell: "u_lut_0".to_owned(),
                bel: Some(lut0_bel.0),
                x: None,
                y: None,
            }],
            max_route_iters: None,
        },
    )
    .expect("no-op move succeeds");
    assert!(!noop.committed);
    assert!(noop.rerouted_nets.is_empty());
    assert_eq!(noop.delta.hpwl, 0);
    assert_eq!(noop.delta.wns_ps, 0);
    assert_eq!(noop.delta.tns_ps, 0);
    assert_eq!(noop.delta.fmax_mhz, 0);
    assert_eq!(noop.delta.total_pips, 0);

    // 2. Relocate u_lut_0 to an empty tile (5, 5).
    let moved = what_if_move(
        &design,
        &WhatIfMoveArgs {
            moves: vec![MoveSpec {
                cell: "u_lut_0".to_owned(),
                bel: None,
                x: Some(5),
                y: Some(5),
            }],
            max_route_iters: Some(64),
        },
    )
    .expect("relocation to (5, 5) succeeds");
    assert!(!moved.committed);
    assert_eq!(moved.applied[0].to.x, 5);
    assert_eq!(moved.applied[0].to.y, 5);
    assert!(!moved.rerouted_nets.is_empty());
    assert_eq!(
        moved.delta.hpwl,
        moved.after.hpwl as i64 - moved.before.hpwl as i64
    );

    // 3. Swap u_lut_0 with u_lut_1's BEL.
    let lut1_id = design
        .packed
        .netlist
        .cells
        .iter()
        .find(|c| c.hier_name == "u_lut_1")
        .unwrap()
        .id;
    let lut1_bel = design.pr.cell_to_bel[&lut1_id];
    let swapped = what_if_move(
        &design,
        &WhatIfMoveArgs {
            moves: vec![MoveSpec {
                cell: "u_lut_0".to_owned(),
                bel: Some(lut1_bel.0),
                x: None,
                y: None,
            }],
            max_route_iters: Some(64),
        },
    )
    .expect("swap succeeds");
    assert_eq!(swapped.applied[0].displaced.as_deref(), Some("u_lut_1"));

    // 4. Incompatible BEL (moving LUT4 onto a DFF BEL).
    let dff_bel = design.pr.cell_to_bel[&design
        .packed
        .netlist
        .cells
        .iter()
        .find(|c| c.hier_name == "u_src_dff")
        .unwrap()
        .id];
    let incompat = what_if_move(
        &design,
        &WhatIfMoveArgs {
            moves: vec![MoveSpec {
                cell: "u_lut_0".to_owned(),
                bel: Some(dff_bel.0),
                x: None,
                y: None,
            }],
            max_route_iters: None,
        },
    );
    assert!(matches!(incompat, Err(ToolError::IncompatibleBel { .. })));

    // Base design must be completely untouched.
    assert_eq!(design.pr.cell_to_bel, orig_cell_to_bel);
    assert_eq!(design.pr.net_pips, orig_net_pips);
}

#[test]
fn what_if_move_excludes_sinkless_nets_from_rerouted_nets() {
    let db = Arc::new(ChipDb::mock_grid(6, 6));
    let arch: Arc<dyn siloom_physdb::Arch> = Arc::new(MockArch);

    let mut nl = Netlist::new("mixed_sinkless_test");
    let src = nl.add_cell("u_src", "LUT4");
    let dst = nl.add_cell("u_dst", "LUT4");
    // Routable net from u_src -> u_dst so reroute_nets actually runs when u_src moves.
    let n_routable = nl.add_net("n_routable");
    nl.connect(src, "F", PortDir::Output, n_routable).unwrap();
    nl.connect(dst, "I0", PortDir::Input, n_routable).unwrap();
    // Sinkless net driven by u_dst with an explicit empty net_pips entry.
    let n_sinkless = nl.add_net("n_sinkless");
    nl.connect(dst, "F", PortDir::Output, n_sinkless).unwrap();

    let packed = MockPacker.pack(&nl, &*db).unwrap();
    let state = BaselinePlacer.place(&*db, &*arch, &packed, 1).unwrap();
    let mut pr = state.to_placed_routed();
    let mut router = RouterCtx::new(&*db, 1);
    router
        .route_with_sink_criticality(
            &*db,
            &*arch,
            &packed,
            &mut pr,
            &BTreeMap::new(),
            &BTreeMap::new(),
            32,
            false,
        )
        .unwrap();
    // Explicit empty net_pips entry on a sinkless net must survive reroute_nets
    // and not be reported as rerouted.
    pr.net_pips.insert(n_sinkless, Vec::new());
    let design = Design::new(db, arch, packed, pr, SdcConstraints::default()).unwrap();

    let res = what_if_move(
        &design,
        &WhatIfMoveArgs {
            moves: vec![MoveSpec {
                cell: "u_dst".to_owned(),
                bel: None,
                x: Some(3),
                y: Some(3),
            }],
            max_route_iters: Some(32),
        },
    )
    .expect("move succeeds");
    assert_eq!(res.rerouted_nets, vec!["n_routable".to_owned()]);
}

#[test]
fn what_if_move_rejects_fixed_and_clustered_cells() {
    let mut design = mock_design().expect("mock design");
    let lut0_id = design
        .packed
        .netlist
        .cells
        .iter()
        .find(|c| c.hier_name == "u_lut_0")
        .unwrap()
        .id;
    let lut1_id = design
        .packed
        .netlist
        .cells
        .iter()
        .find(|c| c.hier_name == "u_lut_1")
        .unwrap()
        .id;
    let lut0_bel = design.pr.cell_to_bel[&lut0_id];

    design.packed.fixed_bels.insert(lut0_id, lut0_bel);
    design.packed.clusters.push(RelativeCluster {
        root: lut1_id,
        require_root_z: None,
        members: Vec::new(),
    });

    let err_fixed = what_if_move(
        &design,
        &WhatIfMoveArgs {
            moves: vec![MoveSpec {
                cell: "u_lut_0".to_owned(),
                bel: None,
                x: Some(4),
                y: Some(4),
            }],
            max_route_iters: None,
        },
    );
    assert!(matches!(err_fixed, Err(ToolError::CellFixed(_))));

    let err_cluster = what_if_move(
        &design,
        &WhatIfMoveArgs {
            moves: vec![MoveSpec {
                cell: "u_lut_1".to_owned(),
                bel: None,
                x: Some(4),
                y: Some(4),
            }],
            max_route_iters: None,
        },
    );
    assert!(matches!(err_cluster, Err(ToolError::CellInCluster(_))));

    let err_bel = what_if_move(
        &design,
        &WhatIfMoveArgs {
            moves: vec![MoveSpec {
                cell: "u_lut_2".to_owned(),
                bel: Some(BelId(999_999).0),
                x: None,
                y: None,
            }],
            max_route_iters: None,
        },
    );
    assert!(matches!(err_bel, Err(ToolError::UnknownBel(999_999))));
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
    nl.nets[clk_net.0 as usize].is_clock = true;
    nl.top_ports.push(TopPort {
        name: "clk".to_owned(),
        dir: PortDir::Input,
        bits: vec![Signal::Net(clk_net)],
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
    let mut router = RouterCtx::new(&*db, 1);
    router
        .route_with_sink_criticality(
            &*db,
            &*arch,
            &packed,
            &mut pr,
            &BTreeMap::new(),
            &BTreeMap::new(),
            64,
            false,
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
