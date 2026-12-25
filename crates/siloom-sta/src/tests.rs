use super::*;
use siloom_ir::{Netlist, PortDir, Signal};
use siloom_physdb::{Arc, ArcStart, CellRole, ChipDb, MockArch};
use std::collections::VecDeque;

#[test]
fn sdc_fails_loudly_on_unsupported_or_invalid_period() {
    assert!(matches!(
        SdcConstraints::parse_subset("set_max_delay 5.0 -datapath_only -from a -to b"),
        Err(SdcError::UnsupportedCommand(_))
    ));
    assert!(matches!(
        SdcConstraints::parse_subset("create_clock -period 0.0 clk"),
        Err(SdcError::InvalidPeriod(_))
    ));
    for invalid in ["1.00000000000000001", "1e-500", "NaN", "2147483.648"] {
        assert!(SdcConstraints::parse_subset(&format!("set_min_delay {invalid} -from a")).is_err());
    }
    // Unsupported flags on supported commands must fail closed.
    assert!(matches!(
        SdcConstraints::parse_subset("set_input_delay -clock clk -add_delay 1.0 din"),
        Err(SdcError::UnsupportedCommand(_))
    ));
    assert!(matches!(
        SdcConstraints::parse_subset(
            "create_generated_clock -source clk -divide_by 2 -invert clk_div"
        ),
        Err(SdcError::UnsupportedCommand(_))
    ));
    assert!(matches!(
        SdcConstraints::parse_subset("set_clock_groups -logically_exclusive -group clk"),
        Err(SdcError::UnsupportedCommand(_))
    ));
    assert!(matches!(
        SdcConstraints::parse_subset("set_false_path -through [get_nets n0]"),
        Err(SdcError::UnsupportedCommand(_))
    ));
    assert!(matches!(
        SdcConstraints::parse_subset("set_multicycle_path 2 -start -from a -to b"),
        Err(SdcError::UnsupportedCommand(_))
    ));
    // Wildcards and nested Tcl fail closed.
    assert!(matches!(
        SdcConstraints::parse_subset("set_false_path -from [get_cells u_*]"),
        Err(SdcError::UnsupportedWildcard(_))
    ));
    assert!(matches!(
        SdcConstraints::parse_subset("set_input_delay -clock clk 1.0 [get_ports [get_nets foo]]"),
        Err(SdcError::Malformed(_))
    ));
}

#[test]
fn combinational_loop_fails_closed() {
    let db = ChipDb::mock_grid(2, 2);
    let arch = MockArch;
    let mut nl = Netlist::new("loop");
    let n0 = nl.add_net("n0");
    let n1 = nl.add_net("n1");
    let l0 = nl.add_cell("l0", "LUT4");
    let l1 = nl.add_cell("l1", "LUT4");
    nl.connect(l0, "I0", PortDir::Input, n1).unwrap();
    nl.connect(l0, "F", PortDir::Output, n0).unwrap();
    nl.connect(l1, "I0", PortDir::Input, n0).unwrap();
    nl.connect(l1, "F", PortDir::Output, n1).unwrap();

    let packed = PackedDesign::from_netlist(nl);
    let pr = PlacedRouted::default();
    let sdc = SdcConstraints::parse_subset("create_clock -period 10.0 clk").unwrap();
    let mut sta = StaEngine::default();
    let err = sta
        .full_analyze(&db, &arch, &packed, &pr, &sdc)
        .unwrap_err();
    assert!(matches!(err, StaError::CombinationalLoop(_)));
}

#[test]
fn top_port_clock_resolves_even_when_net_has_internal_alias() {
    let db = ChipDb::mock_grid(2, 2);
    let arch = MockArch;
    let mut nl = Netlist::new("alias_clk");
    let clk_net = nl.add_net("$clock_alias");
    let d = nl.add_net("d");
    nl.top_ports.push(siloom_ir::TopPort {
        name: "clk".into(),
        dir: PortDir::Input,
        bits: vec![Signal::Net(clk_net)],
        range: Default::default(),
    });
    let f0 = nl.add_cell("f0", "DFF");
    let f1 = nl.add_cell("f1", "DFF");
    nl.connect(f0, "CLK", PortDir::Input, clk_net).unwrap();
    nl.connect(f0, "Q", PortDir::Output, d).unwrap();
    nl.connect(f1, "CLK", PortDir::Input, clk_net).unwrap();
    nl.connect(f1, "D", PortDir::Input, d).unwrap();

    let packed = PackedDesign::from_netlist(nl);
    let pr = PlacedRouted::default();
    let sdc = SdcConstraints::parse_subset("create_clock -period 10.0 clk").unwrap();
    let mut sta = StaEngine::default();
    let rep = sta.full_analyze(&db, &arch, &packed, &pr, &sdc).unwrap();
    assert!(rep.unmatched_clocks.is_empty());
    assert_eq!(rep.unconstrained_endpoints, 0);
    assert_eq!(rep.wns_ps, 9800);
    assert_eq!(rep.whs_ps, 160);
}

#[test]
fn wrong_clock_target_reports_unmatched_and_unconstrained() {
    let db = ChipDb::mock_grid(2, 2);
    let arch = MockArch;
    let mut nl = Netlist::new("clk_mismatch");
    let clk = nl.add_net("clk");
    let d = nl.add_net("d");
    let f0 = nl.add_cell("f0", "DFF");
    let f1 = nl.add_cell("f1", "DFF");
    nl.connect(f0, "CLK", PortDir::Input, clk).unwrap();
    nl.connect(f0, "Q", PortDir::Output, d).unwrap();
    nl.connect(f1, "CLK", PortDir::Input, clk).unwrap();
    nl.connect(f1, "D", PortDir::Input, d).unwrap();

    let packed = PackedDesign::from_netlist(nl);
    let pr = PlacedRouted::default();
    let sdc = SdcConstraints::parse_subset("create_clock -period 10.0 definitely_not_clk").unwrap();
    let mut sta = StaEngine::default();
    let rep = sta.full_analyze(&db, &arch, &packed, &pr, &sdc).unwrap();
    assert_eq!(rep.unmatched_clocks, vec!["definitely_not_clk"]);
    assert_eq!(rep.unconstrained_endpoints, 1);
}

#[test]
fn two_clocks_apply_independent_periods_per_endpoint() {
    let db = ChipDb::mock_grid(2, 2);
    let arch = MockArch;
    let mut nl = Netlist::new("two_clk");
    let clk_fast = nl.add_net("clk_fast");
    let clk_slow = nl.add_net("clk_slow");
    let d_fast = nl.add_net("d_fast");
    let d_slow = nl.add_net("d_slow");

    let f0 = nl.add_cell("f0", "DFF");
    let f1 = nl.add_cell("f1", "DFF");
    nl.connect(f0, "CLK", PortDir::Input, clk_fast).unwrap();
    nl.connect(f0, "Q", PortDir::Output, d_fast).unwrap();
    nl.connect(f1, "CLK", PortDir::Input, clk_fast).unwrap();
    nl.connect(f1, "D", PortDir::Input, d_fast).unwrap();

    let s0 = nl.add_cell("s0", "DFF");
    let s1 = nl.add_cell("s1", "DFF");
    nl.connect(s0, "CLK", PortDir::Input, clk_slow).unwrap();
    nl.connect(s0, "Q", PortDir::Output, d_slow).unwrap();
    nl.connect(s1, "CLK", PortDir::Input, clk_slow).unwrap();
    nl.connect(s1, "D", PortDir::Input, d_slow).unwrap();

    let packed = PackedDesign::from_netlist(nl);
    let pr = PlacedRouted::default();
    let sdc = SdcConstraints::parse_subset(
        "create_clock -period 1.0 -name fast clk_fast\ncreate_clock -period 20.0 -name slow clk_slow",
    )
    .unwrap();
    let mut sta = StaEngine::default();
    let rep = sta.full_analyze(&db, &arch, &packed, &pr, &sdc).unwrap();
    assert!(rep.unmatched_clocks.is_empty());
    assert_eq!(rep.unconstrained_endpoints, 0);
    assert_eq!(rep.wns_ps, 800);
}

#[test]
fn branched_route_gives_sink_specific_delays_and_inc_matches_full_on_inc_and_dec() {
    let db = ChipDb::mock_grid(4, 4);
    let arch = MockArch;
    let mut nl = Netlist::new("branch");
    let clk = nl.add_net("clk");
    let n0 = nl.add_net("n0");
    let dff_src = nl.add_cell("dff_src", "DFF");
    let dff_near = nl.add_cell("dff_near", "DFF");
    let dff_far = nl.add_cell("dff_far", "DFF");
    nl.connect(dff_src, "CLK", PortDir::Input, clk).unwrap();
    nl.connect(dff_src, "Q", PortDir::Output, n0).unwrap();
    nl.connect(dff_near, "CLK", PortDir::Input, clk).unwrap();
    nl.connect(dff_near, "D", PortDir::Input, n0).unwrap();
    nl.connect(dff_far, "CLK", PortDir::Input, clk).unwrap();
    nl.connect(dff_far, "D", PortDir::Input, n0).unwrap();

    let packed = PackedDesign::from_netlist(nl);
    let dffs: Vec<_> = db
        .bels
        .iter()
        .filter(|b| b.kind == "DFF")
        .map(|b| b.id)
        .collect();
    let mut pr = PlacedRouted::default();
    pr.cell_to_bel.insert(dff_src, dffs[0]);
    pr.cell_to_bel.insert(dff_near, dffs[1]);
    pr.cell_to_bel.insert(dff_far, dffs[2]);

    let src_w = db.bel_pin_wire(dffs[0], "Q").unwrap();
    let near_w = db.bel_pin_wire(dffs[1], "D").unwrap();
    let far_w = db.bel_pin_wire(dffs[2], "D").unwrap();

    let find_path = |from: WireId, to: WireId| -> Vec<siloom_physdb::PipId> {
        let mut prev: FxHashMap<WireId, (WireId, siloom_physdb::PipId)> = FxHashMap::default();
        let mut q = VecDeque::new();
        q.push_back(from);
        while let Some(u) = q.pop_front() {
            if u == to {
                break;
            }
            for &pid in db.wire_downhill_pips(u).unwrap() {
                let v = db.pip_dst(pid).unwrap();
                if v != from && !prev.contains_key(&v) {
                    prev.insert(v, (u, pid));
                    q.push_back(v);
                }
            }
        }
        let mut out = Vec::new();
        let mut cur = to;
        while cur != from {
            let (p, pid) = prev[&cur];
            out.push(pid);
            cur = p;
        }
        out.reverse();
        out
    };

    let p_near = find_path(src_w, near_w);
    let p_far = find_path(src_w, far_w);
    let mut all_pips = p_near.clone();
    for pid in &p_far {
        if !all_pips.contains(pid) {
            all_pips.push(*pid);
        }
    }
    pr.net_pips.insert(n0, all_pips);

    let sdc = SdcConstraints::parse_subset("create_clock -period 10.0 clk").unwrap();
    let mut sta = StaEngine::default();
    let rep = sta
        .full_analyze_detailed(&db, &arch, &packed, &pr, &sdc, 4)
        .unwrap();

    let arr_near = rep.report.sink_arrival_max[&packed.netlist.pin_key(dff_near, "D").unwrap()].0;
    let arr_far = rep.report.sink_arrival_max[&packed.netlist.pin_key(dff_far, "D").unwrap()].0;
    assert!(arr_far > arr_near);

    pr.net_pips.insert(n0, p_near);
    let inc_dec = sta
        .incremental_update_detailed(&db, &arch, &packed, &pr, &sdc, &[n0], 4)
        .unwrap();
    let mut fresh = StaEngine::default();
    let full_dec = fresh
        .full_analyze_detailed(&db, &arch, &packed, &pr, &sdc, 4)
        .unwrap();
    assert_eq!(inc_dec, full_dec);

    pr.net_pips.insert(n0, p_far);
    let inc_inc = sta
        .incremental_update_detailed(&db, &arch, &packed, &pr, &sdc, &[n0], 4)
        .unwrap();
    let mut fresh2 = StaEngine::default();
    let full_inc = fresh2
        .full_analyze_detailed(&db, &arch, &packed, &pr, &sdc, 4)
        .unwrap();
    assert_eq!(inc_inc, full_inc);

    // A speed-grade change need not change the architecture name or any PIPs.
    let slower =
        siloom_testkit::arch::TestArch::new(arch.name()).with_cell_delay(|kind, input, output| {
            let mut d = MockArch.arc(kind, ArcStart::Pin(input), output).delay();
            d.max.0 += 250;
            d
        });
    let inc = sta
        .incremental_update_detailed(&db, &slower, &packed, &pr, &sdc, &[], 4)
        .unwrap();
    let full = StaEngine::default()
        .full_analyze_detailed(&db, &slower, &packed, &pr, &sdc, 4)
        .unwrap();
    assert_ne!(inc.report.wns_ps, full_inc.report.wns_ps);
    assert_eq!(inc, full);
}

#[test]
fn clock_propagates_through_ibuf_to_dff_endpoints() {
    let db = ChipDb::mock_grid(2, 2);
    let arch = MockArch;
    let mut nl = Netlist::new("ibuf_clk");
    let n_pad = nl.add_net("clk");
    let n_clk = nl.add_net("clk_buf");
    let n_q = nl.add_net("q");
    nl.top_ports.push(siloom_ir::TopPort {
        name: "clk".into(),
        dir: PortDir::Input,
        bits: vec![Signal::Net(n_pad)],
        range: Default::default(),
    });
    let ibuf = nl.add_cell("u_ibuf", "IBUF");
    nl.connect(ibuf, "I", PortDir::Input, n_pad).unwrap();
    nl.connect(ibuf, "O", PortDir::Output, n_clk).unwrap();

    let d0 = nl.add_cell("u_d0", "DFF");
    nl.connect(d0, "CLK", PortDir::Input, n_clk).unwrap();
    nl.connect(d0, "Q", PortDir::Output, n_q).unwrap();

    let d1 = nl.add_cell("u_d1", "DFF");
    nl.connect(d1, "CLK", PortDir::Input, n_clk).unwrap();
    nl.connect(d1, "D", PortDir::Input, n_q).unwrap();

    let packed = PackedDesign::from_netlist(nl);
    let pr = PlacedRouted::default();
    let sdc = SdcConstraints::parse_subset("create_clock -period 10.0 clk").unwrap();
    let mut sta = StaEngine::default();
    let rep = sta.full_analyze(&db, &arch, &packed, &pr, &sdc).unwrap();
    assert!(rep.unmatched_clocks.is_empty());
    assert_eq!(rep.unconstrained_endpoints, 0);
    assert!(rep.wns_ps > 0 && rep.wns_ps < 10_000);
    assert!(rep.reg_to_reg_fmax_mhz > 0);
    assert!(
        rep.sink_slack_ps
            .contains_key(&packed.netlist.pin_key(d1, "D").unwrap())
    );
    assert!(rep.net_criticality.contains_key(&n_q));
}

#[test]
fn generated_clock_propagates_through_buffers_to_dff_endpoints() {
    let db = ChipDb::mock_grid(2, 2);
    let arch = siloom_testkit::arch::TestArch::new("mock-pll")
        .with_timing_endpoint(|netlist, cell| {
            MockArch.cell_role(netlist, cell).is_endpoint()
                || netlist.interner.resolve(cell.kind) == "CYCLE_PLL"
        })
        .with_generated_clocks(|cell_kind, params| {
            if cell_kind == "PLL" {
                let mul = params
                    .get("MUL")
                    .and_then(|s| s.parse::<u64>().ok())
                    .unwrap_or(1);
                let den = params
                    .get("DIV")
                    .and_then(|s| s.parse::<u64>().ok())
                    .unwrap_or(1);
                vec![("CLKIN", "CLKOUT", mul, den)]
            } else {
                Vec::new()
            }
        });
    let mut nl = Netlist::new("pll_clk");
    let n_pad = nl.add_net("clk_in");
    let n_ibuf = nl.add_net("clk_ibuf");
    let n_pll = nl.add_net("pll_out");
    let n_clk = nl.add_net("clk_fast");
    let n_q = nl.add_net("q");
    let n_lut = nl.add_net("lut_f");
    nl.top_ports.push(siloom_ir::TopPort {
        name: "clk_in".into(),
        dir: PortDir::Input,
        bits: vec![Signal::Net(n_pad)],
        range: Default::default(),
    });

    let ibuf = nl.add_cell("u_ibuf", "IBUF");
    nl.connect(ibuf, "I", PortDir::Input, n_pad).unwrap();
    nl.connect(ibuf, "O", PortDir::Output, n_ibuf).unwrap();

    let pll = nl.add_cell("u_pll", "PLL");
    nl.cells[pll].params.insert("MUL".into(), "2".into());
    nl.cells[pll].params.insert("DIV".into(), "1".into());
    nl.connect(pll, "CLKIN", PortDir::Input, n_ibuf).unwrap();
    nl.connect(pll, "CLKOUT", PortDir::Output, n_pll).unwrap();

    let bufg = nl.add_cell("u_bufg", "BUFG");
    nl.connect(bufg, "I", PortDir::Input, n_pll).unwrap();
    nl.connect(bufg, "O", PortDir::Output, n_clk).unwrap();

    let d0 = nl.add_cell("u_d0", "DFF");
    nl.connect(d0, "CLK", PortDir::Input, n_clk).unwrap();
    nl.connect(d0, "Q", PortDir::Output, n_q).unwrap();

    let lut = nl.add_cell("u_lut", "LUT4");
    nl.connect(lut, "I0", PortDir::Input, n_q).unwrap();
    nl.connect(lut, "F", PortDir::Output, n_lut).unwrap();

    let d1 = nl.add_cell("u_d1", "DFF");
    nl.connect(d1, "CLK", PortDir::Input, n_clk).unwrap();
    nl.connect(d1, "D", PortDir::Input, n_lut).unwrap();

    let packed = PackedDesign::from_netlist(nl);
    let pr = PlacedRouted::default();
    let sdc = SdcConstraints::parse_subset("create_clock -period 20.0 -name sys clk_in").unwrap();
    let mut sta = StaEngine::default();
    let rep = sta.full_analyze(&db, &arch, &packed, &pr, &sdc).unwrap();

    assert!(rep.unmatched_clocks.is_empty());
    assert_eq!(rep.unconstrained_endpoints, 0);
    assert_eq!(rep.derived_clocks.get("sys->pll_out"), Some(&10_000));
    assert_eq!(rep.worst_reg_period_ps, 550);
    assert_eq!(rep.wns_ps, 9_450);
    assert_eq!(rep.reg_to_reg_fmax_mhz, (1_000_000 / 550) as u32);
}

#[test]
fn generated_clock_guards_against_cycles_and_zero_ratios() {
    let db = ChipDb::mock_grid(2, 2);
    let arch = siloom_testkit::arch::TestArch::new("bad-pll")
        .with_timing_endpoint(|netlist, cell| {
            MockArch.cell_role(netlist, cell).is_endpoint()
                || netlist.interner.resolve(cell.kind) == "CYCLE_PLL"
        })
        .with_generated_clocks(|cell_kind, _| match cell_kind {
            "ZERO_PLL" => vec![("IN", "OUT0", 0, 1), ("IN", "OUT1", 1, 0)],
            "CYCLE_PLL" => vec![("IN", "OUT", 2, 1)],
            _ => Vec::new(),
        });
    let mut nl = Netlist::new("guard_clk");
    let clk = nl.add_net("clk");
    let z0 = nl.add_net("z0");
    let z1 = nl.add_net("z1");
    let c_a = nl.add_net("c_a");
    let c_b = nl.add_net("c_b");

    let zero_pll = nl.add_cell("u_zero", "ZERO_PLL");
    nl.connect(zero_pll, "IN", PortDir::Input, clk).unwrap();
    nl.connect(zero_pll, "OUT0", PortDir::Output, z0).unwrap();
    nl.connect(zero_pll, "OUT1", PortDir::Output, z1).unwrap();

    let d0 = nl.add_cell("u_d0", "DFF");
    let d1 = nl.add_cell("u_d1", "DFF");
    let q = nl.add_net("q");
    nl.connect(d0, "CLK", PortDir::Input, z0).unwrap();
    nl.connect(d0, "Q", PortDir::Output, q).unwrap();
    nl.connect(d1, "CLK", PortDir::Input, z1).unwrap();
    nl.connect(d1, "D", PortDir::Input, q).unwrap();

    let p0 = nl.add_cell("u_cyc0", "CYCLE_PLL");
    let p1 = nl.add_cell("u_cyc1", "CYCLE_PLL");
    nl.connect(p0, "IN", PortDir::Input, clk).unwrap();
    nl.connect(p0, "OUT", PortDir::Output, c_a).unwrap();
    nl.connect(p1, "IN", PortDir::Input, c_a).unwrap();
    nl.connect(p1, "OUT", PortDir::Output, c_b).unwrap();
    let p2 = nl.add_cell("u_cyc2", "CYCLE_PLL");
    nl.connect(p2, "IN", PortDir::Input, c_b).unwrap();
    nl.connect(p2, "OUT", PortDir::Output, clk).unwrap();

    let packed = PackedDesign::from_netlist(nl);
    let pr = PlacedRouted::default();
    let sdc = SdcConstraints::parse_subset("create_clock -period 10.0 clk").unwrap();
    let mut sta = StaEngine::default();
    let rep = sta.full_analyze(&db, &arch, &packed, &pr, &sdc).unwrap();
    assert!(
        !rep.derived_clocks
            .keys()
            .any(|k| k.ends_with("->z0") || k.ends_with("->z1"))
    );
    assert!(rep.unconstrained_endpoints >= 1);
}

#[test]
fn clock_selector_takes_its_fastest_input() {
    let db = ChipDb::mock_grid(2, 2);
    let arch = siloom_testkit::arch::TestArch::new("dcs")
        .with_timing_endpoint(|_, _| true)
        .with_generated_clocks(|kind, _| match kind {
            "PLL" => vec![("IN", "OUT", 2, 1)],
            "DCS" => vec![
                ("IN0", "OUT", 1, 1),
                ("IN1", "OUT", 1, 1),
                ("IN2", "OUT", 1, 1),
            ],
            _ => Vec::new(),
        });
    // The slow clock reaches the selector first. The second PLL closes a loop.
    let mut nl = Netlist::new("top");
    let [clk, fast, out, looped] = ["clk", "fast", "out", "looped"].map(|n| nl.add_net(n));
    for (name, kind, inputs, output) in [
        (
            "dcs",
            "DCS",
            vec![("IN0", clk), ("IN1", fast), ("IN2", looped)],
            out,
        ),
        ("pll", "PLL", vec![("IN", clk)], fast),
        ("back", "PLL", vec![("IN", out)], looped),
    ] {
        let cell = nl.add_cell(name, kind);
        for (port, net) in inputs {
            nl.connect(cell, port, PortDir::Input, net).unwrap();
        }
        nl.connect(cell, "OUT", PortDir::Output, output).unwrap();
    }
    let packed = PackedDesign::from_netlist(nl);
    let sdc = SdcConstraints::parse_subset("create_clock -period 10.0 clk").unwrap();
    let report = StaEngine::default()
        .full_analyze(&db, &arch, &packed, &PlacedRouted::default(), &sdc)
        .unwrap();
    // The replaced slow clock is not reported.
    let named = |net: &str| {
        report
            .derived_clocks
            .keys()
            .filter(|n| n.ends_with(net))
            .count()
    };
    assert_eq!(named("->out"), 1);
    let period = |net: &str| {
        let ends = |(name, _): &(&String, _)| name.ends_with(net);
        report
            .derived_clocks
            .iter()
            .filter(ends)
            .map(|(_, &p)| p)
            .min()
    };
    assert_eq!(period("->out"), Some(5_000));
    assert_eq!(period("->looped"), Some(2_500));
}

#[test]
fn loose_clock_criticality_not_masked_by_unconstrained_io() {
    let db = ChipDb::mock_grid(2, 2);
    let arch = MockArch;
    let mut nl = Netlist::new("loose_clk");
    let clk = nl.add_net("clk");
    let q = nl.add_net("q");
    let io_mid = nl.add_net("io_mid");
    let io_out = nl.add_net("io_out");

    let d0 = nl.add_cell("d0", "DFF");
    let d1 = nl.add_cell("d1", "DFF");
    let l0 = nl.add_cell("l0", "LUT4");
    let l1 = nl.add_cell("l1", "LUT4");
    let iob = nl.add_cell("obuf", "IOB");

    nl.connect(d0, "CLK", PortDir::Input, clk).unwrap();
    nl.connect(d0, "Q", PortDir::Output, q).unwrap();
    nl.connect(d1, "CLK", PortDir::Input, clk).unwrap();
    nl.connect(d1, "D", PortDir::Input, q).unwrap();

    nl.connect(l0, "I0", PortDir::Input, q).unwrap();
    nl.connect(l0, "F", PortDir::Output, io_mid).unwrap();
    nl.connect(l1, "I0", PortDir::Input, io_mid).unwrap();
    nl.connect(l1, "F", PortDir::Output, io_out).unwrap();
    nl.connect(iob, "I", PortDir::Input, io_out).unwrap();

    let packed = PackedDesign::from_netlist(nl);
    let pr = PlacedRouted::default();
    let sdc = SdcConstraints::parse_subset("create_clock -period 50.0 clk").unwrap();
    let mut sta = StaEngine::default();
    let rep = sta.full_analyze(&db, &arch, &packed, &pr, &sdc).unwrap();
    assert_eq!(
        rep.sink_criticality[&packed.netlist.pin_key(d1, "D").unwrap()],
        1000
    );
}

#[test]
fn sdc_parses_tcl_get_nets_and_get_ports_targets() {
    let sdc = SdcConstraints::parse_subset(
        "create_clock -name clk -period 8.333 [get_nets {clk}]\n\
         create_clock -name spi_clk -period 14.286 [get_ports {spi_clk_pin}]\n",
    )
    .unwrap();
    assert_eq!(sdc.clocks["clk"].target, "clk");
    assert_eq!(sdc.clocks["clk"].period_ps, 8333);
    assert_eq!(sdc.clocks["clk"].target_kind, TargetKind::Net);
    assert_eq!(sdc.clocks["spi_clk"].target, "spi_clk_pin");
    assert_eq!(sdc.clocks["spi_clk"].period_ps, 14286);
    assert_eq!(sdc.clocks["spi_clk"].target_kind, TargetKind::Port);

    // Gowin IDE SDCs use `//` comments and `report_timing` reporting directives.
    let gowin_sdc = SdcConstraints::parse_subset(
        "//Copyright (C)2014-2022 GOWIN Semiconductor Corporation.\n\
         create_clock -name clk -period 10 -waveform {0 5} [get_nets {clk}] // inline comment\n\
         create_clock -name child -period 20 a//child\n\
         report_timing -setup -from_clock [get_clocks {clk*}] -max_paths 25 -max_common_paths 1\n",
    )
    .unwrap();
    assert_eq!(gowin_sdc.clocks["clk"].period_ps, 10_000);
    // `//` without preceding whitespace must NOT be stripped from bare selectors.
    assert_eq!(gowin_sdc.clocks["child"].target, "a//child");
    // Chained commands or unsupported options on `report_timing` must fail closed.
    assert!(
        SdcConstraints::parse_subset("report_timing -setup; create_clock -period 10 a").is_err()
    );
    assert!(SdcConstraints::parse_subset("report_timing -bogus_flag").is_err());
    assert!(SdcConstraints::parse_subset("report_timing -from_clock [exec bad]").is_err());
}

#[test]
fn negative_slack_criticality_ranks_worst_path_above_less_negative_paths() {
    let db = ChipDb::mock_grid(2, 2);
    let arch = MockArch;
    let mut nl = Netlist::new("neg_slack_rank");
    let clk = nl.add_net("clk");
    let q0 = nl.add_net("q0");
    let l1_out = nl.add_net("l1_out");
    let l2_out = nl.add_net("l2_out");

    let d0 = nl.add_cell("d0", "DFF");
    let d_short = nl.add_cell("d_short", "DFF");
    let d_long = nl.add_cell("d_long", "DFF");
    let l1 = nl.add_cell("l1", "LUT4");
    let l2 = nl.add_cell("l2", "LUT4");

    nl.connect(d0, "CLK", PortDir::Input, clk).unwrap();
    nl.connect(d0, "Q", PortDir::Output, q0).unwrap();
    nl.connect(l1, "I0", PortDir::Input, q0).unwrap();
    nl.connect(l1, "F", PortDir::Output, l1_out).unwrap();
    nl.connect(d_short, "CLK", PortDir::Input, clk).unwrap();
    nl.connect(d_short, "D", PortDir::Input, l1_out).unwrap();
    nl.connect(l2, "I0", PortDir::Input, l1_out).unwrap();
    nl.connect(l2, "F", PortDir::Output, l2_out).unwrap();
    nl.connect(d_long, "CLK", PortDir::Input, clk).unwrap();
    nl.connect(d_long, "D", PortDir::Input, l2_out).unwrap();

    let packed = PackedDesign::from_netlist(nl);
    let pr = PlacedRouted::default();
    let sdc = SdcConstraints::parse_subset("create_clock -period 0.1 clk").unwrap();
    let mut sta = StaEngine::default();
    let rep = sta.full_analyze(&db, &arch, &packed, &pr, &sdc).unwrap();

    assert!(rep.wns_ps < 0);
    let c_long = rep.sink_criticality[&packed.netlist.pin_key(d_long, "D").unwrap()];
    let c_short = rep.sink_criticality[&packed.netlist.pin_key(d_short, "D").unwrap()];
    assert_eq!(c_long, 1000);
    assert!(
        c_short < c_long,
        "less-negative path ({c_short}) must rank strictly below worst path ({c_long})"
    );
}

#[test]
fn unconstrained_io_launch_does_not_pollute_reg_wns_or_criticality() {
    let db = ChipDb::mock_grid(2, 2);
    let arch = MockArch;
    let mut nl = Netlist::new("io_launch_excl");
    let clk = nl.add_net("clk");
    let io_q = nl.add_net("io_q");
    let l1_out = nl.add_net("l1_out");
    let l2_out = nl.add_net("l2_out");
    let l3_out = nl.add_net("l3_out");
    let reg_q = nl.add_net("reg_q");

    let ibuf = nl.add_cell("ibuf", "IBUF");
    let l1 = nl.add_cell("l1", "LUT4");
    let l2 = nl.add_cell("l2", "LUT4");
    let l3 = nl.add_cell("l3", "LUT4");
    let d_io = nl.add_cell("d_io", "DFF");
    nl.connect(ibuf, "O", PortDir::Output, io_q).unwrap();
    nl.connect(l1, "I0", PortDir::Input, io_q).unwrap();
    nl.connect(l1, "F", PortDir::Output, l1_out).unwrap();
    nl.connect(l2, "I0", PortDir::Input, l1_out).unwrap();
    nl.connect(l2, "F", PortDir::Output, l2_out).unwrap();
    nl.connect(l3, "I0", PortDir::Input, l2_out).unwrap();
    nl.connect(l3, "F", PortDir::Output, l3_out).unwrap();
    nl.connect(d_io, "CLK", PortDir::Input, clk).unwrap();
    nl.connect(d_io, "D", PortDir::Input, l3_out).unwrap();

    let d0 = nl.add_cell("d0", "DFF");
    let d1 = nl.add_cell("d1", "DFF");
    nl.connect(d0, "CLK", PortDir::Input, clk).unwrap();
    nl.connect(d0, "Q", PortDir::Output, reg_q).unwrap();
    nl.connect(d1, "CLK", PortDir::Input, clk).unwrap();
    nl.connect(d1, "D", PortDir::Input, reg_q).unwrap();

    let packed = PackedDesign::from_netlist(nl);
    let pr = PlacedRouted::default();
    let sdc = SdcConstraints::parse_subset("create_clock -period 1.0 clk").unwrap();
    let mut sta = StaEngine::default();
    let rep = sta.full_analyze(&db, &arch, &packed, &pr, &sdc).unwrap();

    assert!(
        rep.wns_ps >= 0,
        "unconstrained I/O-launched path must not make reg-to-reg wns_ps negative: {}",
        rep.wns_ps
    );
    assert_eq!(
        rep.sink_criticality[&packed.netlist.pin_key(d1, "D").unwrap()],
        1000
    );
    assert!(
        !rep.sink_criticality
            .contains_key(&packed.netlist.pin_key(d_io, "D").unwrap())
    );
}

#[test]
fn input_and_output_delays_include_iob_delay_for_setup_and_hold() {
    let db = ChipDb::mock_grid(2, 2);
    let arch = MockArch;
    let mut nl = Netlist::new("io_delays");
    let clk = nl.add_net("clk");
    let din = nl.add_net("din");
    let q = nl.add_net("q");
    let dout = nl.add_net("dout");
    nl.top_ports.push(siloom_ir::TopPort {
        name: "clk".into(),
        dir: PortDir::Input,
        bits: vec![Signal::Net(clk)],
        range: Default::default(),
    });
    nl.top_ports.push(siloom_ir::TopPort {
        name: "din".into(),
        dir: PortDir::Input,
        bits: vec![Signal::Net(din)],
        range: Default::default(),
    });
    nl.top_ports.push(siloom_ir::TopPort {
        name: "dout".into(),
        dir: PortDir::Output,
        bits: vec![Signal::Net(dout)],
        range: Default::default(),
    });

    let iob_in = nl.add_cell("u_in", "IOB");
    let din_core = nl.add_net("din_core");
    nl.connect(iob_in, "I", PortDir::Input, din).unwrap();
    nl.connect(iob_in, "O", PortDir::Output, din_core).unwrap();

    let d0 = nl.add_cell("u_d0", "DFF");
    nl.connect(d0, "CLK", PortDir::Input, clk).unwrap();
    nl.connect(d0, "D", PortDir::Input, din_core).unwrap();
    nl.connect(d0, "Q", PortDir::Output, q).unwrap();

    let iob_out = nl.add_cell("u_out", "IOB");
    nl.connect(iob_out, "I", PortDir::Input, q).unwrap();
    nl.connect(iob_out, "O", PortDir::Output, dout).unwrap();

    let packed = PackedDesign::from_netlist(nl);
    let pr = PlacedRouted::default();
    // Period = 2.0 ns (2000 ps).
    // Input:
    //   max = 1700 + IOB max (500) = 2200 -> setup slack = 2000 - 2200 = -200 ps.
    //   min = -600 + IOB min (400) = -200 -> hold slack = -200 - 0 = -200 ps.
    // Output (includes IOB cell delay: max=500, min=400):
    //   max arrival = DFF (200) + IOB (500) = 700, req = 2000 - 1500 = 500 -> setup slack = -200 ps.
    //   min arrival = DFF (160) + IOB (400) = 560, req_hold = 0 - (-900) = 900 -> hold slack = -340 ps.
    let sdc = SdcConstraints::parse_subset(
        "create_clock -period 2.0 clk\n\
         set_input_delay -clock clk -max 1.7 [get_ports din]\n\
         set_input_delay -clock clk -min -0.6 [get_ports din]\n\
         set_output_delay -clock clk -max 1.5 [get_ports dout]\n\
         set_output_delay -clock clk -min -0.9 [get_ports dout]\n",
    )
    .unwrap();
    let delay = |entries: &[IoDelayEntry], max: bool| {
        entries
            .iter()
            .find_map(|e| if max { e.max } else { e.min })
            .map(|d| d.0)
    };
    assert_eq!(delay(&sdc.input_delay_entries, true), Some(1700));
    assert_eq!(delay(&sdc.input_delay_entries, false), Some(-600));
    assert_eq!(delay(&sdc.output_delay_entries, true), Some(1500));
    assert_eq!(delay(&sdc.output_delay_entries, false), Some(-900));

    let mut sta = StaEngine::default();
    let det = sta
        .full_analyze_detailed(&db, &arch, &packed, &pr, &sdc, 4)
        .unwrap();
    assert_eq!(det.report.unconstrained_endpoints, 0);
    assert_eq!(det.report.wns_ps, -200);
    assert_eq!(det.report.whs_ps, -340);
    assert_eq!(det.details.hold_wns_ps, -340);
    assert_eq!(det.details.hold_tns_ps, -540);
    // Output IOB stage must include its 500 ps / 400 ps cell delay.
    assert_eq!(
        det.report.sink_slack_ps[&packed.netlist.pin_key(iob_out, "I").unwrap()],
        -200
    );
    assert_eq!(
        det.details.hold_paths[0]
            .stages
            .last()
            .unwrap()
            .cell_delay_ps,
        400
    );
    // Constrained I/O must not pollute reg-to-reg Fmax.
    assert_eq!(det.report.worst_reg_period_ps, 0);
    assert_eq!(det.report.reg_to_reg_fmax_mhz, 0);
}

#[test]
fn packed_sb_io_output_includes_output_buffer_delay() {
    let db = ChipDb::mock_grid(2, 2);
    let arch = siloom_testkit::arch::TestArch::new("sb-io-test")
        .with_timing_endpoint(|netlist, cell| {
            matches!(netlist.interner.resolve(cell.kind), "DFF" | "SB_IO")
        })
        .with_io_endpoint(|netlist, cell| netlist.interner.resolve(cell.kind) == "SB_IO")
        .with_io_pad_port(|cell_kind| (cell_kind == "SB_IO").then_some("PACKAGE_PIN"))
        .with_clock_port(|cell_kind, port| cell_kind == "DFF" && port == "CLK")
        .with_cell_delay(|cell_kind, in_port, out_port| match cell_kind {
            "SB_IO" => DelayPair {
                min: DelayPs(800),
                max: DelayPs(1100),
            },
            _ => MockArch
                .arc(cell_kind, ArcStart::Pin(in_port), out_port)
                .delay(),
        })
        .with_bel_accepts_cell(|bel_kind, cell_kind| bel_kind == cell_kind);
    let mut nl = Netlist::new("sb_io_out");
    let clk = nl.add_net("clk");
    let out_net = nl.add_net("led");
    nl.top_ports.push(siloom_ir::TopPort {
        name: "led".into(),
        dir: PortDir::Output,
        bits: vec![Signal::Net(out_net)],
        range: Default::default(),
    });
    let d0 = nl.add_cell("u_d0", "DFF");
    nl.connect(d0, "CLK", PortDir::Input, clk).unwrap();
    nl.connect(d0, "Q", PortDir::Output, out_net).unwrap();
    // Packed iCE40 shape: SB_IO has only D_OUT_0 input connected to `led`.
    let sb_io = nl.add_cell("$io_led", "SB_IO");
    nl.connect(sb_io, "D_OUT_0", PortDir::Input, out_net)
        .unwrap();

    let packed = PackedDesign::from_netlist(nl);
    let pr = PlacedRouted::default();
    let sdc = SdcConstraints::parse_subset(
        "create_clock -period 2.0 clk\n\
         set_output_delay -clock clk -max 1.0 [get_ports led]\n\
         set_output_delay -clock clk -min -0.5 [get_ports led]\n",
    )
    .unwrap();
    let mut sta = StaEngine::default();
    let det = sta
        .full_analyze_detailed(&db, &arch, &packed, &pr, &sdc, 2)
        .unwrap();
    // Setup: DFF (200) + SB_IO (1100) = 1300; req = 2000 - 1000 = 1000 -> slack = -300.
    assert_eq!(det.report.wns_ps, -300);
    // Hold: DFF (160) + SB_IO (800) = 960; req_hold = 500 -> hold slack = +460.
    assert_eq!(det.details.hold_wns_ps, 460);
    assert_eq!(
        det.details.setup_paths[0]
            .stages
            .last()
            .unwrap()
            .cell_delay_ps,
        1100
    );
}

#[test]
fn create_generated_clock_overrides_arch_pll_chains_and_preserves_exact_ratio() {
    let db = ChipDb::mock_grid(2, 2);
    let arch = siloom_testkit::arch::TestArch::new("override-pll").with_generated_clocks(
        |cell_kind, _| {
            if cell_kind == "PLL" {
                vec![("CLKIN", "CLKOUT", 4, 1)]
            } else {
                Vec::new()
            }
        },
    );
    let mut nl = Netlist::new("gen_clk");
    let clk_in = nl.add_net("clk_in");
    let clk_3x = nl.add_net("clk");
    nl.nets[clk_3x].aliases.push("clk_3x".into());
    let q = nl.add_net("q");

    let pll = nl.add_cell("u_pll", "PLL");
    nl.connect(pll, "CLKIN", PortDir::Input, clk_in).unwrap();
    nl.connect(pll, "CLKOUT", PortDir::Output, clk_3x).unwrap();

    // Cross-domain path from 10ns master to 3x generated clock (3333.33... ps).
    // Exact rational GCD must give 3333 ps setup window, NOT 1 ps!
    let d0 = nl.add_cell("d0", "DFF");
    let d1 = nl.add_cell("d1", "DFF");
    nl.connect(d0, "CLK", PortDir::Input, clk_in).unwrap();
    nl.connect(d0, "Q", PortDir::Output, q).unwrap();
    nl.connect(d1, "CLK", PortDir::Input, clk_3x).unwrap();
    nl.connect(d1, "D", PortDir::Input, q).unwrap();

    let packed = PackedDesign::from_netlist(nl);
    let pr = PlacedRouted::default();
    let sdc = SdcConstraints::parse_subset(
        "create_clock -period 10.0 -name sys clk_in\n\
         create_generated_clock -name clk_fast -source clk_in -multiply_by 3 clk_3x\n",
    )
    .unwrap();

    let mut sta = StaEngine::default();
    let rep = sta.full_analyze(&db, &arch, &packed, &pr, &sdc).unwrap();
    assert_eq!(rep.derived_clocks.get("clk_fast"), Some(&3333));
    // 3333 ps window - 200 ps DFF clk->q = 3133 ps (not 1 - 200 = -199!).
    assert_eq!(rep.wns_ps, 3133);

    // Generated clock cycle fails closed.
    let sdc_cyc = SdcConstraints::parse_subset(
        "create_clock -period 10.0 -name sys clk_in\n\
         create_generated_clock -name g1 -source clk_3x -divide_by 2 clk_3x\n",
    )
    .unwrap();
    assert!(matches!(
        sta.full_analyze(&db, &arch, &packed, &pr, &sdc_cyc),
        Err(StaError::InvalidClock(_))
    ));
}

#[test]
fn norbert_generated_phase_sets_both_edges_before_rounding() {
    let mut nl = Netlist::new("pll");
    nl.add_net("osc");
    let a = nl.add_net("a");
    let b = nl.add_net("b");
    let q = nl.add_net("q");
    let launch = nl.add_cell("launch", "DFF");
    let capture = nl.add_cell("capture", "DFF");
    nl.connect(launch, "CLK", PortDir::Input, a).unwrap();
    nl.connect(launch, "Q", PortDir::Output, q).unwrap();
    nl.connect(capture, "CLK", PortDir::Input, b).unwrap();
    nl.connect(capture, "D", PortDir::Input, q).unwrap();
    let packed = PackedDesign::from_netlist(nl);
    let db = ChipDb::mock_grid(2, 2);
    let mut sta = StaEngine::default();
    // NORbert: 50 MHz reference, 120 MHz outputs. Setup floors, hold ceils.
    for (from, to, setup, hold) in [
        ("0", "216", 5000, -3333),
        ("216", "0", 3333, -5000),
        ("0", "324", 7500, -833),
        ("324", "0", 833, -7500),
        ("-36.5", "-36", 11, -8321),
        ("0", "0.000001", 0, -8333),
    ] {
        let sdc = SdcConstraints::parse_subset(&format!(
            "create_clock -period 20 osc\n\
            create_generated_clock -source osc -multiply_by 12 -divide_by 5 -phase {from} a\n\
            create_generated_clock -source osc -multiply_by 12 -divide_by 5 -phase {to} b"
        ))
        .unwrap();
        let result = sta
            .full_analyze_detailed(&db, &MockArch, &packed, &PlacedRouted::default(), &sdc, 1)
            .unwrap();
        assert_eq!(result.details.setup_paths[0].required_ps, setup);
        assert_eq!(result.details.hold_paths[0].required_ps, hold);
        assert_eq!(
            (result.report.wns_ps, result.report.whs_ps),
            (setup - 200, 160 - hold)
        );
    }
    for bad in ["NaN", "0.0000001", "45 -phase 90", "-"] {
        assert!(
            SdcConstraints::parse_subset(&format!(
                "create_generated_clock -source osc -divide_by 1 -phase {bad} a"
            ))
            .is_err()
        );
    }
}

#[test]
fn unclocked_register_reconverging_with_clocked_register_does_not_pollute_wns() {
    let db = ChipDb::mock_grid(2, 2);
    let arch = MockArch;
    let mut nl = Netlist::new("unclocked_reconv");
    let clk = nl.add_net("clk");
    let unclk = nl.add_net("unclk");
    let q_bad = nl.add_net("q_bad");
    let q_good = nl.add_net("q_good");
    let l1_out = nl.add_net("l1_out");
    let l2_out = nl.add_net("l2_out");
    let merged = nl.add_net("merged");

    let d_unclk = nl.add_cell("d_unclk", "DFF");
    let l1 = nl.add_cell("l1", "LUT4");
    let l2 = nl.add_cell("l2", "LUT4");
    let d_good = nl.add_cell("d_good", "DFF");
    let l_m = nl.add_cell("l_m", "LUT4");
    let d_cap = nl.add_cell("d_cap", "DFF");

    // Long path from unclocked DFF (200 + 350 + 350 + 350 = 1250 ps > 1000 ps period).
    nl.connect(d_unclk, "CLK", PortDir::Input, unclk).unwrap();
    nl.connect(d_unclk, "Q", PortDir::Output, q_bad).unwrap();
    nl.connect(l1, "I0", PortDir::Input, q_bad).unwrap();
    nl.connect(l1, "F", PortDir::Output, l1_out).unwrap();
    nl.connect(l2, "I0", PortDir::Input, l1_out).unwrap();
    nl.connect(l2, "F", PortDir::Output, l2_out).unwrap();

    // Short valid clocked path (200 + 350 = 550 ps -> slack 450 ps).
    nl.connect(d_good, "CLK", PortDir::Input, clk).unwrap();
    nl.connect(d_good, "Q", PortDir::Output, q_good).unwrap();

    nl.connect(l_m, "I0", PortDir::Input, l2_out).unwrap();
    nl.connect(l_m, "I1", PortDir::Input, q_good).unwrap();
    nl.connect(l_m, "F", PortDir::Output, merged).unwrap();
    nl.connect(d_cap, "CLK", PortDir::Input, clk).unwrap();
    nl.connect(d_cap, "D", PortDir::Input, merged).unwrap();

    let packed = PackedDesign::from_netlist(nl);
    let pr = PlacedRouted::default();
    let sdc = SdcConstraints::parse_subset("create_clock -period 1.0 clk").unwrap();
    let mut sta = StaEngine::default();
    let det = sta
        .full_analyze_detailed(&db, &arch, &packed, &pr, &sdc, 2)
        .unwrap();
    assert_eq!(det.report.wns_ps, 450);
    assert_eq!(det.details.hold_wns_ps, 160 + 280);
}

#[test]
fn typed_selectors_and_io_directions_fail_closed() {
    let db = ChipDb::mock_grid(2, 2);
    let arch = MockArch;
    let mut nl = Netlist::new("typed_sel");
    let clk = nl.add_net("clk");
    let internal = nl.add_net("internal_net");
    let dout = nl.add_net("dout");
    nl.top_ports.push(siloom_ir::TopPort {
        name: "dout".into(),
        dir: PortDir::Output,
        bits: vec![Signal::Net(dout)],
        range: Default::default(),
    });
    let d0 = nl.add_cell("d0", "DFF");
    nl.connect(d0, "CLK", PortDir::Input, clk).unwrap();
    nl.connect(d0, "Q", PortDir::Output, internal).unwrap();

    let packed = PackedDesign::from_netlist(nl);
    let pr = PlacedRouted::default();
    let mut sta = StaEngine::default();

    // get_ports must NOT match an internal net.
    let sdc_bad_port = SdcConstraints::parse_subset(
        "create_clock -period 10.0 clk\n\
         set_input_delay -clock clk 1.0 [get_ports internal_net]\n",
    )
    .unwrap();
    assert!(matches!(
        sta.full_analyze(&db, &arch, &packed, &pr, &sdc_bad_port),
        Err(StaError::UnmatchedConstraint(_))
    ));

    // set_input_delay on an Output top port must fail closed.
    let sdc_bad_dir = SdcConstraints::parse_subset(
        "create_clock -period 10.0 clk\n\
         set_input_delay -clock clk 1.0 [get_ports dout]\n",
    )
    .unwrap();
    assert!(matches!(
        sta.full_analyze(&db, &arch, &packed, &pr, &sdc_bad_dir),
        Err(StaError::UnmatchedConstraint(_))
    ));

    // get_ports in set_false_path must NOT match an internal net.
    let sdc_fp_port = SdcConstraints::parse_subset(
        "create_clock -period 10.0 clk\n\
         set_false_path -from [get_ports internal_net]\n",
    )
    .unwrap();
    assert!(matches!(
        sta.full_analyze(&db, &arch, &packed, &pr, &sdc_fp_port),
        Err(StaError::UnmatchedConstraint(_))
    ));
}

#[test]
fn asynchronous_cut_keeps_bundle_skew_and_synchronizer_evidence() {
    let mut nl = Netlist::new("bundle");
    let mut dirty = Vec::new();
    let a = nl.add_net("a");
    let b = nl.add_net("b");
    for i in 0..2 {
        let src = nl.add_cell(format!("src{i}"), "DFF");
        let dst = nl.add_cell(format!("dst{i}"), "DFF");
        let data = nl.add_net(format!("data{i}"));
        dirty.push(data);
        nl.connect(src, "CLK", PortDir::Input, a).unwrap();
        nl.connect(src, "Q", PortDir::Output, data).unwrap();
        nl.connect(dst, "CLK", PortDir::Input, b).unwrap();
        if i == 0 {
            nl.connect(dst, "D", PortDir::Input, data).unwrap();
            let q = nl.add_net("sync");
            let sync = nl.add_cell("stage2", "DFF");
            nl.connect(dst, "Q", PortDir::Output, q).unwrap();
            nl.connect(sync, "CLK", PortDir::Input, b).unwrap();
            nl.connect(sync, "D", PortDir::Input, q).unwrap();
        } else {
            let lut = nl.add_cell("logic", "LUT4");
            let delayed = nl.add_net("delayed");
            nl.connect(lut, "I0", PortDir::Input, data).unwrap();
            nl.connect(lut, "F", PortDir::Output, delayed).unwrap();
            nl.connect(dst, "D", PortDir::Input, delayed).unwrap();
        }
    }
    let db = ChipDb::mock_grid(2, 2);
    let packed = PackedDesign::from_netlist(nl);
    let pr = PlacedRouted::default();
    let text = "create_clock -period 10 a\ncreate_clock -period 5 b\n\
        set_clock_groups -asynchronous -group a -group b\n\
        set_bus_skew -from [get_regs src*] -to [get_regs dst*] 0.3";
    let sdc = SdcConstraints::parse_subset(text).unwrap();
    let mut sta = StaEngine::default();
    let det = sta
        .full_analyze_detailed(&db, &MockArch, &packed, &pr, &sdc, 0)
        .unwrap();
    let crossings = &det.details.coverage.crossings;
    assert_eq!(crossings.len(), 2);
    assert!(
        crossings
            .iter()
            .all(|c| c.setup == CrossingCheck::AsynchronousGroup
                && c.hold == CrossingCheck::AsynchronousGroup)
    );
    assert_eq!(
        crossings[0].possible_second_stage.as_deref(),
        Some("stage2")
    );
    assert_eq!(crossings[1].possible_second_stage, None);
    assert!(det.details.coverage.unused_exceptions.is_empty());
    let skew = &det.report.bus_skew[&1];
    assert_eq!(
        (skew.earliest_ps, skew.latest_ps, skew.slack_ps),
        (160, 550, -90)
    );
    assert_eq!(
        sta.incremental_update(&db, &MockArch, &packed, &pr, &sdc, &dirty)
            .unwrap(),
        det.report
    );
    let one = SdcConstraints::parse_subset(&text.replace("dst*", "dst0")).unwrap();
    assert!(matches!(
        sta.full_analyze(&db, &MockArch, &packed, &pr, &one),
        Err(StaError::UnmatchedConstraint(_))
    ));
}

#[test]
fn async_clock_groups_and_false_path_cut_cdc_and_preserve_setup_and_hold_runner_up() {
    let db = ChipDb::mock_grid(2, 2);
    let arch = MockArch;
    let mut nl = Netlist::new("cdc_reconv");
    let clk_a = nl.add_net("clk_a");
    let clk_b = nl.add_net("clk_b");
    let qa = nl.add_net("qa");
    let qb = nl.add_net("qb");
    let l_slow = nl.add_net("l_slow");
    let l_merge = nl.add_net("l_merge");

    let d_a = nl.add_cell("d_a", "DFF");
    let l0 = nl.add_cell("l0", "LUT4");
    let l_m = nl.add_cell("l_m", "LUT4");
    let d_b = nl.add_cell("d_b", "DFF");
    let d_cap = nl.add_cell("d_cap", "DFF");

    nl.connect(d_a, "CLK", PortDir::Input, clk_a).unwrap();
    nl.connect(d_a, "Q", PortDir::Output, qa).unwrap();
    nl.connect(l0, "I0", PortDir::Input, qa).unwrap();
    nl.connect(l0, "F", PortDir::Output, l_slow).unwrap();

    nl.connect(d_b, "CLK", PortDir::Input, clk_b).unwrap();
    nl.connect(d_b, "Q", PortDir::Output, qb).unwrap();

    nl.connect(l_m, "I0", PortDir::Input, l_slow).unwrap();
    nl.connect(l_m, "I1", PortDir::Input, qb).unwrap();
    nl.connect(l_m, "F", PortDir::Output, l_merge).unwrap();

    nl.connect(d_cap, "CLK", PortDir::Input, clk_b).unwrap();
    nl.connect(d_cap, "D", PortDir::Input, l_merge).unwrap();

    let packed = PackedDesign::from_netlist(nl);
    let pr = PlacedRouted::default();
    let mut sta = StaEngine::default();

    // The absolute CDC budget replaces edge alignment. A register filter
    // overrides the clock-pair budget, without cutting the other launch.
    let bounded = "create_clock -period 0.7 clk_a\n\
        create_clock -period 1.0 clk_b\n\
        set_max_delay -from [get_clocks clk_a] -to [get_clocks clk_b] 8.333\n\
        set_min_delay -from [get_clocks clk_a] -to [get_clocks clk_b] 1.0\n\
        set_max_delay -from [get_regs {d_a*}] -to [get_regs d_cap] 0.800\n";
    let sdc = SdcConstraints::parse_subset(bounded).unwrap();
    let det = sta
        .full_analyze_detailed(&db, &arch, &packed, &pr, &sdc, 2)
        .unwrap();
    assert_eq!(det.report.wns_ps, -100);
    assert_eq!(det.details.hold_paths[0].required_ps, 1000);
    assert_eq!(det.details.coverage.unused_exceptions, [1]);
    assert!(det.report.whs_ps < 0);
    let cut = SdcConstraints::parse_subset(&format!(
        "{bounded}set_false_path -hold -from [get_regs d_a*]"
    ))
    .unwrap();
    sta.full_analyze_detailed(&db, &arch, &packed, &pr, &cut, 2)
        .unwrap();
    let det = sta
        .incremental_update_detailed(&db, &arch, &packed, &pr, &cut, &[qa, l_slow], 2)
        .unwrap();
    assert_eq!(det.report.wns_ps, -100);
    assert_eq!(det.details.hold_paths.len(), 1);
    assert_eq!(det.details.coverage.unused_exceptions, [1, 2]);
    let crossing = &det.details.coverage.crossings[0];
    assert_eq!(
        (crossing.setup, crossing.hold),
        (CrossingCheck::AbsoluteDelay, CrossingCheck::FalsePath)
    );
    assert_eq!(
        det.details.hold_paths[0].launch_clock.as_deref(),
        Some("clk_b")
    );
    assert_eq!(
        det,
        sta.full_analyze_detailed(&db, &arch, &packed, &pr, &cut, 2)
            .unwrap()
    );
    let bad = SdcConstraints::parse_subset(&format!("{bounded}set_false_path -to [get_regs l_*]"))
        .unwrap();
    assert!(matches!(
        sta.full_analyze(&db, &arch, &packed, &pr, &bad),
        Err(StaError::UnmatchedConstraint(_))
    ));

    // Setup reconvergence: cut slow d_a path -> valid d_b path (550 ps) survives.
    let sdc_async = SdcConstraints::parse_subset(
        "create_clock -period 0.7 clk_a\n\
         create_clock -period 1.0 clk_b\n\
         set_clock_groups -asynchronous -group [get_clocks clk_a] -group [get_clocks clk_b]\n",
    )
    .unwrap();
    let rep_async = sta
        .full_analyze(&db, &arch, &packed, &pr, &sdc_async)
        .unwrap();
    assert_eq!(rep_async.wns_ps, 450);

    // Hold reconvergence: cut SHORT d_b path -> longer d_a -> l0 -> l_m -> d_cap
    // (min: 160 + 280 + 280 = 720 ps) becomes the surviving hold path!
    let sdc_cut_short = SdcConstraints::parse_subset(
        "create_clock -period 1.0 clk_a\n\
         create_clock -period 1.0 clk_b\n\
         set_false_path -from [get_cells d_b] -to [get_cells d_cap]\n",
    )
    .unwrap();
    let det_hold = sta
        .full_analyze_detailed(&db, &arch, &packed, &pr, &sdc_cut_short, 2)
        .unwrap();
    assert_eq!(det_hold.details.hold_wns_ps, 160 + 280 + 280);
    assert_eq!(det_hold.details.hold_paths[0].stages[0].cell_name, "d_a");
}

#[test]
fn multicycle_path_setup_and_hold_edges_and_mixed_selector_specificity() {
    let db = ChipDb::mock_grid(2, 2);
    let arch = MockArch;
    let mut nl = Netlist::new("multicycle");
    let clk = nl.add_net("clk");
    let q0 = nl.add_net("q0");
    let q_other = nl.add_net("q_other");
    let d0 = nl.add_cell("d0", "DFF");
    let d1 = nl.add_cell("d1", "DFF");
    let d_other = nl.add_cell("d_other", "DFF");
    nl.connect(d0, "CLK", PortDir::Input, clk).unwrap();
    nl.connect(d0, "Q", PortDir::Output, q0).unwrap();
    nl.connect(d1, "CLK", PortDir::Input, clk).unwrap();
    nl.connect(d1, "D", PortDir::Input, q0).unwrap();
    nl.connect(d_other, "CLK", PortDir::Input, clk).unwrap();
    nl.connect(d_other, "Q", PortDir::Output, q_other).unwrap();

    let packed = PackedDesign::from_netlist(nl);
    let pr = PlacedRouted::default();
    let mut sta = StaEngine::default();

    // Setup 3 without -hold: setup edge = 30ns, hold edge = 20ns -> hold violation.
    let sdc_no_hold = SdcConstraints::parse_subset(
        "create_clock -period 10.0 clk\n\
         set_multicycle_path -setup 3 -from [get_cells d0] -to [get_cells d1]\n",
    )
    .unwrap();
    let det1 = sta
        .full_analyze_detailed(&db, &arch, &packed, &pr, &sdc_no_hold, 2)
        .unwrap();
    assert_eq!(det1.report.wns_ps, 30_000 - 200);
    assert_eq!(det1.details.hold_wns_ps, 160 - 20_000);
    assert_eq!(det1.details.hold_tns_ps, i64::from(160 - 20_000));

    // Adding -hold 2 pulls hold edge back to 0ns.
    let sdc_with_hold = SdcConstraints::parse_subset(
        "create_clock -period 10.0 clk\n\
         set_multicycle_path -setup 3 -from [get_cells d0] -to [get_cells d1]\n\
         set_multicycle_path -hold 2 -from [get_cells d0] -to [get_cells d1]\n",
    )
    .unwrap();
    let det2 = sta
        .full_analyze_detailed(&db, &arch, &packed, &pr, &sdc_with_hold, 2)
        .unwrap();
    assert_eq!(det2.report.wns_ps, 30_000 - 200);
    assert_eq!(det2.details.hold_wns_ps, 160);
    assert_eq!(det2.details.hold_tns_ps, 0);

    // Mixed-selector specificity: rule 1 has a high-specificity pin `d_other/Q`
    // that does NOT match `d0`, plus clock `clk` that DOES match `d0`.
    // Rule 2 (later clock rule) has equal matched specificity (Clock == Clock),
    // so Rule 2 MUST win over Rule 1 for `d0 -> d1`!
    let mut sdc_mixed = SdcConstraints::parse_subset("create_clock -period 10.0 clk").unwrap();
    sdc_mixed.exceptions.push(PathException {
        from: vec![
            PathFilter::Pin {
                cell: "d_other".into(),
                pin: "Q".into(),
            },
            PathFilter::Clock("clk".into()),
        ],
        to: vec![PathFilter::Clock("clk".into())],
        kind: ExceptionKind::MulticycleSetup(4),
    });
    sdc_mixed.exceptions.push(PathException {
        from: vec![PathFilter::Clock("clk".into())],
        to: vec![PathFilter::Clock("clk".into())],
        kind: ExceptionKind::MulticycleSetup(2),
    });
    let det_mixed = sta
        .full_analyze_detailed(&db, &arch, &packed, &pr, &sdc_mixed, 2)
        .unwrap();
    assert_eq!(det_mixed.report.wns_ps, 20_000 - 200);
}

#[test]
fn extreme_io_delay_and_zero_deserialized_ratios_do_not_panic() {
    let db = ChipDb::mock_grid(2, 2);
    let arch = MockArch;
    let mut nl = Netlist::new("overflow_guard");
    let clk = nl.add_net("clk");
    let din = nl.add_net("din");
    let din_core = nl.add_net("din_core");
    nl.top_ports.push(siloom_ir::TopPort {
        name: "din".into(),
        dir: PortDir::Input,
        bits: vec![Signal::Net(din)],
        range: Default::default(),
    });
    let iob = nl.add_cell("u_in", "IOB");
    nl.connect(iob, "I", PortDir::Input, din).unwrap();
    nl.connect(iob, "O", PortDir::Output, din_core).unwrap();
    let d0 = nl.add_cell("u_d0", "DFF");
    nl.connect(d0, "CLK", PortDir::Input, clk).unwrap();
    nl.connect(d0, "D", PortDir::Input, din_core).unwrap();

    let packed = PackedDesign::from_netlist(nl);
    let pr = PlacedRouted::default();
    let mut sta = StaEngine::default();

    // Near i32::MAX input delay + IOB delay must not panic on addition/subtraction.
    let sdc_big = SdcConstraints::parse_subset(
        "create_clock -period 10.0 clk\n\
         set_input_delay -clock clk -max 2147483.647 [get_ports din]\n",
    )
    .unwrap();
    let rep = sta
        .full_analyze(&db, &arch, &packed, &pr, &sdc_big)
        .unwrap();
    assert!(rep.wns_ps < 0);

    // Manually constructed / deserialized zero ratio must return InvalidClock, not panic.
    let mut sdc_zero = SdcConstraints::parse_subset("create_clock -period 10.0 clk").unwrap();
    sdc_zero.generated_clocks.insert(
        "bad".into(),
        GeneratedClockConstraint {
            name: "bad".into(),
            source: "clk".into(),
            source_kind: TargetKind::Any,
            target: "din_core".into(),
            target_kind: TargetKind::Any,
            divide_by: 0,
            multiply_by: 1,
            phase_udeg: 0,
        },
    );
    assert!(matches!(
        sta.full_analyze(&db, &arch, &packed, &pr, &sdc_zero),
        Err(StaError::InvalidClock(_))
    ));
}

#[test]
fn bare_output_endpoint_receives_net_criticality() {
    let db = ChipDb::mock_grid(2, 2);
    let arch = MockArch;
    let mut nl = Netlist::new("bare_out_crit");
    let clk = nl.add_net("clk");
    let out_net = nl.add_net("dout");
    nl.top_ports.push(siloom_ir::TopPort {
        name: "dout".into(),
        dir: PortDir::Output,
        bits: vec![Signal::Net(out_net)],
        range: Default::default(),
    });
    let d0 = nl.add_cell("d0", "DFF");
    nl.connect(d0, "CLK", PortDir::Input, clk).unwrap();
    nl.connect(d0, "Q", PortDir::Output, out_net).unwrap();

    let packed = PackedDesign::from_netlist(nl);
    let pr = PlacedRouted::default();
    // Period = 1.0ns (1000ps), output_delay = 0.9ns (900ps), DFF clk->q = 200ps -> slack = -100ps.
    let sdc = SdcConstraints::parse_subset(
        "create_clock -period 1.0 clk\n\
         set_output_delay -clock clk -max 0.9 [get_ports dout]\n",
    )
    .unwrap();
    let mut sta = StaEngine::default();
    let rep = sta.full_analyze(&db, &arch, &packed, &pr, &sdc).unwrap();
    assert_eq!(rep.wns_ps, -100);
    assert_eq!(rep.net_criticality.get(&out_net), Some(&1000));
}

#[test]
fn critical_and_hold_paths_attach_hdl_provenance_including_pad_fallback() {
    let db = ChipDb::mock_grid(2, 2);
    let arch = MockArch;
    let mut nl = Netlist::new("prov");
    let clk = nl.add_net("clk");
    let din = nl.add_net("din");
    let din_core = nl.add_net("din_core");
    let lut_f = nl.add_net("lut_f");
    nl.top_ports.push(siloom_ir::TopPort {
        name: "din".into(),
        dir: PortDir::Input,
        bits: vec![Signal::Net(din)],
        range: Default::default(),
    });

    let iob = nl.add_cell("u_in", "IOB");
    let lut = nl.add_cell("u_alu", "LUT4");
    let d1 = nl.add_cell("u_dst", "DFF");
    nl.connect(iob, "I", PortDir::Input, din).unwrap();
    nl.connect(iob, "O", PortDir::Output, din_core).unwrap();
    nl.connect(lut, "I0", PortDir::Input, din_core).unwrap();
    nl.connect(lut, "F", PortDir::Output, lut_f).unwrap();
    nl.connect(d1, "CLK", PortDir::Input, clk).unwrap();
    nl.connect(d1, "D", PortDir::Input, lut_f).unwrap();

    // Pad-only span on `din` (neither `u_in` nor `din_core` has spans),
    // net span fallback on `lut_f`, and cell span on `u_dst`.
    let s_pad = nl.provenance.parse_yosys_src("src/top.v:5.1-5.12")[0];
    let s_net = nl.provenance.parse_yosys_src("src/alu.v:42.5-42.30")[0];
    let s_dst = nl.provenance.parse_yosys_src("src/reg.v:25.1-25.20")[0];
    nl.provenance.attach_net_span(din, s_pad);
    nl.provenance.attach_net_span(lut_f, s_net);
    nl.provenance.attach_cell_span(d1, s_dst);

    let packed = PackedDesign::from_netlist(nl);
    let pr = PlacedRouted::default();
    let sdc = SdcConstraints::parse_subset(
        "create_clock -period 10.0 clk\n\
         set_input_delay -clock clk -max 1.0 [get_ports din]\n\
         set_input_delay -clock clk -min -1.0 [get_ports din]\n",
    )
    .unwrap();
    let mut sta = StaEngine::default();
    let det = sta
        .full_analyze_detailed(&db, &arch, &packed, &pr, &sdc, 4)
        .unwrap();

    for path in [&det.details.setup_paths[0], &det.details.hold_paths[0]] {
        assert_eq!(path.stages.len(), 3);
        assert_eq!(path.stages[0].cell_name, "u_in");
        assert_eq!(path.stages[0].sources[0].to_string(), "src/top.v:5:1");
        assert_eq!(path.stages[1].cell_name, "u_alu");
        assert_eq!(path.stages[1].sources[0].to_string(), "src/alu.v:42:5");
        assert_eq!(path.stages[2].cell_name, "u_dst");
        assert_eq!(path.stages[2].sources[0].to_string(), "src/reg.v:25:1");
        assert_eq!(path.endpoint_sources[0].span_id, s_dst);
    }
}

#[test]
fn single_corner_io_delay_does_not_fabricate_missing_corner() {
    let db = ChipDb::mock_grid(2, 2);
    let arch = MockArch;
    let mut nl = Netlist::new("single_corner");
    let clk = nl.add_net("clk");
    let din = nl.add_net("din");
    nl.top_ports.push(siloom_ir::TopPort {
        name: "din".into(),
        dir: PortDir::Input,
        bits: vec![Signal::Net(din)],
        range: Default::default(),
    });
    let d0 = nl.add_cell("u_d0", "DFF");
    nl.connect(d0, "CLK", PortDir::Input, clk).unwrap();
    nl.connect(d0, "D", PortDir::Input, din).unwrap();

    let packed = PackedDesign::from_netlist(nl);
    let pr = PlacedRouted::default();
    let sdc = SdcConstraints::parse_subset(
        "create_clock -period 10.0 clk\n\
         set_input_delay -clock clk -max 2.0 [get_ports din]\n",
    )
    .unwrap();
    let mut sta = StaEngine::default();
    let det = sta
        .full_analyze_detailed(&db, &arch, &packed, &pr, &sdc, 4)
        .unwrap();
    assert_eq!(det.report.wns_ps, 8_000);
    assert!(det.details.sink_hold_slack_ps.is_empty());
    assert!(det.details.hold_paths.is_empty());
    assert_eq!(det.details.hold_wns_ps, 0);
}

#[test]
fn incremental_constraint_only_edit_matches_full_detailed() {
    let db = ChipDb::mock_grid(2, 2);
    let arch = MockArch;
    let mut nl = Netlist::new("inc_sdc");
    let clk = nl.add_net("clk");
    let q = nl.add_net("q");
    let d0 = nl.add_cell("d0", "DFF");
    let d1 = nl.add_cell("d1", "DFF");
    nl.connect(d0, "CLK", PortDir::Input, clk).unwrap();
    nl.connect(d0, "Q", PortDir::Output, q).unwrap();
    nl.connect(d1, "CLK", PortDir::Input, clk).unwrap();
    nl.connect(d1, "D", PortDir::Input, q).unwrap();

    let packed = PackedDesign::from_netlist(nl);
    let pr = PlacedRouted::default();
    let sdc1 = SdcConstraints::parse_subset("create_clock -period 10.0 clk").unwrap();
    let sdc2 = SdcConstraints::parse_subset(
        "create_clock -period 10.0 clk\n\
         set_multicycle_path -setup 2 -from [get_cells d0] -to [get_cells d1]\n",
    )
    .unwrap();

    let mut sta = StaEngine::default();
    let _ = sta
        .full_analyze_detailed(&db, &arch, &packed, &pr, &sdc1, 4)
        .unwrap();
    let inc = sta
        .incremental_update_detailed(&db, &arch, &packed, &pr, &sdc2, &[], 4)
        .unwrap();
    let mut fresh = StaEngine::default();
    let full = fresh
        .full_analyze_detailed(&db, &arch, &packed, &pr, &sdc2, 4)
        .unwrap();
    assert_eq!(inc, full);
    assert_eq!(inc.report.wns_ps, 19_800);
    assert_eq!(inc.details.hold_wns_ps, 160 - 10_000);
}

#[test]
fn rational_edge_overflow_fails_closed() {
    let db = ChipDb::mock_grid(2, 2);
    let arch = MockArch;
    let mut nl = Netlist::new("rat_ovf");
    let c0 = nl.add_net("c0");
    let _c1 = nl.add_net("c1");
    let _c2 = nl.add_net("c2");
    let _c3 = nl.add_net("c3");
    let c4 = nl.add_net("c4");
    let q = nl.add_net("q");
    let d0 = nl.add_cell("d0", "DFF");
    let d1 = nl.add_cell("d1", "DFF");
    nl.connect(d0, "CLK", PortDir::Input, c0).unwrap();
    nl.connect(d0, "Q", PortDir::Output, q).unwrap();
    nl.connect(d1, "CLK", PortDir::Input, c4).unwrap();
    nl.connect(d1, "D", PortDir::Input, q).unwrap();

    let packed = PackedDesign::from_netlist(nl);
    let pr = PlacedRouted::default();
    let sdc = SdcConstraints::parse_subset(
        "create_clock -period 10.0 -name c0 c0\n\
         create_generated_clock -name c1 -source c0 -multiply_by 4294967291 c1\n\
         create_generated_clock -name c2 -source c1 -multiply_by 4294967291 c2\n\
         create_generated_clock -name c3 -source c2 -multiply_by 4294967291 c3\n\
         create_generated_clock -name c4 -source c3 -multiply_by 4294967291 c4\n",
    )
    .unwrap();
    let mut sta = StaEngine::default();
    assert!(matches!(
        sta.full_analyze(&db, &arch, &packed, &pr, &sdc),
        Err(StaError::InvalidClock(_))
    ));
}

#[test]
fn hold_only_input_does_not_suppress_fallback_setup_path_or_criticality() {
    let db = ChipDb::mock_grid(2, 2);
    let arch = MockArch;
    let mut nl = Netlist::new("hold_only_reconv");
    let clk = nl.add_net("clk");
    let unclk = nl.add_net("unclk");
    let din = nl.add_net("din");
    let q_unclk = nl.add_net("q_unclk");
    let merged = nl.add_net("merged");
    nl.top_ports.push(siloom_ir::TopPort {
        name: "din".into(),
        dir: PortDir::Input,
        bits: vec![Signal::Net(din)],
        range: Default::default(),
    });
    let d_unclk = nl.add_cell("d_unclk", "DFF");
    let lut = nl.add_cell("lut", "LUT4");
    let d_cap = nl.add_cell("d_cap", "DFF");
    nl.connect(d_unclk, "CLK", PortDir::Input, unclk).unwrap();
    nl.connect(d_unclk, "Q", PortDir::Output, q_unclk).unwrap();
    nl.connect(lut, "I0", PortDir::Input, din).unwrap();
    nl.connect(lut, "I1", PortDir::Input, q_unclk).unwrap();
    nl.connect(lut, "F", PortDir::Output, merged).unwrap();
    nl.connect(d_cap, "CLK", PortDir::Input, clk).unwrap();
    nl.connect(d_cap, "D", PortDir::Input, merged).unwrap();

    let packed = PackedDesign::from_netlist(nl);
    let pr = PlacedRouted::default();
    let sdc = SdcConstraints::parse_subset(
        "create_clock -period 1.0 clk\n\
         set_input_delay -clock clk -min -0.5 [get_ports din]\n",
    )
    .unwrap();
    let mut sta = StaEngine::default();
    let det = sta
        .full_analyze_detailed(&db, &arch, &packed, &pr, &sdc, 4)
        .unwrap();
    // Fallback setup path from unclocked register must stay consistent across WNS, paths, and criticality.
    assert_eq!(det.report.wns_ps, 1000 - (200 + 350));
    assert_eq!(det.details.setup_paths.len(), 1);
    assert_eq!(
        det.report
            .sink_criticality
            .get(&packed.netlist.pin_key(d_cap, "D").unwrap()),
        Some(&1000)
    );
    // Hold check from `-min` input still fires independently.
    assert_eq!(det.details.hold_wns_ps, -500 + 280);
}

#[test]
fn ambiguous_bare_exception_selector_between_distinct_port_and_net_fails_closed() {
    let db = ChipDb::mock_grid(2, 2);
    let arch = MockArch;
    let mut nl = Netlist::new("ambig_bare");
    let clk = nl.add_net("clk");
    let alias_net = nl.add_net("$port_foo");
    let other_net = nl.add_net("foo");
    nl.top_ports.push(siloom_ir::TopPort {
        name: "foo".into(),
        dir: PortDir::Input,
        bits: vec![Signal::Net(alias_net)],
        range: Default::default(),
    });
    let d0 = nl.add_cell("d0", "DFF");
    nl.connect(d0, "CLK", PortDir::Input, clk).unwrap();
    nl.connect(d0, "D", PortDir::Input, other_net).unwrap();

    let packed = PackedDesign::from_netlist(nl);
    let pr = PlacedRouted::default();
    let sdc = SdcConstraints::parse_subset(
        "create_clock -period 10.0 clk\n\
         set_false_path -from foo\n",
    )
    .unwrap();
    let mut sta = StaEngine::default();
    assert!(matches!(
        sta.full_analyze(&db, &arch, &packed, &pr, &sdc),
        Err(StaError::UnmatchedConstraint(_))
    ));
}

#[test]
fn aliased_output_delay_corners_merge_without_dropping() {
    let db = ChipDb::mock_grid(2, 2);
    let arch = MockArch;
    let mut nl = Netlist::new("aliased_out");
    let clk = nl.add_net("clk");
    let core_led = nl.add_net("core_led");
    nl.top_ports.push(siloom_ir::TopPort {
        name: "led".into(),
        dir: PortDir::Output,
        bits: vec![Signal::Net(core_led)],
        range: Default::default(),
    });
    let d0 = nl.add_cell("d0", "DFF");
    nl.connect(d0, "CLK", PortDir::Input, clk).unwrap();
    nl.connect(d0, "Q", PortDir::Output, core_led).unwrap();

    let packed = PackedDesign::from_netlist(nl);
    let pr = PlacedRouted::default();
    let sdc = SdcConstraints::parse_subset(
        "create_clock -period 1.0 clk\n\
         set_output_delay -clock clk -max 0.9 [get_ports led]\n\
         set_output_delay -clock clk -min -0.5 [get_nets core_led]\n",
    )
    .unwrap();
    let mut sta = StaEngine::default();
    let det = sta
        .full_analyze_detailed(&db, &arch, &packed, &pr, &sdc, 2)
        .unwrap();
    // Both setup (-100 ps) and hold (160 - 500 = -340 ps) must be present.
    assert_eq!(det.report.wns_ps, -100);
    assert_eq!(det.details.hold_wns_ps, -340);
    assert_eq!(det.details.hold_tns_ps, -340);
}

#[test]
fn wide_i64_hold_tns_is_not_prematurely_clamped_to_i32() {
    let db = ChipDb::mock_grid(2, 2);
    let arch = MockArch;
    let mut nl = Netlist::new("wide_tns");
    let clk = nl.add_net("clk");
    let q = nl.add_net("q");
    let d0 = nl.add_cell("d0", "DFF");
    let d1 = nl.add_cell("d1", "DFF");
    nl.connect(d0, "CLK", PortDir::Input, clk).unwrap();
    nl.connect(d0, "Q", PortDir::Output, q).unwrap();
    nl.connect(d1, "CLK", PortDir::Input, clk).unwrap();
    nl.connect(d1, "D", PortDir::Input, q).unwrap();

    let packed = PackedDesign::from_netlist(nl);
    let pr = PlacedRouted::default();
    let sdc = SdcConstraints::parse_subset(
        "create_clock -period 10.0 clk\n\
         set_multicycle_path -setup 300001 -from [get_cells d0] -to [get_cells d1]\n",
    )
    .unwrap();
    let mut sta = StaEngine::default();
    let det = sta
        .full_analyze_detailed(&db, &arch, &packed, &pr, &sdc, 2)
        .unwrap();
    // 160 - 300_000 * 10_000 = -2_999_999_840 ps (exceeds i32::MIN).
    assert_eq!(det.details.hold_tns_ps, 160 - 3_000_000_000i64);
}

#[test]
fn fallback_clocked_io_path_keeps_criticality_despite_unrelated_unclocked_regs() {
    let db = ChipDb::mock_grid(2, 2);
    let arch = MockArch;
    let mut nl = Netlist::new("fallback_crit");
    let clk = nl.add_net("clk");
    let unclk = nl.add_net("unclk");
    let din = nl.add_net("din");
    let q_unclk = nl.add_net("q_unclk");

    // Unrelated unclocked reg-to-reg path (sets `has_reg_paths = true`).
    let u0 = nl.add_cell("u0", "DFF");
    let u1 = nl.add_cell("u1", "DFF");
    nl.connect(u0, "CLK", PortDir::Input, unclk).unwrap();
    nl.connect(u0, "Q", PortDir::Output, q_unclk).unwrap();
    nl.connect(u1, "CLK", PortDir::Input, unclk).unwrap();
    nl.connect(u1, "D", PortDir::Input, q_unclk).unwrap();

    // Unconstrained input feeding a clocked register (the only clocked setup path).
    let d_cap = nl.add_cell("d_cap", "DFF");
    nl.connect(d_cap, "CLK", PortDir::Input, clk).unwrap();
    nl.connect(d_cap, "D", PortDir::Input, din).unwrap();

    let packed = PackedDesign::from_netlist(nl);
    let pr = PlacedRouted::default();
    let sdc = SdcConstraints::parse_subset("create_clock -period 1.0 clk").unwrap();
    let mut sta = StaEngine::default();
    let det = sta
        .full_analyze_detailed(&db, &arch, &packed, &pr, &sdc, 4)
        .unwrap();
    assert_eq!(det.report.wns_ps, 1000);
    assert_eq!(det.details.setup_paths.len(), 1);
    assert_eq!(
        det.report
            .sink_criticality
            .get(&packed.netlist.pin_key(d_cap, "D").unwrap()),
        Some(&1000)
    );
}

#[test]
fn same_name_get_ports_and_get_nets_io_delay_corners_merge_cleanly() {
    let db = ChipDb::mock_grid(2, 2);
    let arch = MockArch;
    let mut nl = Netlist::new("same_name_alias");
    let clk = nl.add_net("clk");
    let led = nl.add_net("led");
    nl.top_ports.push(siloom_ir::TopPort {
        name: "led".into(),
        dir: PortDir::Output,
        bits: vec![Signal::Net(led)],
        range: Default::default(),
    });
    let d0 = nl.add_cell("d0", "DFF");
    nl.connect(d0, "CLK", PortDir::Input, clk).unwrap();
    nl.connect(d0, "Q", PortDir::Output, led).unwrap();

    let packed = PackedDesign::from_netlist(nl);
    let pr = PlacedRouted::default();
    let sdc = SdcConstraints::parse_subset(
        "create_clock -period 1.0 clk\n\
         set_output_delay -clock clk -max 0.9 [get_ports led]\n\
         set_output_delay -clock clk -min -0.5 [get_nets led]\n",
    )
    .unwrap();
    let mut sta = StaEngine::default();
    let det = sta
        .full_analyze_detailed(&db, &arch, &packed, &pr, &sdc, 2)
        .unwrap();
    assert_eq!(det.report.wns_ps, -100);
    assert_eq!(det.details.hold_wns_ps, -340);
    assert_eq!(det.details.hold_tns_ps, -340);
}

#[test]
fn same_name_port_and_net_on_distinct_nets_keep_independent_io_delays() {
    let db = ChipDb::mock_grid(2, 2);
    let arch = MockArch;
    let mut nl = Netlist::new("distinct_same_name");
    let clk_a = nl.add_net("clk_a");
    let clk_b = nl.add_net("clk_b");
    let port_alias_net = nl.add_net("$port_led");
    let raw_led_net = nl.add_net("led");
    nl.top_ports.push(siloom_ir::TopPort {
        name: "led".into(),
        dir: PortDir::Output,
        bits: vec![Signal::Net(port_alias_net)],
        range: Default::default(),
    });
    let d_a = nl.add_cell("d_a", "DFF");
    let d_b = nl.add_cell("d_b", "DFF");
    nl.connect(d_a, "CLK", PortDir::Input, clk_a).unwrap();
    nl.connect(d_a, "Q", PortDir::Output, port_alias_net)
        .unwrap();
    nl.connect(d_b, "CLK", PortDir::Input, clk_b).unwrap();
    nl.connect(d_b, "Q", PortDir::Output, raw_led_net).unwrap();

    let packed = PackedDesign::from_netlist(nl);
    let pr = PlacedRouted::default();
    // Both use the bare spelling `led` with different clocks and both `-max`,
    // but `[get_ports led]` resolves to `$port_led` while `[get_nets led]` resolves to `led`.
    let sdc = SdcConstraints::parse_subset(
        "create_clock -period 1.0 clk_a\n\
         create_clock -period 2.0 clk_b\n\
         set_output_delay -clock clk_a -max 0.9 [get_ports led]\n\
         set_output_delay -clock clk_b -max 1.95 [get_nets led]\n",
    )
    .unwrap();
    let mut sta = StaEngine::default();
    let det = sta
        .full_analyze_detailed(&db, &arch, &packed, &pr, &sdc, 4)
        .unwrap();
    // port `$port_led`: 1000 - 900 - 200 = -100 ps
    // net `led`:        2000 - 1950 - 200 = -150 ps
    assert_eq!(det.report.wns_ps, -150);
    assert_eq!(det.details.setup_paths.len(), 2);
}

#[test]
fn i64_max_required_time_propagates_backward_criticality() {
    let db = ChipDb::mock_grid(2, 2);
    let arch = siloom_testkit::arch::TestArch::new("zero-comb").with_cell_delay(
        |cell_kind, in_port, out_port| {
            if cell_kind == "LUT4" {
                DelayPair::default()
            } else {
                MockArch
                    .arc(cell_kind, ArcStart::Pin(in_port), out_port)
                    .delay()
            }
        },
    );
    let mut nl = Netlist::new("i64_max_req");
    let _clk_in = nl.add_net("clk_in");
    let clk_gen = nl.add_net("clk_gen");
    let q = nl.add_net("q");
    let dout = nl.add_net("dout");
    nl.top_ports.push(siloom_ir::TopPort {
        name: "dout".into(),
        dir: PortDir::Output,
        bits: vec![Signal::Net(dout)],
        range: Default::default(),
    });
    let d0 = nl.add_cell("d0", "DFF");
    let lut = nl.add_cell("lut", "LUT4");
    nl.connect(d0, "CLK", PortDir::Input, clk_gen).unwrap();
    nl.connect(d0, "Q", PortDir::Output, q).unwrap();
    nl.connect(lut, "I0", PortDir::Input, q).unwrap();
    nl.connect(lut, "F", PortDir::Output, dout).unwrap();

    let packed = PackedDesign::from_netlist(nl);
    let pr = PlacedRouted::default();
    // 2_147_483_647 ps * 2 = 4_294_967_294 ps generated clock.
    // Setup multiplier 2_147_483_649 -> setup edge = i64::MAX - 1.
    // Output delay -0.001 ns (-1 ps) -> req_setup = i64::MAX!
    let sdc = SdcConstraints::parse_subset(
        "create_clock -period 2147483.647 -name base clk_in\n\
         create_generated_clock -name slow -source clk_in -divide_by 2 clk_gen\n\
         set_output_delay -clock slow -max -0.001 [get_ports dout]\n\
         set_multicycle_path -setup 2147483649 -from [get_clocks slow] -to [get_ports dout]\n",
    )
    .unwrap();
    let mut sta = StaEngine::default();
    let det = sta
        .full_analyze_detailed(&db, &arch, &packed, &pr, &sdc, 2)
        .unwrap();
    assert_eq!(det.details.setup_paths.len(), 1);
    assert_eq!(
        det.report
            .sink_criticality
            .get(&packed.netlist.pin_key(lut, "I0").unwrap()),
        Some(&1000)
    );
}

#[test]
fn async_read_ram_times_rad_to_do_and_write_captures_without_rad_capture() {
    let db = ChipDb::mock_grid(2, 2);
    let arch = siloom_testkit::arch::TestArch::new("async_ram")
        .with_timing_endpoint(|netlist, cell| {
            matches!(netlist.interner.resolve(cell.kind), "DFF" | "RAM16SDP4")
        })
        .with_clock_port(|_, port| port == "CLK")
        .with_comb_input_on_endpoint(|cell_kind, port| {
            cell_kind == "RAM16SDP4" && port.starts_with("RAD")
        })
        .with_setup_time(|cell_kind, port| {
            if cell_kind == "DFF" && port == "D"
                || cell_kind == "RAM16SDP4" && matches!(port, "DI0" | "WAD0" | "WRE")
            {
                DelayPs(150)
            } else {
                DelayPs(0)
            }
        })
        .with_cell_delay(|cell_kind, in_port, _| match (cell_kind, in_port) {
            ("DFF", _) => DelayPair::uniform(300),
            ("RAM16SDP4", "CLK") => DelayPair::uniform(500),
            ("RAM16SDP4", p) if p.starts_with("RAD") => DelayPair::uniform(400),
            _ => DelayPair::uniform(100),
        });
    let mut nl = Netlist::new("ram16_sta");
    let clk = nl.add_net("clk");
    let addr_q = nl.add_net("addr_q");
    let ram_do = nl.add_net("ram_do");
    let data_q = nl.add_net("data_q");

    let addr_ff = nl.add_cell("addr_ff", "DFF");
    let ram = nl.add_cell("u_ram", "RAM16SDP4");
    let data_ff = nl.add_cell("data_ff", "DFF");

    nl.connect(addr_ff, "CLK", PortDir::Input, clk).unwrap();
    nl.connect(addr_ff, "Q", PortDir::Output, addr_q).unwrap();

    nl.connect(ram, "CLK", PortDir::Input, clk).unwrap();
    nl.connect(ram, "RAD0_0", PortDir::Input, addr_q).unwrap();
    nl.connect(ram, "DI0", PortDir::Input, data_q).unwrap();
    nl.connect(ram, "DO0", PortDir::Output, ram_do).unwrap();

    nl.connect(data_ff, "CLK", PortDir::Input, clk).unwrap();
    nl.connect(data_ff, "D", PortDir::Input, ram_do).unwrap();
    nl.connect(data_ff, "Q", PortDir::Output, data_q).unwrap();

    let packed = PackedDesign::from_netlist(nl);
    let pr = PlacedRouted::default();
    let sdc = SdcConstraints::parse_subset("create_clock -period 10.0 clk\n").unwrap();
    let mut sta = StaEngine::default();
    let det = sta
        .full_analyze_detailed(&db, &arch, &packed, &pr, &sdc, 8)
        .unwrap();

    // RAD0_0 must NOT be a capture endpoint (neither setup nor hold).
    assert!(
        det.details
            .setup_paths
            .iter()
            .chain(&det.details.hold_paths)
            .all(|p| !p.endpoint_name.contains("RAD")),
        "RAM16SDP4 RAD must not be a capture endpoint: setup={:?}, hold={:?}",
        det.details.setup_paths,
        det.details.hold_paths
    );
    // Full path addr_ff.Q (300) -> u_ram.RAD0_0->DO0 (400) -> data_ff.D (setup 150) = 850 ps.
    // Slack = 10000 - 850 = 9150 ps (beats CLK->DO0 = 500 + 150 = 650 ps).
    let read_path = det
        .details
        .setup_paths
        .iter()
        .find(|p| p.endpoint_name == "data_ff/D")
        .expect("data_ff/D capture path");
    assert!(
        read_path
            .stages
            .first()
            .is_some_and(|s| s.cell_name == "addr_ff"),
        "expected addr_ff startpoint, got {:?}",
        read_path.stages
    );
    assert_eq!(read_path.arrival_ps, 700);
    assert_eq!(read_path.slack_ps, 9150);

    // Write-side DI0 IS a capture endpoint with 150 ps setup (300 + 150 = 450 -> slack 9550).
    let write_path = det
        .details
        .setup_paths
        .iter()
        .find(|p| p.endpoint_name == "u_ram/DI0")
        .expect("u_ram/DI0 write capture path");
    assert!(
        write_path
            .stages
            .first()
            .is_some_and(|s| s.cell_name == "data_ff"),
        "expected data_ff startpoint, got {:?}",
        write_path.stages
    );
    assert_eq!(write_path.slack_ps, 9550);
}

#[test]
fn deterministic_fuzz_incremental_sta_matches_full_analyze() {
    let db = ChipDb::mock_grid(8, 8);
    let arch = MockArch;
    let sdc = SdcConstraints::parse_subset("create_clock -period 10.0 clk").unwrap();

    let mut rng: u64 = 0x51a0_0f00_d123_4567;
    let next_u64 = |s: &mut u64| -> u64 {
        *s = s
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        *s
    };

    for seed in 0..25u32 {
        let mut nl = Netlist::new(format!("sta_fuzz_{seed}"));
        let clk = nl.add_net("clk");
        let n_launch = 2 + (next_u64(&mut rng) as usize % 3);
        let layers = 2 + (next_u64(&mut rng) as usize % 4);
        let width = 3 + (next_u64(&mut rng) as usize % 4);

        let mut avail_nets = Vec::new();
        for i in 0..n_launch {
            let ff = nl.add_cell(format!("src_{i}"), "DFF");
            let q = nl.add_net(format!("q_{i}"));
            nl.connect(ff, "CLK", PortDir::Input, clk).unwrap();
            nl.connect(ff, "Q", PortDir::Output, q).unwrap();
            avail_nets.push(q);
        }

        let mut lut_idx = 0usize;
        for _layer in 0..layers {
            let mut next_layer = Vec::new();
            for _w in 0..width {
                let lut = nl.add_cell(format!("l_{lut_idx}"), "LUT4");
                let out = nl.add_net(format!("n_{lut_idx}"));
                lut_idx += 1;
                let arity = 1 + (next_u64(&mut rng) as usize % 4);
                let mut used = Vec::new();
                for p in 0..arity {
                    let pick = avail_nets[next_u64(&mut rng) as usize % avail_nets.len()];
                    if !used.contains(&pick) {
                        used.push(pick);
                        nl.connect(lut, &format!("I{p}"), PortDir::Input, pick)
                            .unwrap();
                    }
                }
                nl.connect(lut, "F", PortDir::Output, out).unwrap();
                next_layer.push(out);
            }
            avail_nets.extend(next_layer);
        }

        for i in 0..n_launch {
            let dst = nl.add_cell(format!("dst_{i}"), "DFF");
            let pick = avail_nets[next_u64(&mut rng) as usize % avail_nets.len()];
            nl.connect(dst, "CLK", PortDir::Input, clk).unwrap();
            nl.connect(dst, "D", PortDir::Input, pick).unwrap();
        }

        let packed = PackedDesign::from_netlist(nl);
        let mut pr = PlacedRouted::default();
        let all_pips: Vec<siloom_physdb::PipId> = (0..db.pips.len().min(64))
            .map(|i| siloom_physdb::PipId(i as u32))
            .collect();
        for net in &packed.netlist.nets {
            if net.id == clk {
                continue;
            }
            let k = (next_u64(&mut rng) as usize) % 4;
            if k > 0 {
                let mut pips = Vec::with_capacity(k);
                for _ in 0..k {
                    pips.push(all_pips[next_u64(&mut rng) as usize % all_pips.len()]);
                }
                pr.net_pips.insert(net.id, pips);
            }
        }

        let mut sta = StaEngine::default();
        let _base = sta.full_analyze(&db, &arch, &packed, &pr, &sdc).unwrap();

        // Apply 8 random single/multi-net route mutations and verify incremental == fresh full.
        let data_nets: Vec<NetId> = packed
            .netlist
            .nets
            .iter()
            .map(|n| n.id)
            .filter(|&id| id != clk)
            .collect();
        for m in 0..8usize {
            let mut dirty = Vec::new();
            let count = 1 + (next_u64(&mut rng) as usize % 3).min(data_nets.len());
            for _ in 0..count {
                let nid = data_nets[next_u64(&mut rng) as usize % data_nets.len()];
                let k = (next_u64(&mut rng) as usize) % 5;
                if k == 0 {
                    pr.net_pips.remove(&nid);
                } else {
                    let pips: Vec<siloom_physdb::PipId> = (0..k)
                        .map(|_| all_pips[next_u64(&mut rng) as usize % all_pips.len()])
                        .collect();
                    pr.net_pips.insert(nid, pips);
                }
                dirty.push(nid);
            }
            let inc = sta
                .incremental_update(&db, &arch, &packed, &pr, &sdc, &dirty)
                .unwrap();
            let mut fresh = StaEngine::default();
            let full = fresh.full_analyze(&db, &arch, &packed, &pr, &sdc).unwrap();
            assert_eq!(
                inc, full,
                "incremental STA diverged from fresh full_analyze on seed={seed} mut={m}"
            );
        }
    }
}

#[test]
fn incremental_sta_invalidates_cache_on_same_size_data_and_clock_rewire() {
    let db = ChipDb::mock_grid(4, 4);
    let arch = MockArch;
    let mut nl = Netlist::new("rewire");
    let clk_a = nl.add_net("clk_a");
    let clk_b = nl.add_net("clk_b");
    let q0 = nl.add_net("q0");
    let n_lut = nl.add_net("n_lut");

    let ff0 = nl.add_cell("ff0", "DFF");
    let lut = nl.add_cell("lut0", "LUT4");
    let ff1 = nl.add_cell("ff1", "DFF");

    nl.connect(ff0, "CLK", PortDir::Input, clk_a).unwrap();
    nl.connect(ff0, "Q", PortDir::Output, q0).unwrap();
    nl.connect(lut, "I0", PortDir::Input, q0).unwrap();
    nl.connect(lut, "F", PortDir::Output, n_lut).unwrap();
    nl.connect(ff1, "CLK", PortDir::Input, clk_a).unwrap();
    nl.connect(ff1, "D", PortDir::Input, q0).unwrap();

    let sdc = SdcConstraints::parse_subset(
        "create_clock -period 10.0 clk_a\ncreate_clock -period 5.0 clk_b",
    )
    .unwrap();
    let mut packed = PackedDesign::from_netlist(nl);
    let pr = PlacedRouted::default();

    let mut sta = StaEngine::default();
    let _ = sta.full_analyze(&db, &arch, &packed, &pr, &sdc).unwrap();

    // 1. Same-size data rewire: move ff1.D from q0 to n_lut (same cell/net counts!).
    let d_sym = packed.netlist.interner.intern("D");
    packed.netlist.nets[q0]
        .users
        .retain(|u| !(u.cell == ff1 && u.port == d_sym));
    for p in &mut packed.netlist.cells[ff1].ports {
        if p.port == d_sym {
            p.signal = siloom_ir::Signal::Net(n_lut);
        }
    }
    packed.netlist.nets[n_lut].users.push(siloom_ir::PinRef {
        cell: ff1,
        port: d_sym,
    });

    let inc_data = sta
        .incremental_update(&db, &arch, &packed, &pr, &sdc, &[q0, n_lut])
        .unwrap();
    let mut fresh = StaEngine::default();
    let full_data = fresh.full_analyze(&db, &arch, &packed, &pr, &sdc).unwrap();
    assert_eq!(inc_data, full_data);

    // 2. Same-size clock rewire: move ff1.CLK from clk_a to clk_b.
    let clk_sym = packed.netlist.interner.intern("CLK");
    packed.netlist.nets[clk_a]
        .users
        .retain(|u| !(u.cell == ff1 && u.port == clk_sym));
    for p in &mut packed.netlist.cells[ff1].ports {
        if p.port == clk_sym {
            p.signal = siloom_ir::Signal::Net(clk_b);
        }
    }
    packed.netlist.nets[clk_b].users.push(siloom_ir::PinRef {
        cell: ff1,
        port: clk_sym,
    });

    let inc_clk = sta
        .incremental_update(&db, &arch, &packed, &pr, &sdc, &[clk_a, clk_b])
        .unwrap();
    let mut fresh2 = StaEngine::default();
    let full_clk = fresh2.full_analyze(&db, &arch, &packed, &pr, &sdc).unwrap();
    assert_eq!(inc_clk, full_clk);
}

#[test]
fn incremental_sta_handles_net_rename_and_arch_metadata_change() {
    let db = ChipDb::mock_grid(2, 2);
    let arch = MockArch;

    let mut nl = Netlist::new("rename_and_arch");
    let clk_in = nl.add_net("clk_in");
    let clk_buf_out = nl.add_net("clk_buf_out");
    let q0 = nl.add_net("q0");

    let gbuf = nl.add_cell("u_gbuf", "GBUF");
    let ff0 = nl.add_cell("ff0", "DFF");
    let ff1 = nl.add_cell("ff1", "DFF");
    nl.connect(gbuf, "I", PortDir::Input, clk_in).unwrap();
    nl.connect(gbuf, "O", PortDir::Output, clk_buf_out).unwrap();
    nl.connect(ff0, "CLK", PortDir::Input, clk_buf_out).unwrap();
    nl.connect(ff0, "Q", PortDir::Output, q0).unwrap();
    nl.connect(ff1, "CLK", PortDir::Input, clk_buf_out).unwrap();
    nl.connect(ff1, "D", PortDir::Input, q0).unwrap();

    let sdc = SdcConstraints::parse_subset("create_clock -period 10.0 clk_in").unwrap();
    let mut packed = PackedDesign::from_netlist(nl);
    let pr = PlacedRouted::default();

    // Arch with GBUF producing a 2x generated clock (same arch.name() as MockArch!).
    let arch_with_gen =
        siloom_testkit::arch::TestArch::new(arch.name()).with_generated_clocks(|kind, _| {
            if kind == "GBUF" {
                vec![("I", "O", 2, 1)]
            } else {
                vec![]
            }
        });

    let mut sta = StaEngine::default();
    let r0 = sta
        .full_analyze(&db, &arch_with_gen, &packed, &pr, &sdc)
        .unwrap();
    assert!(r0.unmatched_clocks.is_empty());

    // 1. Architecture metadata change (same arch.name(), no GBUF generated clock):
    //    `PreparedSta` must invalidate and match fresh full STA.
    let inc_arch = sta
        .incremental_update(&db, &arch, &packed, &pr, &sdc, &[q0])
        .unwrap();
    let mut fresh_arch = StaEngine::default();
    let full_arch = fresh_arch
        .full_analyze(&db, &arch, &packed, &pr, &sdc)
        .unwrap();
    assert_eq!(inc_arch, full_arch);
    assert_ne!(inc_arch.wns_ps, r0.wns_ps);

    // Re-seed with `arch_with_gen`.
    let _ = sta
        .full_analyze(&db, &arch_with_gen, &packed, &pr, &sdc)
        .unwrap();

    // 2. Rename net targeted by `create_clock` without changing connectivity or counts:
    packed.netlist.nets[clk_in].hier_name = "clk_renamed".into();
    let inc_rename = sta
        .incremental_update(&db, &arch_with_gen, &packed, &pr, &sdc, &[clk_in])
        .unwrap();
    let mut fresh_rename = StaEngine::default();
    let full_rename = fresh_rename
        .full_analyze(&db, &arch_with_gen, &packed, &pr, &sdc)
        .unwrap();
    assert_eq!(inc_rename, full_rename);
    assert_eq!(inc_rename.unmatched_clocks, vec!["clk_in".to_string()]);
}

#[test]
fn set_clock_latency_modifies_slack_and_rejects_unsupported_flags() {
    assert!(SdcConstraints::parse_subset("set_clock_latency -rise 0.5 [get_clocks clk]").is_err());
    assert!(SdcConstraints::parse_subset("set_clock_latency -fall 0.5 [get_clocks clk]").is_err());
    assert!(
        SdcConstraints::parse_subset("set_clock_latency -early -late 0.5 [get_clocks clk]")
            .is_err()
    );

    let db = ChipDb::mock_grid(2, 2);
    let arch = MockArch;
    let mut nl = Netlist::new("clk_lat");
    let clk = nl.add_net("clk");
    let q = nl.add_net("q");
    let d0 = nl.add_cell("d0", "DFF");
    let d1 = nl.add_cell("d1", "DFF");
    nl.connect(d0, "CLK", PortDir::Input, clk).unwrap();
    nl.connect(d0, "Q", PortDir::Output, q).unwrap();
    nl.connect(d1, "CLK", PortDir::Input, clk).unwrap();
    nl.connect(d1, "D", PortDir::Input, q).unwrap();

    let packed = PackedDesign::from_netlist(nl);
    let pr = PlacedRouted::default();

    let sdc_base = SdcConstraints::parse_subset("create_clock -period 10.0 clk").unwrap();
    let sdc_lat = SdcConstraints::parse_subset(
        "create_clock -period 10.0 clk\n\
         set_clock_latency -early 0.5 [get_clocks clk]\n\
         set_clock_latency -late 1.5 [get_clocks clk]\n",
    )
    .unwrap();
    let sdc_unknown = SdcConstraints::parse_subset(
        "create_clock -period 10.0 clk\n\
         set_clock_latency 0.5 [get_clocks missing_clk]\n",
    )
    .unwrap();

    let mut sta = StaEngine::default();
    let r_base = sta
        .full_analyze(&db, &arch, &packed, &pr, &sdc_base)
        .unwrap();
    let r_lat = sta
        .full_analyze(&db, &arch, &packed, &pr, &sdc_lat)
        .unwrap();
    // Late - early = 1500 - 500 = 1000 ps skew penalty on both setup and hold.
    assert_eq!(r_lat.wns_ps, r_base.wns_ps - 1000);
    assert_eq!(r_lat.whs_ps, r_base.whs_ps - 1000);
    assert!(
        sta.full_analyze(&db, &arch, &packed, &pr, &sdc_unknown)
            .is_err()
    );
}

#[test]
fn falling_edge_and_waveform_enforce_half_cycle_setup_and_hold() {
    struct NegEdgeArch;
    impl Arch for NegEdgeArch {
        fn name(&self) -> &str {
            "neg-edge-test"
        }
        fn cell_role(&self, nl: &Netlist, cell: &siloom_ir::Cell) -> CellRole {
            match nl.interner.resolve(cell.kind) {
                "DFF" | "DFFN" => CellRole::Register,
                _ => CellRole::Logic,
            }
        }
        fn is_clock_port(&self, _cell_kind: &str, port: &str) -> bool {
            port == "CLK"
        }
        fn pin_swaps(&self, _cell: &siloom_ir::Cell, _cell_kind: &str) -> siloom_physdb::PinSwaps {
            siloom_physdb::PinSwaps::Always
        }

        fn arc(&self, cell_kind: &str, start: ArcStart<'_>, out_port: &str) -> Arc {
            let k = if cell_kind == "DFFN" {
                "DFF"
            } else {
                cell_kind
            };
            MockArch.arc(k, start, out_port)
        }
        fn setup_time(&self, _cell_kind: &str, _port: &str) -> DelayPs {
            DelayPs(100)
        }
        fn hold_time(&self, _cell_kind: &str, _port: &str) -> DelayPs {
            DelayPs(50)
        }
        fn clock_edge(
            &self,
            nl: &Netlist,
            cell: &siloom_ir::Cell,
            _clock_port: &str,
        ) -> siloom_physdb::ClockEdge {
            if nl.interner.resolve(cell.kind) == "DFFN" {
                siloom_physdb::ClockEdge::Falling
            } else {
                siloom_physdb::ClockEdge::Rising
            }
        }
        fn bel_accepts_cell(&self, bel_kind: &str, cell_kind: &str) -> bool {
            MockArch.bel_accepts_cell(bel_kind, cell_kind)
        }
    }

    let db = ChipDb::mock_grid(2, 2);
    let arch = NegEdgeArch;
    let mut nl = Netlist::new("negedge_wf");
    let clk = nl.add_net("clk");
    let q_pos = nl.add_net("q_pos");
    let q_neg = nl.add_net("q_neg");
    let d_pos = nl.add_cell("d_pos", "DFF");
    let d_neg = nl.add_cell("d_neg", "DFFN");
    let d_pos2 = nl.add_cell("d_pos2", "DFF");
    nl.connect(d_pos, "CLK", PortDir::Input, clk).unwrap();
    nl.connect(d_pos, "Q", PortDir::Output, q_pos).unwrap();
    nl.connect(d_neg, "CLK", PortDir::Input, clk).unwrap();
    nl.connect(d_neg, "D", PortDir::Input, q_pos).unwrap();
    nl.connect(d_neg, "Q", PortDir::Output, q_neg).unwrap();
    nl.connect(d_pos2, "CLK", PortDir::Input, clk).unwrap();
    nl.connect(d_pos2, "D", PortDir::Input, q_neg).unwrap();

    let packed = PackedDesign::from_netlist(nl);
    let pr = PlacedRouted::default();

    // Asymmetric waveform {0 3} on a 10 ns period:
    // d_pos (rise=0) -> d_neg (fall=3000): setup_edge = 3000, hold_edge = -7000
    // d_neg (fall=3000) -> d_pos2 (rise=0): setup_edge = 7000, hold_edge = -3000
    let sdc =
        SdcConstraints::parse_subset("create_clock -period 10.0 -waveform {0 3} clk").unwrap();
    let mut sta = StaEngine::default();
    let det = sta
        .full_analyze_detailed(&db, &arch, &packed, &pr, &sdc, 4)
        .unwrap();
    // MockArch DFF CLK->Q is (160, 200) ps, setup = 100 ps, hold = 50 ps.
    // Worst setup path is d_pos -> d_neg: req = 3000 - 100 = 2900, arr = 200, slack = 2700.
    assert_eq!(det.report.wns_ps, 2700);
    // Worst hold path is d_neg -> d_pos2: req = -3000 + 50 = -2950, arr = 160, slack = 3110.
    assert_eq!(det.report.whs_ps, 3110);
}

#[test]
fn arch_hold_time_and_estimated_timing_arcs_are_surfaced() {
    struct HoldAndUnmodeledArch;
    impl Arch for HoldAndUnmodeledArch {
        fn name(&self) -> &str {
            "hold-unmodeled"
        }
        fn cell_role(&self, nl: &Netlist, cell: &siloom_ir::Cell) -> CellRole {
            MockArch.cell_role(nl, cell)
        }
        fn is_clock_port(&self, cell_kind: &str, port: &str) -> bool {
            MockArch.is_clock_port(cell_kind, port)
        }
        fn pin_swaps(&self, _cell: &siloom_ir::Cell, _cell_kind: &str) -> siloom_physdb::PinSwaps {
            siloom_physdb::PinSwaps::Always
        }

        fn arc(&self, cell_kind: &str, start: ArcStart<'_>, out_port: &str) -> Arc {
            match MockArch.arc(cell_kind, start, out_port) {
                arc if cell_kind == "MYSTERY" => Arc::Unlisted(arc.delay()),
                arc => arc,
            }
        }
        fn hold_time(&self, _cell_kind: &str, _port: &str) -> DelayPs {
            DelayPs(300)
        }
        fn bel_accepts_cell(&self, bel_kind: &str, cell_kind: &str) -> bool {
            MockArch.bel_accepts_cell(bel_kind, cell_kind)
        }
    }

    let db = ChipDb::mock_grid(2, 2);
    let arch = HoldAndUnmodeledArch;
    let mut nl = Netlist::new("hold_and_est");
    let clk = nl.add_net("clk");
    let q0 = nl.add_net("q0");
    let mid = nl.add_net("mid");
    let d0 = nl.add_cell("d0", "DFF");
    let m0 = nl.add_cell("m0", "MYSTERY");
    let d1 = nl.add_cell("d1", "DFF");
    nl.connect(d0, "CLK", PortDir::Input, clk).unwrap();
    nl.connect(d0, "Q", PortDir::Output, q0).unwrap();
    nl.connect(m0, "A", PortDir::Input, q0).unwrap();
    nl.connect(m0, "Y", PortDir::Output, mid).unwrap();
    nl.connect(d1, "CLK", PortDir::Input, clk).unwrap();
    nl.connect(d1, "D", PortDir::Input, mid).unwrap();

    let packed = PackedDesign::from_netlist(nl);
    let pr = PlacedRouted::default();
    let sdc = SdcConstraints::parse_subset("create_clock -period 10.0 clk").unwrap();
    let mut sta = StaEngine::default();
    let audit = sta
        .full_analyze_detailed(&db, &arch, &packed, &pr, &sdc, 0)
        .unwrap();
    let r = audit.report;
    assert_eq!(r.estimated_timing_arcs, 1);
    assert_eq!(audit.details.coverage.estimated_arcs, ["m0/A -> Y"]);
    // Verify hold_time actually reduces whs_ps by 300 relative to MockArch.
    let r_mock = sta
        .full_analyze(&db, &MockArch, &packed, &pr, &sdc)
        .unwrap();
    assert_eq!(r.whs_ps, r_mock.whs_ps - 300);
    assert_eq!(r_mock.estimated_timing_arcs, 0);
}

#[test]
fn set_clock_uncertainty_tightens_setup_and_hold_and_rejects_bad_flags() {
    assert!(
        SdcConstraints::parse_subset("set_clock_uncertainty -setup -hold 0.2 [get_clocks clk]")
            .is_err()
    );
    assert!(SdcConstraints::parse_subset("set_clock_uncertainty -0.2 [get_clocks clk]").is_err());
    assert!(SdcConstraints::parse_subset("set_clock_uncertainty -from clk -to clk 0.2").is_err());

    let db = ChipDb::mock_grid(2, 2);
    let arch = MockArch;
    let mut nl = Netlist::new("clk_unc");
    let clk = nl.add_net("clk");
    let q = nl.add_net("q");
    let d0 = nl.add_cell("d0", "DFF");
    let d1 = nl.add_cell("d1", "DFF");
    nl.connect(d0, "CLK", PortDir::Input, clk).unwrap();
    nl.connect(d0, "Q", PortDir::Output, q).unwrap();
    nl.connect(d1, "CLK", PortDir::Input, clk).unwrap();
    nl.connect(d1, "D", PortDir::Input, q).unwrap();

    let packed = PackedDesign::from_netlist(nl);
    let pr = PlacedRouted::default();
    let sdc_base = SdcConstraints::parse_subset("create_clock -period 10.0 clk").unwrap();
    let sdc_unc = SdcConstraints::parse_subset(
        "create_clock -period 10.0 clk\n\
         set_clock_uncertainty -setup 0.3 [get_clocks clk]\n\
         set_clock_uncertainty -hold 0.2 [get_clocks clk]\n",
    )
    .unwrap();
    let sdc_unknown = SdcConstraints::parse_subset(
        "create_clock -period 10.0 clk\n\
         set_clock_uncertainty 0.2 [get_clocks nope]\n",
    )
    .unwrap();

    let mut sta = StaEngine::default();
    let r_base = sta
        .full_analyze(&db, &arch, &packed, &pr, &sdc_base)
        .unwrap();
    let r_unc = sta
        .full_analyze(&db, &arch, &packed, &pr, &sdc_unc)
        .unwrap();
    assert_eq!(r_unc.wns_ps, r_base.wns_ps - 300);
    assert_eq!(r_unc.whs_ps, r_base.whs_ps - 200);
    assert!(
        sta.full_analyze(&db, &arch, &packed, &pr, &sdc_unknown)
            .is_err()
    );
}
