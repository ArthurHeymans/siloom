use super::*;
use siloom_ir::{ConstBit, Netlist, PortDir, Signal};
use siloom_synth::{ConeEquivOracle, EquivalenceResult, TechLibrary};
use siloom_testkit::netlist::{add_lut, add_top_port, input_design};

fn compare(a: &Netlist, b: &Netlist) -> EquivalenceResult {
    ConeEquivOracle::default().check_combinational(a, b)
}

use siloom_physdb::{BelId, ChipDb, DelayPair, PackedDesign, PlacedRouted};
use siloom_sta::{SdcConstraints, StaEngine};
use siloom_testkit::arch::TestArch;

fn uniform_lut_arch() -> TestArch {
    TestArch::new("uniform-lut-test")
        .with_cell_delay(|kind, input, _| {
            DelayPair::uniform(match (kind, input) {
                ("DFF", "CLK") => 1600,
                _ => 800,
            })
        })
        .with_bel_accepts_cell(|bel_kind, kind| {
            (bel_kind == "LUT4" && matches!(kind, "LUT1" | "LUT2" | "LUT3" | "LUT4"))
                || bel_kind == kind
        })
}

fn place_all(db: &ChipDb, nl: &Netlist) -> PlacedRouted {
    let mut pr = PlacedRouted::default();
    let mut lut_bels = db.bels.iter().filter(|b| b.kind == "LUT4").map(|b| b.id);
    let mut dff_bels = db.bels.iter().filter(|b| b.kind == "DFF").map(|b| b.id);
    for cell in &nl.cells {
        let kind = nl.interner.resolve(cell.kind);
        let bel = if kind == "DFF" {
            dff_bels.next().expect("enough DFF BELs")
        } else {
            lut_bels.next().expect("enough LUT4 BELs")
        };
        pr.cell_to_bel.insert(cell.id, bel);
    }
    pr
}

#[test]
fn physical_lut_remapper_remaps_only_critical_cone_and_reduces_arrival() {
    let (mut nl, x) = input_design(8);
    let clk = nl.add_net("clk");
    add_top_port(&mut nl, "clk", PortDir::Input, &[clk]);

    // Launch flip-flop creates a late-arriving physical boundary signal (1600 ps).
    let late = nl.add_net("late");
    let launch = nl.add_cell("launch_late", "DFF");
    nl.connect(launch, "CLK", PortDir::Input, clk).unwrap();
    nl.connect(launch, "D", PortDir::Input, x[0]).unwrap();
    nl.connect(launch, "Q", PortDir::Output, late).unwrap();

    // Critical cone: 5-input AND with `late` buried at depth 2 (arrival = 3200 ps).
    let (_, c_l1) = add_lut(&mut nl, "c_l1", &[late, x[1]], "1000");
    let (_, c_l2) = add_lut(&mut nl, "c_l2", &[x[2], x[3], x[4]], "10000000");
    let (_, c_out) = add_lut(&mut nl, "c_out", &[c_l1, c_l2], "1000");
    let cap_crit = nl.add_cell("cap_crit", "DFF");
    let y_crit = nl.add_net("y_crit");
    nl.connect(cap_crit, "CLK", PortDir::Input, clk).unwrap();
    nl.connect(cap_crit, "D", PortDir::Input, c_out).unwrap();
    nl.connect(cap_crit, "Q", PortDir::Output, y_crit).unwrap();

    // Non-critical cone: 2-LUT cascade of 3 early inputs (arrival = 1600 ps).
    // If remapped, it would collapse into 1 LUT3, so preserving both LUTs proves
    // the non-critical cone was left untouched.
    let (nc_l1_id, nc_l1) = add_lut(&mut nl, "nc_l1", &[x[5], x[6]], "1000");
    let (nc_out_id, nc_out) = add_lut(&mut nl, "nc_out", &[nc_l1, x[7]], "1000");
    let cap_nc = nl.add_cell("cap_nc", "DFF");
    let y_nc = nl.add_net("y_nc");
    nl.connect(cap_nc, "CLK", PortDir::Input, clk).unwrap();
    nl.connect(cap_nc, "D", PortDir::Input, nc_out).unwrap();
    nl.connect(cap_nc, "Q", PortDir::Output, y_nc).unwrap();
    add_top_port(&mut nl, "y", PortDir::Output, &[y_crit, y_nc]);

    let db = ChipDb::mock_grid(4, 4);
    let sdc = SdcConstraints::parse_subset("create_clock -period 3.0 clk").unwrap();
    let before_packed = PackedDesign::from_netlist(nl.clone());
    let before_pr = place_all(&db, &before_packed.netlist);
    let before_report = StaEngine::default()
        .full_analyze(&db, &uniform_lut_arch(), &before_packed, &before_pr, &sdc)
        .unwrap();

    assert_eq!(before_report.driver_arrival_max[&c_out].0, 3200);
    assert_eq!(before_report.driver_arrival_max[&nc_out].0, 1600);
    assert!(before_report.net_criticality[&c_out] >= 700);
    assert!(
        before_report
            .net_criticality
            .get(&nc_out)
            .copied()
            .unwrap_or(0)
            < 700
    );

    let original = nl.clone();
    let nc_l1_before = original.cells[nc_l1_id].clone();
    let nc_out_before = original.cells[nc_out_id].clone();

    let changed = PhysicalLutRemapper::default()
        .remap_critical_cones(&mut nl, &before_report)
        .unwrap();
    assert!(changed);

    // Non-critical cone cells must be completely untouched.
    for expected in [&nc_l1_before, &nc_out_before] {
        let after = nl
            .cells
            .iter()
            .find(|c| c.hier_name == expected.hier_name)
            .expect("non-critical LUT preserved");
        let mut normalized = expected.clone();
        normalized.id = after.id;
        assert_eq!(after, &normalized);
    }

    // Re-run STA on the remapped netlist and verify strict arrival reduction.
    let after_packed = PackedDesign::from_netlist(nl.clone());
    let after_pr = place_all(&db, &after_packed.netlist);
    let after_report = StaEngine::default()
        .full_analyze(&db, &uniform_lut_arch(), &after_packed, &after_pr, &sdc)
        .unwrap();

    assert_eq!(after_report.driver_arrival_max[&c_out].0, 2400);
    assert!(after_report.driver_arrival_max[&c_out].0 < before_report.driver_arrival_max[&c_out].0);
    assert_eq!(after_report.driver_arrival_max[&nc_out].0, 1600);
    assert_eq!(compare(&original, &nl), EquivalenceResult::Verified);
}

#[test]
fn physical_lut_remapper_returns_false_when_no_net_meets_threshold() {
    let (mut nl, x) = input_design(4);
    let (_, ab) = add_lut(&mut nl, "ab", &[x[0], x[1]], "1000");
    let (_, y) = add_lut(&mut nl, "y", &[ab, x[2], x[3]], "10000000");
    add_top_port(&mut nl, "y", PortDir::Output, &[y]);

    let db = ChipDb::mock_grid(2, 2);
    let sdc = SdcConstraints::default();
    let packed = PackedDesign::from_netlist(nl.clone());
    let pr = place_all(&db, &packed.netlist);
    let mut report = StaEngine::default()
        .full_analyze(&db, &uniform_lut_arch(), &packed, &pr, &sdc)
        .unwrap();
    report.net_criticality.insert(ab, 300);
    report.net_criticality.insert(y, 500);

    let before = nl.clone();
    let changed = PhysicalLutRemapper::default()
        .with_threshold(700)
        .with_lut_delay_ps(800)
        .remap_critical_cones(&mut nl, &report)
        .unwrap();
    assert!(!changed);
    assert_eq!(nl.cells, before.cells);
    assert_eq!(nl.nets, before.nets);

    let err = PhysicalLutRemapper::default()
        .with_lut_delay_ps(-1)
        .remap_critical_cones(&mut nl, &report)
        .unwrap_err();
    assert!(err.to_string().contains("nonnegative"));
}

fn fast_i3_arch() -> TestArch {
    TestArch::new("fast-i3-test")
        .with_cell_delay(|kind, input, _| {
            DelayPair::uniform(match (kind, input) {
                ("DFF", "CLK") => 400,
                (_, "I0") => 600,
                (_, "I1") => 450,
                (_, "I2") => 300,
                (_, "I3") => 100,
                _ => 100,
            })
        })
        .with_bel_accepts_cell(|bel_kind, kind| {
            (bel_kind == "LUT4" && matches!(kind, "LUT2" | "LUT3" | "LUT4")) || bel_kind == kind
        })
}

#[test]
fn routed_aware_pin_swap_moves_late_routed_net_to_fastest_pin_and_improves_wns() {
    use siloom_physdb::archcheck;
    use siloom_route::{Criticality, RouteOptions, RouteTarget, RouterCtx};
    use siloom_sta::{SdcConstraints, StaEngine};

    let mut nl = Netlist::new("routed_pin_swap");
    let clk_gen = nl.add_cell("clk_gen", "LUT4");
    nl.cells[clk_gen]
        .params
        .insert("INIT".into(), "0xffff".into());
    nl.cells[clk_gen].attrs.insert("keep".into(), "1".into());
    let clk = nl.add_net("clk");
    for p in ["I0", "I1", "I2", "I3"] {
        nl.connect_signal(clk_gen, p, PortDir::Input, Signal::Const(ConstBit::Zero))
            .unwrap();
    }
    nl.connect(clk_gen, "F", PortDir::Output, clk).unwrap();

    // Four launch DFFs driving the 4 LUT inputs: identical pre-route arrival (400ps),
    // but placed at very different Manhattan distances so routed arrivals diverge sharply.
    let mut q_nets = Vec::new();
    let mut launch_dffs = Vec::new();
    for i in 0..4 {
        let dff = nl.add_cell(format!("launch_{i}"), "DFF");
        let q = nl.add_net(format!("q_{i}"));
        nl.connect(dff, "CLK", PortDir::Input, clk).unwrap();
        nl.connect_signal(dff, "D", PortDir::Input, Signal::Const(ConstBit::Zero))
            .unwrap();
        nl.connect(dff, "Q", PortDir::Output, q).unwrap();
        launch_dffs.push(dff);
        q_nets.push(q);
    }

    // Asymmetric 4-LUT: q_0 (far, late routed net) starts on slowest pin I0,
    // while q_3 (near, early routed net) starts on fastest pin I3.
    let (lut_id, lut_out) = add_lut(&mut nl, "u_lut", &q_nets, "0xb319");
    let cap = nl.add_cell("capture", "DFF");
    let y = nl.add_net("y");
    nl.connect(cap, "CLK", PortDir::Input, clk).unwrap();
    nl.connect(cap, "D", PortDir::Input, lut_out).unwrap();
    nl.connect(cap, "Q", PortDir::Output, y).unwrap();
    add_top_port(&mut nl, "y", PortDir::Output, &[y]);

    let db = ChipDb::mock_grid(6, 6);
    let bel_at = |kind: &str, gx: u16, gy: u16| -> BelId {
        db.bels
            .iter()
            .find(|b| b.kind == kind && b.coord.x == gx && b.coord.y == gy)
            .unwrap()
            .id
    };
    let mut pr = PlacedRouted::default();
    pr.cell_to_bel.insert(clk_gen, bel_at("LUT4", 2, 2));
    pr.cell_to_bel.insert(launch_dffs[0], bel_at("DFF", 0, 0)); // far -> late routed arrival
    pr.cell_to_bel.insert(launch_dffs[1], bel_at("DFF", 3, 3));
    pr.cell_to_bel.insert(launch_dffs[2], bel_at("DFF", 4, 4));
    pr.cell_to_bel.insert(launch_dffs[3], bel_at("DFF", 5, 5)); // same tile -> earliest routed arrival
    pr.cell_to_bel.insert(lut_id, bel_at("LUT4", 5, 5));
    pr.cell_to_bel.insert(cap, bel_at("DFF", 5, 4));

    let packed = PackedDesign::from_netlist(nl);
    let original_nl = packed.netlist.clone();
    let sdc = SdcConstraints::parse_subset("create_clock -period 1.5 clk").unwrap();
    let arch = fast_i3_arch();

    // Route the design so real wire delays create a large arrival skew.
    let mut router = RouterCtx::new(&db, &arch, 1);
    router
        .route(
            RouteTarget::new(&db, &arch, &packed),
            &mut pr,
            Criticality::NONE,
            RouteOptions::new(32),
        )
        .unwrap();
    archcheck(&db, &arch, &packed, &pr).unwrap();
    let mut bench = Workbench {
        target: Target {
            view: &db,
            arch: &arch,
            sdc: &sdc,
        },
        router: &mut router,
        internal_errors: Vec::new(),
    };
    let mut design = TimedDesign::new(bench.target, packed, pr).unwrap();
    let before = design.report.clone();
    let swapper = PhysicalPinSwapper::default();
    let saved = |d: &TimedDesign| {
        let nl = &d.packed.netlist;
        (nl.cells.clone(), nl.nets.clone(), d.pr.net_pips.clone())
    };

    // A pass whose swaps win one by one can still lose as a whole.
    let original = saved(&design);
    let rejected = design.try_pass(
        |design| swapper.refine(&mut bench, design),
        |&swaps, _, _, _| {
            assert!(swaps >= Some(1), "expected at least one accepted swap");
            false
        },
    );
    assert!(rejected.is_none());
    assert_eq!(saved(&design), original);
    assert_eq!(design.report, before);

    assert!(swapper.refine(&mut bench, &mut design) >= Some(1));
    archcheck(&db, &arch, &design.packed, &design.pr).unwrap();
    let after = StaEngine::default()
        .full_analyze(&db, &arch, &design.packed, &design.pr, &sdc)
        .unwrap();
    assert_eq!(design.report, after);

    // Late-arriving far net `q_0` must now be assigned to fastest LUT pin `I3`.
    let nl = &design.packed.netlist;
    let i3_sig = nl.cells[lut_id]
        .ports
        .iter()
        .find(|p| nl.interner.resolve(p.port) == "I3")
        .unwrap()
        .signal;
    assert_eq!(i3_sig, Signal::Net(q_nets[0]));

    // Undoing the winning swap would put the late signal back on a slow
    // input. Reject it and check the LUT, backlinks and exact routed design.
    let accepted = saved(&design);
    let reverse = LutSwapCandidate {
        cell_id: lut_id,
        out_crit: 1000,
        gain_ps: 0,
        init_key: "INIT",
        width: 16,
        table: u64::from_str_radix(&nl.cells[lut_id].params["INIT"], 2).unwrap(),
        swaps: vec![(3, 0)],
    };
    assert_eq!(try_routed_swaps(&mut bench, &mut design, &[reverse]), None);
    assert_eq!(saved(&design), accepted);
    assert_eq!(bench.internal_errors, Vec::<String>::new());

    // Truth-table permutation must be formally equivalent to the original netlist.
    assert_eq!(
        ConeEquivOracle::default().check_combinational(&original_nl, &design.packed.netlist),
        EquivalenceResult::Verified
    );

    // WNS and Fmax must strictly improve!
    assert!(
        after.wns_ps > before.wns_ps,
        "expected WNS to improve: before={}ps after={}ps",
        before.wns_ps,
        after.wns_ps
    );
    assert!(
        after.worst_reg_period_ps < before.worst_reg_period_ps,
        "expected period to decrease: before={}ps after={}ps",
        before.worst_reg_period_ps,
        after.worst_reg_period_ps
    );
    assert!(
        after.reg_to_reg_fmax_mhz > before.reg_to_reg_fmax_mhz,
        "expected Fmax to increase: before={}MHz after={}MHz",
        before.reg_to_reg_fmax_mhz,
        after.reg_to_reg_fmax_mhz
    );
}

#[test]
fn parse_lut_partial_rejects_ambiguous_short_binary_and_preroute_preserves_promoted_lut4() {
    // Ambiguous 4-char "1010" on LUT4 must be rejected (gowin_pack repeats short binary).
    let mut amb = Netlist::new("amb");
    let a = amb.add_net("a");
    let b = amb.add_net("b");
    let out = amb.add_net("out");
    let l_amb = amb.add_cell("l", "LUT4");
    amb.cells[l_amb].params.insert("INIT".into(), "1010".into());
    amb.connect(l_amb, "I2", PortDir::Input, a).unwrap();
    amb.connect(l_amb, "I3", PortDir::Input, b).unwrap();
    amb.connect(l_amb, "F", PortDir::Output, out).unwrap();
    let lib = TechLibrary::generic();
    assert!(siloom_synth::parse_lut_partial(&amb, &amb.cells[l_amb], &lib).is_err());

    // Real packer-promoted LUT2 (F = I2 & !I3) -> LUT4 with disconnected I0/I1:
    // truth table is independent of I0/I1: bits 4..7 = 1 (`0000_0000_1111_0000`).
    let db = ChipDb::mock_grid(8, 1);
    let mut nl = Netlist::new("promoted_preroute");
    let n_far = nl.add_net("n_far");
    let n_near = nl.add_net("n_near");
    let n_out = nl.add_net("n_out");
    let d_far = nl.add_cell("d_far", "DFF");
    let d_near = nl.add_cell("d_near", "DFF");
    let lut = nl.add_cell("lut", "LUT4");
    nl.cells[lut]
        .params
        .insert("INIT".into(), "0000000011110000".into());
    nl.connect(d_far, "Q", PortDir::Output, n_far).unwrap();
    nl.connect(d_near, "Q", PortDir::Output, n_near).unwrap();
    // Put the far (late) net on slower I2, near net on faster I3.
    nl.connect(lut, "I2", PortDir::Input, n_far).unwrap();
    nl.connect(lut, "I3", PortDir::Input, n_near).unwrap();
    nl.connect(lut, "F", PortDir::Output, n_out).unwrap();

    let bel_at = |kind: &str, x: u16| {
        db.bels
            .iter()
            .find(|b| b.kind == kind && b.coord.x == x)
            .unwrap()
            .id
    };
    let mut pr = PlacedRouted::default();
    pr.cell_to_bel.insert(d_far, bel_at("DFF", 0));
    pr.cell_to_bel.insert(d_near, bel_at("DFF", 7));
    pr.cell_to_bel.insert(lut, bel_at("LUT4", 7));
    let mut packed = PackedDesign::from_netlist(nl);

    let swaps = PhysicalPinSwapper::with_library(lib.clone()).assign_pins_preroute(
        &db,
        &fast_i3_arch(),
        &mut packed,
        &pr,
    );
    assert_eq!(swaps, 1);
    // Late net `n_far` must move onto fastest pin `I3`, and INIT must permute
    // `I2 & !I3` -> `!I2 & I3` (bits 8..11 = 1 -> `0000111100000000`).
    let i3 = packed.netlist.cells[lut]
        .ports
        .iter()
        .find(|p| packed.netlist.interner.resolve(p.port) == "I3")
        .unwrap()
        .signal;
    assert_eq!(i3, Signal::Net(n_far));
    assert_eq!(packed.netlist.cells[lut].params["INIT"], "0000111100000000");
}

#[test]
fn apply_chosen_pin_moves_preserves_truth_table_across_full_4pin_cycle() {
    let (mut nl, x) = input_design(4);
    let (cid, y) = add_lut(&mut nl, "u0", &x, "1010110001100011");
    add_top_port(&mut nl, "y", PortDir::Output, &[y]);
    let orig = nl.clone();

    let mut packed = siloom_physdb::PackedDesign::from_netlist(nl);
    let mut moves = std::collections::BTreeMap::new();
    for (old, new) in [("I0", "I1"), ("I1", "I2"), ("I2", "I3"), ("I3", "I0")] {
        let key = packed.netlist.pin_key(cid, old).unwrap();
        moves.insert(key, new.to_owned());
    }

    let applied = PhysicalPinSwapper::default().apply_chosen_pin_moves(&mut packed, &moves);
    assert_eq!(applied, 4);
    assert_eq!(compare(&orig, &packed.netlist), EquivalenceResult::Verified);
}

/// A pin move can make an SDC pin selector match nothing. STA reports that
/// (correctly) as `UnmatchedConstraint`; refinement must treat it as an
/// ordinary candidate rejection, not as an internal error.
#[test]
fn pin_move_that_breaks_an_sdc_pin_selector_is_a_candidate_rejection() {
    let (mut nl, x) = input_design(3);
    let lut = nl.add_cell("u0", "LUT4");
    nl.cells[lut]
        .params
        .insert("INIT".into(), "0110100110010110".into());
    for (i, &net) in x.iter().enumerate() {
        nl.connect(lut, &format!("I{i}"), PortDir::Input, net)
            .unwrap();
    }
    let y = nl.add_net("y");
    nl.connect(lut, "F", PortDir::Output, y).unwrap();
    add_top_port(&mut nl, "y", PortDir::Output, &[y]);

    let db = ChipDb::mock_grid(4, 4);
    let arch = siloom_physdb::MockArch;
    let pr = PlacedRouted::default();
    let sdc = SdcConstraints::parse_subset("set_false_path -to [get_pins u0/I0]").unwrap();
    let mut packed = PackedDesign::from_netlist(nl);
    StaEngine::default()
        .full_analyze(&db, &arch, &packed, &pr, &sdc)
        .expect("selector matches before the move");

    let mut moves = std::collections::BTreeMap::new();
    moves.insert(packed.netlist.pin_key(lut, "I0").unwrap(), "I3".to_owned());
    assert_eq!(
        PhysicalPinSwapper::default().apply_chosen_pin_moves(&mut packed, &moves),
        1
    );
    let err = StaEngine::default()
        .full_analyze(&db, &arch, &packed, &pr, &sdc)
        .expect_err("`u0/I0` no longer exists after the move");
    assert!(
        crate::sta_rejects_candidate(&err),
        "candidate-specific SDC failure classified as a bug: {err}"
    );
}

#[test]
fn swap_table_permutes_six_input_tables() {
    const I0: u64 = 0xaaaa_aaaa_aaaa_aaaa;
    const I5: u64 = 0xffff_ffff_0000_0000;
    assert_eq!(swap_table(I5, 64, 0, 5), I0);
    assert_eq!(swap_table(I0, 64, 0, 5), I5);
    let table = 0xdead_beef_cafe_babe_u64;
    let swapped = swap_table(table, 64, 1, 4);
    assert_ne!(swapped, table);
    assert_eq!(swap_table(swapped, 64, 1, 4), table);
    // Four-input tables only use the low 16 rows.
    assert_eq!(swap_table(0xaaaa, 16, 0, 3), 0xff00);
}

#[test]
fn routed_timing_improved_optimizes_primary_wns_with_async_crossing() {
    use siloom_sta::ClockDomainTiming;

    let mut prev = TimingReport {
        wns_ps: -7857,
        fixable_wns_ps: -270,
        same_clock_wns_ps: -270,
        same_clock_tns_ps: -1500,
        whs_ps: 307,
        fmax_mhz: 81,
        reg_to_reg_fmax_mhz: 81,
        worst_reg_period_ps: 12288,
        clock_domains: BTreeMap::new(),
        unconstrained_endpoints: 0,
        unmatched_clocks: Vec::new(),
        derived_clocks: BTreeMap::new(),
        estimated_timing_arcs: 0,
        bus_skew: BTreeMap::new(),
        driver_arrival_max: BTreeMap::new(),
        sink_arrival_max: BTreeMap::new(),
        sink_arrival_min: BTreeMap::new(),
        sink_slack_ps: BTreeMap::new(),
        sink_criticality: BTreeMap::new(),
        net_criticality: BTreeMap::new(),
    };
    prev.clock_domains.insert(
        "clk".into(),
        ClockDomainTiming {
            target_period_ps: 8333,
            worst_period_ps: 8603,
            fmax_mhz: 116,
            wns_ps: -270,
            tns_ps: -1500,
            endpoints: 10,
        },
    );
    prev.clock_domains.insert(
        "spi_clk".into(),
        ClockDomainTiming {
            target_period_ps: 14285,
            worst_period_ps: 12288,
            fmax_mhz: 81,
            wns_ps: 1400,
            tns_ps: 0,
            endpoints: 10,
        },
    );

    // Improving `clk` WNS must be accepted even when raw `wns_ps` (unfixable
    // async crossing) and `worst_reg_period_ps` (`spi_clk`) stay unchanged.
    let mut improved = prev.clone();
    improved.fixable_wns_ps = -150;
    improved.same_clock_wns_ps = -150;
    improved.same_clock_tns_ps = -900;
    improved.clock_domains.get_mut("clk").unwrap().wns_ps = -150;
    assert!(routed_timing_improved(&improved, &prev));

    // Never accept a pin swap that introduces a hold violation.
    let mut hold_broken = improved;
    hold_broken.whs_ps = -50;
    assert!(!routed_timing_improved(&hold_broken, &prev));

    // When raw `wns_ps` was strict-clean (>= 0), never break it.
    let mut strict_base = prev.clone();
    strict_base.wns_ps = 10;
    strict_base.fixable_wns_ps = 100;
    strict_base.same_clock_wns_ps = 100;
    strict_base.same_clock_tns_ps = 0;
    strict_base.clock_domains.get_mut("clk").unwrap().wns_ps = 100;
    let mut strict_broken = strict_base.clone();
    strict_broken.wns_ps = -10;
    strict_broken.fixable_wns_ps = 200;
    strict_broken.same_clock_wns_ps = 200;
    strict_broken.clock_domains.get_mut("clk").unwrap().wns_ps = 200;
    assert!(!routed_timing_improved(&strict_broken, &strict_base));
}
