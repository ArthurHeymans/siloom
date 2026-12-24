use super::*;
use proptest::strategy::Strategy;
use siloom_ir::{CellId, Netlist};
use siloom_physdb::BelId;

const TWO_CLOCKS: &str = "create_clock -period 1.0 clk_fast\ncreate_clock -period 10.0 clk_slow";

#[test]
fn occupied_move_is_rejected_and_swap_rollback_is_exact() {
    let mut state = PhysState::new(2, 4);
    state.place_cell_permanent(CellId(0), BelId(0)).unwrap();
    state.place_cell_permanent(CellId(1), BelId(1)).unwrap();

    let err = state.place_cell_permanent(CellId(0), BelId(1)).unwrap_err();
    assert!(matches!(err, PlaceError::BelOccupied { .. }));

    let snap_c = state.cell_to_bel().to_vec();
    let snap_b = state.bel_to_cell().to_vec();

    let mut j = UndoJournal::default();
    state.swap_cells(CellId(0), CellId(1), &mut j).unwrap();
    state.place_cell(CellId(0), BelId(3), &mut j).unwrap();
    state.rollback(&mut j);

    assert_eq!(state.cell_to_bel(), snap_c.as_slice());
    assert_eq!(state.bel_to_cell(), snap_b.as_slice());
    assert!(state.check_bijection());
}

#[test]
fn analytical_placer_reduces_hpwl_and_passes_archcheck() {
    use siloom_ir::PortDir;
    use siloom_physdb::{ChipDb, MockArch};

    let db = ChipDb::mock_grid(8, 8);
    let arch = MockArch;
    let mut nl = Netlist::new("analyt");
    let n0 = nl.add_net("n0");
    let n1 = nl.add_net("n1");
    let n2 = nl.add_net("n2");
    let io_in = nl.add_cell("io_in", "IOB");
    let lut0 = nl.add_cell("lut0", "LUT4");
    let lut1 = nl.add_cell("lut1", "LUT4");
    let io_out = nl.add_cell("io_out", "IOB");
    nl.connect(io_in, "O", PortDir::Output, n0).unwrap();
    nl.connect(lut0, "I0", PortDir::Input, n0).unwrap();
    nl.connect(lut0, "F", PortDir::Output, n1).unwrap();
    nl.connect(lut1, "I0", PortDir::Input, n1).unwrap();
    nl.connect(lut1, "F", PortDir::Output, n2).unwrap();
    nl.connect(io_out, "I", PortDir::Input, n2).unwrap();

    // Lock IO_IN and IO_OUT at opposite far corner (7, 7) / (7, 6) so BaselinePlacer at (0,0) has high HPWL!
    let mut packed = PackedDesign::from_netlist(nl);
    let iobs: Vec<BelId> = db
        .bels
        .iter()
        .filter(|b| b.kind == "IOB" && b.coord.x == 7)
        .map(|b| b.id)
        .collect();
    packed.fixed_bels.insert(io_in, iobs[0]);
    packed.fixed_bels.insert(io_out, iobs[1]);

    let base = BaselinePlacer.place(&db, &arch, &packed, 1).unwrap();
    let analyt = AnalyticalPlacer::default()
        .place(&db, &arch, &packed, 1)
        .unwrap();
    assert!(
        analyt.hpwl(&db, &packed.netlist) < base.hpwl(&db, &packed.netlist),
        "AnalyticalPlacer ({}) should beat BaselinePlacer ({})",
        analyt.hpwl(&db, &packed.netlist),
        base.hpwl(&db, &packed.netlist)
    );
    assert_eq!(analyt.cell_to_bel()[io_in.0 as usize], Some(iobs[0]));
    assert_eq!(analyt.cell_to_bel()[io_out.0 as usize], Some(iobs[1]));
    arch.check_placement_legality(&db, &packed, &analyt.to_placed_routed().cell_to_bel)
        .unwrap();
}

#[test]
fn cluster_placement_selects_locked_member_when_multiple_compatible_bels_share_loc() {
    use siloom_physdb::{BelInfo, ChipDb, DeviceMeta, MockArch, RelativeCluster, TileCoord};
    use std::collections::BTreeMap;

    // Synthetic device with 1 LUT4 at (0,0,z=0) and TWO compatible DFF BELs at (0,0,z=1).
    let db = ChipDb {
        meta: DeviceMeta {
            family: "mock".into(),
            part: "MULTI_BEL".into(),
            package: "pkg".into(),
            speed_grade: "1".into(),
            source_version: "test".into(),
            width: 1,
            height: 1,
        },
        bels: vec![
            BelInfo {
                id: BelId(0),
                name: "LUT0".into(),
                kind: "LUT4".into(),
                coord: TileCoord { x: 0, y: 0 },
                z: 0,
                pins: BTreeMap::new(),
            },
            BelInfo {
                id: BelId(1),
                name: "DFF0_A".into(),
                kind: "DFF".into(),
                coord: TileCoord { x: 0, y: 0 },
                z: 1,
                pins: BTreeMap::new(),
            },
            BelInfo {
                id: BelId(2),
                name: "DFF0_B".into(),
                kind: "DFF".into(),
                coord: TileCoord { x: 0, y: 0 },
                z: 1,
                pins: BTreeMap::new(),
            },
        ],
        wires: vec![],
        pips: vec![],
    };
    let arch = MockArch;
    let mut nl = Netlist::new("multi_bel_cluster");
    let root = nl.add_cell("u_lut", "LUT4");
    let member = nl.add_cell("u_dff", "DFF");
    let mut packed = PackedDesign::from_netlist(nl);
    // Lock the member to the SECOND compatible BEL at (0,0,z=1).
    packed.fixed_bels.insert(member, BelId(2));
    packed.clusters.push(RelativeCluster {
        root,
        require_root_z: None,
        members: vec![(member, 0, 0, 1)],
    });

    let state = AnalyticalPlacer::default()
        .place(&db, &arch, &packed, 1)
        .unwrap();
    assert_eq!(state.bel_of(root), Some(BelId(0)));
    assert_eq!(state.bel_of(member), Some(BelId(2)));
}

/// Two crossing chains of `LUT4 + DFF` clusters between four fixed IOBs on
/// a 12x12 mock grid: legalization alone strands clusters in placement order.
fn crossing_cluster_chains() -> (siloom_physdb::ChipDb, PackedDesign) {
    use siloom_ir::PortDir;
    use siloom_physdb::{ChipDb, RelativeCluster};
    let db = ChipDb::mock_grid(12, 12);
    let mut nl = Netlist::new("chains");
    let mut packed_clusters = Vec::new();
    let mut fixed = Vec::new();
    let iob = |x: u16, y: u16| {
        db.bels
            .iter()
            .find(|b| b.kind == "IOB" && b.coord.x == x && b.coord.y == y)
            .unwrap()
            .id
    };
    for (k, (src, dst)) in [((0, 0), (11, 11)), ((11, 0), (0, 11))]
        .into_iter()
        .enumerate()
    {
        let io_in = nl.add_cell(format!("in{k}"), "IOB");
        let mut prev = nl.add_net(format!("c{k}_n0"));
        nl.connect(io_in, "O", PortDir::Output, prev).unwrap();
        for i in 0..8 {
            let lut = nl.add_cell(format!("c{k}_lut{i}"), "LUT4");
            let ff = nl.add_cell(format!("c{k}_ff{i}"), "DFF");
            let f = nl.add_net(format!("c{k}_f{i}"));
            let q = nl.add_net(format!("c{k}_q{i}"));
            nl.connect(lut, "I0", PortDir::Input, prev).unwrap();
            nl.connect(lut, "F", PortDir::Output, f).unwrap();
            nl.connect(ff, "D", PortDir::Input, f).unwrap();
            nl.connect(ff, "Q", PortDir::Output, q).unwrap();
            packed_clusters.push(RelativeCluster {
                root: lut,
                require_root_z: Some(0),
                members: vec![(ff, 0, 0, 2)],
            });
            prev = q;
        }
        let io_out = nl.add_cell(format!("out{k}"), "IOB");
        nl.connect(io_out, "I", PortDir::Input, prev).unwrap();
        fixed.push((io_in, iob(src.0, src.1)));
        fixed.push((io_out, iob(dst.0, dst.1)));
    }
    let mut packed = PackedDesign::from_netlist(nl);
    packed.clusters = packed_clusters;
    packed.fixed_bels = fixed.into_iter().collect();
    (db, packed)
}

#[test]
fn unit_annealing_and_relocation_are_deterministic_legal_and_reduce_hpwl() {
    use siloom_physdb::MockArch;
    let (db, packed) = crossing_cluster_chains();
    let arch = MockArch;
    let unrefined = AnalyticalPlacer {
        iterations: 0,
        refine_passes: 0,
        anneal_moves_per_unit: 0,
    }
    .place(&db, &arch, &packed, 1)
    .unwrap();
    let a = AnalyticalPlacer::default()
        .place(&db, &arch, &packed, 1)
        .unwrap();
    let b = AnalyticalPlacer::default()
        .place(&db, &arch, &packed, 1)
        .unwrap();
    assert_eq!(
        a.cell_to_bel(),
        b.cell_to_bel(),
        "same seed must be bit-exact"
    );

    let (h0, h1) = (
        unrefined.hpwl(&db, &packed.netlist),
        a.hpwl(&db, &packed.netlist),
    );
    assert!(h1 < h0, "refined HPWL {h1} should beat legalized-only {h0}");

    // Fixed BELs stay put and every cluster keeps its exact relative geometry.
    for (&c, &bel) in &packed.fixed_bels {
        assert_eq!(a.cell_to_bel()[c.0 as usize], Some(bel));
    }
    for cl in &packed.clusters {
        let root = db.bels[a.cell_to_bel()[cl.root.0 as usize].unwrap().0 as usize].clone();
        assert_eq!(root.z, 0);
        for &(m, dx, dy, dz) in &cl.members {
            let mb = &db.bels[a.cell_to_bel()[m.0 as usize].unwrap().0 as usize];
            assert_eq!(
                i32::from(mb.coord.x),
                i32::from(root.coord.x) + i32::from(dx)
            );
            assert_eq!(
                i32::from(mb.coord.y),
                i32::from(root.coord.y) + i32::from(dy)
            );
            assert_eq!(i32::from(mb.z), i32::from(root.z) + i32::from(dz));
        }
    }
    // No two cells share a BEL.
    let mut bels: Vec<_> = a.cell_to_bel().iter().flatten().collect();
    let n = bels.len();
    bels.sort();
    bels.dedup();
    assert_eq!(bels.len(), n);
}

#[test]
fn anneal_untangles_units_on_a_grid_with_no_free_bel() {
    use crate::{global::SteeringNets, refine::RelocCtx};
    use siloom_ir::PortDir;
    use siloom_physdb::{ChipDb, MockArch, RelativeCluster};

    for cluster_swap in [false, true] {
        let mut db = ChipDb::mock_grid(4, 1);
        db.bels.retain(|b| {
            (b.kind == "LUT4" && b.z == 0)
                || (cluster_swap && matches!(b.coord.x, 1 | 2) && b.kind == "DFF" && b.z == 2)
        });
        for (i, b) in db.bels.iter_mut().enumerate() {
            b.id = BelId(i as u32);
        }
        let bel = |x, z| {
            db.bels
                .iter()
                .find(|b| b.coord.x == x && b.z == z)
                .unwrap()
                .id
        };
        let mut nl = Netlist::new("dense-swap");
        let left = nl.add_cell("left", "LUT4");
        let right = nl.add_cell("right", "LUT4");
        let a = nl.add_cell("a", "LUT4");
        let b = nl.add_cell("b", "LUT4");
        for (name, source, sink) in [("left-a", left, a), ("right-b", right, b)] {
            let n = nl.add_net(name);
            nl.connect(source, "F", PortDir::Output, n).unwrap();
            nl.connect(sink, "I0", PortDir::Input, n).unwrap();
        }
        let mut clusters = Vec::new();
        let mut assignments = vec![
            (left, bel(0, 0)),
            (right, bel(3, 0)),
            (a, bel(2, 0)),
            (b, bel(1, 0)),
        ];
        if cluster_swap {
            for (name, root, x) in [("a_member", a, 2), ("b_member", b, 1)] {
                let m = nl.add_cell(name, "DFF");
                assignments.push((m, bel(x, 2)));
                clusters.push(RelativeCluster {
                    root,
                    require_root_z: Some(0),
                    members: vec![(m, 0, 0, 2)],
                });
            }
        }
        let mut packed = PackedDesign::from_netlist(nl);
        packed
            .fixed_bels
            .extend([(left, bel(0, 0)), (right, bel(3, 0))]);
        packed.clusters = clusters;
        let mut state = PhysState::new(packed.netlist.cells.len(), db.bels.len());
        for (c, b) in assignments {
            state.place_cell_permanent(c, b).unwrap();
        }
        assert!(state.bel_to_cell().iter().all(Option::is_some));
        assert_eq!(state.hpwl(&db, &packed.netlist), 4);
        let ctx = PlacementCtx::new(&db, &MockArch, &packed);
        let nets = SteeringNets::new(&MockArch, &packed.netlist, &BTreeMap::new());
        let delay = siloom_physdb::DelayTable::build(ctx.db, ctx.arch);
        let reloc = crate::refine::RelocData::new(&ctx, &nets, &delay);
        // No post-anneal refinement: only an SA swap can improve this fixture.
        RelocCtx::new(&ctx, &nets, &reloc, &delay)
            .run(&mut state, 64, 0, 3, None, &BTreeMap::new())
            .unwrap();
        assert_eq!(state.hpwl(&db, &packed.netlist), 2);
        assert_eq!(state.bel_of(a), Some(bel(1, 0)));
        assert_eq!(state.bel_of(b), Some(bel(2, 0)));
        for cl in &packed.clusters {
            let x = db.bel_coord(state.bel_of(cl.root).unwrap()).unwrap().x;
            assert_eq!(state.bel_of(cl.members[0].0), Some(bel(x, 2)));
        }
    }
}

#[test]
fn global_spreading_distributes_an_overfull_center_by_tile_capacity() {
    use crate::global::{SCALE, SteeringNets, relax};
    use siloom_ir::PortDir;
    use siloom_physdb::{ChipDb, MockArch};
    let db = ChipDb::mock_grid(4, 4);
    let mut nl = Netlist::new("dense-center");
    let n = nl.add_net("shared");
    for i in 0..32 {
        let c = nl.add_cell(format!("lut{i}"), "LUT4");
        if i == 0 {
            nl.connect(c, "F", PortDir::Output, n).unwrap();
        } else {
            nl.connect(c, "I0", PortDir::Input, n).unwrap();
        }
    }
    let packed = PackedDesign::from_netlist(nl);
    let ctx = PlacementCtx::new(&db, &MockArch, &packed);
    let nets = SteeringNets::new(&MockArch, &packed.netlist, &BTreeMap::new());
    assert_eq!(nets.nets.len(), 1, "32-pin ordinary net must still steer");
    let positions = relax(&ctx, &nets, 30, None, 1, None, None);
    let mut bins = BTreeMap::new();
    for (x, y) in positions {
        *bins
            .entry(((x + SCALE / 2) / SCALE, (y + SCALE / 2) / SCALE))
            .or_insert(0) += 1;
    }
    assert_eq!(bins.len(), 16);
    assert!(bins.values().all(|&n| n == 2));
}

#[test]
fn steering_excludes_globals_and_preserves_fractional_criticality() {
    use crate::global::SteeringNets;
    use siloom_ir::PortDir;
    use siloom_physdb::MockArch;
    let mut nl = Netlist::new("steering-nets");
    let ordinary = nl.add_net("ordinary");
    let fanout = nl.add_net("high_fanout");
    let enable = nl.add_net("bank_enable");
    let constant = nl.add_net("constant");
    let clock = nl.add_net("implicit_clock");
    let explicit_clock = nl.add_net("explicit_clock");
    nl.nets[explicit_clock].is_clock = true;
    let source = nl.add_cell("source", "LUT4");
    let vcc = nl.add_cell("vcc", "VCC");
    for (net, driver, port) in [
        (ordinary, source, "O0"),
        (fanout, source, "O1"),
        (enable, source, "O4"),
        (constant, vcc, "V"),
        (clock, source, "O2"),
        (explicit_clock, source, "O3"),
    ] {
        nl.connect(driver, port, PortDir::Output, net).unwrap();
    }
    let ff = nl.add_cell("ff", "DFF");
    nl.connect(ff, "CLK", PortDir::Input, clock).unwrap();
    for i in 0..256 {
        let lut = nl.add_cell(format!("lut{i}"), "LUT4");
        nl.connect(lut, "I0", PortDir::Input, fanout).unwrap();
        let reg = nl.add_cell(format!("reg{i}"), "DFF");
        nl.connect(reg, "CE", PortDir::Input, enable).unwrap();
        if i == 0 {
            nl.connect(lut, "I1", PortDir::Input, ordinary).unwrap();
            nl.connect(lut, "I2", PortDir::Input, constant).unwrap();
            nl.connect(lut, "I3", PortDir::Input, explicit_clock)
                .unwrap();
        }
    }
    let nets = SteeringNets::new(&MockArch, &nl, &BTreeMap::from([(ordinary, 1)]));
    assert_eq!(nets.nets.len(), 2);
    assert_eq!(nets.nets[0].weight, 1001);
    assert_eq!(nets.nets[1].id, enable);
    assert_eq!(nets.nets[1].pins.len(), 257);
    // Adding a combinational load makes this a mixed-use global again.
    let tap = nl.add_cell("tap", "LUT4");
    nl.connect(tap, "I0", PortDir::Input, enable).unwrap();
    assert_eq!(
        SteeringNets::new(&MockArch, &nl, &BTreeMap::new())
            .nets
            .len(),
        1
    );
    assert!(nets.by_cell[ff.0 as usize].is_empty());
    assert!(nets.by_cell[vcc.0 as usize].is_empty());
}

#[test]
fn global_and_refinement_favor_a_critical_net_deterministically() {
    use siloom_ir::PortDir;
    use siloom_physdb::{ChipDb, MockArch};
    let db = ChipDb::mock_grid(9, 1);
    let mut nl = Netlist::new("weighted");
    let a = nl.add_cell("a", "IOB");
    let b = nl.add_cell("b", "IOB");
    let mov = nl.add_cell("lut", "LUT4");
    let critical = nl.add_net("critical");
    let ordinary = nl.add_net("ordinary");
    nl.connect(a, "O", PortDir::Output, critical).unwrap();
    nl.connect(mov, "I0", PortDir::Input, critical).unwrap();
    nl.connect(b, "O", PortDir::Output, ordinary).unwrap();
    nl.connect(mov, "I1", PortDir::Input, ordinary).unwrap();
    let mut packed = PackedDesign::from_netlist(nl);
    for (cell, x) in [(a, 8), (b, 0)] {
        packed.fixed_bels.insert(
            cell,
            db.bels
                .iter()
                .find(|bel| bel.coord.x == x && bel.kind == "IOB")
                .unwrap()
                .id,
        );
    }
    let coords = |s: &PhysState| {
        db.bel_coord(s.cell_to_bel()[mov.0 as usize].unwrap())
            .unwrap()
            .x
    };
    let weights = BTreeMap::from([(critical, 1000)]);
    let global_only = AnalyticalPlacer {
        refine_passes: 0,
        anneal_moves_per_unit: 0,
        ..AnalyticalPlacer::default()
    };
    assert_eq!(
        coords(&global_only.place(&db, &MockArch, &packed, 1).unwrap()),
        4
    );
    // Also test refinement in isolation: no force iterations to favor a side.
    let refine_only = AnalyticalPlacer {
        iterations: 0,
        ..AnalyticalPlacer::default()
    };
    for placer in [global_only, refine_only, AnalyticalPlacer::default()] {
        let s = placer
            .place_with_net_weights(&db, &MockArch, &packed, 1, &weights)
            .unwrap();
        let repeat = placer
            .place_with_net_weights(&db, &MockArch, &packed, 1, &weights)
            .unwrap();
        let x = coords(&s);
        assert!(
            8 - x < x,
            "critical HPWL {} should be less than ordinary HPWL {x}",
            8 - x
        );
        assert_eq!(s.cell_to_bel(), repeat.cell_to_bel());
    }
}

#[test]
fn multi_clock_placement_timing_prioritizes_tighter_failing_domain() {
    use siloom_ir::PortDir;
    use siloom_physdb::{ChipDb, MockArch};

    let db = ChipDb::mock_grid(4, 2);
    let mut nl = Netlist::new("multi_clk");
    let clk_fast = nl.add_net("clk_fast");
    let clk_slow = nl.add_net("clk_slow");
    let f_q = nl.add_net("f_q");
    let f_l = nl.add_net("f_l");
    let s_q = nl.add_net("s_q");
    let s_l1 = nl.add_net("s_l1");
    let s_l2 = nl.add_net("s_l2");

    // Fast clock domain (period 1000 ps): 1 LUT path
    let f0 = nl.add_cell("f0", "DFF");
    let fl = nl.add_cell("fl", "LUT4");
    let f1 = nl.add_cell("f1", "DFF");
    nl.connect(f0, "CLK", PortDir::Input, clk_fast).unwrap();
    nl.connect(f0, "Q", PortDir::Output, f_q).unwrap();
    nl.connect(fl, "I0", PortDir::Input, f_q).unwrap();
    nl.connect(fl, "F", PortDir::Output, f_l).unwrap();
    nl.connect(f1, "CLK", PortDir::Input, clk_fast).unwrap();
    nl.connect(f1, "D", PortDir::Input, f_l).unwrap();

    // Slow clock domain (period 10000 ps): 2 LUT path (longer raw delay, but passing!)
    let s0 = nl.add_cell("s0", "DFF");
    let sl1 = nl.add_cell("sl1", "LUT4");
    let sl2 = nl.add_cell("sl2", "LUT4");
    let s1 = nl.add_cell("s1", "DFF");
    nl.connect(s0, "CLK", PortDir::Input, clk_slow).unwrap();
    nl.connect(s0, "Q", PortDir::Output, s_q).unwrap();
    nl.connect(sl1, "I0", PortDir::Input, s_q).unwrap();
    nl.connect(sl1, "F", PortDir::Output, s_l1).unwrap();
    nl.connect(sl2, "I0", PortDir::Input, s_l1).unwrap();
    nl.connect(sl2, "F", PortDir::Output, s_l2).unwrap();
    nl.connect(s1, "CLK", PortDir::Input, clk_slow).unwrap();
    nl.connect(s1, "D", PortDir::Input, s_l2).unwrap();

    let packed = PackedDesign::from_netlist(nl);
    let sdc = SdcConstraints::parse_subset(TWO_CLOCKS).unwrap();

    let state = AnalyticalPlacer::default()
        .place_with_options(&db, &MockArch, &packed, 1, &BTreeMap::new(), &sdc)
        .unwrap();
    let crits = placement_net_criticality(&db, &MockArch, &packed, &state, &sdc);
    assert_eq!(
        crits[&f_l], 1000,
        "tighter fast clock path must be crit=1000"
    );
    assert!(
        crits.get(&s_l2).copied().unwrap_or(0) < crits[&f_l],
        "passing slow clock path must rank below failing fast clock path"
    );
}

#[test]
fn multi_clock_fast_to_slow_launch_uses_tighter_period() {
    use siloom_ir::PortDir;
    use siloom_physdb::{ChipDb, MockArch};

    let db = ChipDb::mock_grid(4, 2);
    let mut nl = Netlist::new("fast_to_slow");
    let clk_fast = nl.add_net("clk_fast");
    let clk_slow = nl.add_net("clk_slow");
    let x_q = nl.add_net("x_q");
    let x_l = nl.add_net("x_l");
    let s_q = nl.add_net("s_q");
    let s_l1 = nl.add_net("s_l1");
    let s_l2 = nl.add_net("s_l2");

    // Cross-clock path: launched on fast clock (1000 ps), captured on slow clock (10000 ps).
    let f0 = nl.add_cell("f0", "DFF");
    let xl = nl.add_cell("xl", "LUT4");
    let s_cap = nl.add_cell("s_cap", "DFF");
    nl.connect(f0, "CLK", PortDir::Input, clk_fast).unwrap();
    nl.connect(f0, "Q", PortDir::Output, x_q).unwrap();
    nl.connect(xl, "I0", PortDir::Input, x_q).unwrap();
    nl.connect(xl, "F", PortDir::Output, x_l).unwrap();
    nl.connect(s_cap, "CLK", PortDir::Input, clk_slow).unwrap();
    nl.connect(s_cap, "D", PortDir::Input, x_l).unwrap();

    // Pure slow-clock path (10000 ps): 2 LUTs (longer raw delay, but passing).
    let s0 = nl.add_cell("s0", "DFF");
    let sl1 = nl.add_cell("sl1", "LUT4");
    let sl2 = nl.add_cell("sl2", "LUT4");
    let s1 = nl.add_cell("s1", "DFF");
    nl.connect(s0, "CLK", PortDir::Input, clk_slow).unwrap();
    nl.connect(s0, "Q", PortDir::Output, s_q).unwrap();
    nl.connect(sl1, "I0", PortDir::Input, s_q).unwrap();
    nl.connect(sl1, "F", PortDir::Output, s_l1).unwrap();
    nl.connect(sl2, "I0", PortDir::Input, s_l1).unwrap();
    nl.connect(sl2, "F", PortDir::Output, s_l2).unwrap();
    nl.connect(s1, "CLK", PortDir::Input, clk_slow).unwrap();
    nl.connect(s1, "D", PortDir::Input, s_l2).unwrap();

    let packed = PackedDesign::from_netlist(nl);
    let sdc = SdcConstraints::parse_subset(TWO_CLOCKS).unwrap();

    let state = AnalyticalPlacer::default()
        .place_with_options(&db, &MockArch, &packed, 1, &BTreeMap::new(), &sdc)
        .unwrap();
    let crits = placement_net_criticality(&db, &MockArch, &packed, &state, &sdc);
    assert_eq!(
        crits[&x_l], 1000,
        "fast-to-slow cross-clock path must be evaluated against the tighter launch period"
    );
    assert!(
        crits.get(&s_l2).copied().unwrap_or(0) < crits[&x_l],
        "slow-to-slow path must rank below tighter fast-to-slow path"
    );
}

/// The deeper of two paths limits the design until an exception relaxes it.
#[test]
fn placement_timing_follows_path_exceptions() {
    use siloom_ir::PortDir;
    use siloom_physdb::{ChipDb, MockArch};

    let db = ChipDb::mock_grid(4, 4);
    let mut nl = Netlist::new("exceptions");
    let clk = nl.add_net("clk");
    let mut path = |name: &str, depth: usize| {
        let start = nl.add_cell(format!("{name}_start"), "DFF");
        let end = nl.add_cell(format!("{name}_end"), "DFF");
        let mut net = nl.add_net(format!("{name}_q"));
        nl.connect(start, "CLK", PortDir::Input, clk).unwrap();
        nl.connect(start, "Q", PortDir::Output, net).unwrap();
        for i in 0..depth {
            let lut = nl.add_cell(format!("{name}_lut{i}"), "LUT4");
            nl.connect(lut, "I0", PortDir::Input, net).unwrap();
            net = nl.add_net(format!("{name}_n{i}"));
            nl.connect(lut, "F", PortDir::Output, net).unwrap();
        }
        nl.connect(end, "CLK", PortDir::Input, clk).unwrap();
        nl.connect(end, "D", PortDir::Input, net).unwrap();
        net
    };
    let (deep, shallow) = (path("deep", 4), path("shallow", 1));
    let packed = PackedDesign::from_netlist(nl);
    let state = BaselinePlacer.place(&db, &MockArch, &packed, 1).unwrap();
    let criticality = |exception: &str| {
        let sdc = format!("create_clock -period 1.0 clk\n{exception}");
        let sdc = SdcConstraints::parse_subset(&sdc).unwrap();
        let crit = placement_net_criticality(&db, &MockArch, &packed, &state, &sdc);
        [deep, shallow].map(|net| crit.get(&net).copied())
    };

    let [deep_crit, shallow_crit] = criticality("");
    assert_eq!(deep_crit, Some(1000));
    assert!(shallow_crit < deep_crit);
    let from_to = "-from [get_cells deep_start] -to [get_cells deep_end]";
    assert_eq!(
        criticality(&format!("set_false_path {from_to}")),
        [None, Some(1000)]
    );
    let [deep_crit, shallow_crit] = criticality(&format!("set_multicycle_path -setup 8 {from_to}"));
    assert_eq!(shallow_crit, Some(1000));
    assert!(deep_crit < shallow_crit);
}

/// A LUT joins a deep cut path and a shallow timed one. Scoring a move must not
/// hold the cut arrival to the requirement of the timed path.
#[test]
fn local_slack_keeps_cut_and_timed_paths_apart() {
    use siloom_ir::PortDir;
    use siloom_physdb::{ChipDb, DelayTable, MockArch};

    let db = ChipDb::mock_grid(4, 4);
    let mut nl = Netlist::new("join");
    let clk = nl.add_net("clk");
    let join = nl.add_cell("join", "LUT4");
    for (name, depth, pin) in [("cut", 6, "I0"), ("timed", 0, "I1")] {
        let start = nl.add_cell(name, "DFF");
        let mut net = nl.add_net(format!("{name}_q"));
        nl.connect(start, "CLK", PortDir::Input, clk).unwrap();
        nl.connect(start, "Q", PortDir::Output, net).unwrap();
        for i in 0..depth {
            let lut = nl.add_cell(format!("{name}_lut{i}"), "LUT4");
            nl.connect(lut, "I0", PortDir::Input, net).unwrap();
            net = nl.add_net(format!("{name}_n{i}"));
            nl.connect(lut, "F", PortDir::Output, net).unwrap();
        }
        nl.connect(join, pin, PortDir::Input, net).unwrap();
    }
    let end = nl.add_cell("end", "DFF");
    let out = nl.add_net("out");
    nl.connect(join, "F", PortDir::Output, out).unwrap();
    nl.connect(end, "CLK", PortDir::Input, clk).unwrap();
    nl.connect(end, "D", PortDir::Input, out).unwrap();
    let packed = PackedDesign::from_netlist(nl);
    let state = BaselinePlacer.place(&db, &MockArch, &packed, 1).unwrap();

    let sdc = "create_clock -period 3.0 clk\nset_false_path -from [get_cells cut]";
    let sdc = SdcConstraints::parse_subset(sdc).unwrap();
    let delays = DelayTable::build(&db, &MockArch);
    let timing = crate::timing::PlacementTiming::new(&MockArch, &packed.netlist, &sdc, &delays);
    let coords: Vec<_> = (0..db.num_bels() as u32)
        .map(|i| db.bel_coord(BelId(i)))
        .collect();
    let (_, _, snap) = timing.placement_critical_edges_with_snapshot(&state, &coords, 0);
    let (slack, _) = timing.local_cells_slack(&snap, &state, &coords, &[join]);
    assert_eq!(Some(slack), snap.min_constrained_slack);
}

#[test]
fn pure_combinational_anneal_restores_costs_when_timing_is_empty() {
    use siloom_ir::PortDir;
    use siloom_physdb::{ChipDb, MockArch};

    let db = ChipDb::mock_grid(6, 2);
    let mut nl = Netlist::new("comb_only");
    let mut prev = nl.add_net("in");
    let src = nl.add_cell("in_io", "IOB");
    nl.connect(src, "O", PortDir::Output, prev).unwrap();
    for i in 0..8 {
        let l = nl.add_cell(format!("l{i}"), "LUT4");
        let next = nl.add_net(format!("n{i}"));
        nl.connect(l, "I0", PortDir::Input, prev).unwrap();
        nl.connect(l, "F", PortDir::Output, next).unwrap();
        prev = next;
    }
    let dst = nl.add_cell("out_io", "IOB");
    nl.connect(dst, "I", PortDir::Input, prev).unwrap();

    let packed = PackedDesign::from_netlist(nl);
    let state = AnalyticalPlacer::default()
        .place_with_options(
            &db,
            &MockArch,
            &packed,
            7,
            &BTreeMap::new(),
            &SdcConstraints::default(),
        )
        .unwrap();
    let pr = state.to_placed_routed();
    assert!(
        MockArch
            .check_placement_legality(&db, &packed, &pr.cell_to_bel)
            .is_ok()
    );
    assert!(state.hpwl(&db, &packed.netlist) < 20);
}

#[test]
fn deterministic_fuzz_random_netlists_place_legal_and_deterministic() {
    use siloom_ir::PortDir;
    use siloom_physdb::{ChipDb, MockArch};

    let db = ChipDb::mock_grid(8, 8);
    let arch = MockArch;
    let mut rng: u64 = 0x9e37_79b9_7f4a_7c15;
    let next_u64 = |s: &mut u64| -> u64 {
        *s = s
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        *s
    };

    for seed in 0..12u64 {
        let mut nl = Netlist::new(format!("place_fuzz_{seed}"));
        let n_dffs = 4 + (next_u64(&mut rng) as usize % 6);
        let n_luts = 8 + (next_u64(&mut rng) as usize % 16);

        let mut nets = Vec::new();
        for i in 0..n_dffs {
            let ff = nl.add_cell(format!("ff_{i}"), "DFF");
            let q = nl.add_net(format!("q_{i}"));
            nl.connect(ff, "Q", PortDir::Output, q).unwrap();
            nets.push(q);
        }
        for i in 0..n_luts {
            let lut = nl.add_cell(format!("l_{i}"), "LUT4");
            let o = nl.add_net(format!("o_{i}"));
            let arity = 1 + (next_u64(&mut rng) as usize % 3);
            let mut used = Vec::new();
            for p in 0..arity {
                let pick = nets[next_u64(&mut rng) as usize % nets.len()];
                if !used.contains(&pick) {
                    used.push(pick);
                    nl.connect(lut, &format!("I{p}"), PortDir::Input, pick)
                        .unwrap();
                }
            }
            nl.connect(lut, "F", PortDir::Output, o).unwrap();
            nets.push(o);
        }
        for i in 0..n_dffs {
            let ff = CellId(i as u32);
            let pick = nets[next_u64(&mut rng) as usize % nets.len()];
            nl.connect(ff, "D", PortDir::Input, pick).unwrap();
        }

        let packed = PackedDesign::from_netlist(nl);
        let st_a = AnalyticalPlacer::default()
            .place(&db, &arch, &packed, seed + 1)
            .expect("analytical place A");
        let st_b = AnalyticalPlacer::default()
            .place(&db, &arch, &packed, seed + 1)
            .expect("analytical place B");
        let pr_a = st_a.to_placed_routed();
        let pr_b = st_b.to_placed_routed();
        assert_eq!(
            pr_a.cell_to_bel, pr_b.cell_to_bel,
            "placement non-deterministic on seed {seed}"
        );
        arch.check_placement_legality(&db, &packed, &pr_a.cell_to_bel)
            .expect("placement must be legal");
    }
}

#[derive(Debug, Clone)]
enum StateOp {
    Place(u32, u32),
    Swap(u32, u32),
    Commit,
    Rollback,
}

proptest::proptest! {
    #[test]
    fn phys_state_preserves_bijection_and_exact_rollback(
        ops in proptest::collection::vec(
            proptest::prop_oneof![
                (0u32..8, 0u32..14).prop_map(|(c, b)| StateOp::Place(c, b)),
                (0u32..8, 0u32..8).prop_map(|(a, b)| StateOp::Swap(a, b)),
                proptest::strategy::Just(StateOp::Commit),
                proptest::strategy::Just(StateOp::Rollback),
            ],
            1..64,
        )
    ) {
        let mut state = PhysState::new(8, 12);
        let mut journal = UndoJournal::default();
        let mut committed_c = state.cell_to_bel().to_vec();
        let mut committed_b = state.bel_to_cell().to_vec();

        for op in ops {
            match op {
                StateOp::Place(c, b) => {
                    let _ = state.place_cell(CellId(c), BelId(b), &mut journal);
                }
                StateOp::Swap(a, b) => {
                    let _ = state.swap_cells(CellId(a), CellId(b), &mut journal);
                }
                StateOp::Commit => {
                    journal.commit();
                    committed_c = state.cell_to_bel().to_vec();
                    committed_b = state.bel_to_cell().to_vec();
                }
                StateOp::Rollback => {
                    state.rollback(&mut journal);
                    proptest::prop_assert_eq!(state.cell_to_bel(), committed_c.as_slice());
                    proptest::prop_assert_eq!(state.bel_to_cell(), committed_b.as_slice());
                    proptest::prop_assert!(journal.is_empty());
                }
            }
            proptest::prop_assert!(state.check_bijection());
        }
        state.rollback(&mut journal);
        proptest::prop_assert_eq!(state.cell_to_bel(), committed_c.as_slice());
        proptest::prop_assert_eq!(state.bel_to_cell(), committed_b.as_slice());
        proptest::prop_assert!(state.check_bijection());
    }
}

#[test]
fn floorplan_region_constraint_is_enforced_by_placer_and_archcheck() {
    use siloom_physdb::{ArchCheckError, ChipDb, MockArch, RegionConstraint, archcheck};

    let db = ChipDb::mock_grid(6, 6);
    let mut nl = Netlist::new("region_test");
    let c0 = nl.add_cell("l0", "LUT4");
    let c1 = nl.add_cell("l1", "LUT4");
    let mut packed = PackedDesign::from_netlist(nl);
    let region = RegionConstraint::new(4, 4, 5, 5);
    packed.cell_regions.insert(c0, region);

    let state = AnalyticalPlacer::default()
        .place(&db, &MockArch, &packed, 1)
        .unwrap();
    let pr = state.to_placed_routed();
    let c0_coord = db.bel_coord(pr.cell_to_bel[&c0]).unwrap();
    assert!(
        region.contains(c0_coord),
        "c0 placed at {:?} outside region {:?}",
        c0_coord,
        region
    );
    archcheck(&db, &MockArch, &packed, &pr).unwrap();

    // Moving `c0` to a LUT BEL outside `region` must fail `archcheck` with RegionViolation.
    let mut bad_pr = pr.clone();
    let outside_bel = db
        .bels
        .iter()
        .find(|b| b.kind == "LUT4" && !region.contains(b.coord) && bad_pr.cell_to_bel[&c1] != b.id)
        .unwrap()
        .id;
    bad_pr.cell_to_bel.insert(c0, outside_bel);
    assert!(matches!(
        archcheck(&db, &MockArch, &packed, &bad_pr),
        Err(ArchCheckError::RegionViolation { cell, .. }) if cell == c0
    ));
}

#[test]
fn prepared_placement_matches_unprepared_across_seeds() {
    use siloom_ir::PortDir;
    use siloom_physdb::{ChipDb, MockArch};

    let db = ChipDb::mock_grid(6, 6);
    let mut nl = Netlist::new("prepared_equiv");
    let cells: Vec<_> = (0..12)
        .map(|i| nl.add_cell(format!("l{i}"), "LUT4"))
        .collect();
    for w in cells.windows(2) {
        let n = nl.add_net(format!("n_{}_{}", w[0].0, w[1].0));
        nl.connect(w[0], "O", PortDir::Output, n).unwrap();
        nl.connect(w[1], "I0", PortDir::Input, n).unwrap();
    }
    let packed = PackedDesign::from_netlist(nl);
    let clocks = SdcConstraints::default();
    let delay = siloom_physdb::DelayTable::build(&db, &MockArch);
    let placer = AnalyticalPlacer::default();
    let prepared = crate::PreparedPlacement::new(&db, &MockArch, &packed, &clocks, &delay);

    std::thread::scope(|s| {
        let handles: Vec<_> = (1..=4u64)
            .map(|seed| {
                let prepared = &prepared;
                let placer = &placer;
                let db = &db;
                let packed = &packed;
                let clocks = &clocks;
                let delay = &delay;
                s.spawn(move || {
                    let shared = prepared.place(placer, seed).unwrap();
                    let fresh = placer
                        .place_with_options_and_delay(
                            db,
                            &MockArch,
                            packed,
                            seed,
                            &BTreeMap::new(),
                            clocks,
                            delay,
                        )
                        .unwrap();
                    assert_eq!(
                        shared.to_placed_routed().cell_to_bel,
                        fresh.to_placed_routed().cell_to_bel
                    );
                    assert_eq!(
                        prepared.wns_and_period(&shared),
                        crate::placement_wns_and_period_with_delay(
                            db, &MockArch, packed, &fresh, clocks, delay
                        )
                    );
                })
            })
            .collect();
        for h in handles {
            h.join().unwrap();
        }
    });
}
