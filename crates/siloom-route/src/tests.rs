use super::*;
use siloom_ir::{CellId, Netlist, PortDir};
use siloom_physdb::{BelId, ChipDb, MockArch, archcheck};

/// [`MockArch`]'s `max_fabric_pip_span`, which every test here routes with.
const FABRIC_PIP_MAX_SPAN: i64 = 8;

#[test]
fn parallel_router_is_bit_exact_across_1_and_4_threads() {
    let db = ChipDb::mock_grid(8, 8);
    let arch = MockArch;
    let mut nl = Netlist::new("par_route");
    let mut cells = Vec::new();
    for i in 0..8 {
        cells.push(nl.add_cell(format!("l{i}"), "LUT4"));
    }
    // Create 4 quadrant-local nets + 2 cross-quadrant nets.
    for i in 0..7 {
        let n = nl.add_net(format!("n{i}"));
        nl.connect(cells[i], "F", PortDir::Output, n).unwrap();
        nl.connect(cells[i + 1], "I0", PortDir::Input, n).unwrap();
    }
    let packed = PackedDesign::from_netlist(nl);

    // Place pairs in all 4 quadrants.
    let lut_at = |x: u16, y: u16, z: u16| -> BelId {
        db.bels
            .iter()
            .find(|b| b.kind == "LUT4" && b.coord.x == x && b.coord.y == y && b.z == z)
            .unwrap()
            .id
    };
    let mut pr1 = PlacedRouted::default();
    let locs = [
        (1, 1, 0),
        (2, 1, 0),
        (6, 1, 0),
        (5, 2, 0),
        (1, 6, 0),
        (2, 6, 0),
        (6, 6, 0),
        (5, 5, 0),
    ];
    for (i, &(x, y, z)) in locs.iter().enumerate() {
        pr1.cell_to_bel.insert(cells[i], lut_at(x, y, z));
    }
    let mut pr4 = pr1.clone();

    PathFinderRouter::parallel(1)
        .route(RouteTarget::new(&db, &arch, &packed), &mut pr1)
        .unwrap();
    PathFinderRouter::parallel(4)
        .route(RouteTarget::new(&db, &arch, &packed), &mut pr4)
        .unwrap();

    archcheck(&db, &arch, &packed, &pr1).unwrap();
    assert_eq!(pr1.net_pips, pr4.net_pips);
}

#[test]
fn parallel_router_breaks_cross_quadrant_equal_cost_symmetry() {
    use siloom_physdb::{BelInfo, DelayPair, DeviceMeta, PipInfo, TileCoord, WireInfo};

    // Construct the exact counterexample: 2 nets in different quadrants (x=0 vs x=3)
    // that can each route through two equal-cost shared wires A (id=4) or B (id=5).
    let mut db = ChipDb {
        meta: DeviceMeta {
            family: "sym".into(),
            part: "SYM".into(),
            package: "V".into(),
            speed_grade: "1".into(),
            source_version: "test".into(),
            width: 4,
            height: 4,
        },
        bels: Vec::new(),
        wires: Vec::new(),
        pips: Vec::new(),
    };
    let mut add_w = |x: u16, y: u16, name: &str| -> WireId {
        let id = WireId(db.wires.len() as u32);
        db.wires.push(WireInfo {
            id,
            name: name.into(),
            coord: TileCoord { x, y },
            uphill: Vec::new(),
            downhill: Vec::new(),
        });
        id
    };
    let d0 = add_w(0, 0, "d0");
    let s0 = add_w(0, 0, "s0");
    let d1 = add_w(3, 0, "d1");
    let s1 = add_w(3, 0, "s1");
    let wa = add_w(1, 0, "A");
    let wb = add_w(2, 0, "B");

    let mut add_p = |src: WireId, dst: WireId| {
        let id = PipId(db.pips.len() as u32);
        db.pips.push(PipInfo {
            id,
            src,
            dst,
            delay: DelayPair::uniform(100),
            is_clock: false,
        });
        db.wires[src.0 as usize].downhill.push(id);
        db.wires[dst.0 as usize].uphill.push(id);
    };
    // Both nets can use either A or B with identical cost.
    add_p(d0, wa);
    add_p(wa, s0);
    add_p(d0, wb);
    add_p(wb, s0);
    add_p(d1, wa);
    add_p(wa, s1);
    add_p(d1, wb);
    add_p(wb, s1);

    let mut add_bel = |x: u16, p: &str, w: WireId| -> BelId {
        let id = BelId(db.bels.len() as u32);
        let mut pins = BTreeMap::new();
        pins.insert(p.into(), w);
        db.bels.push(BelInfo {
            id,
            name: format!("B{}", id.0),
            kind: "LUT4".into(),
            coord: TileCoord { x, y: 0 },
            z: id.0 as u16,
            pins,
        });
        id
    };
    let b_d0 = add_bel(0, "F", d0);
    let b_s0 = add_bel(0, "I0", s0);
    let b_d1 = add_bel(3, "F", d1);
    let b_s1 = add_bel(3, "I0", s1);

    let mut nl = Netlist::new("sym");
    let c0 = nl.add_cell("c0", "LUT4");
    let c1 = nl.add_cell("c1", "LUT4");
    let c2 = nl.add_cell("c2", "LUT4");
    let c3 = nl.add_cell("c3", "LUT4");
    let n0 = nl.add_net("n0");
    let n1 = nl.add_net("n1");
    nl.connect(c0, "F", PortDir::Output, n0).unwrap();
    nl.connect(c1, "I0", PortDir::Input, n0).unwrap();
    nl.connect(c2, "F", PortDir::Output, n1).unwrap();
    nl.connect(c3, "I0", PortDir::Input, n1).unwrap();

    let packed = PackedDesign::from_netlist(nl);
    let mut pr1 = PlacedRouted::default();
    pr1.cell_to_bel.insert(c0, b_d0);
    pr1.cell_to_bel.insert(c1, b_s0);
    pr1.cell_to_bel.insert(c2, b_d1);
    pr1.cell_to_bel.insert(c3, b_s1);
    let mut pr4 = pr1.clone();

    PathFinderRouter {
        max_iters: 8,
        ..PathFinderRouter::parallel(1)
    }
    .route(RouteTarget::new(&db, &MockArch, &packed), &mut pr1)
    .unwrap();
    PathFinderRouter {
        max_iters: 8,
        ..PathFinderRouter::parallel(4)
    }
    .route(RouteTarget::new(&db, &MockArch, &packed), &mut pr4)
    .unwrap();
    archcheck(&db, &MockArch, &packed, &pr1).unwrap();
    assert_eq!(pr1.net_pips, pr4.net_pips);
}

/// Two nets (`n0`, `n1`) that both want the 2-PIP path through shared wire `S`;
/// each also has a private 4-PIP detour. Returns `(db, packed, pr, n0, n1, S)`.
fn contested_short_path() -> (ChipDb, PackedDesign, PlacedRouted, NetId, NetId, WireId) {
    use siloom_physdb::{BelInfo, DelayPair, DeviceMeta, PipInfo, TileCoord, WireInfo};
    let mut db = ChipDb {
        meta: DeviceMeta {
            family: "crit".into(),
            part: "CRIT".into(),
            package: "V".into(),
            speed_grade: "1".into(),
            source_version: "test".into(),
            width: 2,
            height: 2,
        },
        bels: Vec::new(),
        wires: Vec::new(),
        pips: Vec::new(),
    };
    let add_w = |db: &mut ChipDb, name: &str| -> WireId {
        let id = WireId(db.wires.len() as u32);
        db.wires.push(WireInfo {
            id,
            name: name.into(),
            coord: TileCoord { x: 0, y: 0 },
            uphill: Vec::new(),
            downhill: Vec::new(),
        });
        id
    };
    let add_p = |db: &mut ChipDb, src: WireId, dst: WireId| {
        let id = PipId(db.pips.len() as u32);
        db.pips.push(PipInfo {
            id,
            src,
            dst,
            delay: DelayPair::uniform(100),
            is_clock: false,
        });
        db.wires[src.0 as usize].downhill.push(id);
        db.wires[dst.0 as usize].uphill.push(id);
    };
    let add_bel = |db: &mut ChipDb, pin: &str, w: WireId| -> BelId {
        let id = BelId(db.bels.len() as u32);
        let mut pins = BTreeMap::new();
        pins.insert(pin.into(), w);
        db.bels.push(BelInfo {
            id,
            name: format!("B{}", id.0),
            kind: "LUT4".into(),
            coord: TileCoord { x: 0, y: 0 },
            z: id.0 as u16,
            pins,
        });
        id
    };
    let short = add_w(&mut db, "S");
    let mut nl = Netlist::new("crit");
    let mut pr = PlacedRouted::default();
    let mut nets = Vec::new();
    for k in 0..2 {
        let d = add_w(&mut db, &format!("d{k}"));
        let s = add_w(&mut db, &format!("s{k}"));
        add_p(&mut db, d, short);
        add_p(&mut db, short, s);
        let mut prev = d;
        for j in 0..3 {
            let w = add_w(&mut db, &format!("long{k}_{j}"));
            add_p(&mut db, prev, w);
            prev = w;
        }
        add_p(&mut db, prev, s);
        let bd = add_bel(&mut db, "F", d);
        let bs = add_bel(&mut db, "I0", s);
        let cd = nl.add_cell(format!("drv{k}"), "LUT4");
        let cs = nl.add_cell(format!("snk{k}"), "LUT4");
        let n = nl.add_net(format!("n{k}"));
        nl.connect(cd, "F", PortDir::Output, n).unwrap();
        nl.connect(cs, "I0", PortDir::Input, n).unwrap();
        pr.cell_to_bel.insert(cd, bd);
        pr.cell_to_bel.insert(cs, bs);
        nets.push(n);
    }
    (
        db,
        PackedDesign::from_netlist(nl),
        pr,
        nets[0],
        nets[1],
        short,
    )
}

fn net_delay(db: &ChipDb, pr: &PlacedRouted, n: NetId) -> i64 {
    pr.net_pips[&n]
        .iter()
        .map(|&p| i64::from(db.pip_delay(p).unwrap().max.0))
        .sum()
}

#[test]
fn critical_net_wins_the_short_path_over_a_low_criticality_net() {
    let (db, packed, pr0, n0, n1, short) = contested_short_path();
    let uses_short = |pr: &PlacedRouted, n: NetId| {
        pr.net_pips[&n]
            .iter()
            .any(|&p| db.pip_dst(p) == Some(short))
    };

    // Baseline (no criticality): negotiation hands `S` to n1, n0 detours.
    let mut base = pr0.clone();
    PathFinderRouter::default()
        .route(RouteTarget::new(&db, &MockArch, &packed), &mut base)
        .unwrap();
    assert!(uses_short(&base, n1) && !uses_short(&base, n0));
    // An empty criticality map is exactly `Router::route`.
    let mut empty = pr0.clone();
    PathFinderRouter::default()
        .route_timing_driven(
            RouteTarget::new(&db, &MockArch, &packed),
            &mut empty,
            Criticality::NONE,
        )
        .unwrap();
    assert_eq!(empty.net_pips, base.net_pips);

    // Whichever net is critical takes the shorter-delay path, for both routers.
    for (hi, lo) in [(n0, n1), (n1, n0)] {
        let crit = BTreeMap::from([(hi, CRITICALITY_SCALE), (lo, 50)]);
        let mut serial = pr0.clone();
        PathFinderRouter::default()
            .route_timing_driven(
                RouteTarget::new(&db, &MockArch, &packed),
                &mut serial,
                Criticality::nets(&crit),
            )
            .unwrap();
        archcheck(&db, &MockArch, &packed, &serial).unwrap();
        assert!(uses_short(&serial, hi) && !uses_short(&serial, lo));
        assert_eq!(net_delay(&db, &serial, hi), 200);
        assert_eq!(net_delay(&db, &serial, lo), 400);
        for threads in [1, 4] {
            let mut par = pr0.clone();
            PathFinderRouter::parallel(threads)
                .route_timing_driven(
                    RouteTarget::new(&db, &MockArch, &packed),
                    &mut par,
                    Criticality::nets(&crit),
                )
                .unwrap();
            assert_eq!(par.net_pips, serial.net_pips, "threads={threads}");
        }
    }
}

#[test]
fn criticality_routing_is_bit_exact_across_1_and_4_threads() {
    let db = ChipDb::mock_grid(8, 8);
    let arch = MockArch;
    let mut nl = Netlist::new("crit_par");
    let cells: Vec<_> = (0..12)
        .map(|i| nl.add_cell(format!("l{i}"), "LUT4"))
        .collect();
    let mut nets = Vec::new();
    for i in 0..11 {
        let n = nl.add_net(format!("n{i}"));
        nl.connect(cells[i], "F", PortDir::Output, n).unwrap();
        nl.connect(cells[i + 1], "I0", PortDir::Input, n).unwrap();
        // A fanout sink on every third net to build multi-sink trees.
        if i % 3 == 0 {
            nl.connect(cells[(i + 5) % 12], "I1", PortDir::Input, n)
                .unwrap();
        }
        nets.push(n);
    }
    let packed = PackedDesign::from_netlist(nl);
    let lut_at = |x: u16, y: u16| -> BelId {
        db.bels
            .iter()
            .find(|b| b.kind == "LUT4" && b.coord.x == x && b.coord.y == y && b.z == 0)
            .unwrap()
            .id
    };
    let locs = [
        (1, 1),
        (2, 1),
        (6, 1),
        (5, 2),
        (1, 6),
        (2, 6),
        (6, 6),
        (5, 5),
        (3, 3),
        (4, 4),
        (1, 4),
        (6, 3),
    ];
    let mut pr0 = PlacedRouted::default();
    for (i, &(x, y)) in locs.iter().enumerate() {
        pr0.cell_to_bel.insert(cells[i], lut_at(x, y));
    }
    // Deterministic fixed-point criticalities, including ties and out-of-range values.
    let crit: BTreeMap<NetId, u32> = nets
        .iter()
        .enumerate()
        .map(|(i, &n)| (n, [1000, 0, 750, 750, 20, 5000, 999, 1, 500, 0, 300][i]))
        .collect();

    let mut serial = pr0.clone();
    PathFinderRouter::default()
        .route_timing_driven(
            RouteTarget::new(&db, &arch, &packed),
            &mut serial,
            Criticality::nets(&crit),
        )
        .unwrap();
    archcheck(&db, &arch, &packed, &serial).unwrap();

    let mut results = Vec::new();
    for threads in [1, 4, 1, 4] {
        let mut pr = pr0.clone();
        PathFinderRouter::parallel(threads)
            .route_timing_driven(
                RouteTarget::new(&db, &arch, &packed),
                &mut pr,
                Criticality::nets(&crit),
            )
            .unwrap();
        archcheck(&db, &arch, &packed, &pr).unwrap();
        results.push(pr.net_pips);
    }
    assert!(results.windows(2).all(|w| w[0] == w[1]));
    assert_eq!(results[0].len(), nets.len());

    // Per-sink criticality: also bit-exact across thread counts and serial.
    let mut sink_crit: BTreeMap<SinkCritKey, u32> = BTreeMap::new();
    for (i, net) in packed.netlist.nets.iter().enumerate() {
        for (j, u) in net.users.iter().enumerate() {
            sink_crit.insert((u.cell, u.port), [0, 1000, 400, 999, 50][(i + 3 * j) % 5]);
        }
    }
    let mut serial = pr0.clone();
    PathFinderRouter::default()
        .route_timing_driven(
            RouteTarget::new(&db, &arch, &packed),
            &mut serial,
            Criticality::new(&crit, &sink_crit),
        )
        .unwrap();
    archcheck(&db, &arch, &packed, &serial).unwrap();
    let mut results = Vec::new();
    for threads in [1, 4, 1, 4] {
        let mut pr = pr0.clone();
        PathFinderRouter::parallel(threads)
            .route_timing_driven(
                RouteTarget::new(&db, &arch, &packed),
                &mut pr,
                Criticality::sinks(&sink_crit),
            )
            .unwrap();
        archcheck(&db, &arch, &packed, &pr).unwrap();
        results.push(pr.net_pips);
    }
    assert!(results.windows(2).all(|w| w[0] == w[1]));
    assert_eq!(results[0].len(), nets.len());
}

/// Net `n` drives `far` (only reachable via a 4-PIP meandering branch
/// `d→b0→b1→b2→b3→far`) and `s2`, reachable either by 1 PIP from the branch
/// end `b3` or by 2 PIPs from the driver (`d→x→s2`).
/// Returns `(db, packed, pr, far_cell, s2_cell, b3, x)`.
fn meandering_branch() -> (
    ChipDb,
    PackedDesign,
    PlacedRouted,
    CellId,
    CellId,
    WireId,
    WireId,
) {
    use siloom_physdb::{BelInfo, DelayPair, DeviceMeta, PipInfo, TileCoord, WireInfo};
    let mut db = ChipDb {
        meta: DeviceMeta {
            family: "tree".into(),
            part: "TREE".into(),
            package: "V".into(),
            speed_grade: "1".into(),
            source_version: "test".into(),
            width: 2,
            height: 2,
        },
        bels: Vec::new(),
        wires: Vec::new(),
        pips: Vec::new(),
    };
    let add_w = |db: &mut ChipDb, name: &str| -> WireId {
        let id = WireId(db.wires.len() as u32);
        db.wires.push(WireInfo {
            id,
            name: name.into(),
            coord: TileCoord { x: 0, y: 0 },
            uphill: Vec::new(),
            downhill: Vec::new(),
        });
        id
    };
    let add_p = |db: &mut ChipDb, src: WireId, dst: WireId| {
        let id = PipId(db.pips.len() as u32);
        db.pips.push(PipInfo {
            id,
            src,
            dst,
            delay: DelayPair::uniform(100),
            is_clock: false,
        });
        db.wires[src.0 as usize].downhill.push(id);
        db.wires[dst.0 as usize].uphill.push(id);
    };
    let add_bel = |db: &mut ChipDb, pin: &str, w: WireId| -> BelId {
        let id = BelId(db.bels.len() as u32);
        let mut pins = BTreeMap::new();
        pins.insert(pin.into(), w);
        db.bels.push(BelInfo {
            id,
            name: format!("B{}", id.0),
            kind: "LUT4".into(),
            coord: TileCoord { x: 0, y: 0 },
            z: id.0 as u16,
            pins,
        });
        id
    };
    let d = add_w(&mut db, "d");
    let mut prev = d;
    for j in 0..4 {
        let w = add_w(&mut db, &format!("b{j}"));
        add_p(&mut db, prev, w);
        prev = w;
    }
    let b3 = prev;
    let far = add_w(&mut db, "far");
    let s2 = add_w(&mut db, "s2");
    let x = add_w(&mut db, "x");
    add_p(&mut db, b3, far);
    add_p(&mut db, b3, s2);
    add_p(&mut db, d, x);
    add_p(&mut db, x, s2);

    let mut nl = Netlist::new("tree");
    let cd = nl.add_cell("drv", "LUT4");
    let cf = nl.add_cell("far", "LUT4");
    let cs = nl.add_cell("s2", "LUT4");
    let n = nl.add_net("n");
    nl.connect(cd, "F", PortDir::Output, n).unwrap();
    nl.connect(cf, "I0", PortDir::Input, n).unwrap();
    nl.connect(cs, "I0", PortDir::Input, n).unwrap();
    let mut pr = PlacedRouted::default();
    pr.cell_to_bel.insert(cd, add_bel(&mut db, "F", d));
    pr.cell_to_bel.insert(cf, add_bel(&mut db, "I0", far));
    pr.cell_to_bel.insert(cs, add_bel(&mut db, "I0", s2));
    (db, PackedDesign::from_netlist(nl), pr, cf, cs, b3, x)
}

#[test]
fn critical_sink_branches_near_driver_instead_of_tapping_far_branch() {
    let (db, packed, pr0, cf, cs, b3, x) = meandering_branch();
    let net = packed.netlist.nets[0].id;
    let s2_src = |pr: &PlacedRouted| -> WireId {
        let s2 = db.bels[pr.cell_to_bel[&cs].0 as usize].pins["I0"];
        pr.net_pips[&net]
            .iter()
            .find(|&&p| db.pip_dst(p) == Some(s2))
            .and_then(|&p| db.pip_src(p))
            .unwrap()
    };
    let route = |sink_crit: &BTreeMap<SinkCritKey, u32>, threads: usize| {
        let mut serial = pr0.clone();
        PathFinderRouter::default()
            .route_timing_driven(
                RouteTarget::new(&db, &MockArch, &packed),
                &mut serial,
                Criticality::sinks(sink_crit),
            )
            .unwrap();
        archcheck(&db, &MockArch, &packed, &serial).unwrap();
        let mut par = pr0.clone();
        PathFinderRouter::parallel(threads)
            .route_timing_driven(
                RouteTarget::new(&db, &MockArch, &packed),
                &mut par,
                Criticality::sinks(sink_crit),
            )
            .unwrap();
        assert_eq!(par.net_pips, serial.net_pips, "threads={threads}");
        serial
    };

    // Plain routing (and a 0-criticality s2) reuses the far branch end `b3`.
    let mut plain = pr0.clone();
    PathFinderRouter::default()
        .route(RouteTarget::new(&db, &MockArch, &packed), &mut plain)
        .unwrap();
    assert_eq!(s2_src(&plain), b3);
    for threads in [1, 4] {
        let slack_rich = BTreeMap::from([
            (packed.netlist.pin_key(cf, "I0").unwrap(), 1000),
            (packed.netlist.pin_key(cs, "I0").unwrap(), 0),
        ]);
        let pr = route(&slack_rich, threads);
        assert_eq!(s2_src(&pr), b3);
        assert_eq!(pr.net_pips[&net].len(), 6);

        // A fully critical s2 (tied with `far`, so routed second) branches at the driver.
        let critical = BTreeMap::from([
            (packed.netlist.pin_key(cf, "I0").unwrap(), 1000),
            (packed.netlist.pin_key(cs, "I0").unwrap(), 1000),
        ]);
        let pr = route(&critical, threads);
        assert_eq!(s2_src(&pr), x);
        assert_eq!(pr.net_pips[&net].len(), 7);

        // A more critical s2 routes first and also takes the direct path.
        let first = BTreeMap::from([
            (packed.netlist.pin_key(cf, "I0").unwrap(), 10),
            (packed.netlist.pin_key(cs, "I0").unwrap(), 900),
        ]);
        assert_eq!(s2_src(&route(&first, threads)), x);
    }
}

#[test]
fn reroute_nets_updates_only_dirty_nets_and_stays_legal() {
    let db = ChipDb::mock_grid(6, 6);
    let arch = MockArch;
    let mut nl = Netlist::new("partial_reroute");
    let l0 = nl.add_cell("l0", "LUT4");
    let l1 = nl.add_cell("l1", "LUT4");
    let l2 = nl.add_cell("l2", "LUT4");
    let l3 = nl.add_cell("l3", "LUT4");
    let n0 = nl.add_net("n0");
    let n1 = nl.add_net("n1");
    let n2 = nl.add_net("n2");
    nl.connect(l0, "F", PortDir::Output, n0).unwrap();
    nl.connect(l1, "I0", PortDir::Input, n0).unwrap();
    nl.connect(l1, "F", PortDir::Output, n1).unwrap();
    nl.connect(l2, "I0", PortDir::Input, n1).unwrap();
    nl.connect(l2, "F", PortDir::Output, n2).unwrap();
    nl.connect(l3, "I0", PortDir::Input, n2).unwrap();

    let mut packed = PackedDesign::from_netlist(nl);
    let lut_at = |x: u16, y: u16, z: u16| -> BelId {
        db.bels
            .iter()
            .find(|b| b.kind == "LUT4" && b.coord.x == x && b.coord.y == y && b.z == z)
            .unwrap()
            .id
    };
    let mut pr = PlacedRouted::default();
    pr.cell_to_bel.insert(l0, lut_at(0, 0, 0));
    pr.cell_to_bel.insert(l1, lut_at(2, 0, 0));
    pr.cell_to_bel.insert(l2, lut_at(4, 0, 0));
    pr.cell_to_bel.insert(l3, lut_at(5, 2, 0));

    let router = PathFinderRouter::default();
    router
        .route(RouteTarget::new(&db, &arch, &packed), &mut pr)
        .unwrap();
    archcheck(&db, &arch, &packed, &pr).unwrap();

    let saved_n0 = pr.net_pips[&n0].clone();
    let saved_n1 = pr.net_pips[&n1].clone();

    // Retarget `n2`'s sink on `l3` from `I0` to `I3`.
    let i3_sym = packed.netlist.interner.intern("I3");
    packed.netlist.cells[l3].ports[0].port = i3_sym;
    packed.netlist.nets[n2].users[0].port = i3_sym;

    router
        .reroute_nets(
            RouteTarget::new(&db, &arch, &packed),
            &mut pr,
            &[n2],
            Criticality::NONE,
        )
        .unwrap();
    archcheck(&db, &arch, &packed, &pr).unwrap();

    // Untouched nets keep their exact PIPs; `n2` now reaches `I3`.
    assert_eq!(pr.net_pips[&n0], saved_n0);
    assert_eq!(pr.net_pips[&n1], saved_n1);
    let i3_wire = db.bel_pin_wire(pr.cell_to_bel[&l3], "I3").unwrap();
    assert!(
        pr.net_pips[&n2]
            .iter()
            .any(|&pid| db.pip_dst(pid) == Some(i3_wire))
    );

    // A rejected hold trial must restore the exact route, including the pin edit.
    let before = pr.net_pips.clone();
    let mut ctx = RouterCtx::new(&db, &arch, 1);
    let mut diff = ctx
        .reroute_sink_for_hold(
            RouteTarget::new(&db, &arch, &packed),
            &mut pr,
            n2,
            i3_wire,
            100,
            5_000,
        )
        .unwrap();
    assert_eq!(diff.touched(), &[n2]);
    assert_ne!(pr.net_pips[&n2], before[&n2]);
    archcheck(&db, &arch, &packed, &pr).unwrap();
    diff.rollback(&mut pr);
    assert_eq!(pr.net_pips, before);
}

#[test]
fn high_fanout_wave_is_legal_and_bit_exact_across_1_and_4_threads() {
    let db = ChipDb::mock_grid(8, 8);
    let arch = MockArch;
    let mut nl = Netlist::new("high_fanout");
    let drv = nl.add_cell("drv", "LUT4");
    let net = nl.add_net("fanout");
    nl.connect(drv, "F", PortDir::Output, net).unwrap();

    let lut_at = |x: u16, y: u16, z: u16| -> BelId {
        db.bels
            .iter()
            .find(|b| b.kind == "LUT4" && b.coord.x == x && b.coord.y == y && b.z == z)
            .unwrap()
            .id
    };
    let mut pr0 = PlacedRouted::default();
    pr0.cell_to_bel.insert(drv, lut_at(0, 0, 0));

    // 24 sinks spread across all 4 quadrants.
    let mut idx = 0usize;
    for y in (1..8).step_by(2) {
        for x in (1..8).step_by(2) {
            for z in 0..2u16 {
                if idx >= 24 {
                    break;
                }
                let c = nl.add_cell(format!("s{idx}"), "LUT4");
                nl.connect(c, "I0", PortDir::Input, net).unwrap();
                pr0.cell_to_bel.insert(c, lut_at(x, y, z));
                idx += 1;
            }
        }
    }
    let packed = PackedDesign::from_netlist(nl);

    let mut serial = pr0.clone();
    PathFinderRouter::default()
        .route(RouteTarget::new(&db, &arch, &packed), &mut serial)
        .unwrap();
    archcheck(&db, &arch, &packed, &serial).unwrap();

    let mut pr1 = pr0.clone();
    PathFinderRouter::parallel(1)
        .route(RouteTarget::new(&db, &arch, &packed), &mut pr1)
        .unwrap();
    let mut pr4 = pr0.clone();
    PathFinderRouter::parallel(4)
        .route(RouteTarget::new(&db, &arch, &packed), &mut pr4)
        .unwrap();
    archcheck(&db, &arch, &packed, &pr1).unwrap();
    assert_eq!(pr1.net_pips, pr4.net_pips);
    assert_eq!(pr1.net_pips, serial.net_pips);

    // Verify prepared graph heuristic is positive and deterministic.
    assert!(db.num_pips() > 1024);
    let g1 = PreparedGraph::new_with_max_span(&db, FABRIC_PIP_MAX_SPAN);
    let g2 = PreparedGraph::new_with_max_span(&db, FABRIC_PIP_MAX_SPAN);
    assert!(g1.fabric_h_per_tile > 0);
    assert_eq!(g1.fabric_h_per_tile, g2.fabric_h_per_tile);
    assert_eq!(g1.global_h_per_tile, g2.global_h_per_tile);
}

#[test]
fn high_fanout_fallback_reaches_omitted_tree_tap() {
    use siloom_physdb::{BelInfo, DelayPair, DeviceMeta, PipInfo, TileCoord, WireInfo};

    // Build a chain of 70 wires (exceeding `MAX_ZERO_CRIT_SEEDS * 2 = 64`) where
    // the final sink is only reachable from a single far tap (`w_tap` at x=50)
    // while 65 closer tree wires sit near the sink at x=0..1.
    let mut db = ChipDb {
        meta: DeviceMeta {
            family: "tap".into(),
            part: "TAP".into(),
            package: "V".into(),
            speed_grade: "1".into(),
            source_version: "test".into(),
            width: 60,
            height: 2,
        },
        bels: Vec::new(),
        wires: Vec::new(),
        pips: Vec::new(),
    };
    let add_w = |db: &mut ChipDb, x: u16, name: &str| -> WireId {
        let id = WireId(db.wires.len() as u32);
        db.wires.push(WireInfo {
            id,
            name: name.into(),
            coord: TileCoord { x, y: 0 },
            uphill: Vec::new(),
            downhill: Vec::new(),
        });
        id
    };
    let add_p = |db: &mut ChipDb, src: WireId, dst: WireId| {
        let id = PipId(db.pips.len() as u32);
        db.pips.push(PipInfo {
            id,
            src,
            dst,
            delay: DelayPair::uniform(100),
            is_clock: false,
        });
        db.wires[src.0 as usize].downhill.push(id);
        db.wires[dst.0 as usize].uphill.push(id);
    };
    let drv = add_w(&mut db, 0, "drv");
    let far_tap = add_w(&mut db, 50, "far_tap");
    add_p(&mut db, drv, far_tap);
    let mut prev = drv;
    let mut sink_wires = vec![far_tap];
    for i in 0..66 {
        let w = add_w(&mut db, 1, &format!("near_{i}"));
        add_p(&mut db, prev, w);
        prev = w;
        sink_wires.push(w);
    }
    // Final sink at x=0 is ONLY reachable via `far_tap` (distance 50), so the
    // 32-nearest-seed subset omits `far_tap` and must fall back to seeding all tree wires.
    let orphan_sink = add_w(&mut db, 0, "orphan");
    add_p(&mut db, far_tap, orphan_sink);
    sink_wires.push(orphan_sink);

    let mut nl = Netlist::new("omitted_tap");
    let net = nl.add_net("n");
    let mut pr = PlacedRouted::default();
    let add_bel = |db: &mut ChipDb, pin: &str, w: WireId| -> BelId {
        let id = BelId(db.bels.len() as u32);
        let mut pins = BTreeMap::new();
        pins.insert(pin.into(), w);
        db.bels.push(BelInfo {
            id,
            name: format!("B{}", id.0),
            kind: "LUT4".into(),
            coord: db.wires[w.0 as usize].coord,
            z: id.0 as u16,
            pins,
        });
        id
    };
    let c_drv = nl.add_cell("drv", "LUT4");
    nl.connect(c_drv, "F", PortDir::Output, net).unwrap();
    pr.cell_to_bel.insert(c_drv, add_bel(&mut db, "F", drv));
    for (i, &sw) in sink_wires.iter().enumerate() {
        let c = nl.add_cell(format!("s{i}"), "LUT4");
        nl.connect(c, "I0", PortDir::Input, net).unwrap();
        pr.cell_to_bel.insert(c, add_bel(&mut db, "I0", sw));
    }
    let packed = PackedDesign::from_netlist(nl);
    PathFinderRouter::default()
        .route(RouteTarget::new(&db, &MockArch, &packed), &mut pr)
        .unwrap();
    archcheck(&db, &MockArch, &packed, &pr).unwrap();
}

#[test]
fn two_clocks_sharing_low_delay_bottleneck_resolve_via_fabric_detour() {
    use siloom_physdb::{BelInfo, DelayPair, DeviceMeta, PipInfo, WireInfo};
    let mut db = ChipDb {
        meta: DeviceMeta {
            family: "mock".into(),
            part: "mock".into(),
            package: "mock".into(),
            speed_grade: "0".into(),
            source_version: "test".into(),
            width: 4,
            height: 2,
        },
        bels: Vec::new(),
        wires: Vec::new(),
        pips: Vec::new(),
    };
    let add_w = |db: &mut ChipDb, x: u16, name: &str| -> WireId {
        let id = WireId(db.wires.len() as u32);
        db.wires.push(WireInfo {
            id,
            name: name.into(),
            coord: TileCoord { x, y: 0 },
            uphill: Vec::new(),
            downhill: Vec::new(),
        });
        id
    };
    let add_p = |db: &mut ChipDb, src: WireId, dst: WireId, delay_ps: i32, is_clock: bool| {
        let id = PipId(db.pips.len() as u32);
        db.pips.push(PipInfo {
            id,
            src,
            dst,
            delay: DelayPair::uniform(delay_ps),
            is_clock,
        });
        db.wires[src.0 as usize].downhill.push(id);
        db.wires[dst.0 as usize].uphill.push(id);
    };
    let add_bel = |db: &mut ChipDb, kind: &str, pin: &str, w: WireId| -> BelId {
        let id = BelId(db.bels.len() as u32);
        let mut pins = BTreeMap::new();
        pins.insert(pin.into(), w);
        db.bels.push(BelInfo {
            id,
            name: format!("B{}", id.0),
            kind: kind.into(),
            coord: db.wires[w.0 as usize].coord,
            z: id.0 as u16,
            pins,
        });
        id
    };

    let d0 = add_w(&mut db, 0, "clk0_drv");
    let d1 = add_w(&mut db, 0, "clk1_drv");
    let shared_gclk = add_w(&mut db, 1, "shared_gclk");
    let fabric_detour = add_w(&mut db, 1, "fabric_detour");
    let s0 = add_w(&mut db, 2, "clk0_sink");
    let s1 = add_w(&mut db, 2, "clk1_sink");
    // Both clocks share an architecture-tagged global bottleneck (even at 250 ps),
    // while clk1 also has a cheaper 10 ps non-clock fabric detour that must only
    // be used on conflict fallback (iter > 0), not during the clock-only pass.
    add_p(&mut db, d0, shared_gclk, 250, true);
    add_p(&mut db, d1, shared_gclk, 250, true);
    add_p(&mut db, shared_gclk, s0, 250, true);
    add_p(&mut db, shared_gclk, s1, 250, true);
    add_p(&mut db, d1, fabric_detour, 10, false);
    add_p(&mut db, fabric_detour, s1, 10, false);

    let mut nl = Netlist::new("two_clks");
    let c0 = nl.add_net("clk0");
    let c1 = nl.add_net("clk1");
    nl.nets[c0].is_clock = true;
    nl.nets[c1].is_clock = true;
    let b0 = nl.add_cell("b0", "IOB");
    let b1 = nl.add_cell("b1", "IOB");
    let f0 = nl.add_cell("f0", "DFF");
    let f1 = nl.add_cell("f1", "DFF");
    nl.connect(b0, "O", PortDir::Output, c0).unwrap();
    nl.connect(b1, "O", PortDir::Output, c1).unwrap();
    nl.connect(f0, "CLK", PortDir::Input, c0).unwrap();
    nl.connect(f1, "CLK", PortDir::Input, c1).unwrap();

    let mut pr = PlacedRouted::default();
    pr.cell_to_bel.insert(b0, add_bel(&mut db, "IOB", "O", d0));
    pr.cell_to_bel.insert(b1, add_bel(&mut db, "IOB", "O", d1));
    pr.cell_to_bel
        .insert(f0, add_bel(&mut db, "DFF", "CLK", s0));
    pr.cell_to_bel
        .insert(f1, add_bel(&mut db, "DFF", "CLK", s1));
    let packed = PackedDesign::from_netlist(nl);

    PathFinderRouter::default()
        .route(RouteTarget::new(&db, &MockArch, &packed), &mut pr)
        .unwrap();
    archcheck(&db, &MockArch, &packed, &pr).unwrap();
}

#[test]
fn two_clocks_resolve_conflict_on_alternate_clock_branch_before_fabric() {
    use siloom_physdb::{BelInfo, DelayPair, DeviceMeta, PipInfo, WireInfo};
    let mut db = ChipDb {
        meta: DeviceMeta {
            family: "mock".into(),
            part: "mock".into(),
            package: "mock".into(),
            speed_grade: "0".into(),
            source_version: "test".into(),
            width: 3,
            height: 1,
        },
        bels: Vec::new(),
        wires: Vec::new(),
        pips: Vec::new(),
    };
    let add_w = |db: &mut ChipDb, x: u16, name: &str| -> WireId {
        let id = WireId(db.wires.len() as u32);
        db.wires.push(WireInfo {
            id,
            name: name.into(),
            coord: TileCoord { x, y: 0 },
            uphill: Vec::new(),
            downhill: Vec::new(),
        });
        id
    };
    let add_p = |db: &mut ChipDb, src: WireId, dst: WireId, delay_ps: i32, is_clock: bool| {
        let id = PipId(db.pips.len() as u32);
        db.pips.push(PipInfo {
            id,
            src,
            dst,
            delay: DelayPair::uniform(delay_ps),
            is_clock,
        });
        db.wires[src.0 as usize].downhill.push(id);
        db.wires[dst.0 as usize].uphill.push(id);
    };
    let add_bel = |db: &mut ChipDb, kind: &str, pin: &str, w: WireId| -> BelId {
        let id = BelId(db.bels.len() as u32);
        let mut pins = BTreeMap::new();
        pins.insert(pin.into(), w);
        db.bels.push(BelInfo {
            id,
            name: format!("B{}", id.0),
            kind: kind.into(),
            coord: db.wires[w.0 as usize].coord,
            z: id.0 as u16,
            pins,
        });
        id
    };

    let d0 = add_w(&mut db, 0, "clk0_drv");
    let d1 = add_w(&mut db, 0, "clk1_drv");
    let shared_gclk = add_w(&mut db, 1, "shared_gclk");
    let alt_gclk = add_w(&mut db, 1, "alt_gclk");
    let fabric_detour = add_w(&mut db, 1, "fabric_detour");
    let s0 = add_w(&mut db, 2, "clk0_sink");
    let s1 = add_w(&mut db, 2, "clk1_sink");
    // Both clocks contend for shared_gclk on iter 0; on iter 1, clk1 must pick
    // alt_gclk (even though it is slower than fabric_detour) rather than falling
    // off the global clock tree onto general fabric.
    add_p(&mut db, d0, shared_gclk, 50, true);
    add_p(&mut db, d1, shared_gclk, 50, true);
    add_p(&mut db, shared_gclk, s0, 50, true);
    add_p(&mut db, shared_gclk, s1, 50, true);
    add_p(&mut db, d1, alt_gclk, 250, true);
    add_p(&mut db, alt_gclk, s1, 250, true);
    add_p(&mut db, d1, fabric_detour, 10, false);
    add_p(&mut db, fabric_detour, s1, 10, false);

    let mut nl = Netlist::new("two_clks_alt");
    let c0 = nl.add_net("clk0");
    let c1 = nl.add_net("clk1");
    nl.nets[c0].is_clock = true;
    nl.nets[c1].is_clock = true;
    let b0 = nl.add_cell("b0", "IOB");
    let b1 = nl.add_cell("b1", "IOB");
    let f0 = nl.add_cell("f0", "DFF");
    let f1 = nl.add_cell("f1", "DFF");
    nl.connect(b0, "O", PortDir::Output, c0).unwrap();
    nl.connect(b1, "O", PortDir::Output, c1).unwrap();
    nl.connect(f0, "CLK", PortDir::Input, c0).unwrap();
    nl.connect(f1, "CLK", PortDir::Input, c1).unwrap();

    let mut pr = PlacedRouted::default();
    pr.cell_to_bel.insert(b0, add_bel(&mut db, "IOB", "O", d0));
    pr.cell_to_bel.insert(b1, add_bel(&mut db, "IOB", "O", d1));
    pr.cell_to_bel
        .insert(f0, add_bel(&mut db, "DFF", "CLK", s0));
    pr.cell_to_bel
        .insert(f1, add_bel(&mut db, "DFF", "CLK", s1));
    let packed = PackedDesign::from_netlist(nl);

    PathFinderRouter::default()
        .route(RouteTarget::new(&db, &MockArch, &packed), &mut pr)
        .unwrap();
    archcheck(&db, &MockArch, &packed, &pr).unwrap();
    for &pid in &pr.net_pips[&c1] {
        assert!(
            db.pip_is_clock(pid),
            "clk1 spilled onto non-clock fabric PIP {pid:?} despite alternate clock branch"
        );
    }
}

#[test]
fn multi_target_free_pin_astar_avoids_detour_and_reports_move() {
    use siloom_physdb::{BelInfo, DelayPair, DeviceMeta, PipInfo, WireInfo};
    let mut db = ChipDb {
        meta: DeviceMeta {
            family: "mock".into(),
            part: "mock".into(),
            package: "mock".into(),
            speed_grade: "0".into(),
            source_version: "test".into(),
            width: 3,
            height: 1,
        },
        bels: Vec::new(),
        wires: Vec::new(),
        pips: Vec::new(),
    };
    let add_w = |db: &mut ChipDb, x: u16, name: &str| -> WireId {
        let id = WireId(db.wires.len() as u32);
        db.wires.push(WireInfo {
            id,
            name: name.into(),
            coord: TileCoord { x, y: 0 },
            uphill: Vec::new(),
            downhill: Vec::new(),
        });
        id
    };
    let add_p = |db: &mut ChipDb, src: WireId, dst: WireId, delay_ps: i32| {
        let id = PipId(db.pips.len() as u32);
        db.pips.push(PipInfo {
            id,
            src,
            dst,
            delay: DelayPair::uniform(delay_ps),
            is_clock: false,
        });
        db.wires[src.0 as usize].downhill.push(id);
        db.wires[dst.0 as usize].uphill.push(id);
    };

    let drv = add_w(&mut db, 0, "drv");
    let mid_slow = add_w(&mut db, 1, "mid_slow");
    let mid_fast = add_w(&mut db, 1, "mid_fast");
    let i3 = add_w(&mut db, 2, "i3");
    let i2 = add_w(&mut db, 2, "i2");
    // Nominal I3 path takes 1,000 ps; free alt I2 path takes 200 ps (+90 ps cell diff = 290 ps).
    add_p(&mut db, drv, mid_slow, 500);
    add_p(&mut db, mid_slow, i3, 500);
    add_p(&mut db, drv, mid_fast, 100);
    add_p(&mut db, mid_fast, i2, 100);

    let drv_bel = BelId(0);
    db.bels.push(BelInfo {
        id: drv_bel,
        name: "DRV".into(),
        kind: "LUT4".into(),
        coord: TileCoord { x: 0, y: 0 },
        z: 0,
        pins: BTreeMap::from([("F".into(), drv)]),
    });
    let sink_bel = BelId(1);
    db.bels.push(BelInfo {
        id: sink_bel,
        name: "SINK".into(),
        kind: "LUT4".into(),
        coord: TileCoord { x: 2, y: 0 },
        z: 0,
        pins: BTreeMap::from([("I3".into(), i3), ("I2".into(), i2)]),
    });

    let mut nl = Netlist::new("free_pin_test");
    let net = nl.add_net("n");
    let c_drv = nl.add_cell("drv", "LUT4");
    let c_sink = nl.add_cell("sink", "LUT4");
    nl.connect(c_drv, "F", PortDir::Output, net).unwrap();
    nl.connect(c_sink, "I3", PortDir::Input, net).unwrap();

    let mut pr = PlacedRouted::default();
    pr.cell_to_bel.insert(c_drv, drv_bel);
    pr.cell_to_bel.insert(c_sink, sink_bel);
    let packed = PackedDesign::from_netlist(nl);

    let mut free_pins = FreePinAlts::new();
    let i3_key = packed.netlist.pin_key(c_sink, "I3").unwrap();
    free_pins.insert(i3_key, vec![("I3".into(), i3, 0), ("I2".into(), i2, 90)]);

    let mut ctx = RouterCtx::new(&db, &MockArch, 1);
    ctx.route(
        RouteTarget::new(&db, &MockArch, &packed),
        &mut pr,
        Criticality::nets(&BTreeMap::from([(net, 1000)])),
        RouteOptions::new(8).free_pins(&free_pins),
    )
    .unwrap();
    let moves = ctx.take_pin_moves();
    assert_eq!(moves.get(&i3_key).map(String::as_str), Some("I2"));
    assert!(pr.net_pips[&net].iter().any(|&p| db.pip_dst(p) == Some(i2)));
}

#[test]
fn min_heap4_orders_deterministically_by_f_then_wire() {
    let mut h = MinHeap4::new();
    let inputs = [
        (50, WireId(3)),
        (10, WireId(7)),
        (10, WireId(2)),
        (30, WireId(1)),
        (10, WireId(5)),
        (5, WireId(9)),
        (20, WireId(4)),
        (50, WireId(0)),
        (15, WireId(6)),
    ];
    for (f, wire) in inputs {
        h.push(HeapEntry { f, g: f, wire });
    }
    let mut popped = Vec::new();
    while let Some(e) = h.pop() {
        popped.push((e.f, e.wire.0));
    }
    let mut expected: Vec<(i64, u32)> = inputs.iter().map(|&(f, w)| (f, w.0)).collect();
    expected.sort_unstable();
    assert_eq!(popped, expected);
}

#[test]
fn dead_end_tile_local_flags_prune_trapped_wires_only() {
    use siloom_physdb::{DelayPair, DeviceMeta, PipInfo, WireInfo};
    let mut db = ChipDb {
        meta: DeviceMeta {
            family: "test".into(),
            part: "t".into(),
            package: String::new(),
            speed_grade: String::new(),
            source_version: String::new(),
            width: 3,
            height: 1,
        },
        bels: Vec::new(),
        wires: Vec::new(),
        pips: Vec::new(),
    };
    let add_w = |db: &mut ChipDb, x: u16, name: &str| -> WireId {
        let id = WireId(db.wires.len() as u32);
        db.wires.push(WireInfo {
            id,
            name: name.into(),
            coord: TileCoord { x, y: 0 },
            uphill: Vec::new(),
            downhill: Vec::new(),
        });
        id
    };
    let add_p = |db: &mut ChipDb, src: WireId, dst: WireId| {
        let id = PipId(db.pips.len() as u32);
        db.pips.push(PipInfo {
            id,
            src,
            dst,
            delay: DelayPair::uniform(100),
            is_clock: false,
        });
        db.wires[src.0 as usize].downhill.push(id);
        db.wires[dst.0 as usize].uphill.push(id);
    };
    // Tile 0: drv -> local_bridge -> exit_w -> Tile 1: sink_pin
    // Tile 0 also has trapped_a -> trapped_b (never exits tile 0).
    let drv = add_w(&mut db, 0, "drv");
    let local_bridge = add_w(&mut db, 0, "local_bridge");
    let exit_w = add_w(&mut db, 0, "exit_w");
    let trapped_a = add_w(&mut db, 0, "trapped_a");
    let trapped_b = add_w(&mut db, 0, "trapped_b");
    let sink_pin = add_w(&mut db, 1, "sink_pin");
    add_p(&mut db, drv, local_bridge);
    add_p(&mut db, local_bridge, exit_w);
    add_p(&mut db, exit_w, sink_pin);
    add_p(&mut db, drv, trapped_a);
    add_p(&mut db, trapped_a, trapped_b);

    let pg = PreparedGraph::new_with_max_span(&db, FABRIC_PIP_MAX_SPAN);
    let fg = pg.as_fast();
    let up = UphillGraph::build(&fg);
    let mut st = RouteState::new(db.wires.len(), FABRIC_PIP_MAX_SPAN);
    st.init_static_meta(&fg, &up);

    // `local_bridge` reaches `exit_w` intra-tile, so it CAN exit tile 0.
    assert_ne!(
        st.wires[local_bridge.0 as usize].flags & WIRE_FLAG_CAN_EXIT_TILE_DOWN,
        0
    );
    // `trapped_a` and `trapped_b` cannot exit tile 0 -> pruned when targeting tile 1.
    assert_eq!(
        st.wires[trapped_a.0 as usize].flags & WIRE_FLAG_CAN_EXIT_TILE_DOWN,
        0
    );
    assert!(ClassAwarePolicy::prune_downhill(
        st.wires[trapped_a.0 as usize].flags,
        st.wires[trapped_a.0 as usize].coord,
        1,
        0,
        false,
        true,
    ));
    // Never pruned when targeting tile 0 itself or when `v == target`.
    assert!(!ClassAwarePolicy::prune_downhill(
        st.wires[trapped_a.0 as usize].flags,
        st.wires[trapped_a.0 as usize].coord,
        0,
        0,
        false,
        true,
    ));
    assert!(!ClassAwarePolicy::prune_downhill(
        st.wires[sink_pin.0 as usize].flags,
        st.wires[sink_pin.0 as usize].coord,
        1,
        0,
        true,
        true,
    ));
}

#[test]
fn deterministic_fuzz_random_netlists_route_legal_and_1t_4t_bit_exact() {
    let db = ChipDb::mock_grid(8, 8);
    let arch = MockArch;
    let lut_bels: Vec<BelId> = db
        .bels
        .iter()
        .filter(|b| b.kind == "LUT4")
        .map(|b| b.id)
        .collect();
    let mut rng: u64 = 0xfeed_face_cafe_beef;
    let next_u64 = |s: &mut u64| -> u64 {
        *s = s
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        *s
    };

    for seed in 0..12u32 {
        let mut nl = Netlist::new(format!("route_fuzz_{seed}"));
        let n_cells = 10 + (next_u64(&mut rng) as usize % 12);
        let mut bels = lut_bels.clone();
        // Deterministic Fisher-Yates shuffle for BEL assignment.
        for i in (1..bels.len()).rev() {
            let j = (next_u64(&mut rng) as usize) % (i + 1);
            bels.swap(i, j);
        }

        let mut pr_base = PlacedRouted::default();
        let mut nets = Vec::new();
        for (i, &bel) in bels.iter().enumerate().take(n_cells) {
            let c = nl.add_cell(format!("c_{i}"), "LUT4");
            pr_base.cell_to_bel.insert(c, bel);
            let o = nl.add_net(format!("n_{i}"));
            nl.connect(c, "F", PortDir::Output, o).unwrap();
            if !nets.is_empty() {
                let arity = 1 + (next_u64(&mut rng) as usize % 3);
                let mut used = Vec::new();
                for p in 0..arity {
                    let pick = nets[next_u64(&mut rng) as usize % nets.len()];
                    if !used.contains(&pick) {
                        used.push(pick);
                        nl.connect(c, &format!("I{p}"), PortDir::Input, pick)
                            .unwrap();
                    }
                }
            }
            nets.push(o);
        }

        let packed = PackedDesign::from_netlist(nl);
        let mut pr_1t = pr_base.clone();
        let mut pr_4t = pr_base;
        RouterCtx::new(&db, &arch, 1)
            .route(
                RouteTarget::new(&db, &arch, &packed),
                &mut pr_1t,
                Criticality::NONE,
                RouteOptions::new(64).parallel(true),
            )
            .expect("1T route must succeed");
        RouterCtx::new(&db, &arch, 4)
            .route(
                RouteTarget::new(&db, &arch, &packed),
                &mut pr_4t,
                Criticality::NONE,
                RouteOptions::new(64).parallel(true),
            )
            .expect("4T route must succeed");

        archcheck(&db, &arch, &packed, &pr_1t).expect("1T route must pass archcheck");
        assert_eq!(
            pr_1t.net_pips, pr_4t.net_pips,
            "1T vs 4T routing diverged on fuzz seed {seed}"
        );
    }
}

/// Wrapper around [`ChipDb`] that exposes opaque wire-tile classes derived from
/// each wire's tile-local name suffix (with an optional sparse ID multiplier to
/// exercise dense remapping).
struct ClassedDb {
    inner: ChipDb,
    classes: Vec<u32>,
}

impl ClassedDb {
    fn from_mock_grid(w: u16, h: u16, sparse: bool) -> Self {
        let inner = ChipDb::mock_grid(w, h);
        let mut sym = BTreeMap::<&str, u32>::new();
        let classes = inner
            .wires
            .iter()
            .map(|wi| {
                let local = wi.name.split_once('_').map_or(wi.name.as_str(), |(_, l)| l);
                let next = sym.len() as u32;
                let id = *sym.entry(local).or_insert(next);
                if sparse && id == 0 {
                    u32::MAX
                } else if sparse {
                    id.saturating_mul(100_003)
                } else {
                    id
                }
            })
            .collect();
        Self { inner, classes }
    }
}

impl DeviceView for ClassedDb {
    fn meta(&self) -> &siloom_physdb::DeviceMeta {
        self.inner.meta()
    }
    fn num_bels(&self) -> usize {
        self.inner.num_bels()
    }
    fn num_wires(&self) -> usize {
        self.inner.num_wires()
    }
    fn num_pips(&self) -> usize {
        self.inner.num_pips()
    }
    fn bel_coord(&self, bel: BelId) -> Option<TileCoord> {
        self.inner.bel_coord(bel)
    }
    fn bel_kind(&self, bel: BelId) -> Option<&str> {
        self.inner.bel_kind(bel)
    }
    fn bel_z(&self, bel: BelId) -> Option<u16> {
        self.inner.bel_z(bel)
    }
    fn bel_pin_wire(&self, bel: BelId, pin: &str) -> Option<WireId> {
        self.inner.bel_pin_wire(bel, pin)
    }
    fn bel_pins(&self, bel: BelId) -> Vec<(&str, WireId)> {
        self.inner.bel_pins(bel)
    }
    fn wire_coord(&self, wire: WireId) -> Option<TileCoord> {
        self.inner.wire_coord(wire)
    }
    fn wire_downhill_pips(&self, wire: WireId) -> Option<&[PipId]> {
        self.inner.wire_downhill_pips(wire)
    }
    fn pip_src(&self, pip: PipId) -> Option<WireId> {
        self.inner.pip_src(pip)
    }
    fn pip_dst(&self, pip: PipId) -> Option<WireId> {
        self.inner.pip_dst(pip)
    }
    fn pip_delay(&self, pip: PipId) -> Option<siloom_physdb::DelayPair> {
        self.inner.pip_delay(pip)
    }
    fn pip_is_clock(&self, pip: PipId) -> bool {
        self.inner.pip_is_clock(pip)
    }
    fn wire_tile_classes(&self) -> Option<Vec<u32>> {
        Some(self.classes.clone())
    }
}

#[test]
fn tile_lookahead_sparse_ids_empty_targets_and_reuse() {
    let db = ClassedDb::from_mock_grid(8, 8, true);
    let arch = MockArch;
    let prepared = PreparedGraph::new_with_max_span(&db, FABRIC_PIP_MAX_SPAN);
    let graph = prepared.as_fast();
    let uphill = UphillGraph::build(&graph);
    let mut state = RouteState::new(graph.wire_coords.len(), FABRIC_PIP_MAX_SPAN);
    state.init_static_meta(&graph, &uphill);

    let mut la = tile_la::TileLookahead::new(&graph, &state.wires, &db.classes)
        .expect("sparse classes including u32::MAX must build cleanly");
    assert_eq!(la.delay_ps(&[], WireId(0), TileCoord { x: 0, y: 0 }), None);

    let lut = |x: u16, y: u16| {
        db.inner
            .bels
            .iter()
            .find(|b| b.kind == "LUT4" && b.coord == TileCoord { x, y } && b.z == 0)
            .unwrap()
            .id
    };
    let pin_i0 = db.bel_pin_wire(lut(4, 4), "I0").unwrap();
    let pin_i1 = db.bel_pin_wire(lut(4, 4), "I1").unwrap();
    la.ensure_targets(
        &uphill,
        &state.wires,
        &[pin_i0],
        FABRIC_PIP_MAX_SPAN,
        None,
        false,
    );
    assert!(la.target(pin_i0, TileCoord { x: 4, y: 4 }, 0).is_some());
    assert!(la.target(pin_i1, TileCoord { x: 4, y: 4 }, 0).is_none());
    // Extending for a second sink class preserves the first and adds the second.
    la.ensure_targets(
        &uphill,
        &state.wires,
        &[pin_i1],
        FABRIC_PIP_MAX_SPAN,
        None,
        false,
    );
    assert!(la.target(pin_i0, TileCoord { x: 4, y: 4 }, 0).is_some());
    assert!(la.target(pin_i1, TileCoord { x: 4, y: 4 }, 0).is_some());

    // Reusing one RouterCtx across two designs with different sink pins succeeds legally.
    let mut ctx = RouterCtx::new(&db, &arch, 2);
    for pin in ["I0", "I1"] {
        let mut nl = Netlist::new("reuse");
        let a = nl.add_cell("a", "LUT4");
        let b = nl.add_cell("b", "LUT4");
        let n = nl.add_net("n");
        nl.connect(a, "F", PortDir::Output, n).unwrap();
        nl.connect(b, pin, PortDir::Input, n).unwrap();
        let packed = PackedDesign::from_netlist(nl);
        let mut pr = PlacedRouted::default();
        pr.cell_to_bel.insert(a, lut(1, 1));
        pr.cell_to_bel.insert(b, lut(6, 6));
        ctx.route(
            RouteTarget::new(&db, &arch, &packed),
            &mut pr,
            Criticality::NONE,
            RouteOptions::new(32).parallel(true),
        )
        .unwrap();
        archcheck(&db, &arch, &packed, &pr).unwrap();
    }
}

#[test]
fn tile_lookahead_and_partial_ripup_bit_exact_1t_vs_4t() {
    let db = ClassedDb::from_mock_grid(8, 8, false);
    let arch = MockArch;
    let lut = |x: u16, y: u16, z: u16| {
        db.inner
            .bels
            .iter()
            .find(|b| b.kind == "LUT4" && b.coord == TileCoord { x, y } && b.z == z)
            .unwrap()
            .id
    };

    let mut nl = Netlist::new("classed_par");
    let mut pr_base = PlacedRouted::default();
    let mut cells = Vec::new();
    for y in 1..=6u16 {
        for x in 1..=4u16 {
            let c = nl.add_cell(format!("c_{x}_{y}"), "LUT4");
            pr_base.cell_to_bel.insert(c, lut(x, y, 0));
            cells.push(c);
        }
    }
    // Multi-sink fanout nets across quadrants so both tile_la and compute_keep run.
    for i in 0..8 {
        let n = nl.add_net(format!("m_{i}"));
        nl.connect(cells[i], "F", PortDir::Output, n).unwrap();
        for s in 0..3 {
            let dst = cells[(i * 3 + s + 8) % cells.len()];
            if dst != cells[i] {
                let _ = nl.connect(dst, &format!("I{}", s % 4), PortDir::Input, n);
            }
        }
    }
    let packed = PackedDesign::from_netlist(nl);
    let mut pr_1t = pr_base.clone();
    let mut pr_4t = pr_base;
    RouterCtx::new(&db, &arch, 1)
        .route(
            RouteTarget::new(&db, &arch, &packed),
            &mut pr_1t,
            Criticality::NONE,
            RouteOptions::new(64).parallel(true),
        )
        .unwrap();
    RouterCtx::new(&db, &arch, 4)
        .route(
            RouteTarget::new(&db, &arch, &packed),
            &mut pr_4t,
            Criticality::NONE,
            RouteOptions::new(64).parallel(true),
        )
        .unwrap();
    archcheck(&db, &arch, &packed, &pr_1t).unwrap();
    assert_eq!(pr_1t.net_pips, pr_4t.net_pips);
}

#[test]
fn compute_keep_preserves_clean_branch_and_rejects_contested_driver() {
    use siloom_physdb::{DelayPair, DeviceMeta, PipInfo, WireInfo};

    // Tiny 3-wire Y-tree: drv(0) -> clean_sink(1) via pip 0, drv(0) -> dirty_sink(2) via pip 1.
    let db = ChipDb {
        meta: DeviceMeta {
            family: "keep".into(),
            part: "KEEP".into(),
            package: "V".into(),
            speed_grade: "1".into(),
            source_version: "test".into(),
            width: 2,
            height: 2,
        },
        bels: Vec::new(),
        wires: vec![
            WireInfo {
                id: WireId(0),
                name: "drv".into(),
                coord: TileCoord { x: 0, y: 0 },
                uphill: vec![],
                downhill: vec![PipId(0), PipId(1)],
            },
            WireInfo {
                id: WireId(1),
                name: "s1".into(),
                coord: TileCoord { x: 1, y: 0 },
                uphill: vec![PipId(0)],
                downhill: vec![],
            },
            WireInfo {
                id: WireId(2),
                name: "s2".into(),
                coord: TileCoord { x: 0, y: 1 },
                uphill: vec![PipId(1)],
                downhill: vec![],
            },
        ],
        pips: vec![
            PipInfo {
                id: PipId(0),
                src: WireId(0),
                dst: WireId(1),
                delay: DelayPair::uniform(120),
                is_clock: false,
            },
            PipInfo {
                id: PipId(1),
                src: WireId(0),
                dst: WireId(2),
                delay: DelayPair::uniform(150),
                is_clock: false,
            },
        ],
    };
    let prepared = PreparedGraph::new_with_max_span(&db, FABRIC_PIP_MAX_SPAN);
    let graph = prepared.as_fast();
    let mut state = RouteState::new(3, FABRIC_PIP_MAX_SPAN);
    let spec = NetSpec {
        id: NetId(0),
        drv: WireId(0),
        sinks: vec![WireId(1), WireId(2)],
        sink_crit: vec![0, 0],
        edge_crit: vec![0, 0],
        alt_targets: vec![vec![], vec![]],
        crit: 0,
        is_clock: false,
        bbox: (0, 1, 0, 1),
    };
    state.commit(&graph, &spec, vec![PipId(0), PipId(1)]);

    // Mark sink 2 contested: only branch 0->1 should be kept.
    state.wires[2].present_use = 2;
    let keep = compute_keep(&graph, &state, &spec).expect("clean branch should be kept");
    assert_eq!(keep.pips, vec![PipId(0)]);
    assert_eq!(keep.wires, vec![(WireId(1), 120)]);

    // Mark the driver contested: partial keep must fall back to full reroute.
    state.wires[0].present_use = 2;
    assert!(compute_keep(&graph, &state, &spec).is_none());
}
