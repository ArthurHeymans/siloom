use super::*;
use siloom_ir::{CellId, ConstBit, NetId, PortDir, Signal, TopPort};

fn port(nl: &mut Netlist, name: &str, dir: PortDir, nets: &[NetId]) {
    nl.top_ports.push(TopPort {
        name: name.into(),
        dir,
        bits: nets.iter().copied().map(Signal::Net).collect(),
    });
}

fn design(n: usize) -> (Netlist, Vec<NetId>) {
    let mut nl = Netlist::new("top");
    let inputs: Vec<_> = (0..n).map(|i| nl.add_net(format!("x{i}"))).collect();
    port(&mut nl, "x", PortDir::Input, &inputs);
    (nl, inputs)
}

fn lut(nl: &mut Netlist, name: &str, pins: &[NetId], init: &str) -> (CellId, NetId) {
    let n = pins.len();
    let cell = nl.add_cell(name, &format!("LUT{n}"));
    nl.cells[cell.0 as usize]
        .params
        .insert("INIT".into(), init.into());
    for (i, &net) in pins.iter().enumerate() {
        nl.connect(cell, &format!("I{i}"), PortDir::Input, net)
            .unwrap();
    }
    let out = nl.add_net(format!("{name}.out"));
    nl.connect(cell, "F", PortDir::Output, out).unwrap();
    (cell, out)
}

fn compare(a: &Netlist, b: &Netlist) -> EquivalenceResult {
    ConeEquivOracle::default().check_combinational(a, b)
}

fn lut_depth(nl: &Netlist, output: NetId) -> usize {
    let Some(driver) = &nl.nets[output.0 as usize].driver else {
        return 0;
    };
    let cell = &nl.cells[driver.cell.0 as usize];
    1 + cell
        .ports
        .iter()
        .filter_map(|pin| match (pin.dir, pin.signal) {
            (PortDir::Input, Signal::Net(net)) => Some(lut_depth(nl, net)),
            _ => None,
        })
        .max()
        .unwrap_or(0)
}

fn custom_fixed4_library() -> TechLibrary {
    let mut lib = TechLibrary::generic();
    lib.luts.push(LutSpec {
        kind: "CUSTOM_LUT4",
        arity: 4,
        output_port: "O",
        init_param: "LUT_INIT",
        family: "custom_lut4",
    });
    lib.flops.push(FlopSchema {
        kind_prefix: "CUSTOM_DFF",
        suffixes: &[""],
        allow_neg_prefix: false,
        clk_port: "C",
    });
    lib.comb_cells.push(CombCellSpec {
        kind: "CUSTOM_CARRY",
        inputs: &["I0", "I1", "CI"],
        output: "CO",
        table: 0xe8,
    });
    lib
}

mod physical {
    use super::*;
    use siloom_physdb::{
        Arch, BelId, ChipDb, DelayPair, MockArch, PackedDesign, PipId, PlacedRouted,
    };
    use siloom_sta::{SdcConstraints, StaEngine, TimingEngine};

    struct AsymmetricArch;

    impl Arch for AsymmetricArch {
        fn name(&self) -> &str {
            "asymmetric-test"
        }
        fn is_timing_endpoint(&self, nl: &Netlist, cell: &siloom_ir::Cell) -> bool {
            MockArch.is_timing_endpoint(nl, cell)
        }
        fn is_clock_port(&self, kind: &str, port: &str) -> bool {
            MockArch.is_clock_port(kind, port)
        }
        fn cell_delay(&self, kind: &str, input: &str, _output: &str) -> DelayPair {
            DelayPair::uniform(match (kind, input) {
                ("DFF", "CLK") => 400,
                (_, "I0") => 250,
                (_, "I1") => 50,
                _ => 100,
            })
        }
        fn bel_accepts_cell(&self, bel_kind: &str, kind: &str) -> bool {
            (bel_kind == "LUT4" && matches!(kind, "LUT2" | "LUT3" | "LUT4" | "CUSTOM_LUT4"))
                || bel_kind == kind
        }
    }

    struct Fixture {
        db: ChipDb,
        packed: PackedDesign,
        pr: PlacedRouted,
        sdc: SdcConstraints,
        lut: CellId,
        init_key: &'static str,
        late: NetId,
        early: NetId,
        output: NetId,
    }

    fn fixture(kind: &str, n: usize, init: u16, tied_path: bool) -> Fixture {
        let (mut nl, x) = design(n);
        let clk = nl.add_net("clk");
        port(&mut nl, "clk", PortDir::Input, &[clk]);
        let late = nl.add_net("late");
        let src = nl.add_cell("launch", "DFF");
        nl.connect(src, "CLK", PortDir::Input, clk).unwrap();
        nl.connect(src, "D", PortDir::Input, x[0]).unwrap();
        nl.connect(src, "Q", PortDir::Output, late).unwrap();
        let lut = nl.add_cell("swap_me", kind);
        let output = nl.add_net("lut_out");
        let (init_key, output_pin) = if kind == "CUSTOM_LUT4" {
            ("LUT_INIT", "O")
        } else {
            ("INIT", "F")
        };
        nl.cells[lut.0 as usize]
            .params
            .insert(init_key.into(), format!("0x{init:x}"));
        for (i, net) in std::iter::once(late)
            .chain(x[1..].iter().copied())
            .enumerate()
        {
            nl.connect(lut, &format!("I{i}"), PortDir::Input, net)
                .unwrap();
        }
        nl.connect(lut, output_pin, PortDir::Output, output)
            .unwrap();
        let sink = nl.add_cell("capture", "DFF");
        let q = nl.add_net("out");
        nl.connect(sink, "CLK", PortDir::Input, clk).unwrap();
        nl.connect(sink, "D", PortDir::Input, output).unwrap();
        nl.connect(sink, "Q", PortDir::Output, q).unwrap();
        port(&mut nl, "y", PortDir::Output, &[q]);
        let mut db = ChipDb::mock_grid(2, 1);
        let i1_wire = db.bels[0].pins["I1"];
        db.bels[0].pins.insert("ALT_I1".into(), i1_wire);
        let sink_bel = db
            .bels
            .iter()
            .find(|b| b.kind == "DFF" && b.coord.x == 1)
            .unwrap()
            .id;
        let mut pr = PlacedRouted::default();
        pr.cell_to_bel
            .extend([(lut, BelId(0)), (src, BelId(2)), (sink, sink_bel)]);
        if tied_path {
            // This equally late LUT cannot improve by swapping: both pins
            // are driven by the late net. A local win is not a global win.
            let (tied, out) = super::lut(&mut nl, "tied", &[late, late], "1000");
            port(&mut nl, "tied", PortDir::Output, &[out]);
            pr.cell_to_bel.insert(tied, BelId(1));
        }
        let mut packed = PackedDesign::from_netlist(nl);
        packed.pin_map.insert((lut, "I1".into()), "ALT_I1".into());
        if kind == "CUSTOM_LUT4" {
            packed.pin_map.insert((lut, "O".into()), "F".into());
        }
        let sdc = SdcConstraints::parse_subset("create_clock -period 0.6 clk").unwrap();
        Fixture {
            db,
            packed,
            pr,
            sdc,
            lut,
            init_key,
            late,
            early: x[1],
            output,
        }
    }

    #[test]
    fn swaps_asymmetric_pins_and_preserves_truth_tables() {
        let lib = super::custom_fixed4_library();
        for (kind, n, init, expected) in [
            ("LUT2", 2, 0x2, 0x4),
            ("LUT3", 3, 0x62, 0x64),
            ("LUT4", 4, 0xb319, 0xd519),
            ("CUSTOM_LUT4", 4, 0xb319, 0xd519),
        ] {
            let Fixture {
                db,
                mut packed,
                pr,
                sdc,
                lut,
                init_key,
                late,
                early,
                output,
            } = fixture(kind, n, init, false);
            let original = packed.netlist.clone();
            let pin_map = packed.pin_map.clone();
            let mut sta = StaEngine::default();
            let before = sta
                .full_analyze(&db, &AsymmetricArch, &packed, &pr, &sdc)
                .unwrap();
            assert_eq!(
                PhysicalPinSwapper::with_library(lib.clone())
                    .run(&db, &AsymmetricArch, &mut packed, &pr, &sdc, &mut sta)
                    .unwrap(),
                1,
                "{kind}"
            );
            let after = sta
                .incremental_update(&db, &AsymmetricArch, &packed, &pr, &sdc, &[])
                .unwrap();
            let independently_checked = StaEngine::default()
                .full_analyze(&db, &AsymmetricArch, &packed, &pr, &sdc)
                .unwrap();
            assert_eq!(after, independently_checked);
            assert_eq!((before.wns_ps, after.wns_ps), (-50, 150));
            assert_eq!(
                (
                    before.driver_arrival_max[&output].0,
                    after.driver_arrival_max[&output].0
                ),
                (650, 450)
            );
            let nl = &packed.netlist;
            let cell = &nl.cells[lut.0 as usize];
            assert_eq!(
                cell.params[init_key],
                format!("{expected:0width$b}", width = 1 << n)
            );
            assert_eq!(cell.ports[0].signal, Signal::Net(early));
            assert_eq!(cell.ports[1].signal, Signal::Net(late));
            for (net, pin) in [(early, "I0"), (late, "I1")] {
                let user = nl.nets[net.0 as usize]
                    .users
                    .iter()
                    .find(|u| u.cell == lut)
                    .unwrap();
                assert_eq!(nl.interner.resolve(user.port), pin);
            }
            assert_eq!(packed.pin_map, pin_map);
            assert_eq!(
                ConeEquivOracle::default()
                    .with_library(lib.clone())
                    .check_combinational(&original, nl),
                EquivalenceResult::Verified
            );
        }
    }

    #[test]
    fn non_improving_swap_restores_design_and_sta_cache() {
        let Fixture {
            db,
            mut packed,
            pr,
            sdc,
            ..
        } = fixture("LUT4", 4, 0xb319, true);
        let original = packed.clone();
        let mut sta = StaEngine::default();
        let before = sta
            .full_analyze(&db, &AsymmetricArch, &packed, &pr, &sdc)
            .unwrap();
        assert_eq!(
            PhysicalPinSwapper::default()
                .run(&db, &AsymmetricArch, &mut packed, &pr, &sdc, &mut sta)
                .unwrap(),
            0
        );
        let after = sta
            .incremental_update(&db, &AsymmetricArch, &packed, &pr, &sdc, &[])
            .unwrap();
        assert_eq!(before, after);
        assert_eq!(original.netlist.cells, packed.netlist.cells);
        assert_eq!(original.netlist.nets, packed.netlist.nets);
        assert_eq!(original.pin_map, packed.pin_map);
    }

    #[test]
    fn rejects_routed_design_without_mutation() {
        let Fixture {
            db,
            mut packed,
            mut pr,
            sdc,
            late,
            ..
        } = fixture("LUT2", 2, 0x2, false);
        pr.net_pips.insert(late, vec![PipId(0)]);
        let original = packed.clone();
        let err = PhysicalPinSwapper::default()
            .run(
                &db,
                &AsymmetricArch,
                &mut packed,
                &pr,
                &sdc,
                &mut StaEngine::default(),
            )
            .unwrap_err();
        assert!(err.to_string().contains("unrouted"));
        assert_eq!(original.netlist.cells, packed.netlist.cells);
        assert_eq!(original.netlist.nets, packed.netlist.nets);
    }

    struct UniformLutArch;

    impl Arch for UniformLutArch {
        fn name(&self) -> &str {
            "uniform-lut-test"
        }
        fn is_timing_endpoint(&self, nl: &Netlist, cell: &siloom_ir::Cell) -> bool {
            MockArch.is_timing_endpoint(nl, cell)
        }
        fn is_clock_port(&self, kind: &str, port: &str) -> bool {
            MockArch.is_clock_port(kind, port)
        }
        fn cell_delay(&self, kind: &str, input: &str, _output: &str) -> DelayPair {
            DelayPair::uniform(match (kind, input) {
                ("DFF", "CLK") => 1600,
                _ => 800,
            })
        }
        fn bel_accepts_cell(&self, bel_kind: &str, kind: &str) -> bool {
            (bel_kind == "LUT4" && matches!(kind, "LUT1" | "LUT2" | "LUT3" | "LUT4"))
                || bel_kind == kind
        }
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
        let (mut nl, x) = design(8);
        let clk = nl.add_net("clk");
        port(&mut nl, "clk", PortDir::Input, &[clk]);

        // Launch flip-flop creates a late-arriving physical boundary signal (1600 ps).
        let late = nl.add_net("late");
        let launch = nl.add_cell("launch_late", "DFF");
        nl.connect(launch, "CLK", PortDir::Input, clk).unwrap();
        nl.connect(launch, "D", PortDir::Input, x[0]).unwrap();
        nl.connect(launch, "Q", PortDir::Output, late).unwrap();

        // Critical cone: 5-input AND with `late` buried at depth 2 (arrival = 3200 ps).
        let (_, c_l1) = super::lut(&mut nl, "c_l1", &[late, x[1]], "1000");
        let (_, c_l2) = super::lut(&mut nl, "c_l2", &[x[2], x[3], x[4]], "10000000");
        let (_, c_out) = super::lut(&mut nl, "c_out", &[c_l1, c_l2], "1000");
        let cap_crit = nl.add_cell("cap_crit", "DFF");
        let y_crit = nl.add_net("y_crit");
        nl.connect(cap_crit, "CLK", PortDir::Input, clk).unwrap();
        nl.connect(cap_crit, "D", PortDir::Input, c_out).unwrap();
        nl.connect(cap_crit, "Q", PortDir::Output, y_crit).unwrap();

        // Non-critical cone: 2-LUT cascade of 3 early inputs (arrival = 1600 ps).
        // If remapped, it would collapse into 1 LUT3, so preserving both LUTs proves
        // the non-critical cone was left untouched.
        let (nc_l1_id, nc_l1) = super::lut(&mut nl, "nc_l1", &[x[5], x[6]], "1000");
        let (nc_out_id, nc_out) = super::lut(&mut nl, "nc_out", &[nc_l1, x[7]], "1000");
        let cap_nc = nl.add_cell("cap_nc", "DFF");
        let y_nc = nl.add_net("y_nc");
        nl.connect(cap_nc, "CLK", PortDir::Input, clk).unwrap();
        nl.connect(cap_nc, "D", PortDir::Input, nc_out).unwrap();
        nl.connect(cap_nc, "Q", PortDir::Output, y_nc).unwrap();
        port(&mut nl, "y", PortDir::Output, &[y_crit, y_nc]);

        let db = ChipDb::mock_grid(4, 4);
        let sdc = SdcConstraints::parse_subset("create_clock -period 3.0 clk").unwrap();
        let before_packed = PackedDesign::from_netlist(nl.clone());
        let before_pr = place_all(&db, &before_packed.netlist);
        let before_report = StaEngine::default()
            .full_analyze(&db, &UniformLutArch, &before_packed, &before_pr, &sdc)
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
        let nc_l1_before = original.cells[nc_l1_id.0 as usize].clone();
        let nc_out_before = original.cells[nc_out_id.0 as usize].clone();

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
            .full_analyze(&db, &UniformLutArch, &after_packed, &after_pr, &sdc)
            .unwrap();

        assert_eq!(after_report.driver_arrival_max[&c_out].0, 2400);
        assert!(
            after_report.driver_arrival_max[&c_out].0 < before_report.driver_arrival_max[&c_out].0
        );
        assert_eq!(after_report.driver_arrival_max[&nc_out].0, 1600);
        assert_eq!(compare(&original, &nl), EquivalenceResult::Verified);
    }

    #[test]
    fn physical_lut_remapper_returns_false_when_no_net_meets_threshold() {
        let (mut nl, x) = design(4);
        let (_, ab) = super::lut(&mut nl, "ab", &[x[0], x[1]], "1000");
        let (_, y) = super::lut(&mut nl, "y", &[ab, x[2], x[3]], "10000000");
        port(&mut nl, "y", PortDir::Output, &[y]);

        let db = ChipDb::mock_grid(2, 2);
        let sdc = SdcConstraints::default();
        let packed = PackedDesign::from_netlist(nl.clone());
        let pr = place_all(&db, &packed.netlist);
        let mut report = StaEngine::default()
            .full_analyze(&db, &UniformLutArch, &packed, &pr, &sdc)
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

    struct FastI3Arch;

    impl Arch for FastI3Arch {
        fn name(&self) -> &str {
            "fast-i3-test"
        }
        fn is_timing_endpoint(&self, nl: &Netlist, cell: &siloom_ir::Cell) -> bool {
            MockArch.is_timing_endpoint(nl, cell)
        }
        fn is_clock_port(&self, kind: &str, port: &str) -> bool {
            MockArch.is_clock_port(kind, port)
        }
        fn cell_delay(&self, kind: &str, input: &str, _output: &str) -> DelayPair {
            DelayPair::uniform(match (kind, input) {
                ("DFF", "CLK") => 400,
                (_, "I0") => 600,
                (_, "I1") => 450,
                (_, "I2") => 300,
                (_, "I3") => 100,
                _ => 100,
            })
        }
        fn bel_accepts_cell(&self, bel_kind: &str, kind: &str) -> bool {
            (bel_kind == "LUT4" && matches!(kind, "LUT2" | "LUT3" | "LUT4")) || bel_kind == kind
        }
    }

    #[test]
    fn routed_aware_pin_swap_moves_late_routed_net_to_fastest_pin_and_improves_wns() {
        use siloom_physdb::archcheck;
        use siloom_route::{PathFinderRouter, Router};

        let mut nl = Netlist::new("routed_pin_swap");
        let clk_gen = nl.add_cell("clk_gen", "LUT4");
        nl.cells[clk_gen.0 as usize]
            .params
            .insert("INIT".into(), "0xffff".into());
        nl.cells[clk_gen.0 as usize]
            .attrs
            .insert("keep".into(), "1".into());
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
        let (lut_id, lut_out) = super::lut(&mut nl, "u_lut", &q_nets, "0xb319");
        let cap = nl.add_cell("capture", "DFF");
        let y = nl.add_net("y");
        nl.connect(cap, "CLK", PortDir::Input, clk).unwrap();
        nl.connect(cap, "D", PortDir::Input, lut_out).unwrap();
        nl.connect(cap, "Q", PortDir::Output, y).unwrap();
        port(&mut nl, "y", PortDir::Output, &[y]);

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

        let mut packed = PackedDesign::from_netlist(nl);
        let original_nl = packed.netlist.clone();
        let sdc = SdcConstraints::parse_subset("create_clock -period 1.5 clk").unwrap();
        let mut sta = StaEngine::default();

        // Pre-route pin swapping sees identical DFF Q arrivals (400ps) and does 0 swaps.
        assert_eq!(
            PhysicalPinSwapper::default()
                .run(&db, &FastI3Arch, &mut packed, &pr, &sdc, &mut sta)
                .unwrap(),
            0
        );

        // Route the design so real wire delays create a large arrival skew.
        PathFinderRouter::default()
            .route(&db, &FastI3Arch, &packed, &mut pr)
            .unwrap();
        archcheck(&db, &FastI3Arch, &packed, &pr).unwrap();
        let before = sta
            .full_analyze(&db, &FastI3Arch, &packed, &pr, &sdc)
            .unwrap();

        let swaps = PhysicalPinSwapper::default()
            .run_routed_aware(&db, &FastI3Arch, &mut packed, &mut pr, &sdc, &mut sta)
            .unwrap();
        assert!(
            swaps >= 1,
            "expected routed-aware pin swap to accept >= 1 swap"
        );
        archcheck(&db, &FastI3Arch, &packed, &pr).unwrap();

        let after = StaEngine::default()
            .full_analyze(&db, &FastI3Arch, &packed, &pr, &sdc)
            .unwrap();
        assert_eq!(
            sta.incremental_update(&db, &FastI3Arch, &packed, &pr, &sdc, &[])
                .unwrap(),
            after
        );

        // Late-arriving far net `q_0` must now be assigned to fastest LUT pin `I3`.
        let i3_sig = packed.netlist.cells[lut_id.0 as usize]
            .ports
            .iter()
            .find(|p| packed.netlist.interner.resolve(p.port) == "I3")
            .unwrap()
            .signal;
        assert_eq!(i3_sig, Signal::Net(q_nets[0]));

        // Truth-table permutation must be formally equivalent to the original netlist.
        assert_eq!(
            ConeEquivOracle::default().check_combinational(&original_nl, &packed.netlist),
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
        amb.cells[l_amb.0 as usize]
            .params
            .insert("INIT".into(), "1010".into());
        amb.connect(l_amb, "I2", PortDir::Input, a).unwrap();
        amb.connect(l_amb, "I3", PortDir::Input, b).unwrap();
        amb.connect(l_amb, "F", PortDir::Output, out).unwrap();
        let lib = TechLibrary::generic();
        assert!(crate::cone::parse_lut_partial(&amb, &amb.cells[l_amb.0 as usize], &lib).is_err());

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
        nl.cells[lut.0 as usize]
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
            &FastI3Arch,
            &mut packed,
            &pr,
        );
        assert_eq!(swaps, 1);
        // Late net `n_far` must move onto fastest pin `I3`, and INIT must permute
        // `I2 & !I3` -> `!I2 & I3` (bits 8..11 = 1 -> `0000111100000000`).
        let i3 = packed.netlist.cells[lut.0 as usize]
            .ports
            .iter()
            .find(|p| packed.netlist.interner.resolve(p.port) == "I3")
            .unwrap()
            .signal;
        assert_eq!(i3, Signal::Net(n_far));
        assert_eq!(
            packed.netlist.cells[lut.0 as usize].params["INIT"],
            "0000111100000000"
        );
    }
}

#[test]
fn mapper_absorbs_the_late_input_into_the_output_lut() {
    use std::collections::BTreeMap;

    fn arrival(nl: &Netlist, net: NetId, late: NetId) -> i32 {
        match &nl.nets[net.0 as usize].driver {
            None => {
                if net == late {
                    900
                } else {
                    0
                }
            }
            Some(driver) => {
                100 + nl.cells[driver.cell.0 as usize]
                    .ports
                    .iter()
                    .filter_map(|pin| match (pin.dir, pin.signal) {
                        (PortDir::Input, Signal::Net(n)) => Some(arrival(nl, n, late)),
                        _ => None,
                    })
                    .max()
                    .unwrap_or(0)
            }
        }
    }

    let (mut orig, x) = design(5);
    let (_, ab) = lut(&mut orig, "ab", &x[..2], "1000");
    let (_, cde) = lut(&mut orig, "cde", &x[2..], "10000000");
    let (_, y) = lut(&mut orig, "out", &[ab, cde], "1000");
    port(&mut orig, "y", PortDir::Output, &[y]);
    let mut depth = orig.clone();
    AigLutMapper::default().run(&mut depth).unwrap();
    // By symmetry there are several depth- and area-equivalent covers. Mark
    // a primary input that the deterministic unit-depth cover puts two LUTs away.
    let late = *x.iter().find(|&&n| arrival(&depth, y, n) == 1100).unwrap();
    let mut timing = orig.clone();
    AigLutMapper::default()
        .map_with_arrivals(&mut timing, &BTreeMap::from([(late, 900)]), 100)
        .unwrap();
    assert_eq!(arrival(&timing, y, late), 1000);
    assert_eq!(lut_depth(&timing, y), 2);
    assert_eq!(timing.cells.len(), 2);
    assert_eq!(compare(&orig, &timing), EquivalenceResult::Verified);
}

#[test]
fn aig_strashes_folds_and_sweeps() {
    let mut aig = Aig::default();
    let a = aig.add_pi(0);
    let b = aig.add_pi(1);
    assert_eq!(aig.add_pi(0), a);
    let dead = aig.add_pi(2);
    let dead = aig.add_and(dead, b);
    let ab = aig.add_and(a, b);
    assert_eq!(aig.add_and(b, a), ab);
    assert_eq!(aig.add_and(a, a), a);
    assert_eq!(aig.add_and(a, a.inv()), AigLit::FALSE);
    assert_eq!(aig.add_and(a, AigLit::FALSE), AigLit::FALSE);
    assert_eq!(aig.add_and(a, AigLit::TRUE), a);
    assert_eq!(aig.add_and(a, ab), ab);
    assert_eq!(aig.add_and(a.inv(), ab.inv()), a.inv());
    assert_eq!(aig.add_and(a.inv(), ab), AigLit::FALSE);
    aig.pos.push(ab.inv());
    let remap = aig.sweep();
    assert!(remap[dead.node_index()].is_none());
    assert_eq!(aig.nodes().len(), 4);
    let a = remap[a.node_index()].unwrap();
    let b = remap[b.node_index()].unwrap();
    assert_eq!(aig.add_and(b, a), aig.pos[0].inv());
    assert_eq!(aig.truth_table(aig.pos[0], &[a, b]), Some(0b0111));
    assert_eq!(aig.truth_table(aig.pos[0], &[a]), None);
}

#[test]
fn shannon_decomposes_every_three_input_table_and_selected_four_input_tables() {
    let mut aig = Aig::default();
    let pis = [aig.add_pi(0), aig.add_pi(1), aig.add_pi(2), aig.add_pi(3)];
    for (inputs, tables) in [
        (&pis[..3], (0..=255).collect::<Vec<_>>()),
        (&pis[..], vec![0, 1, 0x8000, 0xb319, 0x6996, u16::MAX]),
    ] {
        for table in tables {
            let lit = aig.add_lut(inputs, table);
            assert_eq!(aig.truth_table(lit, inputs), Some(table));
        }
    }
    let xor = aig.add_lut(&[pis[0], pis[0]], 0b0110);
    assert_eq!(xor, AigLit::FALSE);
}

#[test]
fn mapper_removes_redundant_luts() {
    let (mut nl, x) = design(4);
    let (_, na) = lut(&mut nl, "not_a", &x[..1], "01");
    let (_, a) = lut(&mut nl, "recover_a", &[na], "01");
    let (_, mux) = lut(&mut nl, "mux_aa", &[a, x[0], x[2]], "8'hca");
    let (_, ab) = lut(&mut nl, "ab", &[mux, x[1]], "0x8");
    let (_, zero) = lut(&mut nl, "xor_self", &[x[3], x[3]], "0110");
    let (_, out) = lut(&mut nl, "out", &[ab, zero], "0110");
    port(&mut nl, "y", PortDir::Output, &[out]);
    let expected = nl.clone();
    AigLutMapper::default().run(&mut nl).unwrap();
    assert_eq!((expected.cells.len(), lut_depth(&expected, out)), (6, 5));
    assert_eq!((nl.cells.len(), lut_depth(&nl, out)), (1, 1));
    assert_eq!(nl.interner.resolve(nl.cells[0].kind), "LUT2");
    assert_eq!(nl.cells[0].params["INIT"], "1000");
    assert_eq!(compare(&expected, &nl), EquivalenceResult::Verified);
}

#[test]
fn cut_mapper_collapses_cascades_to_minimum_depth_and_keeps_family_ports() {
    let (mut nl, x) = design(6);
    let mut y = x[0];
    for (i, &b) in x.iter().enumerate().skip(1) {
        (_, y) = lut(&mut nl, &format!("and{i}"), &[y, b], "1000");
    }
    port(&mut nl, "y", PortDir::Output, &[y]);
    let original = nl.clone();
    AigLutMapper::default().run(&mut nl).unwrap();
    assert_eq!((original.cells.len(), lut_depth(&original, y)), (5, 5));
    assert_eq!((nl.cells.len(), lut_depth(&nl, y)), (2, 2));
    assert_eq!(compare(&original, &nl), EquivalenceResult::Verified);
    let root = &nl.nets[y.0 as usize].driver.as_ref().unwrap();
    assert_eq!(nl.interner.resolve(root.port), "F");
}

#[test]
fn cuts_cross_lut_port_conventions_and_reuse_a_boundary_driver() {
    let (mut nl, x) = design(6);
    let (_, tmp) = lut(&mut nl, "tmp", &x[..2], "1000");
    let (_, shared) = lut(&mut nl, "shared", &[tmp, x[2]], "1000");
    let (out, y) = lut(&mut nl, "out", &[shared, x[3], x[4], x[5]], "0x8000");
    let o = nl.interner.intern("O");
    nl.cells[out.0 as usize].ports.last_mut().unwrap().port = o;
    nl.nets[y.0 as usize].driver.as_mut().unwrap().port = o;
    port(&mut nl, "y", PortDir::Output, &[shared, y]);
    let original = nl.clone();
    AigLutMapper::default().run(&mut nl).unwrap();
    assert_eq!(nl.cells.len(), 2);
    assert_eq!(nl.nets[y.0 as usize].driver.as_ref().unwrap().port, o);
    assert_eq!(nl.nets[shared.0 as usize].users.len(), 1);
    assert_eq!(compare(&original, &nl), EquivalenceResult::Verified);
}

#[test]
fn custom_carry_and_flip_flop_are_fixed_boundaries() {
    let lib = custom_fixed4_library();
    let (mut nl, x) = design(4);
    let (_, tmp) = lut(&mut nl, "tmp", &x[..1], "01");
    let (_, carry_in) = lut(&mut nl, "carry_in", &[tmp], "01");
    let carry = nl.add_cell("carry", "CUSTOM_CARRY");
    let c = nl.add_net("c");
    nl.connect(carry, "CI", PortDir::Input, carry_in).unwrap();
    nl.connect(carry, "I0", PortDir::Input, x[1]).unwrap();
    nl.connect(carry, "I1", PortDir::Input, x[2]).unwrap();
    nl.connect(carry, "CO", PortDir::Output, c).unwrap();
    let ff = nl.add_cell("ff", "CUSTOM_DFF");
    let q = nl.add_net("q");
    nl.connect(ff, "D", PortDir::Input, c).unwrap();
    nl.connect(ff, "C", PortDir::Input, x[3]).unwrap();
    nl.connect(ff, "Q", PortDir::Output, q).unwrap();
    port(&mut nl, "y", PortDir::Output, &[q]);
    let original = nl.clone();
    AigLutMapper::with_library(lib.clone())
        .run(&mut nl)
        .unwrap();
    assert_eq!(nl.cells.len(), 3);
    for cell in &nl.cells[..2] {
        let before = original
            .cells
            .iter()
            .find(|c| c.hier_name == cell.hier_name)
            .unwrap();
        assert_eq!(before.ports, cell.ports);
    }
    assert_eq!(
        ConeEquivOracle::default()
            .with_library(lib)
            .check_combinational(&original, &nl),
        EquivalenceResult::Verified
    );
}

#[test]
fn custom_fixed_arity_lut_retains_primitive_and_init_convention() {
    let lib = custom_fixed4_library();
    let (mut nl, x) = design(1);
    let y = nl.add_net("y");
    let sb = nl.add_cell("sb", "CUSTOM_LUT4");
    nl.connect(sb, "O", PortDir::Output, y).unwrap();
    nl.connect(sb, "I0", PortDir::Input, x[0]).unwrap();
    for pin in ["I1", "I2", "I3"] {
        nl.connect_signal(sb, pin, PortDir::Input, Signal::Const(ConstBit::Zero))
            .unwrap();
    }
    nl.cells[sb.0 as usize]
        .params
        .insert("LUT_INIT".into(), "16'h5555".into());
    port(&mut nl, "y", PortDir::Output, &[y]);
    let expected = nl.clone();
    AigLutMapper::with_library(lib.clone())
        .run(&mut nl)
        .unwrap();
    assert_eq!(nl.interner.resolve(nl.cells[0].kind), "CUSTOM_LUT4");
    assert_eq!(nl.cells[0].params["LUT_INIT"], "0101010101010101");
    assert_eq!(nl.cells[0].ports.len(), 5);
    assert_eq!(
        ConeEquivOracle::default()
            .with_library(lib)
            .check_combinational(&expected, &nl),
        EquivalenceResult::Verified
    );
}

#[test]
fn mapper_preserves_fixed_cells_and_provenance_oracle_checks_flop_inputs() {
    let (mut nl, x) = design(3);
    let ib = nl.add_cell("ibuf", "IBUF");
    let buffered = nl.add_net("buffered");
    nl.connect(ib, "I", PortDir::Input, x[0]).unwrap();
    nl.connect(ib, "O", PortDir::Output, buffered).unwrap();
    let (_, tmp) = lut(&mut nl, "tmp", &[buffered], "01");
    let (root, d) = lut(&mut nl, "d", &[tmp], "01");
    let q = nl.add_net("q");
    let ff = nl.add_cell("ff", "DFF");
    nl.connect(ff, "D", PortDir::Input, d).unwrap();
    nl.connect(ff, "CLK", PortDir::Input, x[1]).unwrap();
    nl.connect(ff, "Q", PortDir::Output, q).unwrap();
    nl.cells[ff.0 as usize]
        .attrs
        .insert("keep".into(), "1".into());
    let (_, y) = lut(&mut nl, "y", &[q, x[2]], "0110");
    let ob = nl.add_cell("obuf", "OBUF");
    let pad = nl.add_net("pad");
    nl.connect(ob, "I", PortDir::Input, y).unwrap();
    nl.connect(ob, "O", PortDir::Output, pad).unwrap();
    port(&mut nl, "pad", PortDir::Output, &[pad]);
    let span = nl.provenance.parse_yosys_src("top.v:1.2-1.3")[0];
    nl.provenance.attach_cell_span(ff, span);
    nl.provenance.attach_cell_span(root, span);
    nl.provenance.attach_net_span(d, span);
    let expected = nl.clone();
    AigLutMapper::default().run(&mut nl).unwrap();
    assert_eq!(compare(&expected, &nl), EquivalenceResult::Verified);
    for &id in &[ff, ib, ob] {
        let mut original = expected.cells[id.0 as usize].clone();
        let after = nl
            .cells
            .iter()
            .find(|c| c.hier_name == original.hier_name)
            .unwrap();
        original.id = after.id;
        assert_eq!(&original, after);
    }
    let flop = nl.cells.iter().find(|c| c.hier_name == "ff").unwrap().id;
    let root = nl.nets[d.0 as usize].driver.as_ref().unwrap().cell;
    assert_eq!(
        nl.provenance.cell_spans(flop),
        nl.provenance.cell_spans(root)
    );
    assert_eq!(nl.provenance.cell_spans(root), nl.provenance.net_spans(d));
    nl.cells[root.0 as usize]
        .params
        .insert("INIT".into(), "01".into());
    assert!(
        matches!(compare(&expected, &nl), EquivalenceResult::Counterexample(details) if details.contains("ff.D differs"))
    );
}

#[test]
fn unknown_cells_are_fixed_by_mapper_and_not_verified_by_oracle() {
    let (mut nl, x) = design(1);
    let (_, tmp) = lut(&mut nl, "tmp", &x, "01");
    let (_, in_net) = lut(&mut nl, "feed", &[tmp], "01");
    let opaque = nl.add_cell("opaque", "UNKNOWN");
    let out_net = nl.add_net("opaque.out");
    nl.connect(opaque, "IN", PortDir::Input, in_net).unwrap();
    nl.connect(opaque, "OUT", PortDir::Output, out_net).unwrap();
    nl.cells[opaque.0 as usize]
        .params
        .insert("mode".into(), "2".into());
    let (_, y) = lut(&mut nl, "y", &[out_net], "01");
    port(&mut nl, "y", PortDir::Output, &[y]);
    let mut fixed = nl.cells[opaque.0 as usize].clone();
    AigLutMapper::default().run(&mut nl).unwrap();
    fixed.id = CellId(0);
    assert_eq!(nl.cells[0], fixed);
    assert!(nl.nets[in_net.0 as usize].driver.is_some());
    assert!(
        matches!(compare(&nl, &nl), EquivalenceResult::NotVerified(reason) if reason.contains("UNKNOWN"))
    );
}

#[test]
fn oracle_reports_init_flip_with_concrete_assignment() {
    let (mut a, x) = design(2);
    let (_, y) = lut(&mut a, "out", &x, "0110");
    port(&mut a, "y", PortDir::Output, &[y]);
    let mut b = a.clone();
    b.cells[0].params.insert("INIT".into(), "0100".into());
    assert_eq!(
        compare(&a, &b),
        EquivalenceResult::Counterexample(
            "y[0] differs: reference=1, candidate=0; inputs: x[0]=1, x[1]=0".into()
        )
    );
}

#[test]
fn oracle_rejects_loops_even_if_lut_has_constant_truth_table() {
    let (mut nl, x) = design(1);
    let y = nl.add_net("y");
    let c = nl.add_cell("loop", "LUT1");
    nl.cells[0].params.insert("INIT".into(), "00".into());
    nl.connect(c, "I0", PortDir::Input, y).unwrap();
    nl.connect(c, "F", PortDir::Output, y).unwrap();
    port(&mut nl, "y", PortDir::Output, &x);
    assert!(
        matches!(compare(&nl, &nl), EquivalenceResult::NotVerified(reason) if reason.contains("loop"))
    );
    assert!(AigLutMapper::default().run(&mut nl).is_err());
}

fn wide_and(n: usize, reverse: bool, last_init: &str) -> Netlist {
    let (mut nl, mut x) = design(n);
    if reverse {
        x.reverse();
    }
    let mut v = x[0];
    for (i, &b) in x.iter().enumerate().skip(1) {
        let init = if i + 1 == n { last_init } else { "1000" };
        (_, v) = lut(&mut nl, &format!("and{i}"), &[v, b], init);
    }
    port(&mut nl, "y", PortDir::Output, &[v]);
    nl
}

#[test]
fn oracle_exercises_sat_unsat_and_budget_exhaustion_for_large_cones() {
    let a = wide_and(16, false, "1000");
    let b = wide_and(16, true, "1000");
    assert_eq!(compare(&a, &b), EquivalenceResult::Verified);
    assert!(
        matches!(ConeEquivOracle::new(0).check_combinational(&a, &b), EquivalenceResult::NotVerified(reason) if reason.contains("SAT budget"))
    );
    let changed = wide_and(16, true, "0010");
    assert!(
        matches!(compare(&a, &changed), EquivalenceResult::Counterexample(reason) if reason.contains("x[15]=1") && reason.contains("x[0]="))
    );
}

#[test]
fn oracle_exhausts_fourteen_input_table_without_sat_budget() {
    let a = wide_and(14, false, "1000");
    let reordered = wide_and(14, true, "1000");
    let oracle = ConeEquivOracle::new(0);
    assert_eq!(
        oracle.check_combinational(&a, &reordered),
        EquivalenceResult::Verified
    );
    let b = wide_and(14, true, "0000");
    assert!(
        matches!(oracle.check_combinational(&a, &b), EquivalenceResult::Counterexample(reason)
        if (0..14).all(|i| reason.contains(&format!("x[{i}]=1"))))
    );
}

#[test]
fn oracle_matches_top_pins_across_net_renumbering_and_preserves_input_aliases() {
    let (mut a, x) = design(2);
    port(&mut a, "alias", PortDir::Input, &x[..1]);
    let (_, y) = lut(&mut a, "out", &x, "1000");
    port(&mut a, "y", PortDir::Output, &[y]);
    let mut b = Netlist::new("top");
    let b1 = b.add_net("x1");
    let b0 = b.add_net("x0");
    port(&mut b, "alias", PortDir::Input, &[b0]);
    port(&mut b, "x", PortDir::Input, &[b0, b1]);
    let (_, y) = lut(&mut b, "out", &[b0, b1], "1000");
    port(&mut b, "y", PortDir::Output, &[y]);
    assert_eq!(compare(&a, &b), EquivalenceResult::Verified);
    b.cells[0].params.insert("INIT".into(), "0000".into());
    assert!(
        matches!(compare(&a, &b), EquivalenceResult::Counterexample(reason) if reason.contains("alias[0]=1, x[0]=1, x[1]=1"))
    );
    b.top_ports[0].bits[0] = Signal::Net(b1);
    assert!(matches!(compare(&a, &b), EquivalenceResult::NotVerified(_)));
}

#[test]
fn deterministic_lut_network_fuzz() {
    let mut rng = 0xd1b5_4a32_d192_ed03_u64;
    let mut random = || {
        rng ^= rng << 13;
        rng ^= rng >> 7;
        rng ^= rng << 17;
        rng as u32 as usize
    };
    let (mut before, mut after) = (0, 0);
    for n in 4..=8 {
        for case in 0..20 {
            let (mut nl, mut nets) = design(n);
            for i in 0..18 {
                let k = 1 + (random() % 4);
                let inputs: Vec<_> = (0..k).map(|_| nets[random() % nets.len()]).collect();
                let pattern = (random() as u16) & truth_mask(k);
                let (_, out) = lut(
                    &mut nl,
                    &format!("lut_{i}"),
                    &inputs,
                    &format!("{pattern:0width$b}", width = 1 << k),
                );
                nets.push(out);
            }
            port(&mut nl, "y", PortDir::Output, &nets[nets.len() - 3..]);
            let mut a = nl.clone();
            let mut b = nl.clone();
            AigLutMapper::default().run(&mut a).unwrap();
            AigLutMapper::default().run(&mut b).unwrap();
            before += nl.cells.len();
            after += a.cells.len();
            assert_eq!(a.cells, b.cells);
            assert_eq!(a.nets.len(), b.nets.len());
            for (a, b) in a.nets.iter().zip(&b.nets) {
                assert_eq!(
                    (&a.hier_name, &a.driver, &a.users),
                    (&b.hier_name, &b.driver, &b.users)
                );
            }
            assert_eq!(
                compare(&nl, &a),
                EquivalenceResult::Verified,
                "n={n} case={case}"
            );
        }
    }
    assert!(before > 0 && after > 0);
}

#[test]
fn apply_chosen_pin_moves_preserves_truth_table_across_full_4pin_cycle() {
    let (mut nl, x) = design(4);
    let (cid, y) = lut(&mut nl, "u0", &x, "1010110001100011");
    port(&mut nl, "y", PortDir::Output, &[y]);
    let orig = nl.clone();

    let mut packed = siloom_physdb::PackedDesign::from_netlist(nl);
    let mut moves = std::collections::BTreeMap::new();
    moves.insert((cid, "I0".to_owned()), "I1".to_owned());
    moves.insert((cid, "I1".to_owned()), "I2".to_owned());
    moves.insert((cid, "I2".to_owned()), "I3".to_owned());
    moves.insert((cid, "I3".to_owned()), "I0".to_owned());

    let applied = PhysicalPinSwapper::default().apply_chosen_pin_moves(&mut packed, &moves);
    assert_eq!(applied, 4);
    assert_eq!(compare(&orig, &packed.netlist), EquivalenceResult::Verified);
}

#[test]
fn recover_area_caps_per_po_required_time_with_deep_unrelated_po() {
    // Build a fast 2-level PO (`fast_y`) alongside a much deeper 8-level chain PO (`deep_y`).
    // Per-PO required-time capping must prevent `deep_y` from leaking fake slack to `fast_y`.
    let (mut nl, x) = design(10);
    let (_, f0) = lut(&mut nl, "f0", &[x[0], x[1], x[2], x[3]], "1000000000000000");
    let (_, f1) = lut(&mut nl, "f1", &[x[4], x[5], x[6], x[7]], "1000000000000000");
    let (_, fast_y) = lut(&mut nl, "fast_y", &[f0, f1], "1000");

    let mut cur = x[8];
    for i in 0..8 {
        let (_, next) = lut(&mut nl, &format!("d{i}"), &[cur, x[9]], "0110");
        cur = next;
    }
    port(&mut nl, "fast_y", PortDir::Output, &[fast_y]);
    port(&mut nl, "deep_y", PortDir::Output, &[cur]);

    let orig = nl.clone();
    AigLutMapper::default().run(&mut nl).unwrap();
    assert_eq!(compare(&orig, &nl), EquivalenceResult::Verified);

    // Measure LUT depth of `fast_y` in the mapped netlist: must stay <= 3 levels
    // (min depth 2 + at most 1 level of per-PO slack), never inflated toward `deep_y`.
    let fast_net = match nl
        .top_ports
        .iter()
        .find(|p| p.name == "fast_y")
        .unwrap()
        .bits[0]
    {
        Signal::Net(n) => n,
        _ => panic!("fast_y must be a net"),
    };
    fn lut_depth(nl: &Netlist, net: NetId) -> usize {
        let Some(drv) = &nl.nets[net.0 as usize].driver else {
            return 0;
        };
        let cell = &nl.cells[drv.cell.0 as usize];
        if !nl.interner.resolve(cell.kind).starts_with("LUT") {
            return 0;
        }
        1 + cell
            .ports
            .iter()
            .filter(|p| p.dir == PortDir::Input)
            .filter_map(|p| match p.signal {
                Signal::Net(n) => Some(lut_depth(nl, n)),
                _ => None,
            })
            .max()
            .unwrap_or(0)
    }
    assert!(
        lut_depth(&nl, fast_net) <= 3,
        "fast_y depth {} was degraded by deep_y",
        lut_depth(&nl, fast_net)
    );
}
