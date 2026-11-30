//! Unit, legality, archive round-trip, conformance, and end-to-end tests for `siloom-arch-ecp5`.

use crate::{
    Ecp5Arch, Ecp5ArchivedDevice, Ecp5Db, Ecp5Device, Ecp5Emitter, Ecp5Error, Ecp5Lpf,
    Ecp5NamesArchive, Ecp5Packer, Ecp5Timing, SpeedGrade, ecp5_tech_library, fold_lut4_const,
};
use siloom_archive::{ChipArchive, fnv1a_bytes};
use siloom_flow::{Effort, conformance::assert_arch_conformance, place_route_and_refine};
use siloom_ir::{ConstBit, Netlist, PortDir, Signal, TopPort};
use siloom_pack::{BitstreamEmitter, PackError, Packer};
use siloom_physdb::{
    Arch, BelId, DeviceView, PipId, PlacedRouted, TileBelIndex, WireId, archcheck,
};
use siloom_sta::{SdcConstraints, StaEngine, TimingEngine};
use std::collections::BTreeMap;

fn add_top_port(nl: &mut Netlist, name: &str, dir: PortDir, bits: Vec<Signal>) {
    nl.top_ports.push(TopPort {
        name: name.to_owned(),
        dir,
        bits,
    });
}

/// Evaluate one Lattice ECP5 `CCU2C` primitive using the Yosys `cells_sim.v` equations.
#[allow(clippy::too_many_arguments)]
fn eval_ccu2c_sim(
    init0: u16,
    init1: u16,
    inj0: &str,
    inj1: &str,
    a0: bool,
    b0: bool,
    c0: bool,
    d0: bool,
    a1: bool,
    b1: bool,
    c1: bool,
    d1: bool,
    cin: bool,
) -> (bool, bool, bool) {
    let idx4_0 =
        (usize::from(d0) << 3) | (usize::from(c0) << 2) | (usize::from(b0) << 1) | usize::from(a0);
    let idx2_0 = (usize::from(b0) << 1) | usize::from(a0);
    let l4_0 = ((init0 >> idx4_0) & 1) != 0;
    let l2_0 = ((init0 >> idx2_0) & 1) != 0;
    let (s0, co0) = if inj0 == "YES" {
        (l4_0, false)
    } else {
        (l4_0 ^ cin, (!l4_0 && l2_0) || (l4_0 && cin))
    };

    let idx4_1 =
        (usize::from(d1) << 3) | (usize::from(c1) << 2) | (usize::from(b1) << 1) | usize::from(a1);
    let idx2_1 = (usize::from(b1) << 1) | usize::from(a1);
    let l4_1 = ((init1 >> idx4_1) & 1) != 0;
    let l2_1 = ((init1 >> idx2_1) & 1) != 0;
    let (s1, co1) = if inj1 == "YES" {
        (l4_1, false)
    } else {
        (l4_1 ^ co0, (!l4_1 && l2_1) || (l4_1 && co0))
    };

    (s0, s1, co1)
}

/// Build a constrained registered smoke design:
/// `a` (L1) -> `LUT4(INIT=0x55AA)` -> `TRELLIS_FF(clk=L2)` -> `LUT4(INIT=0x5555)` -> `TRELLIS_FF` -> `y` (R1).
fn build_smoke_design() -> (Netlist, Ecp5Lpf) {
    let mut nl = Netlist::new("ecp5_smoke");
    let n_a = nl.add_net("a");
    let n_clk = nl.add_net("clk");
    nl.nets[n_clk.0 as usize].is_clock = true;
    let n_f0 = nl.add_net("f0");
    let n_q0 = nl.add_net("q0");
    let n_f1 = nl.add_net("f1");
    let n_y = nl.add_net("y");

    add_top_port(&mut nl, "a", PortDir::Input, vec![Signal::Net(n_a)]);
    add_top_port(&mut nl, "clk", PortDir::Input, vec![Signal::Net(n_clk)]);
    add_top_port(&mut nl, "y", PortDir::Output, vec![Signal::Net(n_y)]);

    let lut0 = nl.add_cell("u_lut0", "LUT4");
    nl.cells[lut0.0 as usize]
        .params
        .insert("INIT".into(), "0101010110101010".into()); // 0x55AA
    nl.connect(lut0, "A", PortDir::Input, n_a).unwrap();
    nl.connect_signal(lut0, "B", PortDir::Input, Signal::Const(ConstBit::Zero))
        .unwrap();
    nl.connect(lut0, "Z", PortDir::Output, n_f0).unwrap();

    let ff0 = nl.add_cell("u_ff0", "TRELLIS_FF");
    nl.connect(ff0, "D", PortDir::Input, n_f0).unwrap();
    nl.connect(ff0, "CLK", PortDir::Input, n_clk).unwrap();
    nl.connect(ff0, "Q", PortDir::Output, n_q0).unwrap();

    let lut1 = nl.add_cell("u_lut1", "LUT4");
    nl.cells[lut1.0 as usize]
        .params
        .insert("INIT".into(), "0x5555".into());
    nl.connect(lut1, "A", PortDir::Input, n_q0).unwrap();
    nl.connect(lut1, "Z", PortDir::Output, n_f1).unwrap();

    let ff1 = nl.add_cell("u_ff1", "TRELLIS_FF");
    nl.connect(ff1, "D", PortDir::Input, n_f1).unwrap();
    nl.connect(ff1, "CLK", PortDir::Input, n_clk).unwrap();
    nl.connect(ff1, "Q", PortDir::Output, n_y).unwrap();

    let lpf = Ecp5Lpf::parse(
        r#"
        # ECP5 smoke LPF
        LOCATE COMP "a" SITE "L1";
        LOCATE COMP "clk" SITE "L2";
        LOCATE COMP "y" SITE "R1";
        IOBUF PORT "a" IO_TYPE=LVCMOS33 PULLMODE=UP;
        IOBUF PORT "y" IO_TYPE=LVCMOS33 DRIVE=8 SLEWRATE=FAST;
        FREQUENCY PORT "clk" 100 MHZ;
        SYSCONFIG CONFIG_IOVOLTAGE=3.3;
        "#,
    )
    .unwrap();

    (nl, lpf)
}

#[test]
fn lpf_parses_valid_and_rejects_malformed() {
    let lpf = Ecp5Lpf::parse(
        r#"
        // C++ style comment
        locate comp "led[2]"
            site "R2";
        IOBUF PORT "led[2]" IO_TYPE=LVCMOS33 PULLMODE=NONE;
        FREQUENCY PORT "clk" 25 MHz;
        FREQUENCY NET "pix_clk" 50000 kHz;
        SYSCONFIG CONFIG_IOVOLTAGE=3.3;
        "#,
    )
    .unwrap();
    assert_eq!(lpf.locate.get("led[2]").map(String::as_str), Some("R2"));
    assert_eq!(
        lpf.iobuf
            .get("led[2]")
            .and_then(|m| m.get("IO_TYPE"))
            .map(String::as_str),
        Some("LVCMOS33")
    );
    assert_eq!(lpf.frequencies.len(), 2);

    let sdc = lpf.to_sdc().unwrap();
    assert_eq!(sdc.clocks["clk"].period_ps, 40_000);
    assert_eq!(sdc.clocks["pix_clk"].period_ps, 20_000);

    // Negative cases: missing semicolon, duplicates, unsupported keys/commands/BLOCK.
    assert!(matches!(
        Ecp5Lpf::parse(r#"LOCATE COMP "a" SITE "L1""#),
        Err(Ecp5Error::LpfParse { line: 1, .. })
    ));
    assert!(matches!(
        Ecp5Lpf::parse(r#"LOCATE COMP "a" SITE "L1"; LOCATE COMP "a" SITE "L2";"#),
        Err(Ecp5Error::LpfParse { .. })
    ));
    assert!(matches!(
        Ecp5Lpf::parse(r#"LOCATE COMP "a" SITE "L1"; LOCATE COMP "b" SITE "L1";"#),
        Err(Ecp5Error::LpfParse { .. })
    ));
    assert!(matches!(
        Ecp5Lpf::parse(r#"IOBUF PORT "a" BOGUS=1;"#),
        Err(Ecp5Error::LpfParse { .. })
    ));
    assert!(matches!(
        Ecp5Lpf::parse(r#"IOBUF PORT "a" IO_TYPE=LVDS;"#),
        Err(Ecp5Error::LpfParse { .. })
    ));
    assert!(matches!(
        Ecp5Lpf::parse(r#"FREQUENCY PORT "clk" 0 MHZ;"#),
        Err(Ecp5Error::LpfParse { .. })
    ));
    assert!(matches!(
        Ecp5Lpf::parse(r#"FREQUENCY PORT "clk" 25 MHZ; FREQUENCY NET "clk" 50 MHZ;"#),
        Err(Ecp5Error::LpfParse { .. })
    ));
    assert!(matches!(
        Ecp5Lpf::parse(r#"SYSCONFIG CONFIG_IOVOLTAGE=3.3; SYSCONFIG CONFIG_IOVOLTAGE=2.5;"#),
        Err(Ecp5Error::LpfParse { .. })
    ));
    assert!(matches!(
        Ecp5Lpf::parse(r#"BLOCK ASYNCPATHS;"#),
        Err(Ecp5Error::LpfParse { .. })
    ));
    assert!(matches!(
        Ecp5Lpf::parse(r#"MULTICYCLE FROM CELL "a" TO CELL "b" 2;"#),
        Err(Ecp5Error::LpfParse { .. })
    ));
}

#[test]
fn trellis_json_and_archive_round_trip_match_synthetic_mini() {
    let dev = Ecp5Device::synthetic_mini();
    assert_eq!(dev.carry_step(), (1, 0));

    // 1. Trellis JSON bundle round-trip (with upstream hex idcode & mixed-case package normalization).
    let (devices_json, tilegrid_json, iodb_json, chipdb_json) = dev.to_trellis_bundle();
    assert!(devices_json.contains("\"0x41111043\""));
    let mixed_pkg_devices = devices_json.replace("\"TEST16\"", "\"test16\"");
    let reloaded_json = Ecp5Device::from_trellis_json(
        &mixed_pkg_devices,
        &tilegrid_json,
        &iodb_json,
        &chipdb_json,
        "LFE5U-MINI",
        "TEST16",
        SpeedGrade::Grade6,
    )
    .unwrap();
    assert_eq!(reloaded_json.idcode, 0x4111_1043);
    assert_eq!(reloaded_json.num_bels(), dev.num_bels());
    assert_eq!(reloaded_json.num_wires(), dev.num_wires());
    assert_eq!(reloaded_json.num_pips(), dev.num_pips());
    assert_eq!(reloaded_json.carry_step(), dev.carry_step());
    assert_eq!(
        reloaded_json.pin_bel("L1").unwrap(),
        dev.pin_bel("L1").unwrap()
    );

    // 2. Zero-copy rkyv ChipArchive + Ecp5NamesArchive round-trip.
    let (graph_bytes, names_bytes) = dev.to_archive_bundle().unwrap();
    let archived = Ecp5ArchivedDevice::from_bytes(&graph_bytes, &names_bytes).unwrap();
    assert!(archived.fast_router_graph().is_some());
    assert_eq!(archived.part(), dev.part());
    assert_eq!(archived.package(), dev.package());
    assert_eq!(archived.num_bels(), dev.num_bels());
    assert_eq!(archived.num_wires(), dev.num_wires());
    assert_eq!(archived.num_pips(), dev.num_pips());
    assert_eq!(archived.carry_step(), dev.carry_step());
    assert_eq!(archived.timing(), dev.timing());

    for i in 0..dev.num_bels() {
        let b = BelId(i as u32);
        assert_eq!(archived.bel_kind(b), dev.bel_kind(b));
        assert_eq!(archived.bel_coord(b), dev.bel_coord(b));
        assert_eq!(archived.bel_z(b), dev.bel_z(b));
        assert_eq!(archived.bel_name(b), dev.bel_name(b));
        assert_eq!(archived.bel_cfg_tiles(b), dev.bel_cfg_tiles(b));
        assert_eq!(archived.bel_bank(b), dev.bel_bank(b));
        assert_eq!(archived.carry_next(b), dev.carry_next(b));
    }
    for i in 0..dev.num_wires() {
        let w = WireId(i as u32);
        assert_eq!(archived.wire_coord(w), dev.wire_coord(w));
        assert_eq!(archived.wire_local_name(w), dev.wire_local_name(w));
        assert_eq!(archived.wire_downhill_pips(w), dev.wire_downhill_pips(w));
    }
    for i in 0..dev.num_pips() {
        let p = PipId(i as u32);
        assert_eq!(archived.pip_src(p), dev.pip_src(p));
        assert_eq!(archived.pip_dst(p), dev.pip_dst(p));
        assert_eq!(archived.pip_delay(p), dev.pip_delay(p));
        assert_eq!(archived.pip_is_clock(p), dev.pip_is_clock(p));
        assert_eq!(archived.pip_is_fixed(p), dev.pip_is_fixed(p));
        assert_eq!(archived.pip_tile_name(p), dev.pip_tile_name(p));
        assert_eq!(archived.pip_arc(p), dev.pip_arc(p));
    }

    // Unknown pin / package must fail closed.
    assert!(matches!(
        archived.pin_bel("Z99"),
        Err(Ecp5Error::UnknownPin { .. })
    ));
    assert!(matches!(
        Ecp5Device::from_trellis_json(
            &devices_json,
            &tilegrid_json,
            &iodb_json,
            &chipdb_json,
            "LFE5U-MINI",
            "BADPKG",
            SpeedGrade::Grade6,
        ),
        Err(Ecp5Error::UnknownPackage { .. })
    ));
}

#[test]
fn archive_loader_rejects_corrupt_offsets_carry_cycles_and_mismatches() {
    let dev = Ecp5Device::synthetic_mini();
    let digest = fnv1a_bytes(dev.to_chipdb_json().as_bytes());
    let graph_bytes = ChipArchive::from_device_view(&dev, digest)
        .to_bytes()
        .unwrap();

    // 1. Non-monotonic bel_cfg_tile_offsets.
    let mut bad_offsets = Ecp5NamesArchive::from_device(&dev, digest);
    bad_offsets.bel_cfg_tile_offsets[2] = bad_offsets.bel_cfg_tile_offsets[1] + 5;
    bad_offsets.bel_cfg_tile_offsets[3] = bad_offsets.bel_cfg_tile_offsets[1];
    let bytes = bad_offsets.to_bytes().unwrap();
    assert!(Ecp5ArchivedDevice::from_bytes(&graph_bytes, &bytes).is_err());

    // 2. Carry self-loop.
    let mut bad_carry = Ecp5NamesArchive::from_device(&dev, digest);
    bad_carry.carry_src_bels = vec![0];
    bad_carry.carry_dst_bels = vec![0];
    let bytes = bad_carry.to_bytes().unwrap();
    assert!(Ecp5ArchivedDevice::from_bytes(&graph_bytes, &bytes).is_err());

    // 3. Speed-grade mismatch between graph and sidecar.
    let mut bad_speed = Ecp5NamesArchive::from_device(&dev, digest);
    bad_speed.speed_grade = SpeedGrade::Grade8 as u8;
    let bytes = bad_speed.to_bytes().unwrap();
    assert!(Ecp5ArchivedDevice::from_bytes(&graph_bytes, &bytes).is_err());

    // 4. Digest mismatch.
    let bad_digest = Ecp5NamesArchive::from_device(&dev, digest ^ 1);
    let bytes = bad_digest.to_bytes().unwrap();
    assert!(Ecp5ArchivedDevice::from_bytes(&graph_bytes, &bytes).is_err());
}

#[test]
fn timing_tables_cells_json_and_pll_generated_clocks() {
    let t6 = Ecp5Timing::speed6();
    let t7 = Ecp5Timing::speed7();
    let t8 = Ecp5Timing::speed8();
    assert_eq!((t6.lut_a_to_f.min_ps, t6.lut_a_to_f.max_ps), (200, 236));
    assert_eq!((t7.lut_a_to_f.min_ps, t7.lut_a_to_f.max_ps), (176, 208));
    assert_eq!((t8.lut_a_to_f.min_ps, t8.lut_a_to_f.max_ps), (153, 180));
    assert_eq!((t6.ff_clk_to_q.min_ps, t6.ff_clk_to_q.max_ps), (430, 525));

    // Real Project Trellis top-level cells.json format.
    let trellis_cells_json = r#"{
        "SLOGICB": [
            { "type": "IOPATH", "from_pin": "A0", "to_pin": "F0", "rising": [190, 210, 230] },
            { "type": "IOPATH", "from_pin": "CLK", "to_pin": "Q0", "rising": [410, 460, 510] }
        ],
        "SCCU2C": [
            { "type": "IOPATH", "from_pin": "FCI", "to_pin": "FCO", "rising": [58, 64, 70] }
        ]
    }"#;
    let custom = Ecp5Timing::from_cells_json(SpeedGrade::Grade6, trellis_cells_json).unwrap();
    assert_eq!(
        (custom.lut_a_to_f.min_ps, custom.lut_a_to_f.max_ps),
        (190, 230)
    );
    assert_eq!(
        (custom.ff_clk_to_q.min_ps, custom.ff_clk_to_q.max_ps),
        (410, 510)
    );
    assert_eq!(
        (custom.ccu2_fci_to_fco.min_ps, custom.ccu2_fci_to_fco.max_ps),
        (58, 70)
    );
    // Unrecognized/empty cells.json fails closed.
    assert!(Ecp5Timing::from_cells_json(SpeedGrade::Grade6, "{}").is_err());

    let arch = Ecp5Arch::default();
    let mut params = BTreeMap::new();
    params.insert("FEEDBK_PATH".into(), "CLKOP".into());
    params.insert("CLKI_DIV".into(), "2".into());
    params.insert("CLKFB_DIV".into(), "5".into());
    params.insert("CLKOP_DIV".into(), "4".into());
    params.insert("CLKOS_ENABLE".into(), "ENABLED".into());
    params.insert("CLKOS_DIV".into(), "8".into());
    let gclks = arch.generated_clocks("EHXPLLL", &params);
    assert_eq!(
        gclks,
        vec![("CLKI", "CLKOP", 5, 2), ("CLKI", "CLKOS", 20, 16)]
    );
}

#[test]
fn slice_control_set_and_tile_legality_checks() {
    let dev = Ecp5Device::synthetic_mini();
    let strict_arch = Ecp5Arch::from_device(&dev); // conservative 1-CLK/tile default
    let relaxed_arch = Ecp5Arch::from_device(&dev).with_strict_tile_ctrl(false);
    let tile_bels = TileBelIndex::build(&dev);

    let find_bel = |x: u16, y: u16, z: u16| -> BelId {
        (0..dev.num_bels())
            .map(|i| BelId(i as u32))
            .find(|&b| {
                dev.bel_coord(b) == Some(siloom_physdb::TileCoord { x, y })
                    && dev.bel_z(b) == Some(z)
            })
            .unwrap()
    };
    let ff_a0 = find_bel(1, 1, 1);
    let ff_a1 = find_bel(1, 1, 5);
    let ff_b0 = find_bel(1, 1, 9);
    let comb_a0 = find_bel(1, 1, 0);
    let ccu_a = find_bel(1, 1, 3);

    // Build two standalone FFs (SD=0 -> fabric M) with DIFFERENT clocks.
    let mut nl = Netlist::new("legality");
    let clk0 = nl.add_net("clk0");
    let clk1 = nl.add_net("clk1");
    let d0 = nl.add_net("d0");
    let d1 = nl.add_net("d1");
    let f0 = nl.add_cell("ff0", "TRELLIS_FF");
    nl.cells[f0.0 as usize]
        .params
        .insert("SD".into(), "0".into());
    nl.cells[f0.0 as usize]
        .params
        .insert("REGSET".into(), "RESET".into());
    nl.connect(f0, "CLK", PortDir::Input, clk0).unwrap();
    nl.connect(f0, "M", PortDir::Input, d0).unwrap();

    let f1 = nl.add_cell("ff1", "TRELLIS_FF");
    nl.cells[f1.0 as usize]
        .params
        .insert("SD".into(), "0".into());
    nl.cells[f1.0 as usize]
        .params
        .insert("REGSET".into(), "SET".into());
    nl.connect(f1, "CLK", PortDir::Input, clk1).unwrap();
    nl.connect(f1, "M", PortDir::Input, d1).unwrap();

    let pd = siloom_physdb::PackedDesign::from_netlist(nl);

    // Same slice with different clocks -> ILLEGAL in both modes.
    let mut map_bad = BTreeMap::new();
    map_bad.insert(f0, ff_a0);
    map_bad.insert(f1, ff_a1);
    assert!(
        strict_arch
            .check_placement_legality(&dev, &pd, &map_bad)
            .is_err()
    );
    assert!(
        relaxed_arch
            .check_placement_legality(&dev, &pd, &map_bad)
            .is_err()
    );

    // Different slices with 2 clocks -> ILLEGAL in conservative default, LEGAL in 2-line mode.
    let mut map_two_clks = BTreeMap::new();
    map_two_clks.insert(f0, ff_a0);
    map_two_clks.insert(f1, ff_b0);
    assert!(
        strict_arch
            .check_placement_legality(&dev, &pd, &map_two_clks)
            .is_err()
    );
    assert!(
        relaxed_arch
            .check_placement_legality(&dev, &pd, &map_two_clks)
            .is_ok()
    );

    // Incremental check_move_legality agrees with full check_placement_legality.
    let mut c2b = vec![None; 2];
    let mut b2c = vec![None; dev.num_bels()];
    c2b[f0.0 as usize] = Some(ff_a0);
    c2b[f1.0 as usize] = Some(ff_a1);
    b2c[ff_a0.0 as usize] = Some(f0);
    b2c[ff_a1.0 as usize] = Some(f1);
    assert!(
        strict_arch
            .check_move_legality(&dev, &pd, &c2b, &b2c, &tile_bels, &[f1])
            .is_err()
    );

    // Same slice with SAME clock but different REGSET -> LEGAL!
    let mut nl_same = Netlist::new("same_clk_diff_regset");
    let c0 = nl_same.add_net("clk0");
    let s0 = nl_same.add_cell("ff0", "TRELLIS_FF");
    nl_same.cells[s0.0 as usize]
        .params
        .insert("SD".into(), "0".into());
    nl_same.cells[s0.0 as usize]
        .params
        .insert("REGSET".into(), "RESET".into());
    nl_same.connect(s0, "CLK", PortDir::Input, c0).unwrap();
    let s1 = nl_same.add_cell("ff1", "TRELLIS_FF");
    nl_same.cells[s1.0 as usize]
        .params
        .insert("SD".into(), "0".into());
    nl_same.cells[s1.0 as usize]
        .params
        .insert("REGSET".into(), "SET".into());
    nl_same.connect(s1, "CLK", PortDir::Input, c0).unwrap();
    let pd_same = siloom_physdb::PackedDesign::from_netlist(nl_same);
    assert!(
        strict_arch
            .check_placement_legality(&dev, &pd_same, &map_bad)
            .is_ok()
    );

    // CCU2C + TRELLIS_COMB in the same slice -> ILLEGAL.
    let mut nl_ccu = Netlist::new("ccu_comb_conflict");
    let c_comb = nl_ccu.add_cell("u_comb", "TRELLIS_COMB");
    let c_ccu = nl_ccu.add_cell("u_ccu", "CCU2C");
    let pd_ccu = siloom_physdb::PackedDesign::from_netlist(nl_ccu);
    let mut map_ccu = BTreeMap::new();
    map_ccu.insert(c_comb, comb_a0);
    map_ccu.insert(c_ccu, ccu_a);
    assert!(
        strict_arch
            .check_placement_legality(&dev, &pd_ccu, &map_ccu)
            .is_err()
    );
}

#[test]
fn packer_narrow_lut_replication_dff_variants_and_fail_closed() {
    assert_eq!(fold_lut4_const(0x55AA, 1, false), 0x55AA);
    assert_eq!(fold_lut4_const(0x55AA, 0, false), 0xFF00);

    let dev = Ecp5Device::synthetic_mini();

    // 1. LUT2(INIT=0x8 = A & B) must replicate across C/D to 0x8888 (1000100010001000),
    //    and frontend DFFRE/DFFC with RESET/CLEAR pins must lower with right SRMODE and SD.
    let mut nl = Netlist::new("narrow_lut_and_dff");
    let na = nl.add_net("a");
    let nb = nl.add_net("b");
    let nclk = nl.add_net("clk");
    let nrst = nl.add_net("rst");
    let nen = nl.add_net("en");
    let nand = nl.add_net("and_ab");
    let nq_sync = nl.add_net("q_sync");
    let nq_async = nl.add_net("q_async");
    add_top_port(&mut nl, "a", PortDir::Input, vec![Signal::Net(na)]);
    add_top_port(&mut nl, "b", PortDir::Input, vec![Signal::Net(nb)]);
    add_top_port(&mut nl, "clk", PortDir::Input, vec![Signal::Net(nclk)]);
    add_top_port(&mut nl, "rst", PortDir::Input, vec![Signal::Net(nrst)]);
    add_top_port(&mut nl, "en", PortDir::Input, vec![Signal::Net(nen)]);
    add_top_port(
        &mut nl,
        "q_sync",
        PortDir::Output,
        vec![Signal::Net(nq_sync)],
    );
    add_top_port(
        &mut nl,
        "q_async",
        PortDir::Output,
        vec![Signal::Net(nq_async)],
    );

    let lut2 = nl.add_cell("u_and", "LUT2");
    nl.cells[lut2.0 as usize]
        .params
        .insert("INIT".into(), "0x8".into());
    nl.connect(lut2, "I0", PortDir::Input, na).unwrap();
    nl.connect(lut2, "I1", PortDir::Input, nb).unwrap();
    nl.connect(lut2, "F", PortDir::Output, nand).unwrap();

    // Paired FF (driven by LUT2 -> DI, SD=1) with frontend DFFRE (synchronous reset).
    let dff_sync = nl.add_cell("u_dff_sync", "DFFRE");
    nl.connect(dff_sync, "D", PortDir::Input, nand).unwrap();
    nl.connect(dff_sync, "CLK", PortDir::Input, nclk).unwrap();
    nl.connect(dff_sync, "CE", PortDir::Input, nen).unwrap();
    nl.connect(dff_sync, "RESET", PortDir::Input, nrst).unwrap();
    nl.connect(dff_sync, "Q", PortDir::Output, nq_sync).unwrap();

    // Standalone FF (driven directly by input `a` -> fabric M, SD=0) with DFFC (async clear).
    let dff_async = nl.add_cell("u_dff_async", "DFFC");
    nl.connect(dff_async, "D", PortDir::Input, na).unwrap();
    nl.connect(dff_async, "CLK", PortDir::Input, nclk).unwrap();
    nl.connect(dff_async, "CLEAR", PortDir::Input, nrst)
        .unwrap();
    nl.connect(dff_async, "Q", PortDir::Output, nq_async)
        .unwrap();

    let lpf = Ecp5Lpf::parse(
        r#"
        LOCATE COMP "a" SITE "L1";
        LOCATE COMP "b" SITE "L2";
        LOCATE COMP "clk" SITE "L3";
        LOCATE COMP "rst" SITE "L4";
        LOCATE COMP "en" SITE "L5";
        LOCATE COMP "q_sync" SITE "R1";
        LOCATE COMP "q_async" SITE "R2";
        "#,
    )
    .unwrap();
    let packed = Ecp5Packer {
        device: &dev,
        lpf: &lpf,
    }
    .pack(&nl, &dev)
    .unwrap();

    let comb = packed
        .netlist
        .cells
        .iter()
        .find(|c| c.hier_name == "u_and")
        .unwrap();
    assert_eq!(
        comb.params.get("INIT").map(String::as_str),
        Some("1000100010001000")
    );
    let f_sync = packed
        .netlist
        .cells
        .iter()
        .find(|c| c.hier_name == "u_dff_sync")
        .unwrap();
    assert_eq!(f_sync.params.get("SD").map(String::as_str), Some("1"));
    assert_eq!(
        f_sync.params.get("SRMODE").map(String::as_str),
        Some("LSR_OVER_CE")
    );
    let f_async = packed
        .netlist
        .cells
        .iter()
        .find(|c| c.hier_name == "u_dff_async")
        .unwrap();
    assert_eq!(f_async.params.get("SD").map(String::as_str), Some("0"));
    assert_eq!(
        f_async.params.get("SRMODE").map(String::as_str),
        Some("ASYNC")
    );

    // 2. Unsupported primitive fails closed.
    let mut nl_bad = Netlist::new("bad_prim");
    nl_bad.add_cell("u_alu", "ALU");
    let lpf_empty = Ecp5Lpf::default();
    assert!(matches!(
        Ecp5Packer {
            device: &dev,
            lpf: &lpf_empty
        }
        .pack(&nl_bad, &dev),
        Err(PackError::UnsupportedPrimitive(k, _)) if k == "ALU"
    ));

    // 3. Bank VCCIO conflict fails closed (L1 and L2 are both in bank 6).
    let mut nl_bank = Netlist::new("bank_conflict");
    let na2 = nl_bank.add_net("a");
    let nb2 = nl_bank.add_net("b");
    add_top_port(&mut nl_bank, "a", PortDir::Input, vec![Signal::Net(na2)]);
    add_top_port(&mut nl_bank, "b", PortDir::Input, vec![Signal::Net(nb2)]);
    let lpf_bank = Ecp5Lpf::parse(
        r#"
        LOCATE COMP "a" SITE "L1";
        LOCATE COMP "b" SITE "L2";
        IOBUF PORT "a" IO_TYPE=LVCMOS33;
        IOBUF PORT "b" IO_TYPE=LVCMOS18;
        "#,
    )
    .unwrap();
    assert!(
        Ecp5Packer {
            device: &dev,
            lpf: &lpf_bank
        }
        .pack(&nl_bank, &dev)
        .is_err()
    );

    // 4. Surplus LPF LOCATE fails closed.
    let mut nl_min = Netlist::new("surplus");
    let na3 = nl_min.add_net("a");
    add_top_port(&mut nl_min, "a", PortDir::Input, vec![Signal::Net(na3)]);
    let lpf_surplus = Ecp5Lpf::parse(
        r#"
        LOCATE COMP "a" SITE "L1";
        LOCATE COMP "typo_port" SITE "L2";
        "#,
    )
    .unwrap();
    assert!(
        Ecp5Packer {
            device: &dev,
            lpf: &lpf_surplus
        }
        .pack(&nl_min, &dev)
        .is_err()
    );
}

#[test]
fn ccu2c_fabric_feedin_feedout_and_fork_semantics() {
    let dev = Ecp5Device::synthetic_mini();
    let mut nl = Netlist::new("ccu_feedin_fork");
    let n_ci = nl.add_net("ci");
    let n_a = nl.add_net("a");
    let n_co0 = nl.add_net("co0");
    let n_s_branch = nl.add_net("s_branch");
    let n_co_tap = nl.add_net("co_tap");
    add_top_port(&mut nl, "ci", PortDir::Input, vec![Signal::Net(n_ci)]);
    add_top_port(&mut nl, "a", PortDir::Input, vec![Signal::Net(n_a)]);
    add_top_port(
        &mut nl,
        "s_branch",
        PortDir::Output,
        vec![Signal::Net(n_s_branch)],
    );
    add_top_port(
        &mut nl,
        "co_tap",
        PortDir::Output,
        vec![Signal::Net(n_co_tap)],
    );

    // ccu0 takes fabric `ci` on CIN and drives `co0` which feeds both `ccu1.CIN` AND top port `co_tap` (fork!).
    let ccu0 = nl.add_cell("u_ccu0", "CCU2C");
    nl.cells[ccu0.0 as usize]
        .params
        .insert("INIT0".into(), "0x66AA".into());
    nl.cells[ccu0.0 as usize]
        .params
        .insert("INIT1".into(), "0x66AA".into());
    nl.cells[ccu0.0 as usize]
        .params
        .insert("INJECT1_0".into(), "NO".into());
    nl.cells[ccu0.0 as usize]
        .params
        .insert("INJECT1_1".into(), "NO".into());
    nl.connect(ccu0, "CIN", PortDir::Input, n_ci).unwrap();
    nl.connect(ccu0, "A0", PortDir::Input, n_a).unwrap();
    nl.connect(ccu0, "COUT", PortDir::Output, n_co0).unwrap();

    // Tap `co0` to a LUT4 so `co0` has a fabric consumer AND feeds `ccu1.CIN`.
    let lut_tap = nl.add_cell("u_tap", "LUT4");
    nl.cells[lut_tap.0 as usize]
        .params
        .insert("INIT".into(), "0xAAAA".into());
    nl.connect(lut_tap, "A", PortDir::Input, n_co0).unwrap();
    nl.connect(lut_tap, "Z", PortDir::Output, n_co_tap).unwrap();

    let ccu1 = nl.add_cell("u_ccu1", "CCU2C");
    nl.cells[ccu1.0 as usize]
        .params
        .insert("INIT0".into(), "0x66AA".into());
    nl.cells[ccu1.0 as usize]
        .params
        .insert("INIT1".into(), "0x66AA".into());
    nl.cells[ccu1.0 as usize]
        .params
        .insert("INJECT1_0".into(), "NO".into());
    nl.cells[ccu1.0 as usize]
        .params
        .insert("INJECT1_1".into(), "NO".into());
    nl.connect(ccu1, "CIN", PortDir::Input, n_co0).unwrap();
    nl.connect(ccu1, "S0", PortDir::Output, n_s_branch).unwrap();

    let lpf = Ecp5Lpf::parse(
        r#"
        LOCATE COMP "ci" SITE "L1";
        LOCATE COMP "a" SITE "L2";
        LOCATE COMP "s_branch" SITE "R1";
        LOCATE COMP "co_tap" SITE "R2";
        "#,
    )
    .unwrap();
    let packed = Ecp5Packer {
        device: &dev,
        lpf: &lpf,
    }
    .pack(&nl, &dev)
    .unwrap();

    // Should split into 2 clusters (both with feed-in cells) and a feed-out cell on ccu0.
    assert_eq!(packed.clusters.len(), 2);

    // Verify feed-in cell actually propagates both A0=0 and A0=1 to COUT under Yosys CCU2C model!
    let fi = packed
        .netlist
        .cells
        .iter()
        .find(|c| c.hier_name.starts_with("$ccu_feedin_"))
        .expect("expected feed-in CCU2C");
    let fi_i0 = u16::from_str_radix(&fi.params["INIT0"], 2).unwrap();
    let fi_i1 = u16::from_str_radix(&fi.params["INIT1"], 2).unwrap();
    for a0 in [false, true] {
        for cin in [false, true] {
            let (_, _, cout) = eval_ccu2c_sim(
                fi_i0,
                fi_i1,
                &fi.params["INJECT1_0"],
                &fi.params["INJECT1_1"],
                a0,
                true,
                true,
                true, // B0/C0/D0 tied high when unused
                true,
                true,
                true,
                true, // A1..D1 tied high when unused
                cin,
            );
            assert_eq!(cout, a0, "feed-in failed for a0={a0}, cin={cin}");
        }
    }

    // Verify feed-out cell passes CIN -> S0 for both CIN=0 and CIN=1!
    let fo = packed
        .netlist
        .cells
        .iter()
        .find(|c| c.hier_name.starts_with("$ccu_feedout_"))
        .expect("expected feed-out CCU2C");
    let fo_i0 = u16::from_str_radix(&fo.params["INIT0"], 2).unwrap();
    let fo_i1 = u16::from_str_radix(&fo.params["INIT1"], 2).unwrap();
    for cin in [false, true] {
        let (s0, _, _) = eval_ccu2c_sim(
            fo_i0,
            fo_i1,
            &fo.params["INJECT1_0"],
            &fo.params["INJECT1_1"],
            true,
            true,
            true,
            true,
            true,
            true,
            true,
            true,
            cin,
        );
        assert_eq!(s0, cin, "feed-out failed for cin={cin}");
    }
}

#[test]
fn ecp5_conformance_contract_owned_and_archived_match() {
    let dev = Ecp5Device::synthetic_mini();
    let (nl, lpf) = build_smoke_design();
    let sdc = lpf.to_sdc().unwrap();
    let arch = Ecp5Arch::from_device(&dev);
    let packer = Ecp5Packer {
        device: &dev,
        lpf: &lpf,
    };
    let emitter = Ecp5Emitter::new(&dev).with_lpf(&lpf);

    // 1. Conformance on owned Ecp5Device.
    assert_arch_conformance(
        &dev,
        &arch,
        &packer,
        &emitter,
        &nl,
        ecp5_tech_library(),
        &sdc,
    );

    // 2. Conformance on zero-copy Ecp5ArchivedDevice (fast_router_graph path).
    let (graph_bytes, names_bytes) = dev.to_archive_bundle().unwrap();
    let archived = Ecp5ArchivedDevice::from_bytes(&graph_bytes, &names_bytes).unwrap();
    let arch_a = Ecp5Arch::from_device(&archived);
    let packer_a = Ecp5Packer {
        device: &archived,
        lpf: &lpf,
    };
    let emitter_a = Ecp5Emitter::new(&archived).with_lpf(&lpf);
    assert_arch_conformance(
        &archived,
        &arch_a,
        &packer_a,
        &emitter_a,
        &nl,
        ecp5_tech_library(),
        &sdc,
    );

    // 3. Cross-view parity: emitted `.config` is bit-identical between owned and archived views!
    let packed_owned = packer.pack(&nl, &dev).unwrap();
    let run_owned = place_route_and_refine(
        &dev,
        &arch,
        packed_owned,
        ecp5_tech_library(),
        &sdc,
        Effort::Default,
        1,
    )
    .unwrap();
    let cfg_owned = emitter
        .emit_config(&dev, &run_owned.packed, &run_owned.pr)
        .unwrap();

    let packed_arch = packer_a.pack(&nl, &archived).unwrap();
    let run_arch = place_route_and_refine(
        &archived,
        &arch_a,
        packed_arch,
        ecp5_tech_library(),
        &sdc,
        Effort::Default,
        1,
    )
    .unwrap();
    let cfg_arch = emitter_a
        .emit_config(&archived, &run_arch.packed, &run_arch.pr)
        .unwrap();

    assert_eq!(cfg_owned, cfg_arch);
    assert!(cfg_owned.contains(".device LFE5U-MINI"));
    assert!(cfg_owned.contains(".sysconfig CONFIG_IOVOLTAGE 3.3"));
    assert!(cfg_owned.contains("BASE_TYPE INPUT_LVCMOS33"));
    assert!(cfg_owned.contains("BASE_TYPE OUTPUT_LVCMOS33"));
    assert!(cfg_owned.contains(".tile R0C0:BANKREF6\nenum: BANK.VCCIO 3V3"));
    assert!(cfg_owned.contains(".tile MIB_R0C5:BANKREF2A\nenum: BANK.VCCIO 3V3"));
    // Output pad `y` is at R1C5 (PIOA); upstream fixed links reach `JB0` at adjacent CIB R1C4.
    assert!(cfg_owned.contains(".tile CIB_R1C4:CIB"));
    assert!(cfg_owned.contains("enum: CIB.JB0MUX 0"));
    assert!(!cfg_owned.contains("JPADDTA"));
    assert!(!cfg_owned.contains("TSMUX"));
    assert!(cfg_owned.contains("INIT 0101010110101010"));
    // Paired LUT->FF uses local DI, which is SD=1 in ECP5 hardware!
    assert!(cfg_owned.contains("REG0.SD 1") || cfg_owned.contains("REG1.SD 1"));
    // Fixed connections like `DI0_SLICE` must never appear as `arc:` lines.
    assert!(!cfg_owned.contains("arc: DI"));
}

#[test]
fn e2e_ccu2c_carry_chain_across_two_plc2_tiles() {
    let dev = Ecp5Device::synthetic_mini();
    let mut nl = Netlist::new("ccu2c_counter");
    let n_clk = nl.add_net("clk");
    nl.nets[n_clk.0 as usize].is_clock = true;
    let n_a = nl.add_net("a");
    let n_out = nl.add_net("sum_msb");
    add_top_port(&mut nl, "clk", PortDir::Input, vec![Signal::Net(n_clk)]);
    add_top_port(&mut nl, "a", PortDir::Input, vec![Signal::Net(n_a)]);
    add_top_port(
        &mut nl,
        "sum_msb",
        PortDir::Output,
        vec![Signal::Net(n_out)],
    );

    // 5-stage CCU2C chain -> crosses from tile (x, y) slice D to tile (x+1, y) slice A!
    let mut prev_co: Option<siloom_ir::NetId> = None;
    let mut last_s1 = n_a;
    for i in 0..5usize {
        let ccu = nl.add_cell(format!("u_ccu_{i}"), "CCU2C");
        nl.cells[ccu.0 as usize]
            .params
            .insert("INIT0".into(), "0x66AA".into());
        nl.cells[ccu.0 as usize]
            .params
            .insert("INIT1".into(), "0x66AA".into());
        nl.cells[ccu.0 as usize]
            .params
            .insert("INJECT1_0".into(), "NO".into());
        nl.cells[ccu.0 as usize]
            .params
            .insert("INJECT1_1".into(), "NO".into());
        nl.connect(ccu, "A0", PortDir::Input, n_a).unwrap();
        nl.connect(ccu, "A1", PortDir::Input, n_a).unwrap();
        if let Some(ci) = prev_co {
            nl.connect(ccu, "CIN", PortDir::Input, ci).unwrap();
        }
        let s1 = nl.add_net(format!("s1_{i}"));
        nl.connect(ccu, "S1", PortDir::Output, s1).unwrap();
        last_s1 = s1;
        if i < 4 {
            let co = nl.add_net(format!("co_{i}"));
            nl.connect(ccu, "COUT", PortDir::Output, co).unwrap();
            prev_co = Some(co);
        }
    }

    let ff = nl.add_cell("u_ff_out", "TRELLIS_FF");
    nl.connect(ff, "D", PortDir::Input, last_s1).unwrap();
    nl.connect(ff, "CLK", PortDir::Input, n_clk).unwrap();
    nl.connect(ff, "Q", PortDir::Output, n_out).unwrap();

    let lpf = Ecp5Lpf::parse(
        r#"
        LOCATE COMP "clk" SITE "L1";
        LOCATE COMP "a" SITE "L2";
        LOCATE COMP "sum_msb" SITE "R1";
        FREQUENCY PORT "clk" 50 MHZ;
        "#,
    )
    .unwrap();
    let sdc = lpf.to_sdc().unwrap();
    let arch = Ecp5Arch::from_device(&dev);
    let packer = Ecp5Packer {
        device: &dev,
        lpf: &lpf,
    };
    let emitter = Ecp5Emitter::new(&dev).with_lpf(&lpf);

    let packed = packer.pack(&nl, &dev).unwrap();
    assert_eq!(packed.clusters.len(), 1);
    assert_eq!(packed.clusters[0].require_root_z, Some(3));

    let run = place_route_and_refine(
        &dev,
        &arch,
        packed,
        ecp5_tech_library(),
        &sdc,
        Effort::Default,
        1,
    )
    .unwrap();
    archcheck(&dev, &arch, &run.packed, &run.pr).unwrap();

    let mut sta = StaEngine::default();
    let report = sta
        .full_analyze(&dev, &arch, &run.packed, &run.pr, &sdc)
        .unwrap();
    assert!(report.unmatched_clocks.is_empty());

    let cfg = emitter.emit_config(&dev, &run.packed, &run.pr).unwrap();
    assert!(cfg.contains("SLICEA.MODE CCU2"));
    assert!(cfg.contains("SLICEB.MODE CCU2"));
    assert!(cfg.contains("SLICED.MODE CCU2"));
}

#[test]
fn e2e_dcca_bram_dsp_pll_flow_and_emit() {
    let dev = Ecp5Device::synthetic_mini();
    let mut nl = Netlist::new("hard_blocks");
    let n_clk_in = nl.add_net("clk_in");
    let n_clk_g = nl.add_net("clk_g");
    nl.nets[n_clk_g.0 as usize].is_clock = true;
    let n_d = nl.add_net("d");
    let n_q_bram = nl.add_net("q_bram");
    let n_q_dsp = nl.add_net("q_dsp");
    let n_pll_out = nl.add_net("pll_out");

    add_top_port(
        &mut nl,
        "clk_in",
        PortDir::Input,
        vec![Signal::Net(n_clk_in)],
    );
    add_top_port(&mut nl, "d", PortDir::Input, vec![Signal::Net(n_d)]);
    add_top_port(
        &mut nl,
        "q_bram",
        PortDir::Output,
        vec![Signal::Net(n_q_bram)],
    );
    add_top_port(
        &mut nl,
        "q_dsp",
        PortDir::Output,
        vec![Signal::Net(n_q_dsp)],
    );
    add_top_port(
        &mut nl,
        "pll_out",
        PortDir::Output,
        vec![Signal::Net(n_pll_out)],
    );

    let dcca = nl.add_cell("u_dcca", "DCCA");
    nl.connect(dcca, "CLKI", PortDir::Input, n_clk_in).unwrap();
    nl.connect_signal(dcca, "CE", PortDir::Input, Signal::Const(ConstBit::One))
        .unwrap();
    nl.connect(dcca, "CLKO", PortDir::Output, n_clk_g).unwrap();

    let bram = nl.add_cell("u_bram", "DP16KD");
    nl.cells[bram.0 as usize]
        .params
        .insert("DATA_WIDTH_A".into(), "9".into());
    nl.cells[bram.0 as usize]
        .params
        .insert("REGMODE_A".into(), "NOREG".into());
    // Bit 20 = 1 -> group 1, word 2 (third 9-bit word) = 0x001 after skipping 2 padding bits.
    nl.cells[bram.0 as usize]
        .params
        .insert("INITVAL_00".into(), "0x100000".into());
    nl.connect(bram, "CLKA", PortDir::Input, n_clk_g).unwrap();
    nl.connect(bram, "DIA0", PortDir::Input, n_d).unwrap();
    nl.connect(bram, "DOA0", PortDir::Output, n_q_bram).unwrap();

    let dsp = nl.add_cell("u_dsp", "MULT18X18D");
    nl.cells[dsp.0 as usize]
        .params
        .insert("REG_OUTPUT_CLK".into(), "CLK0".into());
    nl.connect(dsp, "CLK0", PortDir::Input, n_clk_g).unwrap();
    nl.connect(dsp, "A0", PortDir::Input, n_d).unwrap();
    nl.connect(dsp, "B0", PortDir::Input, n_d).unwrap();
    nl.connect(dsp, "P0", PortDir::Output, n_q_dsp).unwrap();

    let pll = nl.add_cell("u_pll", "EHXPLLL");
    nl.cells[pll.0 as usize]
        .params
        .insert("CLKI_DIV".into(), "1".into());
    nl.cells[pll.0 as usize]
        .params
        .insert("CLKFB_DIV".into(), "2".into());
    nl.cells[pll.0 as usize]
        .params
        .insert("CLKOP_DIV".into(), "4".into());
    nl.cells[pll.0 as usize]
        .params
        .insert("FEEDBK_PATH".into(), "CLKOP".into());
    nl.connect(pll, "CLKI", PortDir::Input, n_clk_in).unwrap();
    nl.connect(pll, "CLKOP", PortDir::Output, n_pll_out)
        .unwrap();

    let lpf = Ecp5Lpf::parse(
        r#"
        LOCATE COMP "clk_in" SITE "L1";
        LOCATE COMP "d" SITE "L2";
        LOCATE COMP "q_bram" SITE "R1";
        LOCATE COMP "q_dsp" SITE "R2";
        LOCATE COMP "pll_out" SITE "R3";
        FREQUENCY PORT "clk_in" 25 MHZ;
        "#,
    )
    .unwrap();
    let sdc = lpf.to_sdc().unwrap();
    let arch = Ecp5Arch::from_device(&dev);
    let packer = Ecp5Packer {
        device: &dev,
        lpf: &lpf,
    };
    let emitter = Ecp5Emitter::new(&dev).with_lpf(&lpf);

    let packed = packer.pack(&nl, &dev).unwrap();
    let run = place_route_and_refine(
        &dev,
        &arch,
        packed,
        ecp5_tech_library(),
        &sdc,
        Effort::Default,
        1,
    )
    .unwrap();
    archcheck(&dev, &arch, &run.packed, &run.pr).unwrap();

    let cfg = emitter.emit_config(&dev, &run.packed, &run.pr).unwrap();
    // Gated DCCA (`TDCC0` with constant CE=1) emits `DCC_T0.MODE DCCA`.
    assert!(cfg.contains("enum: DCC_T0.MODE DCCA"));
    // DP16KD owns 2 tiles -> emitted in `.tile_group` with Trellis EBR enum names & bit-reversed WID=1 (100000000).
    assert!(cfg.contains(".tile_group MIB_R4C1:MIB_EBR0 MIB_R4C2:MIB_EBR1"));
    assert!(cfg.contains("enum: EBR0.MODE DP16KD"));
    assert!(cfg.contains("enum: EBR0.DP16KD.DATA_WIDTH_A 9"));
    assert!(cfg.contains("enum: EBR0.REGMODE_A NOREG"));
    assert!(cfg.contains("word: EBR0.WID 100000000"));
    assert!(cfg.contains(".bram_init 1\n000 000 001 "));
    let bram_block = cfg.split(".bram_init 1\n").nth(1).unwrap();
    assert_eq!(bram_block.lines().count(), 128);
    assert_eq!(
        bram_block
            .lines()
            .next()
            .unwrap()
            .split_whitespace()
            .count(),
        16
    );
    // MULT18X18D uses `MULT18_<z>` prefix.
    assert!(cfg.contains("enum: MULT18_0.MODE MULT18X18D"));
    // EHXPLLL dividers are 7-bit words containing `divider - 1`.
    assert!(cfg.contains("word: CLKI_DIV 0000000"));
    assert!(cfg.contains("word: CLKFB_DIV 0000001"));
    assert!(cfg.contains("word: CLKOP_DIV 0000011"));
}

#[test]
fn emitter_rejects_arc_conflict_and_invalid_base_config() {
    let dev = Ecp5Device::synthetic_mini();
    let nl = Netlist::new("arc_conflict");
    let packed = siloom_physdb::PackedDesign::from_netlist(nl);

    let mut seen: BTreeMap<(&str, &str), PipId> = BTreeMap::new();
    let mut pair: Option<(PipId, PipId)> = None;
    for i in 0..dev.num_pips() {
        let p = PipId(i as u32);
        if dev.pip_is_fixed(p) {
            continue;
        }
        let tile = dev.pip_tile_name(p).unwrap();
        let (dst, _) = dev.pip_arc(p).unwrap();
        if let Some(&prev) = seen.get(&(tile, dst)) {
            if dev.pip_arc(prev) != dev.pip_arc(p) {
                pair = Some((prev, p));
                break;
            }
        } else {
            seen.insert((tile, dst), p);
        }
    }
    let (p1, p2) = pair.expect("synthetic_mini must have competing PIPs for at least one sink");
    let mut pr = PlacedRouted::default();
    pr.net_pips.insert(siloom_ir::NetId(0), vec![p1, p2]);

    let emitter = Ecp5Emitter::new(&dev);
    let err = emitter.emit_config(&dev, &packed, &pr).unwrap_err();
    assert!(err.to_string().contains("arc conflict"));

    // Base config with mismatched `.device` or unsupported directive fails closed.
    let empty_pr = PlacedRouted::default();
    assert!(
        Ecp5Emitter::new(&dev)
            .with_base_config(".device LFE5U-85F\n")
            .emit_config(&dev, &packed, &empty_pr)
            .is_err()
    );
    assert!(
        Ecp5Emitter::new(&dev)
            .with_base_config(".device LFE5U-MINI\n.tile_group A B\n")
            .emit_config(&dev, &packed, &empty_pr)
            .is_err()
    );
    assert!(
        Ecp5Emitter::new(&dev)
            .with_base_config(".device LFE5U-MINI\n.commentary typo\n")
            .emit_config(&dev, &packed, &empty_pr)
            .is_err()
    );
}

#[test]
fn lfe5u25f_bankref_a_variant_and_cib_lr_tristate_tieoff() {
    // Minimal real LFE5U-25F-shaped Trellis bundle:
    // - Left-edge PIOA at R2C0 (bank 7, `MIB_R1C0:BANKREF7A`)
    // - Tristate chain: `JB0` (at R2C1, `CIB_R2C1:CIB_LR`) -> `JPADDTA` -> `PADDTA_PIO`
    let devices_json = r#"{
        "families": {
            "ECP5": {
                "devices": {
                    "LFE5U-25F": {
                        "max_row": 3,
                        "max_col": 3,
                        "idcode": "0x41111043",
                        "packages": ["caBGA256"]
                    }
                }
            }
        }
    }"#;
    let tilegrid_json = r#"{
        "MIB_R1C0:BANKREF7A": { "rows": 16, "cols": 16 },
        "R2C0:PICL0": { "rows": 16, "cols": 16 },
        "R2C0:PIOL0": { "rows": 16, "cols": 16 },
        "CIB_R2C1:CIB_LR": { "rows": 16, "cols": 16 }
    }"#;
    let iodb_json = r#"{
        "packages": {
            "CABGA256": {
                "A2": { "row": 2, "col": 0, "pio": "A" }
            }
        },
        "pio_metadata": [
            { "bank": 7, "row": 2, "col": 0, "pio": "A" }
        ]
    }"#;
    let chipdb_json = r#"{
        "schema": 1,
        "part": "LFE5U-25F",
        "trellis_rev": "lfe5u25f-regression",
        "strings": ["TRELLIS_IO", "PIOA", "I", "T", "O", "PADDOA", "PADDTA_PIO", "JPADDTA", "JB0", "PADDIA"],
        "tiles": ["MIB_R1C0:BANKREF7A", "R2C0:PIOL0", "R2C0:PICL0", "CIB_R2C1:CIB_LR"],
        "wires": [
            [0, 2, 5],
            [0, 2, 6],
            [0, 2, 7],
            [1, 2, 8],
            [0, 2, 9]
        ],
        "pips": [
            [3, 2, 2, 8, 7, 0, 0, 1],
            [2, 1, 2, 7, 6, 0, 0, 1]
        ],
        "bels": [
            {
                "x": 0, "y": 2, "z": 0,
                "kind_sym": 0, "name_sym": 1,
                "pins": [[2, 0], [3, 1], [4, 4]],
                "cfg_tiles": [1, 2]
            }
        ]
    }"#;

    let dev = Ecp5Device::from_trellis_json(
        devices_json,
        tilegrid_json,
        iodb_json,
        chipdb_json,
        "LFE5U-25F",
        "CABGA256",
        SpeedGrade::Grade6,
    )
    .unwrap();
    assert_eq!(dev.bank_ref_tile(7), Some("MIB_R1C0:BANKREF7A"));

    let mut nl = Netlist::new("io_25f");
    let cid = nl.add_cell("$io_out", "TRELLIS_IO");
    nl.cells[cid.0 as usize]
        .params
        .insert("DIR".into(), "OUTPUT".into());
    nl.cells[cid.0 as usize]
        .params
        .insert("IO_TYPE".into(), "LVCMOS33".into());
    let packed = siloom_physdb::PackedDesign::from_netlist(nl);
    let mut pr = PlacedRouted::default();
    pr.cell_to_bel.insert(cid, BelId(0));

    let cfg = Ecp5Emitter::new(&dev)
        .emit_config(&dev, &packed, &pr)
        .unwrap();
    assert!(cfg.contains(".device LFE5U-25F"));
    assert!(cfg.contains(".tile MIB_R1C0:BANKREF7A\nenum: BANK.VCCIO 3V3"));
    assert!(cfg.contains(".tile CIB_R2C1:CIB_LR\nenum: CIB.JB0MUX 0"));
}

#[test]
fn empty_sdc_works_with_ecp5_arch() {
    let dev = Ecp5Device::synthetic_mini();
    let arch = Ecp5Arch::from_device(&dev);
    let _sdc = SdcConstraints::default();
    assert_eq!(arch.name(), "ecp5");
    assert!(arch.bel_accepts_cell("TRELLIS_COMB", "TRELLIS_COMB"));
    assert!(!arch.bel_accepts_cell("TRELLIS_COMB", "TRELLIS_FF"));
}
