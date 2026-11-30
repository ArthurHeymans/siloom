use super::*;
use siloom_ir::{ConstBit, NetId, Netlist, PortDir, Signal};
use siloom_pack::{BitstreamEmitter, Packer};
use siloom_physdb::{BelId, PackedDesign, PipId, PlacedRouted, archcheck};

fn minimal_logic_chipdb() -> &'static str {
    "\
.device test 2 2 6
.pins p1
a 0 0 0
.logic_tile 1 1
.logic_tile_bits 20 2
LC_0 B0[0] B0[1] B0[2] B0[3] B0[4] B0[5] B0[6] B0[7] B0[8] B0[9] B1[0] B1[1] B1[2] B1[3] B1[4] B1[5] B1[6] B1[7] B1[8] B1[9]
.net 0
1 1 lutff_0/in_0
.net 1
1 1 lutff_0/out
.net 2
1 1 sp0
.net 3
1 1 sp1
.net 4
1 1 lutff_global/clk
.routing 1 1 0 B0[0] B0[1]
01 2
10 3
"
}

#[test]
fn folds_lut4_constants_accurately() {
    let nand_i0_i1: u16 = 0b0111_0111_0111_0111;
    assert_eq!(fold_lut4_const(nand_i0_i1, 0, true), 0b0011_0011_0011_0011);
    assert_eq!(fold_lut4_const(nand_i0_i1, 0, false), 0xFFFF);
}

#[test]
fn pcf_rejects_duplicate_and_unknown_flags() {
    assert!(Ice40Pcf::parse("set_io -foo a 6").is_err());
    assert!(Ice40Pcf::parse("set_io a 6\nset_io a 9").is_err());
    assert!(Ice40Pcf::parse("set_io a 6\nset_io b 6").is_err());
    let ok = Ice40Pcf::parse("set_io --warn-no-port a 6\nset_io b 9").unwrap();
    assert!(ok.warn_no_port.contains("a"));
    assert!(!ok.warn_no_port.contains("b"));
}

#[test]
fn emitter_rejects_conflicting_mux_selections() {
    let dev = Ice40Device::from_icestorm_chipdb(minimal_logic_chipdb(), "p1").unwrap();
    let nl = Netlist::new("conflict");
    let packed = PackedDesign::from_netlist(nl);
    let mut pr = PlacedRouted::default();
    pr.net_pips.insert(NetId(0), vec![PipId(0), PipId(1)]);

    let emitter = Ice40Emitter { device: &dev };
    let err = emitter.emit_config(&dev, &packed, &pr).unwrap_err();
    assert!(err.to_string().contains("config bit conflict"));
}

#[test]
fn archcheck_rejects_incompatible_tile_clocks() {
    let dev = Ice40Device::from_icestorm_chipdb(minimal_logic_chipdb(), "p1").unwrap();
    let arch = Ice40Arch;
    let mut nl = Netlist::new("clk_conflict");
    let clk_a = nl.add_net("clk_a");
    let clk_b = nl.add_net("clk_b");
    let c0 = nl.add_cell("ff0", "ICESTORM_LC");
    nl.cells[0].params.insert("DFF_ENABLE".into(), "1".into());
    nl.connect(c0, "CLK", PortDir::Input, clk_a).unwrap();
    let c1 = nl.add_cell("ff1", "ICESTORM_LC");
    nl.cells[1].params.insert("DFF_ENABLE".into(), "1".into());
    nl.connect(c1, "CLK", PortDir::Input, clk_b).unwrap();

    let packed = PackedDesign::from_netlist(nl);
    let mut pr = PlacedRouted::default();
    pr.cell_to_bel.insert(c0, BelId(0));
    pr.cell_to_bel.insert(c1, BelId(1));

    let err = archcheck(&dev, &arch, &packed, &pr).unwrap_err();
    assert!(err.to_string().contains("incompatible DFF control sets"));
}

#[test]
fn packer_rejects_pure_carry_cycle_and_splits_forks_and_taps() {
    let dev = Ice40Device::from_icestorm_chipdb(minimal_logic_chipdb(), "p1").unwrap();
    let pcf = Ice40Pcf::default();
    let packer = Ice40Packer {
        device: &dev,
        pcf: &pcf,
    };

    // 1. Pure carry cycle (c0.CO -> c1.CI, c1.CO -> c0.CI) has no head and must fail closed.
    let mut cyc = Netlist::new("cyc");
    let n0 = cyc.add_net("n0");
    let n1 = cyc.add_net("n1");
    let c0 = cyc.add_cell("c0", "SB_CARRY");
    let c1 = cyc.add_cell("c1", "SB_CARRY");
    cyc.connect(c0, "CI", PortDir::Input, n1).unwrap();
    cyc.connect(c0, "CO", PortDir::Output, n0).unwrap();
    cyc.connect(c1, "CI", PortDir::Input, n0).unwrap();
    cyc.connect(c1, "CO", PortDir::Output, n1).unwrap();
    let err = packer.pack(&cyc, &dev).unwrap_err();
    assert!(err.to_string().contains("pure cyclic SB_CARRY"));

    // 2. Carry fork (head.CO feeds TWO SB_CARRY.CI branches) + tail-to-DFF:
    //    must emit a pass-out LC at the fork and 3 independent RelativeClusters!
    let mut fork = Netlist::new("fork");
    let a = fork.add_net("a");
    let b = fork.add_net("b");
    let co_fork = fork.add_net("co_fork");
    let co_left = fork.add_net("co_left");
    let co_right = fork.add_net("co_right");
    let clk = fork.add_net("clk");
    let q = fork.add_net("q");

    let c_head = fork.add_cell("c_head", "SB_CARRY");
    fork.connect_signal(c_head, "CI", PortDir::Input, Signal::Const(ConstBit::Zero))
        .unwrap();
    fork.connect(c_head, "I0", PortDir::Input, a).unwrap();
    fork.connect(c_head, "I1", PortDir::Input, b).unwrap();
    fork.connect(c_head, "CO", PortDir::Output, co_fork)
        .unwrap();

    let c_l = fork.add_cell("c_l", "SB_CARRY");
    fork.connect(c_l, "CI", PortDir::Input, co_fork).unwrap();
    fork.connect(c_l, "I0", PortDir::Input, a).unwrap();
    fork.connect(c_l, "I1", PortDir::Input, b).unwrap();
    fork.connect(c_l, "CO", PortDir::Output, co_left).unwrap();

    let c_r = fork.add_cell("c_r", "SB_CARRY");
    fork.connect(c_r, "CI", PortDir::Input, co_fork).unwrap();
    fork.connect(c_r, "I0", PortDir::Input, a).unwrap();
    fork.connect(c_r, "I1", PortDir::Input, b).unwrap();
    fork.connect(c_r, "CO", PortDir::Output, co_right).unwrap();

    // Tail-to-DFF on co_left!
    let dff = fork.add_cell("dff", "SB_DFF");
    fork.connect(dff, "C", PortDir::Input, clk).unwrap();
    fork.connect(dff, "D", PortDir::Input, co_left).unwrap();
    fork.connect(dff, "Q", PortDir::Output, q).unwrap();

    let packed = packer.pack(&fork, &dev).unwrap();
    // 3 clusters: c_head(+passout), c_l(entry+c_l+passout), c_r(entry+c_r).
    assert_eq!(packed.clusters.len(), 3);
    let passouts = packed
        .netlist
        .cells
        .iter()
        .filter(|c| c.hier_name.starts_with("$carry_passout_"))
        .count();
    assert_eq!(
        passouts, 2,
        "expected pass-out LCs for fork AND tail-to-DFF"
    );
}

#[test]
fn ice40_conformance_contract_passes() {
    use std::fmt::Write as _;
    // Minimal routable IceStorm chipdb: IO tile (0, 1) with pin 1 (IOB 0, input `a`)
    // and pin 2 (IOB 1, output `y`), and logic tile (1, 1) with all 8 LCs routable.
    let mut chipdb = String::from(
        "\
.device test 2 2 20
.pins p1
1 0 1 0
2 0 1 1
.io_tile 0 1
.logic_tile 1 1
.io_tile_bits 20 4
IOB_0.PINTYPE_0 B0[0]
IOB_0.PINTYPE_1 B0[1]
IOB_0.PINTYPE_2 B0[2]
IOB_0.PINTYPE_3 B0[3]
IOB_0.PINTYPE_4 B0[4]
IOB_0.PINTYPE_5 B0[5]
IOB_1.PINTYPE_0 B0[6]
IOB_1.PINTYPE_1 B0[7]
IOB_1.PINTYPE_2 B0[8]
IOB_1.PINTYPE_3 B0[9]
IOB_1.PINTYPE_4 B0[10]
IOB_1.PINTYPE_5 B0[11]
.logic_tile_bits 20 16
",
    );
    for z in 0..8 {
        let r0 = z * 2;
        let r1 = r0 + 1;
        writeln!(
            chipdb,
            "LC_{z} B{r0}[0] B{r0}[1] B{r0}[2] B{r0}[3] B{r0}[4] B{r0}[5] B{r0}[6] B{r0}[7] B{r0}[8] B{r0}[9] B{r1}[0] B{r1}[1] B{r1}[2] B{r1}[3] B{r1}[4] B{r1}[5] B{r1}[6] B{r1}[7] B{r1}[8] B{r1}[9]"
        )
        .unwrap();
    }
    chipdb.push_str(".net 0\n0 1 io_0/D_IN_0\n.net 1\n0 1 io_1/D_OUT_0\n");
    for z in 0..8 {
        let in_net = 2 + z * 2;
        let out_net = in_net + 1;
        writeln!(chipdb, ".net {in_net}\n1 1 lutff_{z}/in_0").unwrap();
        writeln!(chipdb, ".net {out_net}\n1 1 lutff_{z}/out").unwrap();
    }
    // Route io_0/D_IN_0 (net 0) -> every LC in_0, and every LC out -> io_1/D_OUT_0 (net 1).
    for z in 0..8 {
        let in_net = 2 + z * 2;
        writeln!(chipdb, ".routing 1 1 {in_net} B{}[12]\n1 0", z * 2).unwrap();
    }
    writeln!(chipdb, ".routing 0 1 1 B1[0] B1[1] B1[2]").unwrap();
    for z in 0..8 {
        let out_net = 3 + z * 2;
        writeln!(chipdb, "{z:03b} {out_net}").unwrap();
    }

    let dev = Ice40Device::from_icestorm_chipdb(&chipdb, "p1").unwrap();
    let pcf = Ice40Pcf::parse("set_io a 1\nset_io y 2\n").unwrap();
    let arch = Ice40Arch;
    let packer = Ice40Packer {
        device: &dev,
        pcf: &pcf,
    };
    let emitter = Ice40Emitter { device: &dev };

    let mut nl = Netlist::new("ice40_conf");
    let n_a = nl.add_net("a");
    let n_y = nl.add_net("y");
    nl.top_ports.push(siloom_ir::TopPort {
        name: "a".into(),
        dir: PortDir::Input,
        bits: vec![Signal::Net(n_a)],
    });
    nl.top_ports.push(siloom_ir::TopPort {
        name: "y".into(),
        dir: PortDir::Output,
        bits: vec![Signal::Net(n_y)],
    });
    let lut = nl.add_cell("u_lut", "SB_LUT4");
    nl.cells[lut.0 as usize]
        .params
        .insert("LUT_INIT".into(), "0101010101010101".into());
    nl.connect(lut, "I0", PortDir::Input, n_a).unwrap();
    nl.connect(lut, "O", PortDir::Output, n_y).unwrap();

    let sdc = siloom_sta::SdcConstraints::default();
    siloom_flow::conformance::assert_arch_conformance(
        &dev,
        &arch,
        &packer,
        &emitter,
        &nl,
        ice40_tech_library(),
        &sdc,
    );
}
