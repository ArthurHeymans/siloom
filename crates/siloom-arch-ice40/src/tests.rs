use super::*;
use siloom_ir::{CellId, ConstBit, NetId, Netlist, PortDir, Signal};
use siloom_pack::{BitstreamEmitter, Packer};
use siloom_physdb::{
    Arc, ArcStart, Arch, BelId, DeviceView, PackedDesign, PipId, PlacedRouted, archcheck,
};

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
    assert_eq!(
        pack::fold_lut4_const(nand_i0_i1, 0, true),
        0b0011_0011_0011_0011
    );
    assert_eq!(pack::fold_lut4_const(nand_i0_i1, 0, false), 0xFFFF);
}

#[test]
fn pcf_rejects_unknown_flags() {
    assert!(Ice40Pcf::parse("set_io -foo a 6").is_err());
}

#[test]
fn emitter_rejects_conflicting_mux_selections() {
    let dev = Ice40Device::from_icestorm_chipdb(minimal_logic_chipdb(), "p1").unwrap();
    let nl = Netlist::new("conflict");
    let packed = PackedDesign::from_netlist(nl);
    let mut pr = PlacedRouted::default();
    pr.net_pips.insert(NetId(0), vec![PipId(0), PipId(1)]);

    let emitter = Ice40Emitter { device: &dev };
    let err = emitter
        .emit_config(
            &dev,
            &siloom_physdb::LegalDesign::unchecked(packed.clone(), pr.clone(), dev.meta().clone()),
        )
        .unwrap_err();
    assert!(err.to_string().contains("config bit conflict"));
}

#[test]
fn archcheck_rejects_incompatible_tile_clocks() {
    let dev = Ice40Device::from_icestorm_chipdb(minimal_logic_chipdb(), "p1").unwrap();
    let arch = Ice40Arch::default();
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
    let arch = Ice40Arch::default();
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
        range: Default::default(),
    });
    nl.top_ports.push(siloom_ir::TopPort {
        name: "y".into(),
        dir: PortDir::Output,
        bits: vec![Signal::Net(n_y)],
        range: Default::default(),
    });
    let lut = nl.add_cell("u_lut", "SB_LUT4");
    nl.cells[lut]
        .params
        .insert("LUT_INIT".into(), "0101010101010101".into());
    nl.connect(lut, "I0", PortDir::Input, n_a).unwrap();
    nl.connect(lut, "O", PortDir::Output, n_y).unwrap();

    let sdc = siloom_sta::SdcConstraints::default();
    siloom_flow::conformance::assert_arch_conformance(
        &dev,
        &siloom_testkit::arch::StrictTimingArch::new(&arch),
        &packer,
        &emitter,
        &nl,
        ice40_tech_library(),
        &sdc,
    );
}

#[test]
fn sb_gb_and_sb_gb_io_pack_emit_and_reject_conflicts() {
    let chipdb = "\
.device 5k 3 3 12
.pins sg48
35 0 1 0
36 0 1 1
.io_tile 0 1
.logic_tile 1 1
.io_tile_bits 16 4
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
IoCtrl.IE_0 B1[0]
IoCtrl.REN_0 B1[1]
IoCtrl.IE_1 B1[2]
IoCtrl.REN_1 B1[3]
IoCtrl.cf_bit_39 B1[4]
IoCtrl.cf_bit_35 B1[5]
NegClk B1[6]
.logic_tile_bits 20 2
LC_0 B0[0] B0[1] B0[2] B0[3] B0[4] B0[5] B0[6] B0[7] B0[8] B0[9] B1[0] B1[1] B1[2] B1[3] B1[4] B1[5] B1[6] B1[7] B1[8] B1[9]
ColBufCtrl.glb_netwk_0 B1[10]
ColBufCtrl.glb_netwk_1 B1[11]
.ieren
0 1 0 0 1 0
0 1 1 0 1 1
.gbufin
0 1 0
.gbufpin
0 1 0 0
.colbuf
1 1 1 1
.extra_bits
padin_glb_netwk.0 2 10 20
.net 0
0 1 fabout
.net 1
0 1 glb_netwk_0
1 1 glb_netwk_0
.net 2
0 1 io_0/D_IN_0
.net 3
1 1 lutff_global/clk
.buffer 1 1 3 B1[12]
1 1
";

    let dev = Ice40Device::from_icestorm_chipdb(chipdb, "sg48").unwrap();
    assert_eq!(dev.meta.part, "iCE40UP5K");
    // Global -> clk pip must be tagged as clock pip.
    assert!(dev.pip_is_clock(PipId(0)));

    // 1. Valid SB_GB_IO on .gbufpin pad (pin 35) emits .extra_bit, IE=1, ColBufCtrl=1.
    let pcf = Ice40Pcf::parse("set_io clk_in 35\n").unwrap();
    let packer = Ice40Packer {
        device: &dev,
        pcf: &pcf,
    };
    let mut nl = Netlist::new("gb_io_ok");
    let n_pad = nl.add_net("clk_in");
    let n_gclk = nl.add_net("gclk");
    nl.top_ports.push(siloom_ir::TopPort {
        name: "clk_in".into(),
        dir: PortDir::Input,
        bits: vec![Signal::Net(n_pad)],
        range: Default::default(),
    });
    let gb_io = nl.add_cell("u_gb_io", "SB_GB_IO");
    nl.cells[gb_io]
        .params
        .insert("PIN_TYPE".into(), "000001".into());
    nl.connect(gb_io, "PACKAGE_PIN", PortDir::Input, n_pad)
        .unwrap();
    nl.connect(gb_io, "GLOBAL_BUFFER_OUTPUT", PortDir::Output, n_gclk)
        .unwrap();

    let packed = packer.pack(&nl, &dev).unwrap();
    assert_eq!(packed.fixed_bels.len(), 2); // SB_IO + SB_GB

    let mut pr = PlacedRouted::default();
    for (&cid, &bid) in &packed.fixed_bels {
        pr.cell_to_bel.insert(cid, bid);
    }
    // Verify archcheck AND STA clock propagation through packed SB_GB_IO -> gclk.
    let arch = Ice40Arch::for_device(&dev);
    archcheck(&dev, &arch, &packed, &pr).unwrap();
    let sdc = siloom_sta::SdcConstraints::parse_subset("create_clock -period 20.0 clk_in").unwrap();
    let mut sta = siloom_sta::StaEngine::default();
    let rep = sta.full_analyze(&dev, &arch, &packed, &pr, &sdc).unwrap();
    assert!(rep.unmatched_clocks.is_empty());
    assert!(
        rep.derived_clocks.is_empty(),
        "a global buffer is not a PLL"
    );
    let periods = siloom_sta::resolve_clock_periods(&arch, &packed.netlist, &sdc);
    let buffered = packed
        .netlist
        .nets
        .iter()
        .find(|n| n.hier_name == "gclk")
        .unwrap();
    assert_eq!(periods.get(&buffered.id), Some(&20_000));

    let emitter = Ice40Emitter { device: &dev };
    let asc = emitter
        .emit_config(
            &dev,
            &siloom_physdb::LegalDesign::unchecked(packed.clone(), pr.clone(), dev.meta().clone()),
        )
        .unwrap();
    assert!(asc.contains(".extra_bit 2 10 20"));

    // 2. SB_GB_IO on a non-.gbufpin pad (pin 36) must fail closed.
    let bad_pcf = Ice40Pcf::parse("set_io clk_in 36\n").unwrap();
    let bad_packer = Ice40Packer {
        device: &dev,
        pcf: &bad_pcf,
    };
    let err = bad_packer.pack(&nl, &dev).unwrap_err();
    assert!(err.to_string().contains("not a global-buffer pad"));

    // 2b. SB_GB_IO tying another pin on the same cell (CLOCK_ENABLE) to PACKAGE_PIN must fail closed.
    let mut same_cell_gb = nl.clone();
    same_cell_gb
        .connect(gb_io, "CLOCK_ENABLE", PortDir::Input, n_pad)
        .unwrap();
    let sc_err = packer.pack(&same_cell_gb, &dev).unwrap_err();
    assert!(
        sc_err
            .to_string()
            .contains("cannot also drive fabric sinks")
    );

    // 3. 1K device inverts IoCtrl.IE polarity (IE=0 when used, IE=1 when unused).
    let chipdb_1k = chipdb.replace(".device 5k", ".device 1k");
    let dev_1k = Ice40Device::from_icestorm_chipdb(&chipdb_1k, "sg48").unwrap();
    assert_eq!(dev_1k.meta.part, "iCE401K");
    let asc_1k = Ice40Emitter { device: &dev_1k }
        .emit_config(
            &dev_1k,
            &siloom_physdb::LegalDesign::unchecked(
                packed.clone(),
                pr.clone(),
                dev_1k.meta().clone(),
            ),
        )
        .unwrap();
    // On 1k, used pad 0 has IE_0 (B1[0]) = 0, unused pad 1 has IE_1 (B1[2]) = 1.
    let io_section = asc_1k.split(".io_tile 0 1\n").nth(1).unwrap();
    let row1 = io_section.lines().nth(1).unwrap();
    assert_eq!(row1.as_bytes()[0], b'0', "1k used pad IE_0 should be 0");
    assert_eq!(row1.as_bytes()[2], b'1', "1k unused pad IE_1 should be 1");

    // 4. UP5K PULLUP=1 must clear REN_0 and cf_bit_39 (enabling the 100k pull-up).
    let mut pu_nl = Netlist::new("up5k_pullup");
    let n_pu_pad = pu_nl.add_net("clk_in");
    let n_pu_din = pu_nl.add_net("din");
    pu_nl.top_ports.push(siloom_ir::TopPort {
        name: "clk_in".into(),
        dir: PortDir::Input,
        bits: vec![Signal::Net(n_pu_pad)],
        range: Default::default(),
    });
    let io_pu = pu_nl.add_cell("u_io", "SB_IO");
    pu_nl.cells[io_pu]
        .params
        .insert("PIN_TYPE".into(), "000001".into());
    pu_nl.cells[io_pu]
        .params
        .insert("PULLUP".into(), "1".into());
    pu_nl
        .connect(io_pu, "PACKAGE_PIN", PortDir::Input, n_pu_pad)
        .unwrap();
    pu_nl
        .connect(io_pu, "D_IN_0", PortDir::Output, n_pu_din)
        .unwrap();
    let pu_packed = packer.pack(&pu_nl, &dev).unwrap();
    let mut pu_pr = PlacedRouted::default();
    for (&cid, &bid) in &pu_packed.fixed_bels {
        pu_pr.cell_to_bel.insert(cid, bid);
    }
    let pu_asc = emitter
        .emit_config(
            &dev,
            &siloom_physdb::LegalDesign::unchecked(
                pu_packed.clone(),
                pu_pr.clone(),
                dev.meta().clone(),
            ),
        )
        .unwrap();
    let pu_row1 = pu_asc
        .split(".io_tile 0 1\n")
        .nth(1)
        .unwrap()
        .lines()
        .nth(1)
        .unwrap()
        .as_bytes();
    assert_eq!(pu_row1[0], b'1', "5k IE_0=1");
    assert_eq!(pu_row1[1], b'0', "PULLUP=1 -> REN_0=0");
    assert_eq!(pu_row1[4], b'0', "5k PULLUP=1 -> cf_bit_39=0");
}

#[test]
fn bram_4k_variants_pack_emit_both_orientations() {
    let make_chipdb = |device_code: &str, write_in_ramb: bool| -> String {
        let (we_y, re_y) = if write_in_ramb { (0, 1) } else { (1, 0) };
        format!(
            "\
.device {device_code} 2 2 8
.pins p1
1 0 0 0
.ramb_tile 1 0
.ramt_tile 1 1
.ramb_tile_bits 8 2
RamConfig.PowerUp B0[0]
NegClk B0[1]
.ramt_tile_bits 8 2
RamConfig.CBIT_0 B0[0]
RamConfig.CBIT_1 B0[1]
RamConfig.CBIT_2 B0[2]
RamConfig.CBIT_3 B0[3]
NegClk B0[4]
.net 0
1 {we_y} ram/WCLK
.net 1
1 {we_y} ram/WE
.net 2
1 {re_y} ram/RCLK
.net 3
1 {re_y} ram/RE
.net 4
1 {we_y} ram/WDATA_0
.net 5
1 {re_y} ram/RDATA_8
"
        )
    };

    for (code, write_in_ramb) in [("5k", false), ("1k", true)] {
        let dev =
            Ice40Device::from_icestorm_chipdb(&make_chipdb(code, write_in_ramb), "p1").unwrap();
        let ram_bel = dev
            .bels
            .iter()
            .find(|b| b.kind == "ICESTORM_RAM")
            .expect("ICESTORM_RAM BEL");
        assert_eq!(dev.ram_write_in_ramb.get(&ram_bel.id), Some(&write_in_ramb));

        let pcf = Ice40Pcf::default();
        let packer = Ice40Packer {
            device: &dev,
            pcf: &pcf,
        };
        let mut nl = Netlist::new("bram_test");
        let rclk = nl.add_net("rclk");
        let wclk = nl.add_net("wclk");
        let rd8 = nl.add_net("rd8");
        let wd0 = nl.add_net("wd0");

        // NR variant: NEG_CLK_R=1, NEG_CLK_W=0, WRITE_MODE=1, READ_MODE=2.
        let ram = nl.add_cell("u_ram", "SB_RAM40_4KNR");
        nl.cells[ram].params.insert("WRITE_MODE".into(), "1".into());
        nl.cells[ram].params.insert("READ_MODE".into(), "2".into());
        // Asymmetric INIT_0 (hex), INIT_1 (binary with 'x'), INIT_F (hex).
        nl.cells[ram]
            .params
            .insert("INIT_0".into(), "0xdeadbeef".into());
        nl.cells[ram]
            .params
            .insert("INIT_1".into(), "1010xxxx".into());
        nl.cells[ram]
            .params
            .insert("INIT_F".into(), "256'h123456789abcdef0".into());
        nl.connect(ram, "RCLKN", PortDir::Input, rclk).unwrap();
        nl.connect(ram, "WCLK", PortDir::Input, wclk).unwrap();
        nl.connect(ram, "WDATA[0]", PortDir::Input, wd0).unwrap();
        nl.connect(ram, "RDATA[8]", PortDir::Output, rd8).unwrap();

        let packed = packer.pack(&nl, &dev).unwrap();
        let mut pr = PlacedRouted::default();
        pr.cell_to_bel.insert(CellId(0), ram_bel.id);

        let asc = Ice40Emitter { device: &dev }
            .emit_config(
                &dev,
                &siloom_physdb::LegalDesign::unchecked(
                    packed.clone(),
                    pr.clone(),
                    dev.meta().clone(),
                ),
            )
            .unwrap();

        // Verify .ram_data 1 0 has exact 16 rows with MSB-first hex.
        let ram_sec = asc.split(".ram_data 1 0\n").nth(1).unwrap();
        let rows: Vec<&str> = ram_sec.lines().take(16).collect();
        assert_eq!(rows.len(), 16);
        assert_eq!(rows[0], format!("{:0>64}", "deadbeef"));
        assert_eq!(rows[1], format!("{:0>64}", "a0"));
        assert_eq!(rows[15], format!("{:0>64}", "123456789abcdef0"));

        // Verify PowerUp polarity and NegClk half placement.
        let ramb_row0 = asc
            .split(".ramb_tile 1 0\n")
            .nth(1)
            .unwrap()
            .lines()
            .next()
            .unwrap()
            .as_bytes();
        let ramt_row0 = asc
            .split(".ramt_tile 1 1\n")
            .nth(1)
            .unwrap()
            .lines()
            .next()
            .unwrap()
            .as_bytes();
        // PowerUp = B0[0] of ramb: 1 on 5k, 0 on 1k.
        assert_eq!(ramb_row0[0], if code == "1k" { b'0' } else { b'1' });
        // WRITE_MODE=1 (CBIT_0=1, CBIT_1=0), READ_MODE=2 (CBIT_2=0, CBIT_3=1) in ramt.
        assert_eq!(&ramt_row0[0..4], b"1001");
        // NEG_CLK_R=1, NEG_CLK_W=0: read half gets NegClk=1, write half gets NegClk=0.
        if write_in_ramb {
            assert_eq!(ramb_row0[1], b'0', "1k ramb (write half) NegClk=0");
            assert_eq!(ramt_row0[4], b'1', "1k ramt (read half) NegClk=1");
        } else {
            assert_eq!(ramb_row0[1], b'1', "5k ramb (read half) NegClk=1");
            assert_eq!(ramt_row0[4], b'0', "5k ramt (write half) NegClk=0");
        }
    }
}

#[test]
fn up5k_spram_mac16_hfosc_pack_and_emit() {
    let chipdb = "\
.device 5k 4 5 12
.pins sg48
1 0 1 0
.io_tile 0 1
.ipcon_tile 0 2
.dsp0_tile 1 1
.dsp2_tile 1 3
.io_tile_bits 8 2
IpConfig.CBIT_0 B0[0]
.ipcon_tile_bits 8 2
IpConfig.CBIT_3 B0[0]
IpConfig.CBIT_4 B0[1]
IpConfig.CBIT_5 B0[2]
.dsp0_tile_bits 8 2
IpConfig.CBIT_0 B0[0]
IpConfig.CBIT_1 B0[1]
IpConfig.CBIT_2 B0[2]
.dsp2_tile_bits 8 2
NegClk B0[0]
.extra_bits
padin_glb_netwk.4 0 40 12
padin_glb_netwk.5 0 41 13
.extra_cell 0 0 0 SPRAM
SPRAM_EN 0 1 CBIT_0
CLOCK 0 1 spram_clk
.extra_cell 1 1 0 MAC16
A_REG 1 1 CBIT_0
TOPOUTPUT_SELECT_0 1 1 CBIT_1
TOPOUTPUT_SELECT_1 1 1 CBIT_2
CLK 1 1 mac_clk
.extra_cell 0 3 0 HFOSC
CLKHF_DIV_0 0 2 CBIT_3
CLKHF_DIV_1 0 2 CBIT_4
TRIM_EN 0 2 CBIT_5
CLKHF 0 2 glb_netwk_4
.extra_cell 0 4 0 LFOSC
CLKLF 0 2 glb_netwk_5
.net 0
0 1 spram_clk
.net 1
1 1 mac_clk
.net 2
0 2 glb_netwk_4
.net 3
0 2 glb_netwk_5
";
    let dev = Ice40Device::from_icestorm_chipdb(chipdb, "sg48").unwrap();
    let spram_bel = dev.bels.iter().find(|b| b.kind == "SB_SPRAM256KA").unwrap();
    let mac_bel = dev.bels.iter().find(|b| b.kind == "SB_MAC16").unwrap();
    let hfosc_bel = dev.bels.iter().find(|b| b.kind == "SB_HFOSC").unwrap();
    let lfosc_bel = dev.bels.iter().find(|b| b.kind == "SB_LFOSC").unwrap();

    let pcf = Ice40Pcf::default();
    let packer = Ice40Packer {
        device: &dev,
        pcf: &pcf,
    };

    let mut nl = Netlist::new("up5k_ip");
    let clk = nl.add_net("clk");
    let lclk = nl.add_net("lclk");
    let sp = nl.add_cell("u_sp", "SB_SPRAM256KA");
    nl.connect(sp, "CLOCK", PortDir::Input, clk).unwrap();

    let mac = nl.add_cell("u_mac", "SB_MAC16");
    nl.cells[mac].params.insert("A_REG".into(), "1".into());
    nl.cells[mac]
        .params
        .insert("TOPOUTPUT_SELECT".into(), "2'b10".into());
    nl.cells[mac]
        .params
        .insert("NEG_TRIGGER".into(), "1".into());
    nl.connect(mac, "CLK", PortDir::Input, clk).unwrap();

    let osc = nl.add_cell("u_osc", "SB_HFOSC");
    nl.cells[osc]
        .params
        .insert("CLKHF_DIV".into(), "0b10".into());
    nl.cells[osc].params.insert("TRIM_EN".into(), "0b1".into());
    nl.connect(osc, "CLKHF", PortDir::Output, clk).unwrap();

    let losc = nl.add_cell("u_losc", "SB_LFOSC");
    nl.connect(losc, "CLKLF", PortDir::Output, lclk).unwrap();

    let packed = packer.pack(&nl, &dev).unwrap();
    let mut pr = PlacedRouted::default();
    pr.cell_to_bel.insert(CellId(0), spram_bel.id);
    pr.cell_to_bel.insert(CellId(1), mac_bel.id);
    pr.cell_to_bel.insert(CellId(2), hfosc_bel.id);
    pr.cell_to_bel.insert(CellId(3), lfosc_bel.id);

    let asc = Ice40Emitter { device: &dev }
        .emit_config(
            &dev,
            &siloom_physdb::LegalDesign::unchecked(packed.clone(), pr.clone(), dev.meta().clone()),
        )
        .unwrap();
    // Both HFOSC.CLKHF (glb 4) and LFOSC.CLKLF (glb 5) must emit their padin_glb_netwk extra bits.
    assert!(asc.contains(".extra_bit 0 40 12"));
    assert!(asc.contains(".extra_bit 0 41 13"));
    // SPRAM_EN -> io_tile (0,1) B0[0] = 1
    let io_row0 = asc
        .split(".io_tile 0 1\n")
        .nth(1)
        .unwrap()
        .lines()
        .next()
        .unwrap()
        .as_bytes();
    assert_eq!(io_row0[0], b'1');
    // HFOSC CLKHF_DIV=0b10 (div0=0, div1=1), TRIM_EN=1 -> ipcon_tile (0,2) B0[0..3] = 011
    let ip_row0 = asc
        .split(".ipcon_tile 0 2\n")
        .nth(1)
        .unwrap()
        .lines()
        .next()
        .unwrap()
        .as_bytes();
    assert_eq!(&ip_row0[0..3], b"011");
    // MAC16 A_REG=1, TOPOUTPUT_SELECT=2 (bit0=0, bit1=1) -> dsp0_tile (1,1) B0[0..3] = 101
    let dsp0_row0 = asc
        .split(".dsp0_tile 1 1\n")
        .nth(1)
        .unwrap()
        .lines()
        .next()
        .unwrap()
        .as_bytes();
    assert_eq!(&dsp0_row0[0..3], b"101");
    // MAC16 NEG_TRIGGER=1 -> dsp2_tile (1,3) NegClk = 1
    let dsp2_row0 = asc
        .split(".dsp2_tile 1 3\n")
        .nth(1)
        .unwrap()
        .lines()
        .next()
        .unwrap()
        .as_bytes();
    assert_eq!(dsp2_row0[0], b'1');

    // Negative test: MAC16 cascade port ACCUMCI must be rejected.
    let mut bad_nl = Netlist::new("mac_casc");
    let cnet = bad_nl.add_net("cnet");
    let bad_mac = bad_nl.add_cell("u_bad_mac", "SB_MAC16");
    bad_nl
        .connect(bad_mac, "ACCUMCI", PortDir::Input, cnet)
        .unwrap();
    assert!(packer.pack(&bad_nl, &dev).is_err());

    // Negative test: unavailable hard block on minimal chipdb must fail closed.
    let min_dev = Ice40Device::from_icestorm_chipdb(minimal_logic_chipdb(), "p1").unwrap();
    let min_packer = Ice40Packer {
        device: &min_dev,
        pcf: &pcf,
    };
    assert!(min_packer.pack(&nl, &min_dev).is_err());
}

#[test]
fn pll40_variants_pack_emit_locked_and_generated_clocks() {
    use siloom_sta::{SdcConstraints, StaEngine};

    let chipdb = "\
.device 5k 3 3 8
.pins sg48
20 0 1 0
21 0 1 1
.pins locked_pkg
20 0 1 0
.io_tile 0 1
.io_tile_bits 24 2
IOB_0.PINTYPE_0 B0[0]
IOB_0.PINTYPE_1 B0[1]
IoCtrl.IE_0 B0[2]
IoCtrl.REN_0 B0[3]
IOB_1.PINTYPE_0 B0[4]
IOB_1.PINTYPE_1 B0[5]
IoCtrl.IE_1 B0[6]
IoCtrl.REN_1 B0[7]
PLL.PLLCONFIG_0 B1[0]
PLL.PLLCONFIG_1 B1[1]
PLL.PLLCONFIG_2 B1[2]
PLL.PLLCONFIG_3 B1[3]
PLL.PLLCONFIG_4 B1[4]
PLL.PLLCONFIG_5 B1[5]
PLL.PLLCONFIG_6 B1[6]
PLL.PLLCONFIG_7 B1[7]
PLL.PLLCONFIG_8 B1[8]
PLL.PLLCONFIG_9 B1[9]
PLL.PLLCONFIG_10 B1[10]
PLL.PLLCONFIG_11 B1[11]
PLL.PLLCONFIG_12 B1[12]
PLL.PLLCONFIG_13 B1[13]
PLL.PLLCONFIG_14 B1[14]
PLL.PLLCONFIG_15 B1[15]
PLL.PLLCONFIG_16 B1[16]
PLL.PLLCONFIG_17 B1[17]
PLL.PLLCONFIG_18 B1[18]
PLL.PLLCONFIG_19 B1[19]
.ieren
0 1 0 0 1 0
0 1 1 0 1 1
.gbufpin
0 1 0 7
.extra_bits
padin_glb_netwk.7 1 5 9
.extra_cell 0 1 PLL
LOCKED locked_pkg
PLLOUT_A 0 1 0
PLLOUT_B 0 1 1
PLLTYPE_0 0 1 PLLCONFIG_0
PLLTYPE_1 0 1 PLLCONFIG_1
PLLTYPE_2 0 1 PLLCONFIG_2
FEEDBACK_PATH_0 0 1 PLLCONFIG_3
FEEDBACK_PATH_1 0 1 PLLCONFIG_4
FEEDBACK_PATH_2 0 1 PLLCONFIG_5
DELAY_ADJMODE_FB 0 1 PLLCONFIG_6
FDA_FEEDBACK_0 0 1 PLLCONFIG_7
FDA_FEEDBACK_1 0 1 PLLCONFIG_8
FDA_FEEDBACK_2 0 1 PLLCONFIG_9
FDA_FEEDBACK_3 0 1 PLLCONFIG_10
DIVF_0 0 1 PLLCONFIG_11
DIVF_1 0 1 PLLCONFIG_12
DIVF_2 0 1 PLLCONFIG_13
DIVF_3 0 1 PLLCONFIG_14
DIVF_4 0 1 PLLCONFIG_15
DIVF_5 0 1 PLLCONFIG_16
DIVF_6 0 1 PLLCONFIG_17
DIVQ_0 0 1 PLLCONFIG_18
ENABLE_ICEGATE_PORTA 0 1 PLLCONFIG_19
.net 0
0 1 io_0/D_IN_0
.net 1
0 1 glb_netwk_7
.net 2
0 1 io_1/D_IN_0
";

    // Package in LOCKED list must exclude the PLL BEL.
    let locked_dev = Ice40Device::from_icestorm_chipdb(chipdb, "locked_pkg").unwrap();
    assert!(!locked_dev.bels.iter().any(|b| b.kind == "ICESTORM_PLL"));

    let dev = Ice40Device::from_icestorm_chipdb(chipdb, "sg48").unwrap();
    let pcf = Ice40Pcf::parse("set_io clk_pad 20\n").unwrap();
    let packer = Ice40Packer {
        device: &dev,
        pcf: &pcf,
    };

    let mut nl = Netlist::new("pll_test");
    let n_pad = nl.add_net("clk_pad");
    let n_gout = nl.add_net("pll_clk");
    nl.top_ports.push(siloom_ir::TopPort {
        name: "clk_pad".into(),
        dir: PortDir::Input,
        bits: vec![Signal::Net(n_pad)],
        range: Default::default(),
    });
    let pll = nl.add_cell("u_pll", "SB_PLL40_PAD");
    let p = &mut nl.cells[pll].params;
    p.insert("FEEDBACK_PATH".into(), "SIMPLE".into());
    p.insert("DELAY_ADJUSTMENT_MODE_FEEDBACK".into(), "DYNAMIC".into());
    p.insert("DIVR".into(), "0".into());
    // Yosys 7-bit binary for DIVF=10 -> packed as decimal "10"; must NOT be re-parsed as binary 2!
    p.insert("DIVF".into(), "0001010".into());
    p.insert("DIVQ".into(), "1".into());
    p.insert("ENABLE_ICEGATE".into(), "1".into());
    nl.connect(pll, "PACKAGEPIN", PortDir::Input, n_pad)
        .unwrap();
    nl.connect(pll, "PLLOUTGLOBAL", PortDir::Output, n_gout)
        .unwrap();

    let packed = packer.pack(&nl, &dev).unwrap();
    let pll_cell = &packed.netlist.cells[0];
    assert_eq!(
        pll_cell.params.get("PLLTYPE").map(String::as_str),
        Some("2")
    );
    assert_eq!(pll_cell.params.get("DIVF").map(String::as_str), Some("10"));
    assert_eq!(
        pll_cell.params.get("FDA_FEEDBACK").map(String::as_str),
        Some("15")
    );

    // Check generated_clocks: SIMPLE, DIVR=0 (1), DIVF=10 (11), DIVQ=1 (2) => mul=11, den=2.
    let arch = Ice40Arch::for_device(&dev);
    let gen_clks = arch.generated_clocks("ICESTORM_PLL", &pll_cell.params);
    assert!(gen_clks.contains(&("PACKAGEPIN", "PLLOUT_A_GLOBAL", 11, 2)));

    // Check PHASE_AND_DELAY with SHIFTREG_DIV_MODE=3 (/5):
    let mut pd_params = std::collections::BTreeMap::new();
    pd_params.insert("PLLTYPE".into(), "7".into()); // 2F_CORE
    pd_params.insert("FEEDBACK_PATH".into(), "2".into()); // PHASE_AND_DELAY
    pd_params.insert("SHIFTREG_DIV_MODE".into(), "3".into()); // /5
    pd_params.insert("PLLOUT_SELECT_A".into(), "0".into()); // GENCLK (/1)
    pd_params.insert("PLLOUT_SELECT_B".into(), "3".into()); // SHIFTREG_0deg (/5)
    pd_params.insert("DIVR".into(), "0".into());
    pd_params.insert("DIVF".into(), "3".into()); // x4
    let pd_gen = arch.generated_clocks("ICESTORM_PLL", &pd_params);
    assert!(pd_gen.contains(&("REFERENCECLK", "PLLOUT_A", 20, 1)));
    assert!(pd_gen.contains(&("REFERENCECLK", "PLLOUT_B", 4, 1)));

    // Check SB_PLL40_2_PAD (PLLTYPE=4) with EXTERNAL feedback (6):
    // Port A still passes through 1:1 from PACKAGEPIN; Port B is omitted.
    let mut ext_params = std::collections::BTreeMap::new();
    ext_params.insert("PLLTYPE".into(), "4".into());
    ext_params.insert("FEEDBACK_PATH".into(), "6".into());
    let ext_gen = arch.generated_clocks("ICESTORM_PLL", &ext_params);
    assert_eq!(
        ext_gen,
        vec![
            ("PACKAGEPIN", "PLLOUT_A", 1, 1),
            ("PACKAGEPIN", "PLLOUT_A_GLOBAL", 1, 1)
        ]
    );

    // Negative test: PAD PLL PACKAGEPIN net cannot also drive fabric sinks directly.
    let mut fanout_nl = nl.clone();
    let fanout_out = fanout_nl.add_net("fanout_y");
    let lut = fanout_nl.add_cell("u_bad_lut", "SB_LUT4");
    fanout_nl.cells[lut]
        .params
        .insert("LUT_INIT".into(), "0101010101010101".into());
    fanout_nl.connect(lut, "I0", PortDir::Input, n_pad).unwrap();
    fanout_nl
        .connect(lut, "O", PortDir::Output, fanout_out)
        .unwrap();
    let fanout_err = packer.pack(&fanout_nl, &dev).unwrap_err();
    assert!(
        fanout_err
            .to_string()
            .contains("cannot also drive fabric sinks")
    );

    // Negative test: PAD PLL tying another pin on the same cell (RESETB) to PACKAGEPIN must fail closed.
    let mut same_cell_pll = nl.clone();
    same_cell_pll
        .connect(pll, "RESETB", PortDir::Input, n_pad)
        .unwrap();
    let sc_pll_err = packer.pack(&same_cell_pll, &dev).unwrap_err();
    assert!(
        sc_pll_err
            .to_string()
            .contains("cannot also drive fabric sinks")
    );

    let mut pr = PlacedRouted::default();
    for (&cid, &bid) in &packed.fixed_bels {
        pr.cell_to_bel.insert(cid, bid);
    }
    // Verify archcheck AND end-to-end STA propagation from top-level `create_clock clk_pad`.
    archcheck(&dev, &arch, &packed, &pr).unwrap();
    let sdc = SdcConstraints::parse_subset("create_clock -period 22.0 clk_pad").unwrap();
    let mut sta = StaEngine::default();
    let report = sta.full_analyze(&dev, &arch, &packed, &pr, &sdc).unwrap();
    assert!(report.unmatched_clocks.is_empty());
    // 22_000 ps * 2 / 11 = 4_000 ps
    assert_eq!(report.derived_clocks.get("clk_pad->pll_clk"), Some(&4_000));

    let asc = Ice40Emitter { device: &dev }
        .emit_config(
            &dev,
            &siloom_physdb::LegalDesign::unchecked(packed.clone(), pr.clone(), dev.meta().clone()),
        )
        .unwrap();
    assert!(asc.contains(".extra_bit 1 5 9"));
    let io_lines: Vec<&str> = asc
        .split(".io_tile 0 1\n")
        .nth(1)
        .unwrap()
        .lines()
        .take(2)
        .collect();
    // PINTYPE_0=1, PINTYPE_1=1 (icegate), IE_0=1, REN_0=1
    assert_eq!(&io_lines[0].as_bytes()[0..4], b"1111");
    // PLLTYPE=2 (010), FB=1 (100), ADJMODE_FB=1, FDA_FB=15 (1111),
    // DIVF=10 (0101000 LSB-first), DIVQ_0=1, ICEGATE=1
    assert_eq!(&io_lines[1].as_bytes()[0..20], b"01010011111010100011");

    // Legality check: an SB_IO sharing the PLL's PLLOUT_A input pad must be rejected.
    let mut conflict_nl = packed.netlist.clone();
    let io_cid = conflict_nl.add_cell("u_conflict_io", "SB_IO");
    let conflict_packed = PackedDesign::from_netlist(conflict_nl);
    let mut conflict_pr = pr.clone();
    conflict_pr
        .cell_to_bel
        .insert(io_cid, dev.pin_bel("20").unwrap());
    let err = archcheck(&dev, &arch, &conflict_packed, &conflict_pr).unwrap_err();
    assert!(err.to_string().contains("conflicts with SB_IO"));
}

#[test]
fn timing_tables_per_speed_grade_and_stubs_consistency() {
    let hx = Ice40Arch::new(Ice40SpeedGrade::Hx);
    let lp = Ice40Arch::new(Ice40SpeedGrade::Lp);
    let up = Ice40Arch::new(Ice40SpeedGrade::Up5k);

    // icetime-aligned LC I0 -> O ordering: HX (449) < LP (662) < UP5K (1285), and I3 < I0.
    let hx_i0 = hx
        .arc("ICESTORM_LC", ArcStart::Pin("I0"), "O")
        .delay()
        .max
        .0;
    let lp_i0 = lp
        .arc("ICESTORM_LC", ArcStart::Pin("I0"), "O")
        .delay()
        .max
        .0;
    let up_i0 = up
        .arc("ICESTORM_LC", ArcStart::Pin("I0"), "O")
        .delay()
        .max
        .0;
    let up_i3 = up
        .arc("ICESTORM_LC", ArcStart::Pin("I3"), "O")
        .delay()
        .max
        .0;
    assert_eq!((hx_i0, lp_i0, up_i0, up_i3), (449, 662, 1285, 874));
    assert!(up.setup_time("ICESTORM_LC", "I0").0 > up.setup_time("ICESTORM_LC", "I3").0);
    assert!(
        up.arc("SB_MAC16", ArcStart::Pin("A_0"), "O_0")
            .delay()
            .max
            .0
            > up.arc("SB_MAC16", ArcStart::Clock, "O_0").delay().max.0
    );
    assert_eq!(
        up.arc("ICESTORM_RAM", ArcStart::Clock, "RDATA_0")
            .delay()
            .max
            .0,
        1179
    );
    assert!(hx.is_dedicated_wire(Some("ICESTORM_LC"), Some("COUT"), "ICESTORM_LC", "I3"));
    assert!(hx.is_dedicated_wire(Some("ICESTORM_LC"), Some("LO"), "ICESTORM_LC", "I3"));
    assert!(!hx.is_dedicated_wire(Some("ICESTORM_LC"), Some("O"), "ICESTORM_LC", "I3"));
    assert!(!hx.is_dedicated_wire(Some("ICESTORM_LC"), Some("COUT"), "ICESTORM_LC", "I2"));

    // Interconnect PIP timing: explicit HX vs LP on 1k, plus span12_horz, fabout, and hard-IP clk.
    let pip_chipdb = "\
.device 1k 2 2 7
.pins tq144
1 0 1 0
.logic_tile 1 1
.logic_tile_bits 20 2
LC_0 B0[0] B0[1] B0[2] B0[3] B0[4] B0[5] B0[6] B0[7] B0[8] B0[9] B1[0] B1[1] B1[2] B1[3] B1[4] B1[5] B1[6] B1[7] B1[8] B1[9]
.net 0
1 1 local_g0_0
.net 1
1 1 span12_horz_0
.net 2
1 1 sp4_h_l_0
.net 3
1 1 lutff_0/in_0
.net 4
1 1 fabout
.net 5
1 1 clk
.routing 1 1 1 B0[0]
1 0
.routing 1 1 2 B0[1]
1 0
.routing 1 1 3 B0[2]
1 0
.routing 1 1 4 B0[3]
1 0
.routing 1 1 5 B0[4]
1 0
";
    let dev_hx =
        Ice40Device::from_icestorm_chipdb_with_speed(pip_chipdb, "tq144", Ice40SpeedGrade::Hx)
            .unwrap();
    let dev_lp =
        Ice40Device::from_icestorm_chipdb_with_speed(pip_chipdb, "tq144", Ice40SpeedGrade::Lp)
            .unwrap();
    assert_eq!(Ice40Arch::for_device(&dev_hx).speed, Ice40SpeedGrade::Hx);
    assert_eq!(dev_hx.pip_delay(PipId(0)).unwrap().max.0, 540); // Span12 HX
    assert_eq!(dev_lp.pip_delay(PipId(0)).unwrap().max.0, 796); // Span12 LP
    assert_eq!(dev_hx.pip_delay(PipId(1)).unwrap().max.0, 316); // Span4H HX
    assert_eq!(dev_hx.pip_delay(PipId(2)).unwrap().max.0, 259); // InMux HX
    assert_eq!(dev_hx.pip_delay(PipId(3)).unwrap().max.0, 0); // fabout -> 0
    assert_eq!(dev_hx.pip_delay(PipId(4)).unwrap().max.0, 0); // hard-IP clk -> 0
    assert!(dev_hx.pip_is_clock(PipId(4)));
    assert!(!dev_hx.pip_is_clock(PipId(0)));

    // Stubs must declare their own module, preserve vendor port order, and cover all primitives.
    let stubs = ice40_primitive_stub_list();
    for (sname, body) in stubs {
        assert!(body.contains(&format!("module {sname}")));
        assert!(body.contains("endmodule"));
    }
    let gb_io_stub = stubs.iter().find(|(n, _)| *n == "SB_GB_IO").unwrap().1;
    let pin_pos = gb_io_stub.find("PACKAGE_PIN").unwrap();
    let glb_pos = gb_io_stub.find("GLOBAL_BUFFER_OUTPUT").unwrap();
    let latch_pos = gb_io_stub.find("LATCH_INPUT_VALUE").unwrap();
    assert!(
        pin_pos < glb_pos && glb_pos < latch_pos,
        "SB_GB_IO.GLOBAL_BUFFER_OUTPUT must immediately follow PACKAGE_PIN"
    );
    let hfosc_stub = stubs.iter().find(|(n, _)| *n == "SB_HFOSC").unwrap().1;
    let hfosc_ports = hfosc_stub.split(") (").nth(1).unwrap();
    let mut prev_pos = 0usize;
    for port in [
        "input wire TRIM0",
        "input wire TRIM1",
        "input wire TRIM2",
        "input wire TRIM3",
        "input wire TRIM4",
        "input wire TRIM5",
        "input wire TRIM6",
        "input wire TRIM7",
        "input wire TRIM8",
        "input wire TRIM9",
        "input wire CLKHFPU",
        "input wire CLKHFEN",
        "output wire CLKHF",
    ] {
        let pos = hfosc_ports
            .find(port)
            .unwrap_or_else(|| panic!("SB_HFOSC stub missing `{port}`"));
        assert!(
            pos >= prev_pos,
            "SB_HFOSC stub port `{port}` out of Yosys positional order"
        );
        prev_pos = pos;
    }
    for req in [
        "SB_IO",
        "SB_GB",
        "SB_GB_IO",
        "SB_RAM40_4K",
        "SB_RAM40_4KNR",
        "SB_RAM40_4KNW",
        "SB_RAM40_4KNRNW",
        "SB_SPRAM256KA",
        "SB_MAC16",
        "SB_HFOSC",
        "SB_LFOSC",
        "SB_PLL40_CORE",
        "SB_PLL40_PAD",
    ] {
        assert!(
            stubs.iter().any(|(n, _)| *n == req),
            "missing stub for `{req}`"
        );
    }
}

#[test]
fn generic_sv_lut_and_dff_normalize_and_pack_on_ice40() {
    let chipdb = "\
.device 1k 3 3 20
.pins tq144
1 0 1 0
2 0 1 1
3 0 2 0
.io_tile 0 1
.io_tile 0 2
.logic_tile 1 1
.io_tile_bits 2 2
IOB_0.PINTYPE_0 B0[0]
IOB_1.PINTYPE_0 B0[1]
.logic_tile_bits 20 2
LC_0 B0[0] B0[1] B0[2] B0[3] B0[4] B0[5] B0[6] B0[7] B0[8] B0[9] B1[0] B1[1] B1[2] B1[3] B1[4] B1[5] B1[6] B1[7] B1[8] B1[9]
.net 0
0 1 io_0/D_IN_0
.net 1
0 1 io_1/D_IN_0
.net 2
0 2 io_0/D_OUT_0
.net 3
1 1 lutff_0/in_0
.net 4
1 1 lutff_0/out
.net 5
1 1 lutff_global/clk
.buffer 1 1 3 B0[0]
1 0
.buffer 1 1 5 B0[1]
1 1
.buffer 0 2 2 B0[0]
1 4
";
    let dev = Ice40Device::from_icestorm_chipdb(chipdb, "tq144").unwrap();
    let pcf = Ice40Pcf::parse("set_io d 1\nset_io clk 2\nset_io q 3\n").unwrap();

    let mut nl = Netlist::new("top");
    let d = nl.add_net("d");
    let clk = nl.add_net("clk");
    let q = nl.add_net("q");
    let mid = nl.add_net("mid");
    for (name, dir, net) in [
        ("d", PortDir::Input, d),
        ("clk", PortDir::Input, clk),
        ("q", PortDir::Output, q),
    ] {
        nl.top_ports.push(siloom_ir::TopPort {
            name: name.into(),
            dir,
            bits: vec![Signal::Net(net)],
            range: Default::default(),
        });
    }
    let lut = nl.add_cell("u_inv", "LUT1");
    nl.cells[lut].params.insert("INIT".into(), "01".into());
    nl.connect(lut, "I0", PortDir::Input, d).unwrap();
    nl.connect(lut, "F", PortDir::Output, mid).unwrap();

    let ff = nl.add_cell("u_ff", "DFF");
    nl.connect(ff, "D", PortDir::Input, mid).unwrap();
    nl.connect(ff, "CLK", PortDir::Input, clk).unwrap();
    nl.connect(ff, "Q", PortDir::Output, q).unwrap();

    let packer = Ice40Packer {
        device: &dev,
        pcf: &pcf,
    };
    let packed = packer
        .pack(&nl, &dev)
        .expect("generic LUT1 + DFF should normalize and fuse into 1 ICESTORM_LC");
    let lc_cells: Vec<_> = packed
        .netlist
        .cells
        .iter()
        .filter(|c| packed.netlist.interner.resolve(c.kind) == "ICESTORM_LC")
        .collect();
    assert_eq!(lc_cells.len(), 1, "expected LUT1->DFF fusion into 1 LC");
    assert_eq!(
        lc_cells[0].params.get("DFF_ENABLE").map(String::as_str),
        Some("1")
    );
    assert_eq!(
        lc_cells[0].params.get("LUT_INIT").map(String::as_str),
        Some("0101010101010101")
    );
}

#[test]
fn carry_bit0_with_const_one_ci_folds_i3_into_fused_lut_init() {
    let chipdb = "\
.device 1k 3 3 20
.pins tq144
1 0 1 0
2 0 1 1
3 0 2 0
.io_tile 0 1
.io_tile 0 2
.logic_tile 1 1
.io_tile_bits 2 2
IOB_0.PINTYPE_0 B0[0]
IOB_1.PINTYPE_0 B0[1]
.logic_tile_bits 20 2
LC_0 B0[0] B0[1] B0[2] B0[3] B0[4] B0[5] B0[6] B0[7] B0[8] B0[9] B1[0] B1[1] B1[2] B1[3] B1[4] B1[5] B1[6] B1[7] B1[8] B1[9]
CarryInSet B1[10]
.net 0
0 1 io_0/D_IN_0
.net 1
0 1 io_1/D_IN_0
.net 2
0 2 io_0/D_OUT_0
.net 3
1 1 lutff_0/in_1
.net 4
1 1 lutff_0/in_2
.net 5
1 1 lutff_0/out
.buffer 1 1 3 B0[0]
1 0
.buffer 1 1 4 B0[1]
1 1
.buffer 0 2 2 B0[0]
1 5
";
    let dev = Ice40Device::from_icestorm_chipdb(chipdb, "tq144").unwrap();
    let pcf = Ice40Pcf::parse("set_io a 1\nset_io b 2\nset_io y 3\n").unwrap();

    // Full-adder sum LUT (I1 ^ I2 ^ I3 = 0x9696) fused with SB_CARRY (CI = 1).
    // With I3 folded to 1, output must be ~(I1 ^ I2) = 0x9999 (upper half replicated).
    let mut nl = Netlist::new("sub0");
    let a = nl.add_net("a");
    let b = nl.add_net("b");
    let y = nl.add_net("y");
    let co = nl.add_net("co");
    for (name, dir, net) in [
        ("a", PortDir::Input, a),
        ("b", PortDir::Input, b),
        ("y", PortDir::Output, y),
    ] {
        nl.top_ports.push(siloom_ir::TopPort {
            name: name.into(),
            dir,
            bits: vec![Signal::Net(net)],
            range: Default::default(),
        });
    }
    let carry = nl.add_cell("u_c0", "SB_CARRY");
    nl.connect(carry, "I0", PortDir::Input, a).unwrap();
    nl.connect(carry, "I1", PortDir::Input, b).unwrap();
    nl.connect_signal(carry, "CI", PortDir::Input, Signal::Const(ConstBit::One))
        .unwrap();
    nl.connect(carry, "CO", PortDir::Output, co).unwrap();

    let lut = nl.add_cell("u_s0", "SB_LUT4");
    nl.cells[lut]
        .params
        .insert("LUT_INIT".into(), "1100001100111100".into()); // I1 ^ I2 ^ I3
    nl.connect_signal(lut, "I0", PortDir::Input, Signal::Const(ConstBit::Zero))
        .unwrap();
    nl.connect(lut, "I1", PortDir::Input, a).unwrap();
    nl.connect(lut, "I2", PortDir::Input, b).unwrap();
    nl.connect_signal(lut, "I3", PortDir::Input, Signal::Const(ConstBit::One))
        .unwrap();
    nl.connect(lut, "O", PortDir::Output, y).unwrap();

    let packed = Ice40Packer {
        device: &dev,
        pcf: &pcf,
    }
    .pack(&nl, &dev)
    .expect("pack carry bit 0 with CI=1");
    let lc = packed
        .netlist
        .cells
        .iter()
        .find(|c| packed.netlist.interner.resolve(c.kind) == "ICESTORM_LC")
        .expect("packed ICESTORM_LC");
    assert_eq!(lc.params.get("CIN_CONST").map(String::as_str), Some("1"));
    assert_eq!(lc.params.get("CIN_SET").map(String::as_str), Some("1"));
    // When I3=1 and I0=0, I1^I2^1: (I1,I2)=(0,0)->1, (1,0)->0, (0,1)->0, (1,1)->1 => 0b1001...
    let init = u16::from_str_radix(lc.params.get("LUT_INIT").unwrap(), 2).unwrap();
    // For I0=0, I3=0 (unrouted I3 defaults to 0): check every (I1, I2) pair!
    for i1 in 0..2u16 {
        for i2 in 0..2u16 {
            let idx = (i1 << 1) | (i2 << 2);
            let got = (init >> idx) & 1;
            let expected = i1 ^ i2 ^ 1;
            assert_eq!(got, expected, "wrong folded LUT bit for I1={i1} I2={i2}");
        }
    }
}

/// Timing analysis and the placer query every connected input against each
/// output, including arcs with no physical path. Those queries must stay
/// listed so strict (fail-closed) test flows don't panic on valid designs.
#[test]
fn strict_timing_lists_arcs_queried_for_valid_lc_and_io_cells() {
    use siloom_testkit::arch::StrictTimingArch;
    let arch = Ice40Arch::new(Ice40SpeedGrade::Up5k);
    let strict = StrictTimingArch::new(&arch);
    for (kind, in_port, out_port) in [
        // Fused carry LUT with a live `I0` and no DFF.
        ("ICESTORM_LC", "I0", "COUT"),
        ("ICESTORM_LC", "CIN", "LO"),
        ("ICESTORM_LC", "CIN", "O"),
        // Registered / latched SB_IO controls against the pad.
        ("SB_IO", "OUTPUT_CLK", "PACKAGE_PIN"),
        ("SB_IO", "INPUT_CLK", "PACKAGE_PIN"),
        ("SB_IO", "CLOCK_ENABLE", "PACKAGE_PIN"),
        ("SB_IO", "LATCH_INPUT_VALUE", "PACKAGE_PIN"),
    ] {
        assert_eq!(
            strict.arc(kind, ArcStart::Pin(in_port), out_port).delay(),
            arch.arc(kind, ArcStart::Pin(in_port), out_port).delay(),
            "{kind} {in_port} -> {out_port}"
        );
    }
    assert!(matches!(
        arch.arc("SB_WARMBOOT", ArcStart::Pin("BOOT"), "S0"),
        Arc::Unlisted(_)
    ));
}
