use super::*;
use crate::arch::gowin_mux_level;
use crate::legality::check_gowin_placement_legality;
use crate::pack::{promote_small_luts_to_fast_pins, rewire_port};
use rustc_hash::FxHashMap;
use serde_json::Value;
use siloom_archive::LoadedArchive;
use siloom_ir::{CellId, NetId, Netlist, PortDir, Signal};
use siloom_pack::{BitstreamEmitter, Packer};
use siloom_physdb::{
    ArcStart, Arch, BelId, DelayPair, DeviceView, PackedDesign, PipId, PlacedRouted, WireId,
};
use std::collections::BTreeMap;

#[test]
fn gwdb_parser_rejects_bad_counts_oob_wires_overflow_and_dup_pins() {
    let bad_count = "DEVICE GW1N-9C P QFN88P C6/I5 2 2 1 0 0\n";
    assert!(GowinDevice::from_gwdb(bad_count).is_err());
    let oob_pip = "DEVICE GW1N-9C P QFN88P C6/I5 2 2 1 0 1\nW 0 0 X0Y0/A\nP 0 99 0 0 B A\n";
    assert!(GowinDevice::from_gwdb(oob_pip).is_err());
    let huge_header = "DEVICE GW1N-9C P QFN88P C6/I5 2 2 9223372036854775807 0 0\n";
    assert!(GowinDevice::from_gwdb(huge_header).is_err());
    let dup_pin = "DEVICE GW1N-9C P QFN88P C6/I5 2 2 2 1 0\nW 0 0 X0Y0/A\nW 0 0 X0Y0/B\nB 0 0 0 IOB IOBA I=0 I=1\n";
    assert!(GowinDevice::from_gwdb(dup_pin).is_err());
}

#[test]
fn packer_rejects_mismatched_top_port_direction() {
    let db = GowinDevice::from_gwdb(
            "DEVICE GW1N-9C P QFN88P C6/I5 2 2 2 1 0\nW 0 0 X0Y0/I\nW 0 0 X0Y0/O\nB 0 0 0 IOB IOBA I=0 O=1\nPIN 3 0 0 IOBA\n",
        )
        .unwrap();
    let cst = GowinCst::parse("IO_LOC \"a\" 3;").unwrap();
    let packer = GowinPacker {
        device: &db,
        cst: &cst,
    };
    let mut nl = Netlist::new("bad_dir");
    let n_pad = nl.add_net("a");
    let n_fab = nl.add_net("a_fab");
    // Declare `a` as Output while attaching an IBUF!
    nl.top_ports.push(siloom_ir::TopPort {
        name: "a".into(),
        dir: PortDir::Output,
        bits: vec![Signal::Net(n_pad)],
        range: Default::default(),
    });
    let ibuf = nl.add_cell("u_ibuf", "IBUF");
    nl.connect(ibuf, "I", PortDir::Input, n_pad).unwrap();
    nl.connect(ibuf, "O", PortDir::Output, n_fab).unwrap();
    let err = packer.pack(&nl, &db).unwrap_err();
    assert!(err.to_string().contains("expected Input"));
}

#[test]
fn packer_pairs_lut_dff_and_inserts_passthrough_for_unpaired_dff() {
    let db = GowinDevice::from_gwdb(
            "DEVICE GW1N-9C P QFN88P C6/I5 2 2 6 3 1\n\
             W 0 0 X0Y0/I\nW 0 0 X0Y0/O\nW 1 1 X1Y1/F0\nW 1 1 X1Y1/XD0\nW 1 1 X1Y1/Q0\nW 1 1 X1Y1/CLK0\n\
             B 0 0 0 IOB IOBA I=0 O=1\n\
             B 1 1 0 LUT4 LUT0 F=2\n\
             B 1 1 1 DFF DFF0 D=3 Q=4 CLK=5\n\
             PIN 52 0 0 IOBA\n\
             P 2 3 1 1 XD0 F0\n",
        )
        .unwrap();
    let cst = GowinCst::parse("IO_LOC \"clk\" 52;").unwrap();
    let packer = GowinPacker {
        device: &db,
        cst: &cst,
    };
    let mut nl = Netlist::new("dff_pack_test");
    let n_clk_pad = nl.add_net("clk");
    let n_clk = nl.add_net("clk_i");
    let n_f = nl.add_net("f");
    let n_q0 = nl.add_net("q0");
    let n_q1 = nl.add_net("q1");
    nl.top_ports.push(siloom_ir::TopPort {
        name: "clk".into(),
        dir: PortDir::Input,
        bits: vec![Signal::Net(n_clk_pad)],
        range: Default::default(),
    });
    let ibuf = nl.add_cell("u_clk", "IBUF");
    nl.connect(ibuf, "I", PortDir::Input, n_clk_pad).unwrap();
    nl.connect(ibuf, "O", PortDir::Output, n_clk).unwrap();

    let lut = nl.add_cell("u_lut", "LUT1");
    nl.connect(lut, "I0", PortDir::Input, n_q0).unwrap();
    nl.connect(lut, "F", PortDir::Output, n_f).unwrap();

    // dff0 pairs directly with u_lut; dff1 also reads n_f so it must get a pass-through LUT1.
    let dff0 = nl.add_cell("u_dff0", "DFF");
    nl.connect(dff0, "CLK", PortDir::Input, n_clk).unwrap();
    nl.connect(dff0, "D", PortDir::Input, n_f).unwrap();
    nl.connect(dff0, "Q", PortDir::Output, n_q0).unwrap();

    let dff1 = nl.add_cell("u_dff1", "DFF");
    nl.connect(dff1, "CLK", PortDir::Input, n_clk).unwrap();
    nl.connect(dff1, "D", PortDir::Input, n_f).unwrap();
    nl.connect(dff1, "Q", PortDir::Output, n_q1).unwrap();

    let packed = packer.pack(&nl, &db).unwrap();
    assert_eq!(packed.clusters.len(), 2);
    assert_eq!(packed.clusters[0].root, lut);
    assert_eq!(packed.clusters[0].members, vec![(dff0, 0, 0, 1)]);
    // Second cluster has a newly synthesized LUT4 root on fastest pin I3 with INIT=0xFF00.
    let pass_root = packed.clusters[1].root;
    assert_ne!(pass_root, lut);
    assert_eq!(
        packed
            .netlist
            .interner
            .resolve(packed.netlist.cells[pass_root].kind),
        "LUT4"
    );
    assert_eq!(
        packed.netlist.cells[pass_root]
            .params
            .get("INIT")
            .map(String::as_str),
        Some("1111111100000000")
    );
    assert_eq!(packed.clusters[1].members, vec![(dff1, 0, 0, 1)]);
}

#[test]
fn emitter_rejects_incompatible_dffs_in_same_cls() {
    let db = GowinDevice::from_gwdb(
        "DEVICE GW1N-9C P QFN88P C6/I5 2 2 6 2 0\n\
             W 1 1 X1Y1/XD0\nW 1 1 X1Y1/Q0\nW 1 1 X1Y1/CLK0\n\
             W 1 1 X1Y1/XD1\nW 1 1 X1Y1/Q1\nW 1 1 X1Y1/LSR0\n\
             B 1 1 1 DFF DFF0 D=0 Q=1 CLK=2\n\
             B 1 1 3 DFF DFF1 D=3 Q=4 CLK=2 RESET=5\n",
    )
    .unwrap();
    let mut nl = Netlist::new("bad_cls");
    let clk = nl.add_net("clk");
    let d0 = nl.add_net("d0");
    let q0 = nl.add_net("q0");
    let d1 = nl.add_net("d1");
    let q1 = nl.add_net("q1");
    let rst = nl.add_net("rst");
    let c0 = nl.add_cell("u0", "DFF");
    nl.connect(c0, "CLK", PortDir::Input, clk).unwrap();
    nl.connect(c0, "D", PortDir::Input, d0).unwrap();
    nl.connect(c0, "Q", PortDir::Output, q0).unwrap();
    let c1 = nl.add_cell("u1", "DFFR");
    nl.connect(c1, "CLK", PortDir::Input, clk).unwrap();
    nl.connect(c1, "RESET", PortDir::Input, rst).unwrap();
    nl.connect(c1, "D", PortDir::Input, d1).unwrap();
    nl.connect(c1, "Q", PortDir::Output, q1).unwrap();

    let packed = PackedDesign::from_netlist(nl);
    let mut pr = PlacedRouted::default();
    pr.cell_to_bel.insert(c0, BelId(0));
    pr.cell_to_bel.insert(c1, BelId(1));

    let emitter = GowinEmitter { device: &db };
    let err = emitter
        .emit_config(
            &db,
            &siloom_physdb::LegalDesign::unchecked(packed.clone(), pr.clone(), db.meta().clone()),
        )
        .unwrap_err();
    assert!(err.to_string().contains("incompatible DFFs"));

    // GowinArch::check_placement_legality must also reject this placement during PnR.
    let arch = GowinArch::default();
    let arch_err = arch
        .check_placement_legality(&db, &packed, &pr.cell_to_bel)
        .unwrap_err();
    assert!(arch_err.contains("incompatible DFFs"));
}

/// Synthetic `.gwdb` with `ntiles` CLU tiles at `y = 0`, `x = 1..=ntiles`
/// (LUT0..5 / DFF0..5 / ALU0..5, merged carry nodes), two IOBs at `x = 0`
/// (pins `1`/`2`), global `VCC`/`GND` drivers, and `F{i} -> XD{i}` PIPs.
fn logic_gwdb(ntiles: u16) -> String {
    let mut wires: Vec<String> = Vec::new();
    let mut bels: Vec<String> = Vec::new();
    let mut pips: Vec<String> = Vec::new();
    let w = |x: u16, name: &str, wires: &mut Vec<String>| -> usize {
        wires.push(format!("W {x} 0 X{x}Y0/{name}"));
        wires.len() - 1
    };
    let vcc = w(0, "VCC", &mut wires);
    let gnd = w(0, "VSS", &mut wires);
    for (z, n) in [(0, "IOBA"), (1, "IOBB")] {
        let i = w(0, &format!("I{n}"), &mut wires);
        let o = w(0, &format!("O{n}"), &mut wires);
        bels.push(format!("B 0 0 {z} IOB {n} I={i} O={o}"));
    }
    let mut prev_cout5: Option<usize> = None;
    for x in 1..=ntiles {
        let clk = w(x, "CLK0", &mut wires);
        let mut cin = prev_cout5.unwrap_or_else(|| w(x, "CIN0", &mut wires));
        for i in 0..6 {
            let f = w(x, &format!("F{i}"), &mut wires);
            let xd = w(x, &format!("XD{i}"), &mut wires);
            let q = w(x, &format!("Q{i}"), &mut wires);
            let abcd: Vec<usize> = ["A", "B", "C", "D"]
                .iter()
                .map(|p| w(x, &format!("{p}{i}"), &mut wires))
                .collect();
            let cout = w(x, &format!("COUT{i}"), &mut wires);
            bels.push(format!(
                "B {x} 0 {} LUT4 LUT{i} F={f} I0={} I1={} I2={} I3={}",
                2 * i,
                abcd[0],
                abcd[1],
                abcd[2],
                abcd[3]
            ));
            bels.push(format!(
                "B {x} 0 {} DFF DFF{i} CLK={clk} D={xd} Q={q}",
                2 * i + 1
            ));
            bels.push(format!(
                "B {x} 0 {} ALU ALU{i} CIN={cin} COUT={cout} I0={} I1={} I2={} I3={} SUM={f}",
                30 + i,
                abcd[0],
                abcd[1],
                abcd[2],
                abcd[3]
            ));
            pips.push(format!("P {f} {xd} {x} 0 XD{i} F{i}"));
            cin = cout;
        }
        prev_cout5 = Some(cin);
    }
    bels.push(format!("B 0 0 900 VCC VCC V={vcc}"));
    bels.push(format!("B 0 0 901 GND GND G={gnd}"));
    let mut s = format!(
        "DEVICE GW1N-9C P QFN88P C6/I5 {} 1 {} {} {}\n",
        ntiles + 1,
        wires.len(),
        bels.len(),
        pips.len()
    );
    for l in wires.iter().chain(&bels) {
        s.push_str(l);
        s.push('\n');
    }
    s.push_str("PIN 1 0 0 IOBA\nPIN 2 0 0 IOBB\n");
    for l in &pips {
        s.push_str(l);
        s.push('\n');
    }
    s
}

fn cell_named(nl: &Netlist, name: &str) -> CellId {
    nl.cells
        .iter()
        .find(|c| c.hier_name == name)
        .unwrap_or_else(|| panic!("no cell `{name}`"))
        .id
}

/// Yosys-style 3-bit `cnt + 1` ALU chain: CIN=GND, I0=GND, I1=q[i], I3=VCC,
/// with DFFs on every SUM (one with a different CE to test CLS fallback).
fn alu_counter_netlist(nbits: usize, odd_ce_bit: Option<usize>) -> Netlist {
    let mut nl = Netlist::new("alu_counter");
    let gnd = nl.add_net("gnd_net");
    let vcc = nl.add_net("vcc_net");
    let g = nl.add_cell("u_gnd", "GND");
    nl.connect(g, "G", PortDir::Output, gnd).unwrap();
    let v = nl.add_cell("u_vcc", "VCC");
    nl.connect(v, "V", PortDir::Output, vcc).unwrap();
    let clk = nl.add_net("clk");
    let ce = nl.add_net("ce");
    let mut cin = gnd;
    for i in 0..nbits {
        let q = nl.add_net(format!("q{i}"));
        let sum = nl.add_net(format!("sum{i}"));
        let cout = nl.add_net(format!("cout{i}"));
        let a = nl.add_cell(format!("u_alu{i}"), "ALU");
        nl.cells[a]
            .params
            .insert("ALU_MODE".into(), "00000000000000000000000000000010".into());
        nl.connect(a, "CIN", PortDir::Input, cin).unwrap();
        nl.connect(a, "I0", PortDir::Input, gnd).unwrap();
        nl.connect(a, "I1", PortDir::Input, q).unwrap();
        nl.connect(a, "I3", PortDir::Input, vcc).unwrap();
        nl.connect(a, "SUM", PortDir::Output, sum).unwrap();
        nl.connect(a, "COUT", PortDir::Output, cout).unwrap();
        let kind = if odd_ce_bit == Some(i) { "DFFE" } else { "DFF" };
        let d = nl.add_cell(format!("u_dff{i}"), kind);
        nl.connect(d, "CLK", PortDir::Input, clk).unwrap();
        if odd_ce_bit == Some(i) {
            nl.connect(d, "CE", PortDir::Input, ce).unwrap();
        }
        nl.connect(d, "D", PortDir::Input, sum).unwrap();
        nl.connect(d, "Q", PortDir::Output, q).unwrap();
        cin = cout;
    }
    nl
}

#[test]
fn alu_chain_packs_into_relative_cluster_with_alu_dff_pairing() {
    let db = GowinDevice::from_gwdb(&logic_gwdb(2)).unwrap();
    let cst = GowinCst::default();
    let packer = GowinPacker {
        device: &db,
        cst: &cst,
    };
    let packed = packer.pack(&alu_counter_netlist(2, None), &db).unwrap();
    let nl = &packed.netlist;

    // One chain cluster: HEAD(k=0) + 2 ALUs + DUMMY (pairing) + 2 DFFs.
    assert_eq!(packed.clusters.len(), 1);
    let cl = &packed.clusters[0];
    let head = cell_named(nl, "u_alu0_HEAD_ALULC");
    let dummy = cell_named(nl, "u_alu1_DUMMY_ALULC");
    let (a0, a1) = (cell_named(nl, "u_alu0"), cell_named(nl, "u_alu1"));
    let (d0, d1) = (cell_named(nl, "u_dff0"), cell_named(nl, "u_dff1"));
    assert_eq!(cl.root, head);
    assert_eq!(cl.require_root_z, Some(ALU0_Z));
    assert_eq!(
        cl.members,
        vec![
            (a0, 0, 0, 1),
            (a1, 0, 0, 2),
            (dummy, 0, 0, 3),
            (d0, 0, 0, 3 - 30),
            (d1, 0, 0, 5 - 30),
        ]
    );

    // CIN == GND -> C2L carry-in block feeding u_alu0.CIN; I2 tied to $PACKER_VCC.
    let vcc = nl
        .nets
        .iter()
        .find(|n| n.hier_name == "$PACKER_VCC")
        .unwrap()
        .id;
    assert_eq!(nl.cells[head].params["ALU_MODE"], "C2L");
    assert_eq!(nl.port_net(head, "COUT"), nl.port_net(a0, "CIN"));
    assert_eq!(nl.port_net(head, "I2"), Some(vcc));
    // ADDSUB with I0 = GND, I3 = VCC folds into RAW_ALU_LUT 0xc0c0 (as nextpnr).
    for a in [a0, a1] {
        let c = &nl.cells[a];
        assert_eq!(c.params["RAW_ALU_LUT"], format!("{:032b}", 0xc0c0_u32));
        assert_eq!(nl.port_net(a, "I0"), None);
        assert_eq!(nl.port_net(a, "I3"), None);
        assert_eq!(nl.port_net(a, "I2"), Some(vcc));
    }
    // Constant drivers are locked to the device VCC/GND BELs.
    let v = cell_named(nl, "u_vcc");
    assert_eq!(db.bel_kind(packed.fixed_bels[&v]), Some("VCC"));
    assert_eq!(packed.netlist.nets[vcc].hier_name, "$PACKER_VCC");
}

#[test]
fn alu_dff_with_incompatible_cls_falls_back_to_passthrough_lut() {
    let db = GowinDevice::from_gwdb(&logic_gwdb(2)).unwrap();
    let cst = GowinCst::default();
    let packer = GowinPacker {
        device: &db,
        cst: &cst,
    };
    // bit 2 (slice 3) is a DFFE sharing CLS1 with bit 1's DFF (slice 2) -> not ALU-paired.
    let packed = packer.pack(&alu_counter_netlist(3, Some(2)), &db).unwrap();
    let nl = &packed.netlist;
    let d2 = cell_named(nl, "u_dff2");
    assert_eq!(packed.clusters.len(), 2);
    assert!(packed.clusters[0].members.iter().all(|m| m.0 != d2));
    assert_eq!(packed.clusters[0].members.len(), 3 + 2);
    let pass = cell_named(nl, "u_dff2$pass_lut");
    assert_eq!(packed.clusters[1].root, pass);
    assert_eq!(packed.clusters[1].members, vec![(d2, 0, 0, 1)]);
}

#[test]
fn alu_chain_spans_tiles_and_places_through_cin0_cout5_node() {
    let db = GowinDevice::from_gwdb(&logic_gwdb(2)).unwrap();
    let cst = GowinCst::default();
    let packer = GowinPacker {
        device: &db,
        cst: &cst,
    };
    let packed = packer.pack(&alu_counter_netlist(7, None), &db).unwrap();
    let cl = &packed.clusters[0];
    // HEAD + 7 ALUs = 8 (even, no dummy); k=6,7 land in the next tile.
    let a5 = cell_named(&packed.netlist, "u_alu5");
    let a6 = cell_named(&packed.netlist, "u_alu6");
    assert!(cl.members.contains(&(a5, 1, 0, 0)));
    assert!(cl.members.contains(&(a6, 1, 0, 1)));
    let d5 = cell_named(&packed.netlist, "u_dff5");
    assert!(cl.members.contains(&(d5, 1, 0, 1 - 30)));

    // Hand-place the cluster at X1/ALU0 and check slice + carry legality.
    let mut map = BTreeMap::new();
    let bel_at = |x: u16, name: &str| db.bel_by_loc_name[&(x, 0, name.to_owned())];
    map.insert(cl.root, bel_at(1, "ALU0"));
    for &(c, dx, _, dz) in &cl.members {
        let z = (ALU0_Z as i16 + dz) as u16;
        let name = if z >= ALU0_Z {
            format!("ALU{}", z - ALU0_Z)
        } else {
            format!("DFF{}", z / 2)
        };
        map.insert(c, bel_at(1 + dx as u16, &name));
    }
    let arch = GowinArch::default();
    arch.check_placement_legality(&db, &packed, &map).unwrap();

    // Breaking carry continuity (u_alu6 + its DFF moved off the COUT0 -> CIN1 node) is illegal.
    let d6 = cell_named(&packed.netlist, "u_dff6");
    let mut bad = map.clone();
    bad.insert(a6, bel_at(2, "ALU2"));
    bad.insert(d6, bel_at(2, "DFF2"));
    let err = check_gowin_placement_legality(&db, db.family(), &packed.netlist, &bad).unwrap_err();
    assert!(err.contains("dedicated carry"), "{err}");
}

#[test]
fn alu_constant_and_fabric_carry_handling() {
    let db = GowinDevice::from_gwdb(&logic_gwdb(1)).unwrap();
    let cst = GowinCst::default();
    let packer = GowinPacker {
        device: &db,
        cst: &cst,
    };
    // Literal `1` on I3, CIN from logic net, COUT consumed by a LUT (fabric).
    let mut nl = Netlist::new("alu_consts");
    let (a, b, ci, s, co, y) = (
        nl.add_net("a"),
        nl.add_net("b"),
        nl.add_net("ci"),
        nl.add_net("s"),
        nl.add_net("co"),
        nl.add_net("y"),
    );
    let alu = nl.add_cell("u_alu", "ALU");
    nl.cells[alu].params.insert("ALU_MODE".into(), "2".into());
    nl.connect(alu, "CIN", PortDir::Input, ci).unwrap();
    nl.connect(alu, "I0", PortDir::Input, a).unwrap();
    nl.connect(alu, "I1", PortDir::Input, b).unwrap();
    nl.connect_signal(
        alu,
        "I3",
        PortDir::Input,
        Signal::Const(siloom_ir::ConstBit::One),
    )
    .unwrap();
    nl.connect(alu, "SUM", PortDir::Output, s).unwrap();
    nl.connect(alu, "COUT", PortDir::Output, co).unwrap();
    let lut = nl.add_cell("u_lut", "LUT1");
    nl.connect(lut, "I0", PortDir::Input, co).unwrap();
    nl.connect(lut, "F", PortDir::Output, y).unwrap();

    let packed = packer.pack(&nl, &db).unwrap();
    let pnl = &packed.netlist;
    let vcc = pnl
        .nets
        .iter()
        .find(|n| n.hier_name == "$PACKER_VCC")
        .unwrap()
        .id;
    let alu = cell_named(pnl, "u_alu");
    // Literal 1 lowered onto a synthesized $PACKER_VCC (driver locked to the VCC BEL).
    assert_eq!(pnl.port_net(alu, "I3"), Some(vcc));
    let drv = pnl.nets[vcc].driver.as_ref().unwrap().cell;
    assert_eq!(db.bel_kind(packed.fixed_bels[&drv]), Some("VCC"));
    // Non-constant I0/I1 => no LUT folding.
    assert!(!pnl.cells[alu].params.contains_key("RAW_ALU_LUT"));
    // CIN from logic -> carry-in block passes I0 through to COUT.
    let head = cell_named(pnl, "u_alu_HEAD_ALULC");
    let hp = &pnl.cells[head].params;
    assert_eq!(hp["RAW_ALU_LUT"], format!("{:032b}", 0x000a_u32));
    assert_eq!(hp["CIN_NETTYPE"], "LOGIC");
    assert_eq!(pnl.port_net(head, "I0"), Some(ci));
    // COUT into fabric -> carry-out block re-drives the original `co` net from SUM.
    let tail = cell_named(pnl, "u_alu_TAIL_ALULC");
    assert_eq!(pnl.port_net(tail, "SUM"), Some(co));
    assert_eq!(pnl.port_net(tail, "CIN"), pnl.port_net(alu, "COUT"));
    assert_ne!(pnl.port_net(alu, "COUT"), Some(co));
    // HEAD + ALU + TAIL = 3 -> padded with a dummy to keep ALUs paired.
    assert_eq!(packed.clusters[0].members.len(), 3);

    // Literal 0/1 on LUT1..4 inputs lowers cleanly onto $PACKER_GND/$PACKER_VCC
    // (matching AigLutMapper constant-output LUTs), while X/Z and non-ALU/LUT constants fail closed.
    let mut const_lut = nl.clone();
    let bl = const_lut.add_cell("u_lut_c", "LUT1");
    const_lut
        .connect_signal(
            bl,
            "I0",
            PortDir::Input,
            Signal::Const(siloom_ir::ConstBit::Zero),
        )
        .unwrap();
    assert!(packer.pack(&const_lut, &db).is_ok());

    let mut bad_x = nl.clone();
    let bx = bad_x.add_cell("u_alu_x", "ALU");
    bad_x
        .connect_signal(
            bx,
            "CIN",
            PortDir::Input,
            Signal::Const(siloom_ir::ConstBit::X),
        )
        .unwrap();
    assert!(
        packer
            .pack(&bad_x, &db)
            .unwrap_err()
            .to_string()
            .contains("unsupported constant")
    );

    let mut bad_dff = nl.clone();
    let bd = bad_dff.add_cell("u_dff_c", "DFF");
    bad_dff
        .connect_signal(
            bd,
            "D",
            PortDir::Input,
            Signal::Const(siloom_ir::ConstBit::Zero),
        )
        .unwrap();
    let err = packer.pack(&bad_dff, &db).unwrap_err().to_string();
    assert!(
        err.contains("unsupported constant") && err.contains("DFF"),
        "{err}"
    );

    let mut bad_raw = nl.clone();
    let alu_id = cell_named(&bad_raw, "u_alu");
    bad_raw.cells[alu_id]
        .params
        .insert("RAW_ALU_LUT".into(), "zzzz".into());
    let err = packer.pack(&bad_raw, &db).unwrap_err().to_string();
    assert!(err.contains("invalid RAW_ALU_LUT"), "{err}");
}

#[test]
fn duplicate_const_cells_merge_and_alu_cycles_fail_closed() {
    let db = GowinDevice::from_gwdb(&logic_gwdb(1)).unwrap();
    let cst = GowinCst::default();
    let packer = GowinPacker {
        device: &db,
        cst: &cst,
    };
    let mut nl = alu_counter_netlist(1, None);
    let vcc2 = nl.add_net("vcc2");
    let v2 = nl.add_cell("u_vcc2", "VCC");
    nl.connect(v2, "V", PortDir::Output, vcc2).unwrap();
    let alu = cell_named(&nl, "u_alu0");
    rewire_port(&mut nl, alu, "I3", PortDir::Input, vcc2).unwrap();
    let packed = packer.pack(&nl, &db).unwrap();
    let kinds: Vec<&str> = packed
        .netlist
        .cells
        .iter()
        .map(|c| packed.netlist.interner.resolve(c.kind))
        .filter(|k| *k == "VCC")
        .collect();
    assert_eq!(kinds.len(), 1, "duplicate VCC drivers must merge");
    for (i, c) in packed.netlist.cells.iter().enumerate() {
        assert_eq!(c.id.0 as usize, i);
    }

    // Pure ALU loop: a.COUT -> b.CIN, b.COUT -> a.CIN.
    let mut cyc = Netlist::new("alu_loop");
    let (n0, n1) = (cyc.add_net("n0"), cyc.add_net("n1"));
    let a = cyc.add_cell("a", "ALU");
    let b = cyc.add_cell("b", "ALU");
    cyc.connect(a, "CIN", PortDir::Input, n1).unwrap();
    cyc.connect(a, "COUT", PortDir::Output, n0).unwrap();
    cyc.connect(b, "CIN", PortDir::Input, n0).unwrap();
    cyc.connect(b, "COUT", PortDir::Output, n1).unwrap();
    let err = packer.pack(&cyc, &db).unwrap_err().to_string();
    assert!(err.contains("cyclic ALU"), "{err}");
}

#[test]
fn slice_legality_rejects_alu_lut_mixing() {
    let db = GowinDevice::from_gwdb(&logic_gwdb(1)).unwrap();
    let bel_at = |name: &str| db.bel_by_loc_name[&(1, 0, name.to_owned())];
    let mut nl = Netlist::new("mix");
    let alu = nl.add_cell("alu", "ALU");
    let lut = nl.add_cell("lut", "LUT4");
    let mut map = BTreeMap::new();
    map.insert(alu, bel_at("ALU0"));
    map.insert(lut, bel_at("LUT0"));
    let e = check_gowin_placement_legality(&db, db.family(), &nl, &map).unwrap_err();
    assert!(e.contains("share Gowin slice"), "{e}");
    map.insert(lut, bel_at("LUT1"));
    let e = check_gowin_placement_legality(&db, db.family(), &nl, &map).unwrap_err();
    assert!(e.contains("ALU-mode CLS"), "{e}");
    map.insert(lut, bel_at("LUT2"));
    check_gowin_placement_legality(&db, db.family(), &nl, &map).unwrap();
    assert!(GowinArch::default().bel_accepts_cell("ALU", "ALU"));
    assert!(!GowinArch::default().bel_accepts_cell("LUT4", "ALU"));
}

#[test]
fn names_archive_round_trips_and_archived_device_emits_identical_json() {
    let txt = logic_gwdb(2);
    let mut db = GowinDevice::from_gwdb(&txt).unwrap();
    db.dqs_groups
        .insert(0, siloom_physdb::TileCoord { x: 0, y: 0 });
    db.dqs_pads.insert(BelId(0), (0, true));
    db.bottom_io_tiles
        .insert(siloom_physdb::TileCoord { x: 1, y: 0 });
    db.diff_iob_true_lvds.insert(BelId(0), true);
    let digest = siloom_archive::fnv1a_bytes(txt.as_bytes());
    let chip =
        siloom_archive::ChipArchive::from_device_view(&db, &GowinArch::from_device(&db), digest)
            .to_bytes()
            .unwrap();
    let names = GowinNamesArchive::from_device(&db, digest)
        .unwrap()
        .to_bytes()
        .unwrap();
    let arch_dev = GowinArchivedDevice::new(
        LoadedArchive::from_bytes(&chip).unwrap(),
        LoadedGowinNames::from_bytes(&names).unwrap(),
    )
    .unwrap();
    assert!(arch_dev.has_dqs_metadata());
    assert_eq!(
        arch_dev.dqs_group_tile(0),
        Some(siloom_physdb::TileCoord { x: 0, y: 0 })
    );
    assert_eq!(arch_dev.dqs_pad_info(BelId(0)), Some((0, true)));
    assert!(arch_dev.has_bottom_io_strap(siloom_physdb::TileCoord { x: 1, y: 0 }));
    assert!(arch_dev.has_diff_iob_metadata());
    assert_eq!(arch_dev.iob_diff_is_true_lvds(BelId(0)), Some(true));

    // Malformed DDR/diff metadata in archive must be rejected.
    let mut bad_names = GowinNamesArchive::from_device(&db, digest).unwrap();
    bad_names.dqs_pads.push((0, 99, false));
    let bad_bytes = bad_names.to_bytes().unwrap();
    assert!(
        GowinArchivedDevice::new(
            LoadedArchive::from_bytes(&chip).unwrap(),
            LoadedGowinNames::from_bytes(&bad_bytes).unwrap(),
        )
        .is_err(),
        "dqs_pad referencing unknown dqs_group must be rejected"
    );
    let mut dup_diff = GowinNamesArchive::from_device(&db, digest).unwrap();
    dup_diff.diff_iob_true_lvds.push((0, false));
    let dup_diff_bytes = dup_diff.to_bytes().unwrap();
    assert!(
        GowinArchivedDevice::new(
            LoadedArchive::from_bytes(&chip).unwrap(),
            LoadedGowinNames::from_bytes(&dup_diff_bytes).unwrap(),
        )
        .is_err(),
        "duplicate diff_iob_true_lvds BelId must be rejected"
    );
    for w in 0..db.num_wires() {
        let w = WireId(w as u32);
        assert_eq!(GowinDb::wire_name(&db, w), arch_dev.wire_name(w));
    }
    for p in 0..db.num_pips() {
        let p = PipId(p as u32);
        assert_eq!(GowinDb::pip_name(&db, p), arch_dev.pip_name(p));
    }
    for b in 0..db.num_bels() {
        let b = BelId(b as u32);
        assert_eq!(GowinDb::bel_name(&db, b), arch_dev.bel_name(b));
    }
    assert_eq!(
        arch_dev.pin_bel("2").unwrap(),
        GowinDb::pin_bel(&db, "2").unwrap()
    );
    assert!(arch_dev.pin_bel("99").is_err());

    // Mismatched digest between chip and names archives is rejected.
    let other_bytes = GowinNamesArchive::from_device(&db, digest ^ 1)
        .unwrap()
        .to_bytes()
        .unwrap();
    let other = LoadedGowinNames::from_bytes(&other_bytes).unwrap();
    assert!(GowinArchivedDevice::new(LoadedArchive::from_bytes(&chip).unwrap(), other).is_err());
    // Truncated names archive fails bytecheck.
    assert!(LoadedGowinNames::from_bytes(&names[..names.len() / 2]).is_err());

    // Pack + hand-place + emit through both devices: byte-identical JSON.
    let cst = GowinCst::default();
    let emit = |dev: &dyn GowinDb| -> String {
        let packer = GowinPacker {
            device: dev,
            cst: &cst,
        };
        let packed = packer.pack(&alu_counter_netlist(2, None), dev).unwrap();
        let cl = &packed.clusters[0];
        let mut pr = PlacedRouted::default();
        let find = |name: &str| {
            (0..dev.num_bels())
                .map(|i| BelId(i as u32))
                .find(|&b| dev.bel_coord(b).unwrap().x == 1 && dev.bel_name(b) == name)
                .unwrap()
        };
        pr.cell_to_bel.insert(cl.root, find("ALU0"));
        for &(c, _, _, dz) in &cl.members {
            let z = (ALU0_Z as i16 + dz) as u16;
            let name = if z >= ALU0_Z {
                format!("ALU{}", z - ALU0_Z)
            } else {
                format!("DFF{}", z / 2)
            };
            pr.cell_to_bel.insert(c, find(&name));
        }
        for (&c, &b) in &packed.fixed_bels {
            pr.cell_to_bel.insert(c, b);
        }
        // Route each DFF.D through its F -> XD PIP.
        for &(c, _, _, _) in &cl.members {
            let Some(d) = packed.netlist.port_net(c, "D") else {
                continue;
            };
            let xd = dev.bel_pin_wire(pr.cell_to_bel[&c], "D").unwrap();
            let pip = (0..dev.num_pips())
                .map(|p| PipId(p as u32))
                .find(|&p| dev.pip_dst(p) == Some(xd))
                .unwrap();
            pr.net_pips.insert(d, vec![pip]);
        }
        GowinEmitter { device: dev }
            .emit_config(
                dev,
                &siloom_physdb::LegalDesign::unchecked(
                    packed.clone(),
                    pr.clone(),
                    dev.meta().clone(),
                ),
            )
            .unwrap()
    };
    let a = emit(&db);
    let b = emit(&arch_dev);
    assert_eq!(a, b);
    assert!(a.contains("\"X1Y0/ALU0\"") && a.contains("X1Y0/XD1/F1"));
    assert!(
        !a.contains("\"type\": \"VCC\""),
        "VCC/GND cells are implicit"
    );
}

/// Synthetic `.gwdb` with `ntiles` 8-LUT logic tiles at `y = 0`, `x = 1..=ntiles`
/// (LUT0..7, DFF0..5, `F{i} -> XD{i}` PIPs) plus the wide-LUT muxes of
/// [`apycula::WIDE_LUT_BELS`], with `X{x}/OF30` merged into `X{x+1}/OF3`.
fn wide_gwdb(ntiles: u16) -> String {
    let mut wires: Vec<String> = Vec::new();
    let mut bels: Vec<String> = Vec::new();
    let mut pips: Vec<String> = Vec::new();
    let w = |x: u16, name: &str, wires: &mut Vec<String>| -> usize {
        wires.push(format!("W {x} 0 X{x}Y0/{name}"));
        wires.len() - 1
    };
    let vcc = w(0, "VCC", &mut wires);
    let gnd = w(0, "VSS", &mut wires);
    let of3: Vec<usize> = (1..=ntiles).map(|x| w(x, "OF3", &mut wires)).collect();
    for x in 1..=ntiles {
        let xi = (x - 1) as usize;
        let mut tw: FxHashMap<String, usize> = FxHashMap::default();
        tw.insert("OF3".into(), of3[xi]);
        let of30 = of3
            .get(xi + 1)
            .copied()
            .unwrap_or_else(|| w(x, "OF30", &mut wires));
        tw.insert("OF30".into(), of30);
        for i in 0..8 {
            for p in ["F", "OF", "SEL"] {
                let n = format!("{p}{i}");
                tw.entry(n.clone()).or_insert_with(|| w(x, &n, &mut wires));
            }
        }
        let clk = w(x, "CLK0", &mut wires);
        for i in 0..8 {
            let abcd: Vec<usize> = ["A", "B", "C", "D"]
                .iter()
                .map(|p| w(x, &format!("{p}{i}"), &mut wires))
                .collect();
            let f = tw[&format!("F{i}")];
            bels.push(format!(
                "B {x} 0 {} LUT4 LUT{i} F={f} I0={} I1={} I2={} I3={}",
                2 * i,
                abcd[0],
                abcd[1],
                abcd[2],
                abcd[3]
            ));
            if i < 6 {
                let xd = w(x, &format!("XD{i}"), &mut wires);
                let q = w(x, &format!("Q{i}"), &mut wires);
                bels.push(format!(
                    "B {x} 0 {} DFF DFF{i} CLK={clk} D={xd} Q={q}",
                    2 * i + 1
                ));
                pips.push(format!("P {f} {xd} {x} 0 XD{i} F{i}"));
            }
        }
        for wb in &apycula::WIDE_LUT_BELS {
            bels.push(format!(
                "B {x} 0 {} {} {} I0={} I1={} O={} S0={}",
                wb.z, wb.kind, wb.name, tw[wb.i0], tw[wb.i1], tw[wb.o], tw[wb.s0]
            ));
        }
    }
    bels.push(format!("B 0 0 900 VCC VCC V={vcc}"));
    bels.push(format!("B 0 0 901 GND GND G={gnd}"));
    let mut s = format!(
        "DEVICE GW1N-9C P QFN88P C6/I5 {} 1 {} {} {}\n",
        ntiles + 1,
        wires.len(),
        bels.len(),
        pips.len()
    );
    for l in wires.iter().chain(&bels).chain(&pips) {
        s.push_str(l);
        s.push('\n');
    }
    s
}

/// Yosys-style `MUX2_LUT{level}` tree (`level = 4` is a single LUT4 leaf).
/// Returns the output net.
fn wide_tree(nl: &mut Netlist, level: u8, prefix: &str, ins: &[NetId; 4]) -> NetId {
    let out = nl.add_net(format!("{prefix}_o"));
    if level == 4 {
        let lut = nl.add_cell(format!("{prefix}_lut"), "LUT4");
        nl.cells[lut]
            .params
            .insert("INIT".into(), "1000000000000110".into());
        for (i, &n) in ins.iter().enumerate() {
            nl.connect(lut, &format!("I{i}"), PortDir::Input, n)
                .unwrap();
        }
        nl.connect(lut, "F", PortDir::Output, out).unwrap();
        return out;
    }
    let a = wide_tree(nl, level - 1, &format!("{prefix}a"), ins);
    let b = wide_tree(nl, level - 1, &format!("{prefix}b"), ins);
    let sel = nl.add_net(format!("{prefix}_sel"));
    let mux = nl.add_cell(format!("{prefix}_mux"), &format!("MUX2_LUT{level}"));
    nl.connect(mux, "I0", PortDir::Input, a).unwrap();
    nl.connect(mux, "I1", PortDir::Input, b).unwrap();
    nl.connect(mux, "S0", PortDir::Input, sel).unwrap();
    nl.connect(mux, "O", PortDir::Output, out).unwrap();
    out
}

/// Leaf LUT of a [`wide_tree`] reached through only `I1` (`b`) or only `I0` (`a`) inputs.
fn wide_leaf(nl: &Netlist, level: u8, path: &str) -> CellId {
    cell_named(nl, &format!("t{}_lut", path.repeat(usize::from(level - 4))))
}

/// Wide-LUT tree of `level` plus DFFs on the all-`I1` leaf (`u_dff_leaf`),
/// the all-`I0` leaf (`u_dff_hi`), and the root `O` (`u_dff_out`).
fn wide_netlist(level: u8) -> Netlist {
    let mut nl = Netlist::new("wide");
    let ins = [0, 1, 2, 3].map(|i| nl.add_net(format!("in{i}")));
    let out = wide_tree(&mut nl, level, "t", &ins);
    let clk = nl.add_net("clk");
    let leaf_b = nl.port_net(wide_leaf(&nl, level, "b"), "F").unwrap();
    let leaf_a = nl.port_net(wide_leaf(&nl, level, "a"), "F").unwrap();
    for (name, d) in [
        ("u_dff_leaf", leaf_b),
        ("u_dff_hi", leaf_a),
        ("u_dff_out", out),
    ] {
        let q = nl.add_net(format!("{name}_q"));
        let ff = nl.add_cell(name, "DFF");
        nl.connect(ff, "CLK", PortDir::Input, clk).unwrap();
        nl.connect(ff, "D", PortDir::Input, d).unwrap();
        nl.connect(ff, "Q", PortDir::Output, q).unwrap();
    }
    nl
}

fn bel_at_z(db: &GowinDevice, x: i16, z: i16) -> BelId {
    db.bels
        .iter()
        .find(|b| i16::try_from(b.coord.x) == Ok(x) && i16::try_from(b.z) == Ok(z))
        .unwrap_or_else(|| panic!("no BEL at X{x}/z={z}"))
        .id
}

/// Every mux input must sit on its child's output wire, and every DFF on
/// its LUT's `F -> XD` slice (in silicon these connections are hard-wired).
fn assert_wide_wiring(db: &GowinDevice, nl: &Netlist, map: &BTreeMap<CellId, BelId>) {
    for cell in &nl.cells {
        let kind = nl.interner.resolve(cell.kind);
        if gowin_mux_level(kind).is_some() {
            for port in ["I0", "I1"] {
                let n = nl.port_net(cell.id, port).unwrap();
                let drv = nl.nets[n].driver.as_ref().unwrap();
                let dport = nl.interner.resolve(drv.port);
                assert_eq!(
                    db.bel_pin_wire(map[&cell.id], port),
                    db.bel_pin_wire(map[&drv.cell], dport),
                    "{}.{port} vs {}.{dport}",
                    cell.hier_name,
                    nl.cells[drv.cell].hier_name
                );
            }
        }
    }
    check_gowin_placement_legality(db, db.family(), nl, map).unwrap();
}

#[test]
fn wide_lut_mux5_to_mux7_pack_into_hardwired_relative_clusters() {
    let db = GowinDevice::from_gwdb(&wide_gwdb(1)).unwrap();
    let cst = GowinCst::default();
    let packer = GowinPacker {
        device: &db,
        cst: &cst,
    };
    for level in 5..=7u8 {
        let packed = packer.pack(&wide_netlist(level), &db).unwrap();
        let nl = &packed.netlist;
        let root = cell_named(nl, "t_mux");
        let cl = packed.clusters.iter().find(|c| c.root == root).unwrap();
        assert_eq!(cl.require_root_z, None);
        // 2^(L-4) LUTs + (2^(L-4) - 2) inner muxes + the leaf DFFs.
        let leaves = 1usize << (level - 4);
        // The all-`I0` leaf of a MUX2_LUT7 is LUT6, whose slice has no DFF.
        let merged_dffs = if level == 7 { 1 } else { 2 };
        assert_eq!(
            cl.members.len(),
            2 * leaves - 2 + merged_dffs,
            "level {level}"
        );
        let leaf_dz = |leaf: CellId| cl.members.iter().find(|m| m.0 == leaf).unwrap().3;
        let dff_leaf = cell_named(nl, "u_dff_leaf");
        let dz = leaf_dz(wide_leaf(nl, level, "b"));
        assert!(cl.members.contains(&(dff_leaf, 0, 0, dz + 1)));
        let dff_hi = cell_named(nl, "u_dff_hi");
        if level == 7 {
            assert_eq!(leaf_dz(wide_leaf(nl, level, "a")), 12 - 22);
            assert!(cl.members.iter().all(|m| m.0 != dff_hi));
        } else {
            let dz = leaf_dz(wide_leaf(nl, level, "a"));
            assert!(cl.members.contains(&(dff_hi, 0, 0, dz + 1)));
        }
        // The DFF on the mux output has no `OF -> XD` path: pass-through LUT.
        // The DFF on the DFF-less LUT6 leaf clones the driving LUT directly.
        let mut passed = vec![("u_dff_out$pass_lut", "u_dff_out")];
        if level == 7 {
            passed.push(("u_dff_hi$clone_lut", "u_dff_hi"));
        }
        for (pass, ff) in passed {
            let (pass, ff) = (cell_named(nl, pass), cell_named(nl, ff));
            assert!(
                packed
                    .clusters
                    .iter()
                    .any(|c| c.root == pass && c.members == vec![(ff, 0, 0, 1)])
            );
        }

        // Every legal root `z` of this level yields hard-wired, legal slices.
        let root_zs: &[i16] = match level {
            5 => &[16, 20, 24],
            6 => &[18],
            _ => &[22],
        };
        for &rz in root_zs {
            let mut map = BTreeMap::new();
            map.insert(root, bel_at_z(&db, 1, rz));
            for &(c, dx, _, dz) in &cl.members {
                map.insert(c, bel_at_z(&db, 1 + dx, rz + dz));
            }
            assert_wide_wiring(&db, nl, &map);
            GowinArch::default()
                .check_placement_legality(&db, &packed, &map)
                .unwrap();
        }
    }
}

#[test]
fn wide_lut_mux8_spans_two_tiles_through_of30_node() {
    let db = GowinDevice::from_gwdb(&wide_gwdb(2)).unwrap();
    let cst = GowinCst::default();
    let packer = GowinPacker {
        device: &db,
        cst: &cst,
    };
    let packed = packer.pack(&wide_netlist(8), &db).unwrap();
    let nl = &packed.netlist;
    let root = cell_named(nl, "t_mux");
    let cl = packed.clusters.iter().find(|c| c.root == root).unwrap();
    assert_eq!(cl.members.iter().filter(|m| m.1 == 1).count(), 15);
    let mut map = BTreeMap::new();
    map.insert(root, bel_at_z(&db, 1, 29));
    for &(c, dx, _, dz) in &cl.members {
        map.insert(c, bel_at_z(&db, 1 + dx, 29 + dz));
    }
    assert_wide_wiring(&db, nl, &map);
    // The I0 subtree lives in the next tile: X1/OF30 == X2/OF3.
    let i0_child = nl.nets[nl.port_net(root, "I0").unwrap()]
        .driver
        .as_ref()
        .unwrap()
        .cell;
    assert_eq!(db.bel_coord(map[&i0_child]).unwrap().x, 2);
}

#[test]
fn wide_lut_clusters_place_legally_and_emit_mux_bels() {
    use siloom_place::{AnalyticalPlacer, Placer};
    let db = GowinDevice::from_gwdb(&wide_gwdb(4)).unwrap();
    let cst = GowinCst::default();
    let packer = GowinPacker {
        device: &db,
        cst: &cst,
    };
    // A MUX2_LUT7 tree and an independent MUX2_LUT5 tree share the device.
    let mut nl = wide_netlist(7);
    let ins = [0, 1, 2, 3].map(|i| nl.add_net(format!("x{i}")));
    wide_tree(&mut nl, 5, "s", &ins);
    let packed = packer.pack(&nl, &db).unwrap();
    let state = AnalyticalPlacer::default()
        .place(&db, &GowinArch::default(), &packed, 1)
        .unwrap();
    let pr = state.to_placed_routed();
    assert_wide_wiring(&db, &packed.netlist, &pr.cell_to_bel);
    GowinArch::default()
        .check_placement_legality(&db, &packed, &pr.cell_to_bel)
        .unwrap();

    let json = GowinEmitter { device: &db }
        .emit_config(
            &db,
            &siloom_physdb::LegalDesign::unchecked(packed.clone(), pr.clone(), db.meta().clone()),
        )
        .unwrap();
    let doc: Value = serde_json::from_str(&json).unwrap();
    let cells = &doc["modules"]["wide"]["cells"];
    let bel = cells["t_mux"]["attributes"]["NEXTPNR_BEL"]
        .as_str()
        .unwrap();
    assert!(bel.ends_with("/MUX3"), "{bel}");
    assert_eq!(cells["t_mux"]["type"], "MUX2_LUT7");
    let s_bel = cells["s_mux"]["attributes"]["NEXTPNR_BEL"]
        .as_str()
        .unwrap();
    assert!(
        ["/MUX0", "/MUX2", "/MUX4", "/MUX6"]
            .iter()
            .any(|m| s_bel.ends_with(m)),
        "{s_bel}"
    );
}

#[test]
fn wide_lut_rejects_shared_or_mistyped_children() {
    let db = GowinDevice::from_gwdb(&wide_gwdb(1)).unwrap();
    let cst = GowinCst::default();
    let packer = GowinPacker {
        device: &db,
        cst: &cst,
    };
    // Two MUX2_LUT5s reading the same LUT output cannot both own it.
    let mut nl = wide_netlist(5);
    let leaf = cell_named(&nl, "ta_lut");
    let f = nl.port_net(leaf, "F").unwrap();
    let o = nl.add_net("o2");
    let m2 = nl.add_cell("m2", "MUX2_LUT5");
    nl.connect(m2, "I0", PortDir::Input, f).unwrap();
    nl.connect(m2, "I1", PortDir::Input, f).unwrap();
    nl.connect(m2, "O", PortDir::Output, o).unwrap();
    let err = packer.pack(&nl, &db).unwrap_err().to_string();
    assert!(err.contains("shared by another MUX2 tree"), "{err}");

    // MUX2_LUT6 fed directly by a LUT (not a MUX2_LUT5) is not a legal tree.
    let mut nl = wide_netlist(5);
    let leaf = cell_named(&nl, "ta_lut");
    let f = nl.port_net(leaf, "F").unwrap();
    let root_o = nl.port_net(cell_named(&nl, "t_mux"), "O").unwrap();
    let o = nl.add_net("o6");
    let m6 = nl.add_cell("m6", "MUX2_LUT6");
    nl.connect(m6, "I0", PortDir::Input, root_o).unwrap();
    nl.connect(m6, "I1", PortDir::Input, f).unwrap();
    nl.connect(m6, "O", PortDir::Output, o).unwrap();
    let err = packer.pack(&nl, &db).unwrap_err().to_string();
    assert!(err.contains("must be driven by MUX2_LUT5.O"), "{err}");
}

#[test]
fn iobuf_tbuf_and_io_port_pack_and_emit_with_default_gsr() {
    let db = GowinDevice::from_gwdb(
        "DEVICE GW2A-18C P QFN88 C8/I7 2 2 9 5 0\n\
             W 0 0 X0Y0/VCC\nW 0 0 X0Y0/VSS\n\
             W 0 0 X0Y0/IA\nW 0 0 X0Y0/OA\nW 0 0 X0Y0/OEA\n\
             W 0 0 X0Y0/IB\nW 0 0 X0Y0/OB\nW 0 0 X0Y0/OEB\n\
             W 1 1 X1Y1/C4\n\
             B 0 0 0 IOB IOBA I=2 O=3 OEN=4\n\
             B 0 0 1 IOB IOBB I=5 O=6 OEN=7\n\
             B 0 0 900 VCC VCC V=0\n\
             B 0 0 901 GND GND G=1\n\
             B 1 1 902 GSR GSR GSRI=8\n\
             PIN 10 0 0 IOBA\n\
             PIN 11 0 0 IOBB\n",
    )
    .unwrap();
    let cst = GowinCst::parse(
        "IO_LOC \"bidir\" 10;\n\
             IO_PORT \"bidir\" IO_TYPE=LVCMOS33 PULL_MODE=UP DRIVE=8;\n\
             IO_LOC \"tri_o\" 11;\n\
             IO_PORT \"tri_o\" IO_TYPE=LVCMOS33;\n",
    )
    .unwrap();
    let packer = GowinPacker {
        device: &db,
        cst: &cst,
    };
    let mut nl = Netlist::new("io_tri");
    let n_bidir_pad = nl.add_net("bidir");
    let n_tri_pad = nl.add_net("tri_o");
    let n_i = nl.add_net("d_in");
    let n_o = nl.add_net("d_out");
    let n_oen = nl.add_net("oen_sig");
    nl.top_ports.push(siloom_ir::TopPort {
        name: "bidir".into(),
        dir: PortDir::Inout,
        bits: vec![Signal::Net(n_bidir_pad)],
        range: Default::default(),
    });
    nl.top_ports.push(siloom_ir::TopPort {
        name: "tri_o".into(),
        dir: PortDir::Output,
        bits: vec![Signal::Net(n_tri_pad)],
        range: Default::default(),
    });
    let iobuf = nl.add_cell("u_iobuf", "IOBUF");
    nl.connect(iobuf, "I", PortDir::Input, n_i).unwrap();
    nl.connect(iobuf, "O", PortDir::Output, n_o).unwrap();
    nl.connect(iobuf, "OEN", PortDir::Input, n_oen).unwrap();
    nl.connect(iobuf, "IO", PortDir::Inout, n_bidir_pad)
        .unwrap();

    let tbuf = nl.add_cell("u_tbuf", "TBUF");
    nl.connect(tbuf, "I", PortDir::Input, n_o).unwrap();
    nl.connect_signal(
        tbuf,
        "OEN",
        PortDir::Input,
        Signal::Const(siloom_ir::ConstBit::Zero),
    )
    .unwrap();
    nl.connect(tbuf, "O", PortDir::Output, n_tri_pad).unwrap();

    assert!(GowinArch::default().bel_accepts_cell("IOB", "IOBUF"));
    assert!(GowinArch::default().bel_accepts_cell("IOB", "TBUF"));

    let packed = packer.pack(&nl, &db).unwrap();
    let mut pr = PlacedRouted::default();
    for (&c, &b) in &packed.fixed_bels {
        pr.cell_to_bel.insert(c, b);
    }
    let json = GowinEmitter { device: &db }
        .emit_config(
            &db,
            &siloom_physdb::LegalDesign::unchecked(packed.clone(), pr.clone(), db.meta().clone()),
        )
        .unwrap();
    let doc: Value = serde_json::from_str(&json).unwrap();
    let cells = &doc["modules"]["io_tri"]["cells"];

    // IO_PORT attributes emitted onto IOBUF + NET_OEN=NET.
    assert_eq!(cells["u_iobuf"]["type"], "IOBUF");
    assert_eq!(cells["u_iobuf"]["attributes"]["IO_TYPE"], "LVCMOS33");
    assert_eq!(cells["u_iobuf"]["attributes"]["PULL_MODE"], "UP");
    assert_eq!(cells["u_iobuf"]["attributes"]["DRIVE"], "8");
    assert_eq!(cells["u_iobuf"]["parameters"]["NET_OEN"], "NET");

    // TBUF literal 0 on OEN lowered to $PACKER_GND -> NET_OEN=GND.
    assert_eq!(cells["u_tbuf"]["type"], "TBUF");
    assert_eq!(cells["u_tbuf"]["attributes"]["IO_TYPE"], "LVCMOS33");
    assert_eq!(cells["u_tbuf"]["parameters"]["NET_OEN"], "GND");

    // Default GSR cell placed on the device's real GSR BEL (X1Y1/GSR) and tied to $PACKER_VCC.
    assert_eq!(cells["GSR"]["type"], "GSR");
    assert_eq!(cells["GSR"]["attributes"]["NEXTPNR_BEL"], "X1Y1/GSR");
    let vcc_bits = &doc["modules"]["io_tri"]["netnames"]["$PACKER_VCC"]["bits"];
    assert_eq!(&cells["GSR"]["connections"]["GSRI"], vcc_bits);

    // Unknown IO_PORT port fails closed.
    let bad_cst = GowinCst::parse(
        "IO_LOC \"bidir\" 10;\nIO_LOC \"tri_o\" 11;\nIO_PORT \"ghost\" IO_TYPE=LVCMOS33;",
    )
    .unwrap();
    let bad_packer = GowinPacker {
        device: &db,
        cst: &bad_cst,
    };
    let err = bad_packer.pack(&nl, &db).unwrap_err().to_string();
    assert!(err.contains("CST IO_PORT references unknown port"), "{err}");
}

#[test]
fn sp_bram_and_rpll_pack_place_and_emit() {
    let db = GowinDevice::from_gwdb(
            "DEVICE GW2A-18C P QFN88 C8/I7 3 3 23 5 0\n\
             W 0 0 X0Y0/VCC\nW 0 0 X0Y0/VSS\n\
             W 1 1 X1Y1/CLK0\nW 1 1 X1Y1/CE1\nW 1 1 X1Y1/CE0\nW 1 1 X1Y1/LSR0\nW 1 1 X1Y1/LSR1\n\
             W 1 1 X1Y1/AD0\nW 1 1 X1Y1/DI0\nW 1 1 X1Y1/DI8\nW 1 1 X1Y1/DI9\n\
             W 1 1 X1Y1/DO0\nW 1 1 X1Y1/DO8\nW 1 1 X1Y1/DO9\nW 1 1 X1Y1/BLK0\n\
             W 2 2 X2Y2/CLKIN\nW 2 2 X2Y2/CLKOUT\nW 2 2 X2Y2/LOCK\n\
             W 2 2 X2Y2/RESET\nW 2 2 X2Y2/RESET_P\nW 2 2 X2Y2/FBDSEL0\nW 2 2 X2Y2/IDSEL0\n\
             W 0 0 X0Y0/C4\n\
             B 0 0 900 VCC VCC V=0\n\
             B 0 0 901 GND GND G=1\n\
             B 1 1 100 BSRAM BSRAM CLK=2 CE=3 OCE=4 RESET=5 WRE=6 AD0=7 DI0=8 DI8=9 DI9=10 DO0=11 DO8=12 DO9=13 BLKSEL0=14\n\
             B 2 2 275 rPLL PLL CLKIN=15 CLKOUT=16 LOCK=17 RESET=18 RESET_P=19 FBDSEL0=20 IDSEL0=21\n\
             B 0 0 902 GSR GSR GSRI=22\n",
        )
        .unwrap();
    let cst = GowinCst::default();
    let packer = GowinPacker {
        device: &db,
        cst: &cst,
    };
    let mut nl = Netlist::new("bram_pll");
    let n_clkin = nl.add_net("clkin");
    let n_clkout = nl.add_net("clkout");
    let n_lock = nl.add_net("lock");
    let n_ad0 = nl.add_net("ad0");
    let n_di0 = nl.add_net("di0");
    let n_di8 = nl.add_net("di8");
    let n_do0 = nl.add_net("do0");
    let n_do8 = nl.add_net("do8");

    // rPLL with bracketed bus ports and literal 0 on RESET_P / IDSEL[0].
    let pll = nl.add_cell("u_pll", "rPLL");
    nl.cells[pll].params.insert("FCLKIN".into(), "27".into());
    nl.connect(pll, "CLKIN", PortDir::Input, n_clkin).unwrap();
    nl.connect(pll, "CLKOUT", PortDir::Output, n_clkout)
        .unwrap();
    nl.connect(pll, "LOCK", PortDir::Output, n_lock).unwrap();
    nl.connect_signal(
        pll,
        "RESET",
        PortDir::Input,
        Signal::Const(siloom_ir::ConstBit::Zero),
    )
    .unwrap();
    nl.connect_signal(
        pll,
        "RESET_P",
        PortDir::Input,
        Signal::Const(siloom_ir::ConstBit::Zero),
    )
    .unwrap();
    nl.connect_signal(
        pll,
        "FBDSEL[0]",
        PortDir::Input,
        Signal::Const(siloom_ir::ConstBit::Zero),
    )
    .unwrap();
    nl.connect_signal(
        pll,
        "IDSEL[0]",
        PortDir::Input,
        Signal::Const(siloom_ir::ConstBit::One),
    )
    .unwrap();

    // 16-bit SP BRAM: DI[8]/DO[8] must skip bit 8 and map to DI9/DO9.
    let sp = nl.add_cell("u_sp", "SP");
    nl.cells[sp].params.insert("BIT_WIDTH".into(), "16".into());
    nl.connect(sp, "CLK", PortDir::Input, n_clkout).unwrap();
    nl.connect_signal(
        sp,
        "CE",
        PortDir::Input,
        Signal::Const(siloom_ir::ConstBit::One),
    )
    .unwrap();
    nl.connect_signal(
        sp,
        "OCE",
        PortDir::Input,
        Signal::Const(siloom_ir::ConstBit::One),
    )
    .unwrap();
    nl.connect_signal(
        sp,
        "RESET",
        PortDir::Input,
        Signal::Const(siloom_ir::ConstBit::Zero),
    )
    .unwrap();
    nl.connect_signal(
        sp,
        "WRE",
        PortDir::Input,
        Signal::Const(siloom_ir::ConstBit::Zero),
    )
    .unwrap();
    nl.connect_signal(
        sp,
        "BLKSEL[0]",
        PortDir::Input,
        Signal::Const(siloom_ir::ConstBit::Zero),
    )
    .unwrap();
    nl.connect(sp, "AD[0]", PortDir::Input, n_ad0).unwrap();
    nl.connect(sp, "DI[0]", PortDir::Input, n_di0).unwrap();
    nl.connect(sp, "DI[8]", PortDir::Input, n_di8).unwrap();
    nl.connect(sp, "DO[0]", PortDir::Output, n_do0).unwrap();
    nl.connect(sp, "DO[8]", PortDir::Output, n_do8).unwrap();

    assert!(GowinArch::default().bel_accepts_cell("BSRAM", "SP"));
    assert!(GowinArch::default().bel_accepts_cell("BSRAM", "SDP"));
    assert!(GowinArch::default().bel_accepts_cell("rPLL", "rPLL"));

    let packed = packer.pack(&nl, &db).unwrap();
    let pnl = &packed.netlist;
    let sp_id = cell_named(pnl, "u_sp");
    let pll_id = cell_named(pnl, "u_pll");
    let vcc = pnl
        .nets
        .iter()
        .find(|n| n.hier_name == "$PACKER_VCC")
        .unwrap()
        .id;
    let gnd = pnl
        .nets
        .iter()
        .find(|n| n.hier_name == "$PACKER_GND")
        .unwrap()
        .id;

    // Verify port renames and constant lowering.
    assert_eq!(pnl.port_net(pll_id, "FBDSEL0"), Some(gnd));
    assert_eq!(pnl.port_net(pll_id, "IDSEL0"), Some(vcc));
    assert_eq!(pnl.port_net(sp_id, "AD0"), Some(n_ad0));
    assert_eq!(pnl.port_net(sp_id, "DI0"), Some(n_di0));
    assert_eq!(pnl.port_net(sp_id, "DI9"), Some(n_di8));
    assert_eq!(pnl.port_net(sp_id, "DO9"), Some(n_do8));
    assert_eq!(pnl.port_net(sp_id, "CE"), Some(vcc));
    assert_eq!(pnl.cells[sp_id].attrs["BSRAM_SUBTYPE"], "");
    assert_eq!(pnl.cells[sp_id].params["BIT_WIDTH"], format!("{:032b}", 16));

    let mut pr = PlacedRouted::default();
    for (&c, &b) in &packed.fixed_bels {
        pr.cell_to_bel.insert(c, b);
    }
    pr.cell_to_bel.insert(sp_id, BelId(2));
    pr.cell_to_bel.insert(pll_id, BelId(3));

    let json = GowinEmitter { device: &db }
        .emit_config(
            &db,
            &siloom_physdb::LegalDesign::unchecked(packed.clone(), pr.clone(), db.meta().clone()),
        )
        .unwrap();
    let doc: Value = serde_json::from_str(&json).unwrap();
    let cells = &doc["modules"]["bram_pll"]["cells"];
    assert_eq!(cells["u_sp"]["type"], "SP");
    assert_eq!(cells["u_sp"]["attributes"]["NEXTPNR_BEL"], "X1Y1/BSRAM");
    assert_eq!(cells["u_sp"]["attributes"]["BSRAM_SUBTYPE"], "");
    assert!(cells["u_sp"]["connections"].get("DI9").is_some());
    assert_eq!(cells["u_pll"]["type"], "rPLL");
    assert_eq!(cells["u_pll"]["attributes"]["NEXTPNR_BEL"], "X2Y2/PLL");
    assert!(cells["u_pll"]["connections"].get("FBDSEL0").is_some());
    assert_eq!(cells["GSR"]["type"], "GSR");
}

#[test]
fn bsram_fail_closed_checks_param_padding_and_explicit_gsr_literal() {
    let make_db = |family: &str| {
        GowinDevice::from_gwdb(&format!(
            "DEVICE {family} P QFN88 C8/I7 2 2 5 4 0\n\
                 W 0 0 X0Y0/VCC\nW 0 0 X0Y0/VSS\nW 0 0 X0Y0/C4\nW 1 1 X1Y1/CLK0\nW 1 1 X1Y1/DO0\n\
                 B 0 0 900 VCC VCC V=0\n\
                 B 0 0 901 GND GND G=1\n\
                 B 0 0 902 GSR GSR GSRI=2\n\
                 B 1 1 100 BSRAM BSRAM CLK=3 DO0=4\n"
        ))
        .unwrap()
    };
    let cst = GowinCst::default();

    // 1. Explicit GSR(GSRI=1) lowers literal 1 to $PACKER_VCC and unpadded BLK_SEL="0" pads to "000".
    let db_2a = make_db("GW2A-18C");
    let packer_2a = GowinPacker {
        device: &db_2a,
        cst: &cst,
    };
    let mut nl = Netlist::new("gsr_and_pad");
    let clk = nl.add_net("clk");
    let gsr = nl.add_cell("u_gsr", "GSR");
    nl.connect_signal(
        gsr,
        "GSRI",
        PortDir::Input,
        Signal::Const(siloom_ir::ConstBit::One),
    )
    .unwrap();
    let sp = nl.add_cell("u_sp", "SP");
    nl.cells[sp].params.insert("BIT_WIDTH".into(), "8".into());
    nl.cells[sp].params.insert("BLK_SEL".into(), "0".into());
    nl.connect(sp, "CLK", PortDir::Input, clk).unwrap();
    let packed = packer_2a.pack(&nl, &db_2a).unwrap();
    let pnl = &packed.netlist;
    let vcc = pnl
        .nets
        .iter()
        .find(|n| n.hier_name == "$PACKER_VCC")
        .unwrap()
        .id;
    assert_eq!(pnl.port_net(cell_named(pnl, "u_gsr"), "GSRI"), Some(vcc));
    assert_eq!(pnl.cells[cell_named(pnl, "u_sp")].params["BLK_SEL"], "000");

    // 2. Malformed BSRAM param fails closed.
    let mut bad_param = nl.clone();
    bad_param.cells[sp]
        .params
        .insert("BLK_SEL".into(), "bogus".into());
    assert!(packer_2a.pack(&bad_param, &db_2a).is_err());

    // 3. GW2A-18C READ_MODE=1 with BIT_WIDTH=8 fails closed (NEED_BSRAM_OUTREG_FIX).
    let mut outreg = nl.clone();
    outreg.cells[sp]
        .params
        .insert("READ_MODE".into(), "1".into());
    assert!(
        packer_2a
            .pack(&outreg, &db_2a)
            .unwrap_err()
            .to_string()
            .contains("NEED_BSRAM_OUTREG_FIX")
    );

    // 4. GW1N-9C 32-bit SP fails closed (two-BSRAM splitting required).
    let db_9c = make_db("GW1N-9C");
    let packer_9c = GowinPacker {
        device: &db_9c,
        cst: &cst,
    };
    let mut sp32 = nl.clone();
    sp32.cells[sp]
        .params
        .insert("BIT_WIDTH".into(), "32".into());
    assert!(
        packer_9c
            .pack(&sp32, &db_9c)
            .unwrap_err()
            .to_string()
            .contains("two-BSRAM")
    );

    // 5. GW1N-1 fails closed (NEED_SP_FIX).
    let db_1 = make_db("GW1N-1");
    let packer_1 = GowinPacker {
        device: &db_1,
        cst: &cst,
    };
    assert!(
        packer_1
            .pack(&nl, &db_1)
            .unwrap_err()
            .to_string()
            .contains("NEED_SP_FIX")
    );

    // 6. Legacy SDP with BLK_SEL="011" fails closed (instead of silently zeroing) and asymmetric SDP fails closed.
    let mut sdp_nl = Netlist::new("sdp_checks");
    let sdp = sdp_nl.add_cell("u_sdp", "SDP");
    sdp_nl.cells[sdp]
        .params
        .insert("BIT_WIDTH_0".into(), "8".into());
    sdp_nl.cells[sdp]
        .params
        .insert("BIT_WIDTH_1".into(), "8".into());
    sdp_nl.cells[sdp]
        .params
        .insert("BLK_SEL".into(), "011".into());
    assert!(
        packer_2a
            .pack(&sdp_nl, &db_2a)
            .unwrap_err()
            .to_string()
            .contains("NEED_BLKSEL_FIX")
    );
    sdp_nl.cells[sdp]
        .params
        .insert("BLK_SEL".into(), "000".into());
    sdp_nl.cells[sdp]
        .params
        .insert("BIT_WIDTH_1".into(), "16".into());
    assert!(
        packer_2a
            .pack(&sdp_nl, &db_2a)
            .unwrap_err()
            .to_string()
            .contains("asymmetric widths")
    );
}

#[test]
fn bufg_and_osc_pack_place_and_emit() {
    use siloom_place::{AnalyticalPlacer, Placer};
    let db = GowinDevice::from_gwdb(
        "DEVICE GW1NS-4 P QFN48 C7/I6 2 2 9 6 1\n\
             W 0 0 X0Y0/VCC\nW 0 0 X0Y0/VSS\n\
             W 0 1 X0Y1/Q4\nW 0 1 X0Y1/D6\n\
             W 1 0 X1Y0/BUFG0_I\nW 1 0 X1Y0/CLK0\n\
             W 1 1 X1Y1/CLK0\nW 1 1 X1Y1/XD0\nW 1 1 X1Y1/Q0\n\
             B 0 0 900 VCC VCC V=0\n\
             B 0 0 901 GND GND G=1\n\
             B 0 1 274 OSCZ OSCZ OSCOUT=2 OSCEN=3\n\
             B 1 0 76 BUFG BUFG0 I=4 O=5\n\
             B 1 1 0 LUT4 LUT0 F=7 I0=8\n\
             B 1 1 1 DFF DFF0 CLK=6 D=7 Q=8\n\
             P 5 6 1 0 SPINE0 CLK0\n",
    )
    .unwrap();
    let cst = GowinCst::default();
    let packer = GowinPacker {
        device: &db,
        cst: &cst,
    };

    assert_eq!(
        GowinArch::default().clock_buffer_ports("BUFG"),
        Some(("I", "O"))
    );
    assert!(GowinArch::default().bel_accepts_cell("BUFG", "BUFG"));
    assert!(GowinArch::default().bel_accepts_cell("OSCZ", "OSCZ"));
    assert!(!GowinArch::default().bel_accepts_cell("OSC", "OSCZ"));
    assert_eq!(
        GowinArch::default()
            .arc("BUFG", ArcStart::Pin("I"), "O")
            .delay(),
        DelayPair::uniform(0)
    );
    assert_eq!(
        GowinArch::default()
            .arc("OSCZ", ArcStart::Pin(""), "OSCOUT")
            .delay(),
        DelayPair::uniform(0)
    );

    let mut nl = Netlist::new("osc_bufg");
    let n_osc = nl.add_net("osc_raw");
    let n_clk = nl.add_net("clk_g");
    let n_q = nl.add_net("q");
    let n_f = nl.add_net("f");

    let osc = nl.add_cell("u_osc", "OSCZ");
    nl.cells[osc].params.insert("FREQ_DIV".into(), "96".into());
    nl.connect(osc, "OSCOUT", PortDir::Output, n_osc).unwrap();
    nl.connect_signal(
        osc,
        "OSCEN",
        PortDir::Input,
        Signal::Const(siloom_ir::ConstBit::One),
    )
    .unwrap();

    let bufg = nl.add_cell("u_bufg", "BUFG");
    nl.connect(bufg, "I", PortDir::Input, n_osc).unwrap();
    nl.connect(bufg, "O", PortDir::Output, n_clk).unwrap();

    let lut = nl.add_cell("u_lut", "LUT1");
    nl.cells[lut].params.insert("INIT".into(), "01".into());
    nl.connect(lut, "I0", PortDir::Input, n_q).unwrap();
    nl.connect(lut, "F", PortDir::Output, n_f).unwrap();

    let dff = nl.add_cell("u_dff", "DFF");
    nl.connect(dff, "CLK", PortDir::Input, n_clk).unwrap();
    nl.connect(dff, "D", PortDir::Input, n_f).unwrap();
    nl.connect(dff, "Q", PortDir::Output, n_q).unwrap();

    let packed = packer.pack(&nl, &db).unwrap();
    let pnl = &packed.netlist;
    let osc_id = cell_named(pnl, "u_osc");
    let vcc = pnl
        .nets
        .iter()
        .find(|n| n.hier_name == "$PACKER_VCC")
        .unwrap()
        .id;
    assert_eq!(pnl.port_net(osc_id, "OSCEN"), Some(vcc));
    assert_eq!(
        pnl.cells[osc_id].params["FREQ_DIV"],
        format!("{:032b}", 96u32)
    );

    let state = AnalyticalPlacer::default()
        .place(&db, &GowinArch::default(), &packed, 1)
        .unwrap();
    let pr = state.to_placed_routed();
    let json = GowinEmitter { device: &db }
        .emit_config(
            &db,
            &siloom_physdb::LegalDesign::unchecked(packed.clone(), pr.clone(), db.meta().clone()),
        )
        .unwrap();
    let doc: Value = serde_json::from_str(&json).unwrap();
    let cells = &doc["modules"]["osc_bufg"]["cells"];
    assert_eq!(cells["u_osc"]["type"], "OSCZ");
    assert_eq!(cells["u_osc"]["attributes"]["NEXTPNR_BEL"], "X0Y1/OSCZ");
    assert_eq!(cells["u_bufg"]["type"], "BUFG");
    assert_eq!(cells["u_bufg"]["attributes"]["NEXTPNR_BEL"], "X1Y0/BUFG0");

    // Odd FREQ_DIV fails closed.
    let mut bad_osc = nl.clone();
    bad_osc.cells[osc]
        .params
        .insert("FREQ_DIV".into(), "15".into());
    let err = packer.pack(&bad_osc, &db).unwrap_err().to_string();
    assert!(err.contains("positive even integer"), "{err}");
}

#[test]
fn dsp_mult18x18_and_multalu18x18_pack_place_legality_and_emit() {
    let db = GowinDevice::from_gwdb(
            "DEVICE GW2A-18C P QFN88 C8/I7 2 2 28 7 0\n\
             W 0 0 X0Y0/VCC\nW 0 0 X0Y0/VSS\n\
             W 1 1 X1Y1/A0\nW 1 1 X1Y1/B0\nW 1 1 X1Y1/DOUT0\n\
             W 1 1 X1Y1/ASEL\nW 1 1 X1Y1/BSEL\nW 1 1 X1Y1/ASIGN\nW 1 1 X1Y1/BSIGN\n\
             W 1 1 X1Y1/CLK0\nW 1 1 X1Y1/CE0\nW 1 1 X1Y1/RESET0\n\
             W 1 1 X1Y1/M9A0\nW 1 1 X1Y1/M9B0\nW 1 1 X1Y1/M9D0\n\
             W 1 1 X1Y1/MA_A01\nW 1 1 X1Y1/MA_B01\nW 1 1 X1Y1/MA_C0\nW 1 1 X1Y1/MA_DOUT0\n\
             W 1 1 X1Y1/MA_AS0\nW 1 1 X1Y1/MA_AS1\nW 1 1 X1Y1/MA_BS0\nW 1 1 X1Y1/MA_BS1\n\
             W 1 1 X1Y1/MA_ACC0\nW 1 1 X1Y1/MA_ACC1\nW 1 1 X1Y1/MA_CLK0\nW 1 1 X1Y1/MA_CE0\nW 1 1 X1Y1/MA_RST0\n\
             B 0 0 900 VCC VCC V=0\n\
             B 0 0 901 GND GND G=1\n\
             B 1 1 520 MULT18X18 MULT18X1800 A0=2 B0=3 DOUT0=4 ASEL=5 BSEL=6 ASIGN=7 BSIGN=8 CLK0=9 CE0=10 RESET0=11\n\
             B 1 1 521 MULT9X9 MULT9X900 A0=12 B0=13 DOUT0=14\n\
             B 1 1 525 MULT9X9 MULT9X902 A0=12 B0=13 DOUT0=14\n\
             B 1 1 528 MULTALU18X18 MULTALU18X180 A01=15 B01=16 C0=17 DOUT0=18 ASIGN0=19 ASIGN1=20 BSIGN0=21 BSIGN1=22 ACCLOAD0=23 ACCLOAD1=24 CLK0=25 CE0=26 RESET0=27\n\
             B 1 1 560 MULTALU18X18 MULTALU18X181 A01=15 B01=16 C0=17 DOUT0=18 ASIGN0=19 ASIGN1=20 BSIGN0=21 BSIGN1=22 ACCLOAD0=23 ACCLOAD1=24 CLK0=25 CE0=26 RESET0=27\n",
        )
        .unwrap();
    let cst = GowinCst::default();
    let packer = GowinPacker {
        device: &db,
        cst: &cst,
    };

    assert!(GowinArch::default().bel_accepts_cell("MULT18X18", "MULT18X18"));
    assert!(GowinArch::default().bel_accepts_cell("MULT9X9", "MULT9X9"));
    assert!(GowinArch::default().bel_accepts_cell("MULTALU18X18", "MULTALU18X18"));
    assert!(GowinArch::default().is_clock_port("MULT18X18", "CLK0"));

    let mut nl = Netlist::new("dsp_test");
    let (a0, b0, d0, clk) = (
        nl.add_net("a0"),
        nl.add_net("b0"),
        nl.add_net("d0"),
        nl.add_net("clk"),
    );
    let (ma_c0, ma_d0) = (nl.add_net("ma_c0"), nl.add_net("ma_d0"));

    let mult = nl.add_cell("u_mult", "MULT18X18");
    nl.connect(mult, "A[0]", PortDir::Input, a0).unwrap();
    nl.connect(mult, "B[0]", PortDir::Input, b0).unwrap();
    nl.connect(mult, "DOUT[0]", PortDir::Output, d0).unwrap();
    nl.connect(mult, "CLK", PortDir::Input, clk).unwrap();
    nl.connect_signal(
        mult,
        "CE",
        PortDir::Input,
        Signal::Const(siloom_ir::ConstBit::One),
    )
    .unwrap();
    nl.connect_signal(
        mult,
        "RESET",
        PortDir::Input,
        Signal::Const(siloom_ir::ConstBit::Zero),
    )
    .unwrap();
    nl.connect_signal(
        mult,
        "ASEL",
        PortDir::Input,
        Signal::Const(siloom_ir::ConstBit::Zero),
    )
    .unwrap();
    nl.connect_signal(
        mult,
        "BSEL",
        PortDir::Input,
        Signal::Const(siloom_ir::ConstBit::One),
    )
    .unwrap();
    nl.connect_signal(
        mult,
        "ASIGN",
        PortDir::Input,
        Signal::Const(siloom_ir::ConstBit::Zero),
    )
    .unwrap();
    nl.connect_signal(
        mult,
        "BSIGN",
        PortDir::Input,
        Signal::Const(siloom_ir::ConstBit::Zero),
    )
    .unwrap();
    nl.connect_signal(
        mult,
        "SIA[0]",
        PortDir::Input,
        Signal::Const(siloom_ir::ConstBit::Zero),
    )
    .unwrap();

    let malu = nl.add_cell("u_malu", "MULTALU18X18");
    nl.cells[malu]
        .params
        .insert("MULTALU18X18_MODE".into(), "0".into());
    nl.connect(malu, "A[0]", PortDir::Input, a0).unwrap();
    nl.connect(malu, "B[0]", PortDir::Input, b0).unwrap();
    nl.connect(malu, "C[0]", PortDir::Input, ma_c0).unwrap();
    nl.connect_signal(
        malu,
        "D[0]",
        PortDir::Input,
        Signal::Const(siloom_ir::ConstBit::Zero),
    )
    .unwrap();
    nl.connect(malu, "DOUT[0]", PortDir::Output, ma_d0).unwrap();
    nl.connect(malu, "CLK", PortDir::Input, clk).unwrap();
    nl.connect_signal(
        malu,
        "ACCLOAD",
        PortDir::Input,
        Signal::Const(siloom_ir::ConstBit::Zero),
    )
    .unwrap();
    nl.connect_signal(
        malu,
        "ASIGN",
        PortDir::Input,
        Signal::Const(siloom_ir::ConstBit::Zero),
    )
    .unwrap();
    nl.connect_signal(
        malu,
        "BSIGN",
        PortDir::Input,
        Signal::Const(siloom_ir::ConstBit::Zero),
    )
    .unwrap();

    let packed = packer.pack(&nl, &db).unwrap();
    let pnl = &packed.netlist;
    let vcc = pnl
        .nets
        .iter()
        .find(|n| n.hier_name == "$PACKER_VCC")
        .unwrap()
        .id;
    let gnd = pnl
        .nets
        .iter()
        .find(|n| n.hier_name == "$PACKER_GND")
        .unwrap()
        .id;
    let mult_id = cell_named(pnl, "u_mult");
    let malu_id = cell_named(pnl, "u_malu");

    assert_eq!(pnl.port_net(mult_id, "A0"), Some(a0));
    assert_eq!(pnl.port_net(mult_id, "CLK0"), Some(clk));
    assert_eq!(pnl.port_net(mult_id, "CE0"), Some(vcc));
    assert_eq!(pnl.port_net(mult_id, "SIA0"), None);
    assert_eq!(pnl.cells[mult_id].attrs["NET_ASEL"], "GND");
    assert_eq!(pnl.cells[mult_id].attrs["NET_BSEL"], "VCC");
    assert_eq!(pnl.cells[mult_id].attrs["CLK"], format!("{:032b}", 0u32));

    assert_eq!(pnl.port_net(malu_id, "A01"), Some(a0));
    assert_eq!(pnl.port_net(malu_id, "B01"), Some(b0));
    assert_eq!(pnl.port_net(malu_id, "C0"), Some(ma_c0));
    assert_eq!(pnl.port_net(malu_id, "D0"), None);
    assert_eq!(pnl.port_net(malu_id, "ASIGN0"), Some(gnd));
    assert_eq!(pnl.port_net(malu_id, "ACCLOAD0"), Some(gnd));
    assert_eq!(pnl.port_net(malu_id, "ACCLOAD1"), Some(gnd));
    assert_eq!(pnl.cells[malu_id].attrs["NET_ACCLOAD"], "GND");

    // Overlapping DSP placement (MULT18X1800 + MULTALU18X180 in macro 0) is rejected.
    let mut bad_pr = PlacedRouted::default();
    for (&c, &b) in &packed.fixed_bels {
        bad_pr.cell_to_bel.insert(c, b);
    }
    bad_pr.cell_to_bel.insert(mult_id, BelId(2)); // MULT18X1800 (macro 0)
    bad_pr.cell_to_bel.insert(malu_id, BelId(5)); // MULTALU18X180 (macro 0)
    let err = GowinArch::default()
        .check_placement_legality(&db, &packed, &bad_pr.cell_to_bel)
        .unwrap_err();
    assert!(err.contains("overlapping DSP"), "{err}");

    // Non-overlapping placement (macro 0 MULT18X1800 + macro 1 MULTALU18X181) is legal and emits cleanly.
    let mut pr = PlacedRouted::default();
    for (&c, &b) in &packed.fixed_bels {
        pr.cell_to_bel.insert(c, b);
    }
    pr.cell_to_bel.insert(mult_id, BelId(2)); // MULT18X1800
    pr.cell_to_bel.insert(malu_id, BelId(6)); // MULTALU18X181
    GowinArch::default()
        .check_placement_legality(&db, &packed, &pr.cell_to_bel)
        .unwrap();

    let json = GowinEmitter { device: &db }
        .emit_config(
            &db,
            &siloom_physdb::LegalDesign::unchecked(packed.clone(), pr.clone(), db.meta().clone()),
        )
        .unwrap();
    let doc: Value = serde_json::from_str(&json).unwrap();
    let cells = &doc["modules"]["dsp_test"]["cells"];
    assert_eq!(cells["u_mult"]["type"], "MULT18X18");
    assert_eq!(
        cells["u_mult"]["attributes"]["NEXTPNR_BEL"],
        "X1Y1/MULT18X1800"
    );
    assert_eq!(cells["u_malu"]["type"], "MULTALU18X18");
    assert_eq!(
        cells["u_malu"]["attributes"]["NEXTPNR_BEL"],
        "X1Y1/MULTALU18X181"
    );
}

#[test]
fn gw5a_plla_pincfg_dp_and_sdp36_split_pack_and_emit() {
    let db = GowinDevice::from_gwdb(
            "DEVICE GW5A-25A GW5A-LV25MG121NC1/I0 MBGA121N C1/I0 4 4 20 7 0\n\
             W 0 0 X0Y0/VCC\nW 0 0 X0Y0/VSS\n\
             W 1 1 X1Y1/CLKIN\nW 1 1 X1Y1/CLKOUT0\nW 1 1 X1Y1/LOCK\nW 1 1 X1Y1/PSSEL0\n\
             W 2 2 X2Y2/UNK0\nW 2 2 X2Y2/I2C\nW 2 2 X2Y2/SSPI\n\
             W 3 1 X3Y1/CLKA\nW 3 1 X3Y1/CLKB\nW 3 1 X3Y1/ADA0\nW 3 1 X3Y1/ADB0\nW 3 1 X3Y1/DI0\nW 3 1 X3Y1/DO18\nW 3 1 X3Y1/DIA0\nW 3 1 X3Y1/DOA0\nW 3 1 X3Y1/DIB0\nW 3 1 X3Y1/DOB0\nW 3 1 X3Y1/RESETB\n\
             B 0 0 900 VCC VCC V=0\n\
             B 0 0 901 GND GND G=1\n\
             B 1 1 275 PLLA PLL CLKIN=2 CLKOUT0=3 LOCK=4 PSSEL0=5\n\
             B 2 2 903 PINCFG PINCFG UNK0_VCC=6 I2C=7 SSPI=8\n\
             B 3 1 100 BSRAM BSRAM CLKA=9 CLKB=10 ADA0=11 ADB0=12 DI0=13 DO18=14 DIA0=15 DOA0=16 DIB0=17 DOB0=18 RESETB=19\n\
             B 3 2 100 BSRAM BSRAM CLKA=9 CLKB=10 ADA0=11 ADB0=12 DI0=13 DO18=14 DIA0=15 DOA0=16 DIB0=17 DOB0=18 RESETB=19\n\
             B 3 3 100 BSRAM BSRAM CLKA=9 CLKB=10 ADA0=11 ADB0=12 DI0=13 DO18=14 DIA0=15 DOA0=16 DIB0=17 DOB0=18 RESETB=19\n",
        )
        .unwrap();
    let cst = GowinCst {
        i2c_as_gpio: true,
        sspi_as_gpio: true,
        ..Default::default()
    };
    let packer = GowinPacker {
        device: &db,
        cst: &cst,
    };

    let mut nl = Netlist::new("gw5a_top");
    let clkin = nl.add_net("clkin");
    let clkout = nl.add_net("clkout");
    let lock = nl.add_net("lock");
    let pll = nl.add_cell("u_pll", "PLLA");
    nl.cells[pll]
        .params
        .insert("IDIV_SEL".into(), format!("{:032b}", 1u32));
    nl.cells[pll]
        .params
        .insert("MDIV_SEL".into(), format!("{:032b}", 24u32));
    nl.cells[pll]
        .params
        .insert("ODIV0_SEL".into(), format!("{:032b}", 10u32));
    nl.cells[pll]
        .params
        .insert("CLKOUT0_EN".into(), "TRUE".into());
    nl.connect(pll, "CLKIN", PortDir::Input, clkin).unwrap();
    nl.connect(pll, "CLKOUT0", PortDir::Output, clkout).unwrap();
    nl.connect(pll, "LOCK", PortDir::Output, lock).unwrap();
    nl.connect_signal(
        pll,
        "PSSEL[0]",
        PortDir::Input,
        Signal::Const(siloom_ir::ConstBit::Zero),
    )
    .unwrap();

    // Derived clock ratio for PLLA: 50 * 24 / (1 * 10) = 120 MHz -> (24, 10).
    let derived = GowinArch::default().generated_clocks("PLLA", &nl.cells[pll].params);
    assert_eq!(derived, vec![("CLKIN", "CLKOUT0", 24, 10)]);

    // DPX9B (9-bit dual-port BSRAM).
    let dp = nl.add_cell("u_dp", "DPX9B");
    nl.cells[dp].params.insert("BIT_WIDTH_0".into(), "9".into());
    nl.cells[dp].params.insert("BIT_WIDTH_1".into(), "9".into());
    nl.connect(dp, "CLKA", PortDir::Input, clkout).unwrap();
    nl.connect(dp, "CLKB", PortDir::Input, clkout).unwrap();
    let dia0 = nl.add_net("dia0");
    let doa0 = nl.add_net("doa0");
    nl.connect(dp, "DIA[0]", PortDir::Input, dia0).unwrap();
    nl.connect(dp, "DOA[0]", PortDir::Output, doa0).unwrap();

    // 36-bit SDPX9B on GW5A must split into two 18-bit SDPs (`u_sdp` + `u_sdp_AUX`).
    let sdp = nl.add_cell("u_sdp", "SDPX9B");
    nl.cells[sdp]
        .params
        .insert("BIT_WIDTH_0".into(), "36".into());
    nl.cells[sdp]
        .params
        .insert("BIT_WIDTH_1".into(), "36".into());
    let rst = nl.add_net("rst");
    let di0 = nl.add_net("di0");
    let di18 = nl.add_net("di18");
    let do0 = nl.add_net("do0");
    let do18 = nl.add_net("do18");
    nl.connect(sdp, "CLKA", PortDir::Input, clkout).unwrap();
    nl.connect(sdp, "CLKB", PortDir::Input, clkout).unwrap();
    nl.connect(sdp, "RESET", PortDir::Input, rst).unwrap();
    nl.connect(sdp, "DI[0]", PortDir::Input, di0).unwrap();
    nl.connect(sdp, "DI[18]", PortDir::Input, di18).unwrap();
    nl.connect(sdp, "DO[0]", PortDir::Output, do0).unwrap();
    nl.connect(sdp, "DO[18]", PortDir::Output, do18).unwrap();

    let packed = packer.pack(&nl, &db).unwrap();
    let pnl = &packed.netlist;
    let vcc = pnl
        .nets
        .iter()
        .find(|n| n.hier_name == "$PACKER_VCC")
        .unwrap()
        .id;
    let gnd = pnl
        .nets
        .iter()
        .find(|n| n.hier_name == "$PACKER_GND")
        .unwrap()
        .id;

    let pincfg_id = cell_named(pnl, "PINCFG");
    assert_eq!(pnl.port_net(pincfg_id, "UNK0_VCC"), Some(vcc));
    assert_eq!(pnl.port_net(pincfg_id, "I2C"), Some(vcc));
    assert_eq!(pnl.port_net(pincfg_id, "SSPI"), Some(vcc));
    assert_eq!(
        pnl.cells[pincfg_id].params["I2C"],
        "00000000000000000000000000000001"
    );
    assert_eq!(
        pnl.cells[pincfg_id].params["SSPI"],
        "00000000000000000000000000000001"
    );

    let dp_id = cell_named(pnl, "u_dp");
    assert_eq!(pnl.cell_kind(dp_id), "DP");
    assert_eq!(pnl.cells[dp_id].attrs["BSRAM_SUBTYPE"], "X9");

    let sdp_id = cell_named(pnl, "u_sdp");
    let aux_id = cell_named(pnl, "u_sdp_AUX");
    assert_eq!(pnl.cell_kind(sdp_id), "SDP");
    assert_eq!(pnl.cell_kind(aux_id), "SDP");
    assert_eq!(
        pnl.cells[sdp_id].params["BIT_WIDTH_0"],
        format!("{:032b}", 18u32)
    );
    assert_eq!(
        pnl.cells[aux_id].params["BIT_WIDTH_0"],
        format!("{:032b}", 18u32)
    );
    assert_eq!(
        pnl.cells[aux_id].attrs["AUX"],
        "00000000000000000000000000000001"
    );
    assert_eq!(pnl.port_net(sdp_id, "RESETB"), Some(rst));
    assert_eq!(pnl.port_net(aux_id, "RESETB"), Some(rst));
    assert_eq!(pnl.port_net(sdp_id, "ADA4"), Some(gnd));
    assert_eq!(pnl.port_net(aux_id, "ADA4"), Some(vcc));
    assert_eq!(pnl.port_net(sdp_id, "DI0"), Some(di0));
    assert_eq!(pnl.port_net(aux_id, "DI0"), Some(di18));
    assert_eq!(pnl.port_net(sdp_id, "DO18"), Some(do0));
    assert_eq!(pnl.port_net(aux_id, "DO18"), Some(do18));

    let mut pr = PlacedRouted::default();
    for (&c, &b) in &packed.fixed_bels {
        pr.cell_to_bel.insert(c, b);
    }
    pr.cell_to_bel.insert(cell_named(pnl, "u_pll"), BelId(2));
    pr.cell_to_bel.insert(dp_id, BelId(4));
    pr.cell_to_bel.insert(sdp_id, BelId(5));
    pr.cell_to_bel.insert(aux_id, BelId(6));
    let json = GowinEmitter { device: &db }
        .emit_config(
            &db,
            &siloom_physdb::LegalDesign::unchecked(packed.clone(), pr.clone(), db.meta().clone()),
        )
        .unwrap();
    let doc: Value = serde_json::from_str(&json).unwrap();
    let cells = &doc["modules"]["gw5a_top"]["cells"];
    assert_eq!(cells["u_pll"]["type"], "PLLA");
    assert_eq!(cells["u_pll"]["attributes"]["NEXTPNR_BEL"], "X1Y1/PLL");
    assert_eq!(cells["PINCFG"]["attributes"]["NEXTPNR_BEL"], "X2Y2/PINCFG");
    assert_eq!(cells["u_dp"]["type"], "DP");
    assert_eq!(cells["u_sdp_AUX"]["type"], "SDP");
}

#[test]
fn ff_d_from_sel_leaves_unpaired_dff_standalone_without_pass_lut() {
    let db = GowinDevice::from_gwdb(
            "DEVICE GW5A-25A P QFN88P C6/I5 2 2 6 3 1\n\
             W 0 0 X0Y0/I\nW 0 0 X0Y0/O\nW 1 1 X1Y1/F0\nW 1 1 X1Y1/XD0\nW 1 1 X1Y1/Q0\nW 1 1 X1Y1/CLK0\n\
             B 0 0 0 IOB IOBA I=0 O=1\n\
             B 1 1 0 LUT4 LUT0 F=2\n\
             B 1 1 1 DFF DFF0 D=3 Q=4 CLK=5\n\
             PIN 52 0 0 IOBA\n\
             P 2 3 1 1 XD0 F0\n",
        )
        .unwrap();
    let mut nl = Netlist::new("sel_test");
    let clk = nl.add_net("clk");
    let d_in = nl.add_net("d_in");
    let q1 = nl.add_net("q1");
    let q2 = nl.add_net("q2");

    let ff1 = nl.add_cell("ff1", "DFF");
    let ff2 = nl.add_cell("ff2", "DFF");
    nl.connect(ff1, "CLK", PortDir::Input, clk).unwrap();
    nl.connect(ff1, "D", PortDir::Input, d_in).unwrap();
    nl.connect(ff1, "Q", PortDir::Output, q1).unwrap();
    nl.connect(ff2, "CLK", PortDir::Input, clk).unwrap();
    nl.connect(ff2, "D", PortDir::Input, q1).unwrap();
    nl.connect(ff2, "Q", PortDir::Output, q2).unwrap();

    let default_cst = GowinCst::default();
    let default_packed = GowinPacker {
        device: &db,
        cst: &default_cst,
    }
    .pack(&nl, &db)
    .unwrap();
    let default_pass_luts = default_packed
        .netlist
        .cells
        .iter()
        .filter(|c| c.hier_name.contains("$pass_lut"))
        .count();
    assert_eq!(default_pass_luts, 2);

    let sel_cst = GowinCst {
        ff_d_from_sel: true,
        ..GowinCst::default()
    };
    let sel_packed = GowinPacker {
        device: &db,
        cst: &sel_cst,
    }
    .pack(&nl, &db)
    .unwrap();
    let sel_pass_luts = sel_packed
        .netlist
        .cells
        .iter()
        .filter(|c| c.hier_name.contains("$pass_lut"))
        .count();
    assert_eq!(sel_pass_luts, 0);
    assert!(sel_packed.clusters.is_empty());

    // Even-slice `INS_LOC`-locked DFF must retain its `$pass_lut` under
    // `ff_d_from_sel` so it remains legal on GW5A even slices (Sol H2).
    let mut locked_cst = GowinCst::parse("INS_LOC \"ff1\" R2C2[0][A];\n").unwrap();
    locked_cst.ff_d_from_sel = true;
    let locked_packed = GowinPacker {
        device: &db,
        cst: &locked_cst,
    }
    .pack(&nl, &db)
    .unwrap();
    let locked_pass_luts = locked_packed
        .netlist
        .cells
        .iter()
        .filter(|c| c.hier_name.contains("$pass_lut"))
        .count();
    assert_eq!(locked_pass_luts, 1);
}

#[test]
fn gw2a_wide_mux_pairs_with_dff_via_of_to_di_without_pass_lut() {
    let db = GowinDevice::from_gwdb(
        "DEVICE GW2A-18C P PBGA256 C8/I7 2 2 8 4 3\n\
         W 1 1 X1Y1/F0\nW 1 1 X1Y1/F1\nW 1 1 X1Y1/OF0\nW 1 1 X1Y1/DI0\nW 1 1 X1Y1/XD0\nW 1 1 X1Y1/Q0\nW 1 1 X1Y1/CLK0\nW 1 1 X1Y1/SEL0\n\
         B 1 1 0 LUT4 LUT0 F=0\n\
         B 1 1 1 DFF DFF0 D=4 Q=5 CLK=6\n\
         B 1 1 2 LUT4 LUT1 F=1\n\
         B 1 1 16 MUX2_LUT5 MUX0 I0=0 I1=1 S0=7 O=2\n\
         P 0 4 1 1 XD0 F0\n\
         P 2 3 1 1 DI0 OF0\n\
         P 3 4 1 1 XD0 DI0\n",
    )
    .unwrap();
    assert!(db.has_of_to_di());

    let mut nl = Netlist::new("of_di_test");
    let clk = nl.add_net("clk");
    let a = nl.add_net("a");
    let b = nl.add_net("b");
    let s = nl.add_net("s");
    let f0 = nl.add_net("f0");
    let f1 = nl.add_net("f1");
    let mo = nl.add_net("mo");
    let q = nl.add_net("q");

    let l0 = nl.add_cell("l0", "LUT4");
    nl.cells[l0].params.insert("INIT".into(), "AAAA".into());
    nl.connect(l0, "I0", PortDir::Input, a).unwrap();
    nl.connect(l0, "F", PortDir::Output, f0).unwrap();

    let l1 = nl.add_cell("l1", "LUT4");
    nl.cells[l1].params.insert("INIT".into(), "CCCC".into());
    nl.connect(l1, "I1", PortDir::Input, b).unwrap();
    nl.connect(l1, "F", PortDir::Output, f1).unwrap();

    let mux = nl.add_cell("m0", "MUX2_LUT5");
    nl.connect(mux, "I0", PortDir::Input, f0).unwrap();
    nl.connect(mux, "I1", PortDir::Input, f1).unwrap();
    nl.connect(mux, "S0", PortDir::Input, s).unwrap();
    nl.connect(mux, "O", PortDir::Output, mo).unwrap();

    let dff = nl.add_cell("ff0", "DFF");
    nl.connect(dff, "CLK", PortDir::Input, clk).unwrap();
    nl.connect(dff, "D", PortDir::Input, mo).unwrap();
    nl.connect(dff, "Q", PortDir::Output, q).unwrap();

    let cst = GowinCst::default();
    let packed = GowinPacker {
        device: &db,
        cst: &cst,
    }
    .pack(&nl, &db)
    .unwrap();

    let pass_luts = packed
        .netlist
        .cells
        .iter()
        .filter(|c| c.hier_name.contains("$pass_lut"))
        .count();
    assert_eq!(pass_luts, 0);
    assert_eq!(packed.clusters.len(), 1);
    assert!(
        packed.clusters[0]
            .members
            .iter()
            .any(
                |&(cid, dx, dy, dz)| packed.netlist.cells[cid].hier_name == "ff0"
                    && (dx, dy, dz) == (0, 0, -15)
            ),
        "expected ff0 paired at dz=-15 with MUX2_LUT5 root, got {:?}",
        packed.clusters[0].members
    );
}

#[test]
fn small_luts_promote_to_fast_upper_lut4_pins_preserving_truth_tables() {
    let mut nl = Netlist::new("fast_pins");
    let a = nl.add_net("a");
    let b = nl.add_net("b");
    let c = nl.add_net("c");
    let y1 = nl.add_net("y1");
    let y2 = nl.add_net("y2");
    let y3 = nl.add_net("y3");

    let l1 = nl.add_cell("l1", "LUT1");
    nl.cells[l1].params.insert("INIT".into(), "01".into()); // !I0
    nl.connect(l1, "I0", PortDir::Input, a).unwrap();
    nl.connect(l1, "F", PortDir::Output, y1).unwrap();

    let l2 = nl.add_cell("l2", "LUT2");
    nl.cells[l2].params.insert("INIT".into(), "1000".into()); // I0 & I1
    nl.connect(l2, "I0", PortDir::Input, a).unwrap();
    nl.connect(l2, "I1", PortDir::Input, b).unwrap();
    nl.connect(l2, "F", PortDir::Output, y2).unwrap();

    let l3 = nl.add_cell("l3", "LUT3");
    nl.cells[l3].params.insert("INIT".into(), "10000000".into()); // I0 & I1 & I2
    nl.connect(l3, "I0", PortDir::Input, a).unwrap();
    nl.connect(l3, "I1", PortDir::Input, b).unwrap();
    nl.connect(l3, "I2", PortDir::Input, c).unwrap();
    nl.connect(l3, "F", PortDir::Output, y3).unwrap();

    promote_small_luts_to_fast_pins(&mut nl).unwrap();

    assert_eq!(nl.cell_kind(l1), "LUT4");
    assert_eq!(nl.cells[l1].params["INIT"], "0000000011111111");
    assert_eq!(nl.port_net(l1, "I3"), Some(a));
    assert_eq!(nl.port_net(l1, "I0"), None);

    assert_eq!(nl.cell_kind(l2), "LUT4");
    assert_eq!(nl.cells[l2].params["INIT"], "1111000000000000");
    assert_eq!(nl.port_net(l2, "I2"), Some(a));
    assert_eq!(nl.port_net(l2, "I3"), Some(b));

    assert_eq!(nl.cell_kind(l3), "LUT4");
    assert_eq!(nl.cells[l3].params["INIT"], "1100000000000000");
    assert_eq!(nl.port_net(l3, "I1"), Some(a));
    assert_eq!(nl.port_net(l3, "I2"), Some(b));
    assert_eq!(nl.port_net(l3, "I3"), Some(c));
}

#[test]
fn gowin_conformance_contract_passes() {
    // Minimal routable Gowin device: 2 IOBs (pin 3, pin 10), 1 LUT4 (z=0), 1 DFF (z=1),
    // plus CLK/data wires and PIPs connecting IOB -> LUT4 -> DFF -> IOB.
    let gwdb = "\
DEVICE GW1N-9C P QFN88P C6/I5 3 2 8 5 4
W 0 0 R1C1_IOBA_O
W 1 0 R1C2_A0
W 1 0 R1C2_F0
W 1 0 R1C2_Q0
W 2 0 R1C3_IOBA_I
W 0 1 R2C1_CLK_O
W 1 0 R1C2_CLK0
W 1 0 R1C2_D0
B 0 0 0 IOB IOBA O=0
B 1 0 0 LUT4 LUT0 I0=1 F=2
B 1 0 1 DFF DFF0 CLK=6 D=7 Q=3
B 2 0 0 IOB IOBA I=4
B 0 1 0 IOB IOBB O=5
P 0 1 1 0 R1C2_A0 R1C1_IOBA_O
P 2 7 1 0 R1C2_D0 R1C2_F0
P 3 4 2 0 R1C3_IOBA_I R1C2_Q0
P 5 6 1 0 R1C2_CLK0 R2C1_CLK_O
PIN 3 0 0 IOBA
PIN 10 2 0 IOBA
PIN 4 0 1 IOBB
";
    let db = GowinDevice::from_gwdb(gwdb).unwrap();
    let cst = GowinCst::parse("IO_LOC \"a\" 3;\nIO_LOC \"clk\" 4;\nIO_LOC \"y\" 10;").unwrap();
    let arch = GowinArch::from_device(&db);
    let packer = GowinPacker {
        device: &db,
        cst: &cst,
    };
    let emitter = GowinEmitter { device: &db };

    let mut nl = Netlist::new("gowin_conf");
    let n_a_pad = nl.add_net("a");
    let n_a = nl.add_net("a_int");
    let n_clk_pad = nl.add_net("clk");
    let n_clk = nl.add_net("clk_int");
    let n_f = nl.add_net("f");
    let n_y = nl.add_net("y_int");
    let n_y_pad = nl.add_net("y");
    nl.top_ports.push(siloom_ir::TopPort {
        name: "a".into(),
        dir: PortDir::Input,
        bits: vec![Signal::Net(n_a_pad)],
        range: Default::default(),
    });
    nl.top_ports.push(siloom_ir::TopPort {
        name: "clk".into(),
        dir: PortDir::Input,
        bits: vec![Signal::Net(n_clk_pad)],
        range: Default::default(),
    });
    nl.top_ports.push(siloom_ir::TopPort {
        name: "y".into(),
        dir: PortDir::Output,
        bits: vec![Signal::Net(n_y_pad)],
        range: Default::default(),
    });

    let ib_a = nl.add_cell("ib_a", "IBUF");
    nl.connect(ib_a, "I", PortDir::Input, n_a_pad).unwrap();
    nl.connect(ib_a, "O", PortDir::Output, n_a).unwrap();
    let ib_clk = nl.add_cell("ib_clk", "IBUF");
    nl.connect(ib_clk, "I", PortDir::Input, n_clk_pad).unwrap();
    nl.connect(ib_clk, "O", PortDir::Output, n_clk).unwrap();
    let lut = nl.add_cell("u_lut", "LUT4");
    nl.cells[lut]
        .params
        .insert("INIT".into(), "0101010101010101".into());
    nl.connect(lut, "I0", PortDir::Input, n_a).unwrap();
    nl.connect(lut, "F", PortDir::Output, n_f).unwrap();
    let dff = nl.add_cell("u_dff", "DFF");
    nl.connect(dff, "CLK", PortDir::Input, n_clk).unwrap();
    nl.connect(dff, "D", PortDir::Input, n_f).unwrap();
    nl.connect(dff, "Q", PortDir::Output, n_y).unwrap();
    let ob_y = nl.add_cell("ob_y", "OBUF");
    nl.connect(ob_y, "I", PortDir::Input, n_y).unwrap();
    nl.connect(ob_y, "O", PortDir::Output, n_y_pad).unwrap();

    let sdc = siloom_sta::SdcConstraints::parse_subset("create_clock -period 10.0 clk").unwrap();
    siloom_flow::conformance::assert_arch_conformance(
        &db,
        &siloom_testkit::arch::StrictTimingArch::new(&arch),
        &packer,
        &emitter,
        &nl,
        gowin_tech_library(),
        &sdc,
    );
}

#[test]
fn gowin_production_stubs_elaborate_with_frontend() {
    let sv = r#"
        module top(input wire clk_in, input wire d, output reg q);
            wire clk_fast, locked;
            rPLL #(.FCLKIN("27"), .IDIV_SEL(0), .FBDIV_SEL(1), .ODIV_SEL(8)) u_pll (
                .CLKOUT(clk_fast), .LOCK(locked), .CLKOUTP(), .CLKOUTD(), .CLKOUTD3(),
                .RESET(1'b0), .RESET_P(1'b0), .CLKIN(clk_in), .CLKFB(1'b0),
                .FBDSEL(6'd0), .IDSEL(6'd0), .ODSEL(6'd0), .PSDA(4'd0), .DUTYDA(4'd0), .FDLY(4'd0)
            );
            always @(posedge clk_fast) q <= d & locked;
        endmodule
    "#;
    let opts = siloom_frontend::FrontendOptions {
        top: Some("top".into()),
        io_buffers: Some(("IBUF".into(), "OBUF".into())),
        target: siloom_frontend::TargetCapabilities::all(),
        black_box_stubs: gowin_primitive_stub_list()
            .iter()
            .map(|&(n, s)| (n.to_owned(), s.to_owned()))
            .collect(),
        ..Default::default()
    };
    let nl = siloom_frontend::elaborate_sv_source("top.v", sv, &opts)
        .expect("production Gowin stubs must elaborate cleanly with siloom-frontend");
    assert!(
        nl.cells
            .iter()
            .any(|c| nl.interner.resolve(c.kind) == "rPLL")
    );
}
#[test]
fn ram16sdp4_pack_place_legality_and_emit() {
    let db = GowinDevice::from_gwdb(
        "DEVICE GW5A-25A P MBGA121N C1/I0 2 2 14 5 0\n\
         W 0 0 X0Y0/VCC\nW 0 0 X0Y0/VSS\n\
         W 1 1 X1Y1/A0\nW 1 1 X1Y1/A1\nW 1 1 X1Y1/A2\nW 1 1 X1Y1/A3\n\
         W 1 1 X1Y1/A4\nW 1 1 X1Y1/A5\nW 1 1 X1Y1/F0\nW 1 1 X1Y1/CLK2\nW 1 1 X1Y1/LSR2\n\
         W 1 1 X1Y1/F1\n\
         W 1 0 X1Y0/A0\nW 1 0 X1Y0/F0\n\
         B 0 0 900 VCC VCC V=0\n\
         B 0 0 901 GND GND G=1\n\
         B 1 1 64 RAM16SDP4 RAM16SDP4 RAD0_0=2 RAD0_1=3 RAD0_2=4 RAD0_3=5 WAD0=6 DI0=7 DO0=8 CLK=9 WRE=10\n\
         B 1 1 0 LUT4 LUT0 I0=2 F=11\n\
         B 1 0 0 LUT4 LUT0 I0=12 F=13\n",
    )
    .unwrap();
    let cst = GowinCst::default();
    let packer = GowinPacker {
        device: &db,
        cst: &cst,
    };

    assert!(GowinArch::default().bel_accepts_cell("RAM16SDP4", "RAM16SDP4"));
    assert!(GowinArch::default().is_clock_port("RAM16SDP4", "CLK"));

    let mut nl = Netlist::new("ram16_test");
    let (clk, wre, wa0, ra0, di0, do0, lut_o) = (
        nl.add_net("clk"),
        nl.add_net("wre"),
        nl.add_net("wa0"),
        nl.add_net("ra0"),
        nl.add_net("di0"),
        nl.add_net("do0"),
        nl.add_net("lut_o"),
    );
    let r = nl.add_cell("u_ram", "RAM16SDP4");
    nl.connect(r, "CLK", PortDir::Input, clk).unwrap();
    nl.connect(r, "WRE", PortDir::Input, wre).unwrap();
    nl.connect(r, "WAD[0]", PortDir::Input, wa0).unwrap();
    nl.connect(r, "RAD[0]", PortDir::Input, ra0).unwrap();
    nl.connect(r, "DI[0]", PortDir::Input, di0).unwrap();
    nl.connect(r, "DO[0]", PortDir::Output, do0).unwrap();

    let l = nl.add_cell("u_lut", "LUT1");
    nl.cells[l].params.insert("INIT".into(), "01".into());
    nl.connect(l, "I0", PortDir::Input, do0).unwrap();
    nl.connect(l, "F", PortDir::Output, lut_o).unwrap();

    let packed = packer.pack(&nl, &db).expect("pack RAM16SDP4");
    let ram_id = packed
        .netlist
        .cells
        .iter()
        .find(|c| c.hier_name == "u_ram")
        .unwrap()
        .id;
    let lut_id = packed
        .netlist
        .cells
        .iter()
        .find(|c| c.hier_name == "u_lut")
        .unwrap()
        .id;
    // Packed RAM16SDP4 must fan RAD[0] onto RAD0_0..RAD0_3 and default INIT_0..3.
    let ram_cell = &packed.netlist.cells[ram_id];
    for i in 0..4 {
        assert!(
            ram_cell
                .ports
                .iter()
                .any(|p| packed.netlist.interner.resolve(p.port) == format!("RAD0_{i}")),
            "expected fanned RAD0_{i}"
        );
        assert_eq!(
            ram_cell
                .params
                .get(&format!("INIT_{i}"))
                .map(String::as_str),
            Some("0000000000000000")
        );
    }

    // Co-locating RAM16SDP4 and LUT4 on the same tile must fail legality.
    let mut bad_pr = PlacedRouted::default();
    bad_pr.cell_to_bel.insert(ram_id, BelId(2));
    bad_pr.cell_to_bel.insert(lut_id, BelId(3));
    assert!(
        check_gowin_placement_legality(&db, db.family(), &packed.netlist, &bad_pr.cell_to_bel)
            .is_err(),
        "RAM16SDP4 sharing tile with LUT4 must be rejected"
    );

    // Placing RAM16SDP4 alone on X1Y1 (and LUT on X1Y0) is legal and emits cleanly.
    let mut pr = PlacedRouted::default();
    for (&c, &b) in &packed.fixed_bels {
        pr.cell_to_bel.insert(c, b);
    }
    pr.cell_to_bel.insert(ram_id, BelId(2));
    pr.cell_to_bel.insert(lut_id, BelId(4));
    check_gowin_placement_legality(&db, db.family(), &packed.netlist, &pr.cell_to_bel)
        .expect("standalone RAM16SDP4 is legal");
    let json_txt = GowinEmitter { device: &db }
        .emit_config(
            &db,
            &siloom_physdb::LegalDesign::unchecked(packed.clone(), pr.clone(), db.meta().clone()),
        )
        .expect("emit PNR JSON");
    let v: Value = serde_json::from_str(&json_txt).unwrap();
    let u_ram = &v["modules"]["ram16_test"]["cells"]["u_ram"];
    assert_eq!(u_ram["type"], "RAM16SDP4");
    assert_eq!(u_ram["attributes"]["NEXTPNR_BEL"], "X1Y1/RAM16SDP4");
}

#[test]
fn ddr3_phy_sv_stubs_elaborate_with_optional_ports_omitted() {
    let sv = r#"
        module top(
            input wire pclk,
            input wire fclk,
            input wire rst,
            inout wire dq,
            inout wire dqs,
            output wire cmd,
            output wire [7:0] dq_in,
            output wire rburst
        );
            wire [7:0] dllstep;
            wire dlllock, clk_dqsr, clk_dqsw, clk_dqsw270;
            wire [2:0] waddr, raddr;
            DLL #(.SCAL_EN("true"), .CODESCAL("101")) u_dll (
                .CLKIN(fclk), .RESET(rst), .STOP(1'b0), .UPDNCNTL(1'b0),
                .STEP(dllstep), .LOCK(dlllock)
            );
            DQS #(.DQS_MODE("X4"), .HWL("false")) u_dqs (
                .FCLK(fclk), .PCLK(pclk), .DQSIN(dqs), .RESET(rst), .HOLD(1'b0),
                .RLOADN(1'b0), .WLOADN(1'b0), .RMOVE(1'b0), .WMOVE(1'b0),
                .DLLSTEP(dllstep), .WSTEP(8'd0), .RCLKSEL(3'd0), .READ(4'd0),
                .DQSR90(clk_dqsr), .WPOINT(waddr), .RPOINT(raddr),
                .DQSW0(clk_dqsw), .DQSW270(clk_dqsw270), .RBURST(rburst)
            );
            wire dq_o, dq_oe;
            OSER8_MEM #(.TCLK_SOURCE("DQSW270")) u_oser_dq (
                .D0(1'b0), .D1(1'b1), .D2(1'b0), .D3(1'b1),
                .D4(1'b0), .D5(1'b1), .D6(1'b0), .D7(1'b1),
                .TX0(1'b0), .TX1(1'b0), .TX2(1'b0), .TX3(1'b0),
                .FCLK(fclk), .PCLK(pclk), .TCLK(clk_dqsw270), .RESET(rst),
                .Q0(dq_o), .Q1(dq_oe)
            );
            assign dq = dq_oe ? 1'bz : dq_o;
            IDES8_MEM u_ides_dq (
                .D(dq), .ICLK(clk_dqsr), .FCLK(fclk), .PCLK(pclk),
                .CALIB(1'b0), .RESET(rst),
                .Q0(dq_in[0]), .Q1(dq_in[1]), .Q2(dq_in[2]), .Q3(dq_in[3]),
                .Q4(dq_in[4]), .Q5(dq_in[5]), .Q6(dq_in[6]), .Q7(dq_in[7]),
                .WADDR(waddr), .RADDR(raddr)
            );
            wire dqs_o, dqs_oe;
            OSER8_MEM u_oser_dqs (
                .D0(1'b0), .D1(1'b1), .D2(1'b0), .D3(1'b1),
                .D4(1'b0), .D5(1'b1), .D6(1'b0), .D7(1'b1),
                .TX0(1'b0), .TX1(1'b0), .TX2(1'b0), .TX3(1'b0),
                .FCLK(fclk), .PCLK(pclk), .TCLK(clk_dqsw), .RESET(rst),
                .Q0(dqs_o), .Q1(dqs_oe)
            );
            assign dqs = dqs_oe ? 1'bz : dqs_o;
            OSER8 u_oser_cmd (
                .D0(1'b0), .D1(1'b1), .D2(1'b0), .D3(1'b1),
                .D4(1'b0), .D5(1'b1), .D6(1'b0), .D7(1'b1),
                .FCLK(fclk), .PCLK(pclk), .RESET(rst), .Q0(cmd)
            );
        endmodule
    "#;
    let opts = siloom_frontend::FrontendOptions {
        top: Some("top".into()),
        io_buffers: Some(("IBUF".into(), "OBUF".into())),
        iobuf_kind: Some("IOBUF".into()),
        target: siloom_frontend::TargetCapabilities::all(),
        black_box_stubs: gowin_primitive_stub_list()
            .iter()
            .map(|&(n, s)| (n.to_owned(), s.to_owned()))
            .collect(),
        ..Default::default()
    };
    let nl = siloom_frontend::elaborate_sv_source("ddr3_mini.v", sv, &opts)
        .expect("DDR3 PHY primitives must elaborate cleanly with omitted optional ports");
    for expected in ["DLL", "DQS", "OSER8_MEM", "IDES8_MEM", "OSER8"] {
        assert!(
            nl.cells
                .iter()
                .any(|c| nl.interner.resolve(c.kind) == expected),
            "missing elaborated primitive `{expected}`"
        );
    }
}

#[test]
fn ddr3_phy_dll_dqs_iologic_diff_io_and_ins_loc_pack_place_and_emit() {
    // 4x2 Gowin device with:
    // - (0,0): VCC/GND/GSR + rPLL (left) + IOB(clk)
    // - (1,0): IOB(dq=G5, lane 5 data) + IOLOGICAO + IOLOGICAI + companion IOLOGICBO/IOLOGICBI
    // - (2,0): IOB(dqs=G2/G3, lane 5 strobe) + IOBB(G3) + IOLOGICAO/BO + DQS (lane 5)
    // - (3,0): DLL + rPLL (right) + IOB(cmd=R4)
    // - (3,1): DQS (lane 6) + IOB(J5, lane 6 strobe)
    let mut db = GowinDevice::from_gwdb(
        "DEVICE GW2A-18C GW2A-LV18PG256C8/I7 PBGA256 C8/I7 4 2 25 19 25\n\
         W 0 0 X0Y0/VCC\n\
         W 0 0 X0Y0/VSS\n\
         W 0 0 X0Y0/GSRI\n\
         W 0 0 X0Y0/CLK_O\n\
         W 0 0 X0Y0/PLL_CLKOUT\n\
         W 0 0 X0Y0/PLL_CLKOUTD\n\
         W 1 0 X1Y0/DQ_I\n\
         W 1 0 X1Y0/DQ_O\n\
         W 1 0 X1Y0/DQ_OEN\n\
         W 1 0 X1Y0/DQ_PCLK\n\
         W 1 0 X1Y0/DQ_Q2\n\
         W 2 0 X2Y0/DQS_I\n\
         W 2 0 X2Y0/DQS_O\n\
         W 2 0 X2Y0/DQS_OEN\n\
         W 2 0 X2Y0/DQS_PCLK\n\
         W 2 0 X2Y0/DQS_RBURST\n\
         W 3 0 X3Y0/DLL_CLKIN\n\
         W 3 0 X3Y0/DLL_LOCK\n\
         W 3 0 X3Y0/CMD_I\n\
         W 3 0 X3Y0/CMD_PCLK\n\
         W 1 0 X1Y0/HCLK_OUT0\n\
         W 1 0 X1Y0/FCLKA\n\
         W 2 0 X2Y0/HCLK_OUT0\n\
         W 2 0 X2Y0/FCLKA\n\
         W 3 1 X3Y1/DQS6_O\n\
         B 0 0 900 VCC VCC V=0\n\
         B 0 0 901 GND GND G=1\n\
         B 0 0 902 GSR GSR GSRI=2\n\
         B 0 0 0 IOB IOBA O=3\n\
         B 0 0 275 rPLL PLL CLKIN=3 CLKOUT=4 CLKOUTD=5\n\
         B 1 0 0 IOB IOBA I=6 O=7 OEN=8\n\
         B 1 0 288 IOLOGICO IOLOGICAO PCLK=9 FCLK=21 D0=1 RESET=1 Q0=6 Q1=8\n\
         B 1 0 289 IOLOGICI IOLOGICAI PCLK=9 FCLK=21 D=7 RESET=1 Q2=10\n\
         B 1 0 290 IOLOGICO IOLOGICBO PCLK=9 RESET=1\n\
         B 1 0 291 IOLOGICI IOLOGICBI PCLK=9 RESET=1\n\
         B 2 0 0 IOB IOBA I=11 O=12 OEN=13\n\
         B 2 0 1 IOB IOBB\n\
         B 2 0 288 IOLOGICO IOLOGICAO PCLK=14 FCLK=23 D0=1 RESET=1 Q0=11 Q1=13\n\
         B 2 0 290 IOLOGICO IOLOGICBO PCLK=14 RESET=1\n\
         B 2 0 292 DQS DQS PCLK=14 RESET=1 HOLD=1 RBURST=15\n\
         B 3 0 293 DLL DLL CLKIN=16 RESET=1 STOP=1 UPDNCNTL=1 LOCK=17 STEP0=17 STEP1=17 STEP2=17 STEP3=17 STEP4=17 STEP5=17 STEP6=17 STEP7=17\n\
         B 3 0 275 rPLL PLL CLKIN=16 CLKOUT=4 CLKOUTD=5\n\
         B 3 0 0 IOB IOBA I=18\n\
         B 3 1 0 IOB IOBA O=24\n\
         P 0 2 0 0 GSRI VCC\n\
         P 4 16 0 0 DLL_CLKIN PLL_CLKOUT\n\
         P 4 20 1 0 HCLK_OUT0 PLL_CLKOUT\n\
         P 20 21 1 0 FCLKA HCLK_OUT0\n\
         P 4 22 2 0 HCLK_OUT0 PLL_CLKOUT\n\
         P 22 23 2 0 FCLKA HCLK_OUT0\n\
         P 5 9 0 0 DQ_PCLK PLL_CLKOUTD\n\
         P 5 14 0 0 DQS_PCLK PLL_CLKOUTD\n\
         P 5 19 0 0 CMD_PCLK PLL_CLKOUTD\n\
         P 1 16 0 0 DLL_CLKIN VSS\n\
         P 1 9 0 0 DQ_PCLK VSS\n\
         P 1 14 0 0 DQS_PCLK VSS\n\
         P 1 19 0 0 CMD_PCLK VSS\n\
         P 1 6 0 0 DQ_I VSS\n\
         P 1 8 0 0 DQ_OEN VSS\n\
         P 1 11 0 0 DQS_I VSS\n\
         P 1 13 0 0 DQS_OEN VSS\n\
         P 1 18 0 0 CMD_I VSS\n\
         P 0 9 0 0 DQ_PCLK VCC\n\
         P 0 14 0 0 DQS_PCLK VCC\n\
         P 0 19 0 0 CMD_PCLK VCC\n\
         P 0 16 0 0 DLL_CLKIN VCC\n\
         P 15 18 0 0 CMD_I DQS_RBURST\n\
         P 17 18 0 0 CMD_I DLL_LOCK\n\
         P 10 18 1 0 CMD_I DQ_Q2\n\
         PIN H11 0 0 IOBA\n\
         PIN G5 1 0 IOBA\n\
         PIN G2 2 0 IOBA\n\
         PIN G3 2 0 IOBB\n\
         PIN R4 3 0 IOBA\n\
         PIN J5 3 1 IOBA\n",
    )
    .unwrap();
    let g5_bel = db.pin_bel("G5").unwrap();
    let g2_bel = db.pin_bel("G2").unwrap();
    let j5_bel = db.pin_bel("J5").unwrap();
    db.dqs_groups
        .insert(5, siloom_physdb::TileCoord { x: 2, y: 0 });
    db.dqs_pads.insert(g5_bel, (5, false));
    db.dqs_pads.insert(g2_bel, (5, true));
    db.dqs_pads.insert(j5_bel, (6, true));

    let mut nl = Netlist::new("top");
    let n_clk_pad = nl.add_net("sys_clk");
    let n_dq_pad = nl.add_net("DDR3_DQ");
    let n_dqs_pad = nl.add_net("DDR3_DQS");
    let n_cmd_pad = nl.add_net("DDR3_nRAS");
    nl.top_ports.push(siloom_ir::TopPort {
        name: "sys_clk".into(),
        dir: PortDir::Input,
        bits: vec![Signal::Net(n_clk_pad)],
        range: Default::default(),
    });
    nl.top_ports.push(siloom_ir::TopPort {
        name: "DDR3_DQ".into(),
        dir: PortDir::Inout,
        bits: vec![Signal::Net(n_dq_pad)],
        range: Default::default(),
    });
    nl.top_ports.push(siloom_ir::TopPort {
        name: "DDR3_DQS".into(),
        dir: PortDir::Inout,
        bits: vec![Signal::Net(n_dqs_pad)],
        range: Default::default(),
    });
    nl.top_ports.push(siloom_ir::TopPort {
        name: "DDR3_nRAS".into(),
        dir: PortDir::Output,
        bits: vec![Signal::Net(n_cmd_pad)],
        range: Default::default(),
    });

    let n_clk_in = nl.add_net("clk_in");
    let n_fclk = nl.add_net("fclk");
    let n_pclk = nl.add_net("pclk");
    let n_dllstep0 = nl.add_net("dllstep0");
    let n_dqsr = nl.add_net("clk_dqsr");
    let n_dqsw = nl.add_net("clk_dqsw");
    let n_dqsw270 = nl.add_net("clk_dqsw270");
    let n_wpt0 = nl.add_net("wpt0");
    let n_rpt0 = nl.add_net("rpt0");
    let n_dq_o = nl.add_net("dq_o");
    let n_dq_oe = nl.add_net("dq_oe");
    let n_dq_i = nl.add_net("dq_i");
    let n_dqs_o = nl.add_net("dqs_o");
    let n_dqs_oe = nl.add_net("dqs_oe");
    let n_rburst = nl.add_net("rburst");

    let ib_clk = nl.add_cell("ib_clk", "IBUF");
    nl.connect(ib_clk, "I", PortDir::Input, n_clk_pad).unwrap();
    nl.connect(ib_clk, "O", PortDir::Output, n_clk_in).unwrap();

    let pll = nl.add_cell("pll/rpll_inst", "rPLL");
    nl.connect(pll, "CLKIN", PortDir::Input, n_clk_in).unwrap();
    nl.connect(pll, "CLKOUT", PortDir::Output, n_fclk).unwrap();
    nl.connect(pll, "CLKOUTD", PortDir::Output, n_pclk).unwrap();

    let dll = nl.add_cell("u_dll", "DLL");
    nl.cells[dll].params.insert("SCAL_EN".into(), "true".into());
    nl.cells[dll].params.insert("CODESCAL".into(), "101".into());
    nl.connect(dll, "CLKIN", PortDir::Input, n_fclk).unwrap();
    nl.connect_signal(
        dll,
        "RESET",
        PortDir::Input,
        Signal::Const(siloom_ir::ConstBit::Zero),
    )
    .unwrap();
    nl.connect_signal(
        dll,
        "STOP",
        PortDir::Input,
        Signal::Const(siloom_ir::ConstBit::Zero),
    )
    .unwrap();
    nl.connect_signal(
        dll,
        "UPDNCNTL",
        PortDir::Input,
        Signal::Const(siloom_ir::ConstBit::Zero),
    )
    .unwrap();
    nl.connect(dll, "STEP[0]", PortDir::Output, n_dllstep0)
        .unwrap();
    for bit in 1..8usize {
        let s = nl.add_net(format!("dllstep{bit}"));
        nl.connect(dll, &format!("STEP[{bit}]"), PortDir::Output, s)
            .unwrap();
    }

    let dqs = nl.add_cell("u_dqs", "DQS");
    nl.cells[dqs].params.insert("DQS_MODE".into(), "X4".into());
    nl.cells[dqs].params.insert("HWL".into(), "false".into());
    nl.connect(dqs, "FCLK", PortDir::Input, n_fclk).unwrap();
    nl.connect(dqs, "PCLK", PortDir::Input, n_pclk).unwrap();
    nl.connect(dqs, "DQSIN", PortDir::Input, n_dqs_pad).unwrap();
    nl.connect_signal(
        dqs,
        "RESET",
        PortDir::Input,
        Signal::Const(siloom_ir::ConstBit::Zero),
    )
    .unwrap();
    nl.connect_signal(
        dqs,
        "HOLD",
        PortDir::Input,
        Signal::Const(siloom_ir::ConstBit::Zero),
    )
    .unwrap();
    nl.connect(dqs, "DLLSTEP[0]", PortDir::Input, n_dllstep0)
        .unwrap();
    for bit in 1..8usize {
        let s = nl
            .nets
            .iter()
            .find(|n| n.hier_name == format!("dllstep{bit}"))
            .unwrap()
            .id;
        nl.connect(dqs, &format!("DLLSTEP[{bit}]"), PortDir::Input, s)
            .unwrap();
    }
    nl.connect(dqs, "DQSR90", PortDir::Output, n_dqsr).unwrap();
    nl.connect(dqs, "DQSW0", PortDir::Output, n_dqsw).unwrap();
    nl.connect(dqs, "DQSW270", PortDir::Output, n_dqsw270)
        .unwrap();
    nl.connect(dqs, "WPOINT[0]", PortDir::Output, n_wpt0)
        .unwrap();
    nl.connect(dqs, "RPOINT[0]", PortDir::Output, n_rpt0)
        .unwrap();
    let n_wpt1 = nl.add_net("wpt1");
    let n_wpt2 = nl.add_net("wpt2");
    let n_rpt1 = nl.add_net("rpt1");
    let n_rpt2 = nl.add_net("rpt2");
    nl.connect(dqs, "WPOINT[1]", PortDir::Output, n_wpt1)
        .unwrap();
    nl.connect(dqs, "WPOINT[2]", PortDir::Output, n_wpt2)
        .unwrap();
    nl.connect(dqs, "RPOINT[1]", PortDir::Output, n_rpt1)
        .unwrap();
    nl.connect(dqs, "RPOINT[2]", PortDir::Output, n_rpt2)
        .unwrap();
    nl.connect(dqs, "RBURST", PortDir::Output, n_rburst)
        .unwrap();

    let iob_dq = nl.add_cell("iob_dq", "IOBUF");
    nl.connect(iob_dq, "IO", PortDir::Inout, n_dq_pad).unwrap();
    nl.connect(iob_dq, "I", PortDir::Input, n_dq_o).unwrap();
    nl.connect(iob_dq, "OEN", PortDir::Input, n_dq_oe).unwrap();
    nl.connect(iob_dq, "O", PortDir::Output, n_dq_i).unwrap();

    let oser_dq = nl.add_cell("u_oser_dq", "OSER8_MEM");
    nl.cells[oser_dq]
        .params
        .insert("TCLK_SOURCE".into(), "DQSW270".into());
    nl.connect(oser_dq, "PCLK", PortDir::Input, n_pclk).unwrap();
    nl.connect(oser_dq, "FCLK", PortDir::Input, n_fclk).unwrap();
    nl.connect(oser_dq, "TCLK", PortDir::Input, n_dqsw270)
        .unwrap();
    nl.connect_signal(
        oser_dq,
        "D0",
        PortDir::Input,
        Signal::Const(siloom_ir::ConstBit::Zero),
    )
    .unwrap();
    nl.connect_signal(
        oser_dq,
        "RESET",
        PortDir::Input,
        Signal::Const(siloom_ir::ConstBit::Zero),
    )
    .unwrap();
    nl.connect(oser_dq, "Q0", PortDir::Output, n_dq_o).unwrap();
    nl.connect(oser_dq, "Q1", PortDir::Output, n_dq_oe).unwrap();

    let ides_dq = nl.add_cell("u_ides_dq", "IDES8_MEM");
    nl.connect(ides_dq, "D", PortDir::Input, n_dq_i).unwrap();
    nl.connect(ides_dq, "PCLK", PortDir::Input, n_pclk).unwrap();
    nl.connect(ides_dq, "FCLK", PortDir::Input, n_fclk).unwrap();
    nl.connect(ides_dq, "ICLK", PortDir::Input, n_dqsr).unwrap();
    nl.connect(ides_dq, "WADDR[0]", PortDir::Input, n_wpt0)
        .unwrap();
    nl.connect(ides_dq, "WADDR[1]", PortDir::Input, n_wpt1)
        .unwrap();
    nl.connect(ides_dq, "WADDR[2]", PortDir::Input, n_wpt2)
        .unwrap();
    nl.connect(ides_dq, "RADDR[0]", PortDir::Input, n_rpt0)
        .unwrap();
    nl.connect(ides_dq, "RADDR[1]", PortDir::Input, n_rpt1)
        .unwrap();
    nl.connect(ides_dq, "RADDR[2]", PortDir::Input, n_rpt2)
        .unwrap();
    nl.connect_signal(
        ides_dq,
        "RESET",
        PortDir::Input,
        Signal::Const(siloom_ir::ConstBit::Zero),
    )
    .unwrap();

    let iob_dqs = nl.add_cell("iob_dqs", "IOBUF");
    nl.connect(iob_dqs, "IO", PortDir::Inout, n_dqs_pad)
        .unwrap();
    nl.connect(iob_dqs, "I", PortDir::Input, n_dqs_o).unwrap();
    nl.connect(iob_dqs, "OEN", PortDir::Input, n_dqs_oe)
        .unwrap();

    let oser_dqs = nl.add_cell("u_oser_dqs", "OSER8_MEM");
    nl.connect(oser_dqs, "PCLK", PortDir::Input, n_pclk)
        .unwrap();
    nl.connect(oser_dqs, "FCLK", PortDir::Input, n_fclk)
        .unwrap();
    nl.connect(oser_dqs, "TCLK", PortDir::Input, n_dqsw)
        .unwrap();
    nl.connect_signal(
        oser_dqs,
        "D0",
        PortDir::Input,
        Signal::Const(siloom_ir::ConstBit::Zero),
    )
    .unwrap();
    nl.connect_signal(
        oser_dqs,
        "RESET",
        PortDir::Input,
        Signal::Const(siloom_ir::ConstBit::Zero),
    )
    .unwrap();
    nl.connect(oser_dqs, "Q0", PortDir::Output, n_dqs_o)
        .unwrap();
    nl.connect(oser_dqs, "Q1", PortDir::Output, n_dqs_oe)
        .unwrap();

    let ob_cmd = nl.add_cell("ob_cmd", "OBUF");
    nl.connect(ob_cmd, "I", PortDir::Input, n_rburst).unwrap();
    nl.connect(ob_cmd, "O", PortDir::Output, n_cmd_pad).unwrap();

    let cst = GowinCst::parse(
        "IO_LOC \"sys_clk\" H11;\n\
         IO_LOC \"DDR3_DQ\" G5;\n\
         IO_PORT \"DDR3_DQ\" IO_TYPE=SSTL15 PULL_MODE=NONE DRIVE=8 VREF=INTERNAL BANK_VCCIO=1.5;\n\
         IO_LOC \"DDR3_DQS\" G2,G3;\n\
         IO_PORT \"DDR3_DQS\" IO_TYPE=SSTL15D PULL_MODE=NONE DRIVE=8 BANK_VCCIO=1.5;\n\
         IO_LOC \"DDR3_nRAS\" R4;\n\
         IO_PORT \"DDR3_nRAS\" IO_TYPE=SSTL15 PULL_MODE=NONE DRIVE=8 BANK_VCCIO=1.5;\n\
         INS_LOC \"pll/rpll_inst\" PLL_L[0];\n",
    )
    .unwrap();

    let packer = GowinPacker {
        device: &db,
        cst: &cst,
    };
    let packed = packer.pack(&nl, &db).unwrap();
    let arch = GowinArch::default();
    let res = siloom_flow::place_route_and_refine(
        &db,
        &arch,
        packed,
        gowin_tech_library(),
        &siloom_sta::SdcConstraints::default(),
        siloom_flow::Effort::Fast,
        1,
    )
    .unwrap();
    let json_str = GowinEmitter { device: &db }
        .emit_config(&db, &res.legal)
        .unwrap();
    let doc: serde_json::Value = serde_json::from_str(&json_str).unwrap();
    let cells = &doc["modules"]["top"]["cells"];

    assert_eq!(
        cells["pll/rpll_inst"]["attributes"]["NEXTPNR_BEL"],
        "X0Y0/PLL"
    );
    assert_eq!(cells["u_dll"]["attributes"]["NEXTPNR_BEL"], "X3Y0/DLL");
    assert_eq!(cells["u_dqs"]["attributes"]["NEXTPNR_BEL"], "X2Y0/DQS");
    assert_eq!(
        cells["u_oser_dq"]["attributes"]["NEXTPNR_BEL"],
        "X1Y0/IOLOGICAO"
    );
    assert_eq!(
        cells["u_ides_dq"]["attributes"]["NEXTPNR_BEL"],
        "X1Y0/IOLOGICAI"
    );
    assert_eq!(cells["u_oser_dq"]["parameters"]["OUTMODE"], "MODDRX4");
    assert_eq!(cells["u_ides_dq"]["parameters"]["INMODE"], "MIDDRX4");
    assert_eq!(
        cells["u_oser_dq"]["attributes"]["IOLOGIC_FCLK"],
        "HCLK_OUT0"
    );
    assert_eq!(
        cells["u_ides_dq"]["attributes"]["IOLOGIC_FCLK"],
        "HCLK_OUT0"
    );
    // Companion B-slot IOLOGIC_DUMMY cells must be materialized and locked.
    assert_eq!(
        cells["u_oser_dq$aux"]["attributes"]["NEXTPNR_BEL"],
        "X1Y0/IOLOGICBO"
    );
    assert_eq!(cells["u_oser_dq$aux"]["parameters"]["OUTMODE"], "DDRENABLE");
    assert_eq!(
        cells["u_oser_dq$aux"]["attributes"]["MAIN_CELL"],
        "u_oser_dq"
    );
    assert_eq!(
        cells["u_ides_dq$aux"]["attributes"]["NEXTPNR_BEL"],
        "X1Y0/IOLOGICBI"
    );
    assert_eq!(cells["u_ides_dq$aux"]["parameters"]["INMODE"], "DDRENABLE");
    // Differential IO_LOC must emit both P (IOBA) and N (IOBB) with parameters.DIFF/DIFF_TYPE.
    assert_eq!(cells["iob_dqs"]["parameters"]["DIFF"], "P");
    assert_eq!(cells["iob_dqs"]["parameters"]["DIFF_TYPE"], "ELVDS_IOBUF");
    assert_eq!(cells["iob_dqs$diff_n"]["parameters"]["DIFF"], "N");
    assert_eq!(
        cells["iob_dqs$diff_n"]["parameters"]["DIFF_TYPE"],
        "ELVDS_IOBUF"
    );
    assert_eq!(
        cells["iob_dqs$diff_n"]["attributes"]["NEXTPNR_BEL"],
        "X2Y0/IOBB"
    );
    assert_eq!(cells["iob_dq"]["attributes"]["VREF"], "INTERNAL");
}

#[test]
fn ddr3_phy_negative_fail_closed_checks() {
    // 1. Duplicate INS_LOC in CST must be rejected.
    assert!(
        GowinCst::parse("INS_LOC \"u_pll\" PLL_L[0];\nINS_LOC \"u_pll\" PLL_R[0];\n").is_err(),
        "duplicate INS_LOC must fail CST parsing"
    );

    // Minimal device with two DQS lanes (lane 5 at (2,0) with G2=DQS5, G5=DQ5;
    // lane 6 at (3,1) with J5=DQS6) + bottom_io strap tile at (1,1).
    let mut db = GowinDevice::from_gwdb(
        "DEVICE GW2A-18C GW2A-LV18PG256C8/I7 PBGA256 C8/I7 4 2 18 16 8\n\
         W 0 0 X0Y0/VCC\n\
         W 0 0 X0Y0/VSS\n\
         W 0 0 X0Y0/GSRI\n\
         W 1 0 X1Y0/DQ_I\n\
         W 1 0 X1Y0/DQ_O\n\
         W 1 0 X1Y0/DQ_OEN\n\
         W 1 0 X1Y0/DQ_PCLK\n\
         W 1 0 X1Y0/DQ_FCLK\n\
         W 2 0 X2Y0/DQS5_I\n\
         W 2 0 X2Y0/DQS5_O\n\
         W 2 0 X2Y0/DQS5_OEN\n\
         W 2 0 X2Y0/DQS5_PCLK\n\
         W 3 1 X3Y1/DQS6_O\n\
         W 3 1 X3Y1/DQS6_PCLK\n\
         W 0 1 X0Y1/LUT_I0\n\
         W 0 1 X0Y1/LUT_F\n\
         W 1 1 X1Y1/BOT_I\n\
         W 1 1 X1Y1/BOT_PCLK\n\
         B 0 0 900 VCC VCC V=0\n\
         B 0 0 901 GND GND G=1\n\
         B 0 0 902 GSR GSR GSRI=2\n\
         B 1 0 0 IOB IOBA I=3 O=4 OEN=5\n\
         B 1 0 288 IOLOGICO IOLOGICAO PCLK=6 FCLK=7 D0=1 RESET=1 Q0=3 Q1=5\n\
         B 1 0 289 IOLOGICI IOLOGICAI PCLK=6 FCLK=7 D=4 RESET=1 Q2=1\n\
         B 1 0 290 IOLOGICO IOLOGICBO PCLK=6 RESET=1\n\
         B 1 0 291 IOLOGICI IOLOGICBI PCLK=6 RESET=1\n\
         B 2 0 0 IOB IOBA I=8 O=9 OEN=10\n\
         B 2 0 1 IOB IOBB\n\
         B 2 0 292 DQS DQS PCLK=11 RESET=1 HOLD=1\n\
         B 3 1 0 IOB IOBA O=12\n\
         B 3 1 292 DQS DQS PCLK=13 RESET=1 HOLD=1\n\
         B 0 1 0 LUT4 LUT0 I0=14 F=15\n\
         B 1 1 0 IOB IOBA I=16\n\
         B 1 1 288 IOLOGICO IOLOGICAO PCLK=17 D0=1 RESET=1 Q0=16\n\
         P 0 2 0 0 GSRI VCC\n\
         P 1 6 0 0 DQ_PCLK VSS\n\
         P 1 11 0 0 DQS5_PCLK VSS\n\
         P 1 13 0 0 DQS6_PCLK VSS\n\
         P 1 14 0 0 LUT_I0 VSS\n\
         P 1 17 0 0 BOT_PCLK VSS\n\
         P 1 3 0 0 DQ_I VSS\n\
         P 1 5 0 0 DQ_OEN VSS\n\
         PIN G5 1 0 IOBA\n\
         PIN G2 2 0 IOBA\n\
         PIN G3 2 0 IOBB\n\
         PIN J5 3 1 IOBA\n\
         PIN B1 1 1 IOBA\n",
    )
    .unwrap();
    let g5 = db.pin_bel("G5").unwrap();
    let g2 = db.pin_bel("G2").unwrap();
    let j5 = db.pin_bel("J5").unwrap();
    db.dqs_groups
        .insert(5, siloom_physdb::TileCoord { x: 2, y: 0 });
    db.dqs_groups
        .insert(6, siloom_physdb::TileCoord { x: 3, y: 1 });
    db.dqs_pads.insert(g5, (5, false));
    db.dqs_pads.insert(g2, (5, true));
    db.dqs_pads.insert(j5, (6, true));
    db.bottom_io_tiles
        .insert(siloom_physdb::TileCoord { x: 1, y: 1 });

    // 2. Nonexistent differential N pin must fail closed.
    {
        let mut nl = Netlist::new("top");
        let n_o = nl.add_net("o");
        nl.top_ports.push(siloom_ir::TopPort {
            name: "o".into(),
            dir: PortDir::Output,
            bits: vec![Signal::Net(n_o)],
            range: Default::default(),
        });
        let ob = nl.add_cell("ob", "OBUF");
        nl.connect_signal(
            ob,
            "I",
            PortDir::Input,
            Signal::Const(siloom_ir::ConstBit::Zero),
        )
        .unwrap();
        nl.connect(ob, "O", PortDir::Output, n_o).unwrap();
        let cst = GowinCst::parse("IO_LOC \"o\" G2,NOT_A_PIN;\n").unwrap();
        let err = GowinPacker {
            device: &db,
            cst: &cst,
        }
        .pack(&nl, &db)
        .unwrap_err();
        assert!(
            err.to_string().contains("NOT_A_PIN"),
            "unexpected err: {err}"
        );
    }

    // 3. Mismatched differential mate (G2,G5) must fail closed.
    {
        let mut nl = Netlist::new("top");
        let n_o = nl.add_net("o");
        nl.top_ports.push(siloom_ir::TopPort {
            name: "o".into(),
            dir: PortDir::Output,
            bits: vec![Signal::Net(n_o)],
            range: Default::default(),
        });
        let ob = nl.add_cell("ob", "OBUF");
        nl.connect_signal(
            ob,
            "I",
            PortDir::Input,
            Signal::Const(siloom_ir::ConstBit::Zero),
        )
        .unwrap();
        nl.connect(ob, "O", PortDir::Output, n_o).unwrap();
        let cst = GowinCst::parse("IO_LOC \"o\" G2,G5;\n").unwrap();
        let err = GowinPacker {
            device: &db,
            cst: &cst,
        }
        .pack(&nl, &db)
        .unwrap_err();
        assert!(
            err.to_string().contains("IOBA/IOBB"),
            "unexpected err: {err}"
        );
    }

    // 4. Non-strobe DQ5 pad (G5) driving DQS.DQSIN must fail closed.
    {
        let mut nl = Netlist::new("top");
        let n_pad = nl.add_net("dqs_pad");
        let n_in = nl.add_net("dqs_in");
        nl.top_ports.push(siloom_ir::TopPort {
            name: "dqs_pad".into(),
            dir: PortDir::Input,
            bits: vec![Signal::Net(n_pad)],
            range: Default::default(),
        });
        let ib = nl.add_cell("ib", "IBUF");
        nl.connect(ib, "I", PortDir::Input, n_pad).unwrap();
        nl.connect(ib, "O", PortDir::Output, n_in).unwrap();
        let n_fclk = nl.add_net("fclk");
        let dqs = nl.add_cell("u_dqs", "DQS");
        nl.cells[dqs].params.insert("DQS_MODE".into(), "X4".into());
        nl.connect(dqs, "FCLK", PortDir::Input, n_fclk).unwrap();
        nl.connect(dqs, "DQSIN", PortDir::Input, n_in).unwrap();
        nl.connect_signal(
            dqs,
            "PCLK",
            PortDir::Input,
            Signal::Const(siloom_ir::ConstBit::Zero),
        )
        .unwrap();
        nl.connect_signal(
            dqs,
            "RESET",
            PortDir::Input,
            Signal::Const(siloom_ir::ConstBit::Zero),
        )
        .unwrap();
        let cst = GowinCst::parse("IO_LOC \"dqs_pad\" G5;\n").unwrap();
        let err = GowinPacker {
            device: &db,
            cst: &cst,
        }
        .pack(&nl, &db)
        .unwrap_err();
        assert!(
            err.to_string().contains("not a DQS5 strobe pad"),
            "unexpected err: {err}"
        );
    }

    // 5. Cross-lane DQS (J5 = DQS6 feeding lane-5 IDES8_MEM on G5 = DQ5) must fail closed.
    {
        let mut nl = Netlist::new("top");
        let n_dqs_pad = nl.add_net("dqs6");
        let n_dqs_in = nl.add_net("dqs6_in");
        let n_dq_pad = nl.add_net("dq5");
        let n_dq_in = nl.add_net("dq5_in");
        let n_dqsr = nl.add_net("dqsr6");
        nl.top_ports.push(siloom_ir::TopPort {
            name: "dqs6".into(),
            dir: PortDir::Input,
            bits: vec![Signal::Net(n_dqs_pad)],
            range: Default::default(),
        });
        nl.top_ports.push(siloom_ir::TopPort {
            name: "dq5".into(),
            dir: PortDir::Input,
            bits: vec![Signal::Net(n_dq_pad)],
            range: Default::default(),
        });
        let ib_dqs = nl.add_cell("ib_dqs", "IBUF");
        nl.connect(ib_dqs, "I", PortDir::Input, n_dqs_pad).unwrap();
        nl.connect(ib_dqs, "O", PortDir::Output, n_dqs_in).unwrap();
        let n_fclk = nl.add_net("fclk");
        let dll = nl.add_cell("u_dll", "DLL");
        let mut steps = Vec::new();
        for bit in 0..8usize {
            let s = nl.add_net(format!("step{bit}"));
            nl.connect(dll, &format!("STEP{bit}"), PortDir::Output, s)
                .unwrap();
            steps.push(s);
        }
        let dqs = nl.add_cell("u_dqs6", "DQS");
        nl.cells[dqs].params.insert("DQS_MODE".into(), "X4".into());
        nl.connect(dqs, "FCLK", PortDir::Input, n_fclk).unwrap();
        nl.connect(dqs, "DQSIN", PortDir::Input, n_dqs_in).unwrap();
        nl.connect(dqs, "DQSR90", PortDir::Output, n_dqsr).unwrap();
        for (bit, &s) in steps.iter().enumerate() {
            nl.connect(dqs, &format!("DLLSTEP{bit}"), PortDir::Input, s)
                .unwrap();
        }
        nl.connect_signal(
            dqs,
            "PCLK",
            PortDir::Input,
            Signal::Const(siloom_ir::ConstBit::Zero),
        )
        .unwrap();
        nl.connect_signal(
            dqs,
            "RESET",
            PortDir::Input,
            Signal::Const(siloom_ir::ConstBit::Zero),
        )
        .unwrap();
        let ib_dq = nl.add_cell("ib_dq", "IBUF");
        nl.connect(ib_dq, "I", PortDir::Input, n_dq_pad).unwrap();
        nl.connect(ib_dq, "O", PortDir::Output, n_dq_in).unwrap();
        let ides = nl.add_cell("u_ides5", "IDES8_MEM");
        nl.connect(ides, "D", PortDir::Input, n_dq_in).unwrap();
        nl.connect(ides, "FCLK", PortDir::Input, n_fclk).unwrap();
        nl.connect(ides, "ICLK", PortDir::Input, n_dqsr).unwrap();
        nl.connect_signal(
            ides,
            "PCLK",
            PortDir::Input,
            Signal::Const(siloom_ir::ConstBit::Zero),
        )
        .unwrap();
        nl.connect_signal(
            ides,
            "RESET",
            PortDir::Input,
            Signal::Const(siloom_ir::ConstBit::Zero),
        )
        .unwrap();
        let cst = GowinCst::parse("IO_LOC \"dqs6\" J5;\nIO_LOC \"dq5\" G5;\n").unwrap();
        let err = GowinPacker {
            device: &db,
            cst: &cst,
        }
        .pack(&nl, &db)
        .unwrap_err();
        assert!(
            err.to_string().contains("cross-lane DQS"),
            "unexpected err: {err}"
        );
    }

    // 6. Inverting OSER8.Q1 -> LUT1(INIT="01") -> IOBUF.OEN must fail closed.
    {
        let mut nl = Netlist::new("top");
        let n_dq = nl.add_net("dq");
        let n_q0 = nl.add_net("q0");
        let n_q1 = nl.add_net("q1");
        let n_oen = nl.add_net("oen");
        nl.top_ports.push(siloom_ir::TopPort {
            name: "dq".into(),
            dir: PortDir::Inout,
            bits: vec![Signal::Net(n_dq)],
            range: Default::default(),
        });
        let iob = nl.add_cell("iob", "IOBUF");
        nl.connect(iob, "IO", PortDir::Inout, n_dq).unwrap();
        nl.connect(iob, "I", PortDir::Input, n_q0).unwrap();
        nl.connect(iob, "OEN", PortDir::Input, n_oen).unwrap();
        let inv = nl.add_cell("inv_oen", "LUT1");
        nl.cells[inv].params.insert("INIT".into(), "01".into());
        nl.connect(inv, "I0", PortDir::Input, n_q1).unwrap();
        nl.connect(inv, "F", PortDir::Output, n_oen).unwrap();
        let n_fclk = nl.add_net("fclk");
        let oser = nl.add_cell("u_oser", "OSER8");
        nl.connect(oser, "FCLK", PortDir::Input, n_fclk).unwrap();
        nl.connect(oser, "Q0", PortDir::Output, n_q0).unwrap();
        nl.connect(oser, "Q1", PortDir::Output, n_q1).unwrap();
        nl.connect_signal(
            oser,
            "PCLK",
            PortDir::Input,
            Signal::Const(siloom_ir::ConstBit::Zero),
        )
        .unwrap();
        let cst = GowinCst::parse("IO_LOC \"dq\" G5;\n").unwrap();
        let err = GowinPacker {
            device: &db,
            cst: &cst,
        }
        .pack(&nl, &db)
        .unwrap_err();
        assert!(
            err.to_string().contains("polarity-inverting"),
            "unexpected err: {err}"
        );
    }

    // 7. Unresolved INS_LOC (nonexistent cell) must fail closed.
    {
        let nl = Netlist::new("top");
        let cst = GowinCst::parse("INS_LOC \"no.such.cell\" R999C999;\n").unwrap();
        let err = GowinPacker {
            device: &db,
            cst: &cst,
        }
        .pack(&nl, &db)
        .unwrap_err();
        assert!(
            err.to_string().contains("matched no cell"),
            "unexpected err: {err}"
        );
    }

    // 8. INS_LOC PLL_L[0] applied to a LUT4 must fail closed.
    {
        let mut nl = Netlist::new("top");
        let lut = nl.add_cell("my_lut", "LUT1");
        nl.cells[lut].params.insert("INIT".into(), "10".into());
        nl.connect_signal(
            lut,
            "I0",
            PortDir::Input,
            Signal::Const(siloom_ir::ConstBit::Zero),
        )
        .unwrap();
        let cst = GowinCst::parse("INS_LOC \"my_lut\" PLL_L[0];\n").unwrap();
        let err = GowinPacker {
            device: &db,
            cst: &cst,
        }
        .pack(&nl, &db)
        .unwrap_err();
        assert!(
            err.to_string().contains("cannot be placed at `PLL_L[0]`"),
            "unexpected err: {err}"
        );
    }

    // 9. GW1N bottom-edge OSER8 on a bottom_io strap tile must fail closed.
    {
        let mut nl = Netlist::new("top");
        let n_o = nl.add_net("o");
        let n_q0 = nl.add_net("q0");
        nl.top_ports.push(siloom_ir::TopPort {
            name: "o".into(),
            dir: PortDir::Output,
            bits: vec![Signal::Net(n_o)],
            range: Default::default(),
        });
        let ob = nl.add_cell("ob", "OBUF");
        nl.connect(ob, "I", PortDir::Input, n_q0).unwrap();
        nl.connect(ob, "O", PortDir::Output, n_o).unwrap();
        let n_fclk = nl.add_net("fclk");
        let oser = nl.add_cell("u_oser_bot", "OSER8");
        nl.connect(oser, "FCLK", PortDir::Input, n_fclk).unwrap();
        nl.connect(oser, "Q0", PortDir::Output, n_q0).unwrap();
        nl.connect_signal(
            oser,
            "PCLK",
            PortDir::Input,
            Signal::Const(siloom_ir::ConstBit::Zero),
        )
        .unwrap();
        let cst = GowinCst::parse("IO_LOC \"o\" B1;\n").unwrap();
        let err = GowinPacker {
            device: &db,
            cst: &cst,
        }
        .pack(&nl, &db)
        .unwrap_err();
        assert!(
            err.to_string().contains("BOTTOM_IO_PORT"),
            "unexpected err: {err}"
        );
    }
}

#[test]
fn ddr3_phy_adversarial_fixes_timing_dll_dqs_orphan_lut_lvds_and_ins_loc() {
    use siloom_physdb::Arch;
    let arch = GowinArch::default();
    let push_top_port = |nl: &mut Netlist, name: &str, dir: PortDir, net: siloom_ir::NetId| {
        nl.top_ports.push(siloom_ir::TopPort {
            name: name.into(),
            dir,
            bits: vec![siloom_ir::Signal::Net(net)],
            range: Default::default(),
        });
    };

    // 1. STA timing endpoints include IOLOGIC, DLL, and DQS.
    let mut ep_nl = Netlist::new("ep_check");
    for kind in ["OSER8", "IDES8", "OSER8_MEM", "IDES8_MEM", "DLL", "DQS"] {
        let cid = ep_nl.add_cell(format!("u_{kind}"), kind);
        assert!(
            arch.cell_role(&ep_nl, &ep_nl.cells[cid]).is_endpoint(),
            "{kind} must be a timing endpoint"
        );
    }

    // 2. DLL corner locking, DLL_CLKSEL emission, invalid CODESCAL, and cross-corner rejection.
    let mut db_2corner = GowinDevice::from_gwdb(
        "DEVICE GW2A-18C GW2A-LV18PG256C8/I7 PBGA256 C8/I7 6 6 20 14 2\n\
         W 0 0 X0Y0/CLK0\nW 0 0 X0Y0/F0\nW 0 0 X0Y0/LSR0\n\
         W 5 5 X5Y5/CLK0\nW 5 5 X5Y5/F0\nW 5 5 X5Y5/LSR0\n\
         W 0 1 X0Y1/PCLK\nW 0 1 X0Y1/PAD_S0\nW 0 1 X0Y1/O_S0\n\
         W 5 4 X5Y4/PCLK\nW 5 4 X5Y4/PAD_S1\nW 5 4 X5Y4/O_S1\n\
         W 2 2 X2Y2/A0\nW 2 2 X2Y2/F0\nW 2 2 X2Y2/A1\nW 2 2 X2Y2/F1\n\
         W 1 1 X1Y1/I0\nW 1 1 X1Y1/F0\nW 1 1 X1Y1/I1\nW 1 1 X1Y1/F1\n\
         B 0 0 293 DLL DLL CLKIN=0 STEP0=1 RESET=2\n\
         B 5 5 293 DLL DLL CLKIN=3 STEP0=4 RESET=5\n\
         B 0 1 292 DQS DQS PCLK=6\n\
         B 0 1 0 IOB IOBA O=8\n\
         B 0 1 1 IOB IOBB O=8\n\
         B 5 4 292 DQS DQS PCLK=9\n\
         B 5 4 0 IOB IOBA O=11\n\
         B 5 4 1 IOB IOBB O=11\n\
         B 2 2 0 LUT4 LUT0 I0=12 F=13\n\
         B 2 2 1 LUT4 LUT1 I0=14 F=15\n\
         B 1 1 0 LUT4 LUT0 I0=16 F=17\n\
         B 1 1 1 LUT4 LUT1 I0=18 F=19\n\
         B 0 0 900 VCC VCC V=0\n\
         B 0 0 901 GND GND G=2\n\
         P 0 1 0 0 F0 CLK0\n\
         P 3 4 5 5 F0 CLK0\n\
         PIN A1 0 1 IOBA\nPIN A2 0 1 IOBB\nPIN B1 5 4 IOBA\nPIN B2 5 4 IOBB\n",
    )
    .unwrap();
    db_2corner
        .dqs_groups
        .insert(0, siloom_physdb::TileCoord { x: 0, y: 1 });
    db_2corner
        .dqs_groups
        .insert(1, siloom_physdb::TileCoord { x: 5, y: 4 });
    db_2corner.dqs_pads.insert(BelId(3), (0, true));
    db_2corner.dqs_pads.insert(BelId(6), (1, true));

    // Cross-corner DLL -> 2 DQS lanes belonging to opposite corners must fail closed.
    {
        let mut nl = Netlist::new("cross_corner_dll");
        let n_clk = nl.add_net("clk");
        let n_fclk = nl.add_net("fclk");
        let n_p0 = nl.add_net("p0");
        let n_p1 = nl.add_net("p1");
        let n_o0 = nl.add_net("o0");
        let n_o1 = nl.add_net("o1");
        push_top_port(&mut nl, "p0", PortDir::Input, n_p0);
        push_top_port(&mut nl, "p1", PortDir::Input, n_p1);
        let ib0 = nl.add_cell("ib0", "IBUF");
        nl.connect(ib0, "I", PortDir::Input, n_p0).unwrap();
        nl.connect(ib0, "O", PortDir::Output, n_o0).unwrap();
        let ib1 = nl.add_cell("ib1", "IBUF");
        nl.connect(ib1, "I", PortDir::Input, n_p1).unwrap();
        nl.connect(ib1, "O", PortDir::Output, n_o1).unwrap();
        let dll = nl.add_cell("u_dll", "DLL");
        nl.connect(dll, "CLKIN", PortDir::Input, n_clk).unwrap();
        let mut steps = Vec::new();
        for bit in 0..8usize {
            let s = nl.add_net(format!("step{bit}"));
            nl.connect(dll, &format!("STEP{bit}"), PortDir::Output, s)
                .unwrap();
            steps.push(s);
        }
        for (name, o) in [("dqs0", n_o0), ("dqs1", n_o1)] {
            let dqs = nl.add_cell(name, "DQS");
            nl.cells[dqs].params.insert("DQS_MODE".into(), "X4".into());
            nl.connect(dqs, "FCLK", PortDir::Input, n_fclk).unwrap();
            nl.connect(dqs, "DQSIN", PortDir::Input, o).unwrap();
            for (bit, &s) in steps.iter().enumerate() {
                nl.connect(dqs, &format!("DLLSTEP{bit}"), PortDir::Input, s)
                    .unwrap();
            }
            nl.connect(dqs, "PCLK", PortDir::Input, n_clk).unwrap();
        }
        let cst = GowinCst::parse("IO_LOC \"p0\" A1;\nIO_LOC \"p1\" B1;\n").unwrap();
        let err = GowinPacker {
            device: &db_2corner,
            cst: &cst,
        }
        .pack(&nl, &db_2corner)
        .unwrap_err();
        assert!(
            err.to_string().contains("different DLL corners"),
            "unexpected err: {err}"
        );
    }

    // Non-SYSCLK DLL_CLKSEL must fail closed.
    {
        let mut nl = Netlist::new("bad_dll_clksel");
        let dll = nl.add_cell("u_dll", "DLL");
        nl.cells[dll]
            .attrs
            .insert("DLL_CLKSEL".into(), "HECLK0".into());
        let cst = GowinCst::default();
        let err = GowinPacker {
            device: &db_2corner,
            cst: &cst,
        }
        .pack(&nl, &db_2corner)
        .unwrap_err();
        assert!(
            err.to_string().contains("DLL_CLKSEL"),
            "unexpected err: {err}"
        );
    }

    // Invalid DLL CODESCAL and non-zero DQS RD_PNTR / FIFO_MODE_SEL must fail closed.
    {
        let mut nl = Netlist::new("bad_dll_codescal");
        let dll = nl.add_cell("u_dll", "DLL");
        nl.cells[dll].params.insert("CODESCAL".into(), "999".into());
        let cst = GowinCst::default();
        let err = GowinPacker {
            device: &db_2corner,
            cst: &cst,
        }
        .pack(&nl, &db_2corner)
        .unwrap_err();
        assert!(
            err.to_string().contains("CODESCAL"),
            "unexpected err: {err}"
        );
    }
    {
        let mut nl = Netlist::new("bad_dqs_rd_pntr");
        let n_p0 = nl.add_net("p0");
        let n_o0 = nl.add_net("o0");
        push_top_port(&mut nl, "p0", PortDir::Input, n_p0);
        let ib0 = nl.add_cell("ib0", "IBUF");
        nl.connect(ib0, "I", PortDir::Input, n_p0).unwrap();
        nl.connect(ib0, "O", PortDir::Output, n_o0).unwrap();
        let dqs = nl.add_cell("u_dqs", "DQS");
        nl.cells[dqs].params.insert("DQS_MODE".into(), "X4".into());
        nl.cells[dqs].params.insert("RD_PNTR".into(), "001".into());
        nl.connect(dqs, "DQSIN", PortDir::Input, n_o0).unwrap();
        let cst = GowinCst::parse("IO_LOC \"p0\" A1;\n").unwrap();
        let err = GowinPacker {
            device: &db_2corner,
            cst: &cst,
        }
        .pack(&nl, &db_2corner)
        .unwrap_err();
        assert!(err.to_string().contains("RD_PNTR"), "unexpected err: {err}");
    }

    // 3. INS_LOC R<r>C<c>[slice][AB] targets exact LUT BEL; bare R<r>C<c> on multi-LUT tile fails closed.
    {
        let mut nl = Netlist::new("ins_loc_slice");
        let n_a = nl.add_net("a");
        let n_b = nl.add_net("b");
        let lut = nl.add_cell("u_lut", "LUT1");
        nl.cells[lut].params.insert("INIT".into(), "10".into());
        nl.connect(lut, "I0", PortDir::Input, n_a).unwrap();
        nl.connect(lut, "F", PortDir::Output, n_b).unwrap();

        let cst_exact = GowinCst::parse("INS_LOC \"u_lut\" R3C3[0][B];\n").unwrap();
        let packed = GowinPacker {
            device: &db_2corner,
            cst: &cst_exact,
        }
        .pack(&nl, &db_2corner)
        .expect("exact slice INS_LOC should succeed");
        let lut_id = packed
            .netlist
            .cells
            .iter()
            .find(|c| c.hier_name == "u_lut")
            .unwrap()
            .id;
        assert_eq!(db_2corner.bel_name(packed.fixed_bels[&lut_id]), "LUT1");

        let cst_ambig = GowinCst::parse("INS_LOC \"u_lut\" R3C3;\n").unwrap();
        assert!(
            GowinPacker {
                device: &db_2corner,
                cst: &cst_ambig,
            }
            .pack(&nl, &db_2corner)
            .is_err(),
            "ambiguous bare R3C3 on 2-LUT tile must fail closed"
        );
    }

    // 4. LVDS25 IO_PORT selects TLVDS_OBUF (not ELVDS_OBUF), and explicit TLVDS_OBUF packs cleanly.
    {
        let mut nl = Netlist::new("lvds_diff");
        let n_i = nl.add_net("i");
        let n_o = nl.add_net("lvds_o");
        push_top_port(&mut nl, "lvds_o", PortDir::Output, n_o);
        let ob = nl.add_cell("u_ob", "OBUF");
        nl.connect(ob, "I", PortDir::Input, n_i).unwrap();
        nl.connect(ob, "O", PortDir::Output, n_o).unwrap();
        let cst = GowinCst::parse(
            "IO_LOC \"lvds_o\" A1,A2;\n\
             IO_PORT \"lvds_o\" IO_TYPE=LVDS25;\n",
        )
        .unwrap();
        let packed = GowinPacker {
            device: &db_2corner,
            cst: &cst,
        }
        .pack(&nl, &db_2corner)
        .expect("LVDS25 diff OBUF");
        let p_cell = packed
            .netlist
            .cells
            .iter()
            .find(|c| c.hier_name == "u_ob")
            .unwrap();
        assert_eq!(
            p_cell.params.get("DIFF_TYPE").map(String::as_str),
            Some("TLVDS_OBUF")
        );
    }
    {
        let mut nl = Netlist::new("explicit_tlvds_obuf");
        let n_i = nl.add_net("i");
        let n_p = nl.add_net("tx_p");
        let n_n = nl.add_net("tx_n");
        push_top_port(&mut nl, "tx_p", PortDir::Output, n_p);
        push_top_port(&mut nl, "tx_n", PortDir::Output, n_n);
        let ob = nl.add_cell("u_tlvds", "TLVDS_OBUF");
        nl.connect(ob, "I", PortDir::Input, n_i).unwrap();
        nl.connect(ob, "O", PortDir::Output, n_p).unwrap();
        nl.connect(ob, "OB", PortDir::Output, n_n).unwrap();
        let cst = GowinCst::parse("IO_LOC \"tx_p\" A1;\nIO_LOC \"tx_n\" A2;\n").unwrap();
        let packed = GowinPacker {
            device: &db_2corner,
            cst: &cst,
        }
        .pack(&nl, &db_2corner)
        .expect("explicit TLVDS_OBUF");
        let p_cell = packed
            .netlist
            .cells
            .iter()
            .find(|c| c.hier_name == "u_tlvds")
            .unwrap();
        assert_eq!(packed.netlist.interner.resolve(p_cell.kind), "OBUF");
        assert_eq!(
            p_cell.params.get("DIFF_TYPE").map(String::as_str),
            Some("TLVDS_OBUF")
        );
    }

    // 5. Absorbed Q1 -> identity-LUT -> IOB.OEN removes the orphan LUT cell from packed netlist.
    {
        let mut db_iol = GowinDevice::from_gwdb(
            "DEVICE GW2A-18C GW2A-LV18PG256C8/I7 PBGA256 C8/I7 2 2 10 8 1\n\
             W 1 0 X1Y0/PCLK\nW 1 0 X1Y0/FCLK\nW 1 0 X1Y0/HCLK0\nW 1 0 X1Y0/D0\n\
             W 1 0 X1Y0/Q0\nW 1 0 X1Y0/Q1\nW 1 0 X1Y0/RST\nW 1 1 X1Y1/I0\nW 1 1 X1Y1/F0\nW 0 0 X0Y0/VCC\n\
             B 1 0 0 IOB IOBA I=4 OEN=5\n\
             B 1 0 288 IOLOGICO IOLOGICAO PCLK=0 FCLK=1 D0=3 Q0=4 Q1=5 RESET=6\n\
             B 1 0 290 IOLOGICO IOLOGICBO PCLK=0 FCLK=1 RESET=6\n\
             B 1 1 0 LUT4 LUT0 I0=7 F=8\n\
             B 0 0 900 VCC VCC V=9\n\
             B 0 0 901 GND GND G=6\n\
             B 0 0 902 GSR GSR GSRI=9\n\
             B 0 0 274 OSC OSC OSCOUT=0\n\
             P 2 1 1 0 FCLKA HCLK_OUT0\n\
             PIN A1 1 0 IOBA\n",
        )
        .unwrap();
        db_iol.dqs_groups.clear();
        let mut nl = Netlist::new("orphan_oen_lut");
        let n_pad = nl.add_net("pad");
        let n_q0 = nl.add_net("q0");
        let n_q1 = nl.add_net("q1");
        let n_oen = nl.add_net("oen");
        let n_pclk = nl.add_net("pclk");
        let n_fclk = nl.add_net("fclk");
        let n_d0 = nl.add_net("d0");
        push_top_port(&mut nl, "pad", PortDir::Output, n_pad);
        let tbuf = nl.add_cell("u_tb", "TBUF");
        nl.connect(tbuf, "I", PortDir::Input, n_q0).unwrap();
        nl.connect(tbuf, "OEN", PortDir::Input, n_oen).unwrap();
        nl.connect(tbuf, "O", PortDir::Output, n_pad).unwrap();
        let id_lut = nl.add_cell("u_oen_buf", "LUT1");
        nl.cells[id_lut].params.insert("INIT".into(), "10".into());
        nl.connect(id_lut, "I0", PortDir::Input, n_q1).unwrap();
        nl.connect(id_lut, "F", PortDir::Output, n_oen).unwrap();
        let oser = nl.add_cell("u_oser", "OSER8");
        nl.connect(oser, "D0", PortDir::Input, n_d0).unwrap();
        nl.connect(oser, "PCLK", PortDir::Input, n_pclk).unwrap();
        nl.connect(oser, "FCLK", PortDir::Input, n_fclk).unwrap();
        nl.connect(oser, "Q0", PortDir::Output, n_q0).unwrap();
        nl.connect(oser, "Q1", PortDir::Output, n_q1).unwrap();
        let cst = GowinCst::parse("IO_LOC \"pad\" A1;\n").unwrap();
        let packed = GowinPacker {
            device: &db_iol,
            cst: &cst,
        }
        .pack(&nl, &db_iol)
        .expect("pack with identity OEN buffer");
        assert!(
            !packed
                .netlist
                .cells
                .iter()
                .any(|c| c.hier_name == "u_oen_buf"),
            "absorbed identity-buffer LUT must be compacted out of packed netlist"
        );

        // Locking u_oen_buf with INS_LOC must prevent silent deletion (fail closed).
        let cst_locked =
            GowinCst::parse("IO_LOC \"pad\" A1;\nINS_LOC \"u_oen_buf\" R2C2[0][A];\n").unwrap();
        let err = GowinPacker {
            device: &db_iol,
            cst: &cst_locked,
        }
        .pack(&nl, &db_iol)
        .unwrap_err();
        assert!(
            err.to_string().contains("INS_LOC"),
            "locked OEN LUT must not be silently absorbed: {err}"
        );
    }

    // 6. Explicit TLVDS_OBUF with extra fabric fanout on OB must fail closed;
    //    SV elaboration with frontend OBUF wrappers unwraps cleanly.
    {
        let mut nl = Netlist::new("bad_tlvds_n_fanout");
        let n_i = nl.add_net("i");
        let n_p = nl.add_net("tx_p");
        let n_n = nl.add_net("tx_n");
        let n_f = nl.add_net("f");
        push_top_port(&mut nl, "tx_p", PortDir::Output, n_p);
        push_top_port(&mut nl, "tx_n", PortDir::Output, n_n);
        let ob = nl.add_cell("u_tlvds", "TLVDS_OBUF");
        nl.connect(ob, "I", PortDir::Input, n_i).unwrap();
        nl.connect(ob, "O", PortDir::Output, n_p).unwrap();
        nl.connect(ob, "OB", PortDir::Output, n_n).unwrap();
        let spy = nl.add_cell("spy", "LUT1");
        nl.cells[spy].params.insert("INIT".into(), "10".into());
        nl.connect(spy, "I0", PortDir::Input, n_n).unwrap();
        nl.connect(spy, "F", PortDir::Output, n_f).unwrap();
        let cst = GowinCst::parse("IO_LOC \"tx_p\" A1,A2;\n").unwrap();
        let err = GowinPacker {
            device: &db_2corner,
            cst: &cst,
        }
        .pack(&nl, &db_2corner)
        .unwrap_err();
        assert!(
            err.to_string().contains("negative pad net"),
            "unexpected err: {err}"
        );
    }
    // Positive SV-to-pack test for explicit TLVDS_OBUF (unwraps frontend OBUF wrappers).
    {
        let sv = r#"
            module tlvds_top (input wire d_in, output wire tx_p, output wire tx_n);
                TLVDS_OBUF u_tx (.I(d_in), .O(tx_p), .OB(tx_n));
            endmodule
        "#;
        let opts = siloom_frontend::FrontendOptions {
            top: Some("tlvds_top".into()),
            lib: crate::gowin_tech_library(),
            io_buffers: Some(("IBUF".into(), "OBUF".into())),
            iobuf_kind: Some("IOBUF".into()),
            black_box_stubs: crate::gowin_primitive_stub_list()
                .iter()
                .map(|&(n, s)| (n.to_owned(), s.to_owned()))
                .collect(),
            explicit_io_pad_ports: crate::gowin_explicit_io_pad_ports(),
            single_unit: true,
            ..Default::default()
        };
        let nl = siloom_frontend::elaborate_sv_source("tlvds_top.sv", sv, &opts)
            .expect("elaborate explicit TLVDS_OBUF SV");
        let cst =
            GowinCst::parse("IO_LOC \"d_in\" B1;\nIO_LOC \"tx_p\" A1;\nIO_LOC \"tx_n\" A2;\n")
                .unwrap();
        let packed = GowinPacker {
            device: &db_2corner,
            cst: &cst,
        }
        .pack(&nl, &db_2corner)
        .expect("pack explicit TLVDS_OBUF elaborated from SV");
        let p_cell = packed
            .netlist
            .cells
            .iter()
            .find(|c| c.hier_name.ends_with("u_tx"))
            .expect("u_tx cell");
        assert_eq!(packed.netlist.interner.resolve(p_cell.kind), "OBUF");
        assert_eq!(
            p_cell.params.get("DIFF_TYPE").map(String::as_str),
            Some("TLVDS_OBUF")
        );
        assert!(
            packed
                .netlist
                .cells
                .iter()
                .any(|c| c.hier_name.ends_with("u_tx$diff_n")),
            "expected companion N cell for explicit TLVDS_OBUF"
        );
    }

    // 7. Non-GW2A IOLOGIC BEL exposing DAADJ0/DAADJ1 gets tied to $PACKER_GND / $PACKER_VCC.
    {
        let db_daadj = GowinDevice::from_gwdb(
            "DEVICE GW1N-9C GW1NR-LV9QN88PC6/I5 QN88P C6/I5 2 2 10 7 1\n\
             W 1 0 X1Y0/PCLK\nW 1 0 X1Y0/FCLK\nW 1 0 X1Y0/HCLK0\nW 1 0 X1Y0/D0\n\
             W 1 0 X1Y0/Q0\nW 1 0 X1Y0/RST\nW 1 0 X1Y0/DA0\nW 1 0 X1Y0/DA1\nW 0 0 X0Y0/VCC\nW 0 0 X0Y0/GND\n\
             B 1 0 0 IOB IOBA I=4\n\
             B 1 0 288 IOLOGICO IOLOGICAO PCLK=0 FCLK=1 D0=3 Q0=4 RESET=5 DAADJ0=6 DAADJ1=7\n\
             B 1 0 290 IOLOGICO IOLOGICBO PCLK=0 FCLK=1 RESET=5\n\
             B 0 0 900 VCC VCC V=8\n\
             B 0 0 901 GND GND G=9\n\
             B 0 0 902 GSR GSR GSRI=8\n\
             B 0 0 274 OSC OSC OSCOUT=0\n\
             P 2 1 1 0 FCLKA HCLK_OUT0\n\
             PIN A1 1 0 IOBA\n",
        )
        .unwrap();
        let mut nl = Netlist::new("daadj_tie");
        let n_pad = nl.add_net("pad");
        let n_q0 = nl.add_net("q0");
        let n_pclk = nl.add_net("pclk");
        let n_fclk = nl.add_net("fclk");
        let n_d0 = nl.add_net("d0");
        push_top_port(&mut nl, "pad", PortDir::Output, n_pad);
        let ob = nl.add_cell("u_ob", "OBUF");
        nl.connect(ob, "I", PortDir::Input, n_q0).unwrap();
        nl.connect(ob, "O", PortDir::Output, n_pad).unwrap();
        let oser = nl.add_cell("u_oser", "OSER8");
        nl.connect(oser, "D0", PortDir::Input, n_d0).unwrap();
        nl.connect(oser, "PCLK", PortDir::Input, n_pclk).unwrap();
        nl.connect(oser, "FCLK", PortDir::Input, n_fclk).unwrap();
        nl.connect(oser, "Q0", PortDir::Output, n_q0).unwrap();
        let cst = GowinCst::parse("IO_LOC \"pad\" A1;\n").unwrap();
        let packed = GowinPacker {
            device: &db_daadj,
            cst: &cst,
        }
        .pack(&nl, &db_daadj)
        .expect("pack OSER8 with DAADJ0/DAADJ1");
        let oser_c = packed
            .netlist
            .cells
            .iter()
            .find(|c| c.hier_name == "u_oser")
            .unwrap();
        assert!(
            oser_c
                .ports
                .iter()
                .any(|p| packed.netlist.interner.resolve(p.port) == "DAADJ0"),
            "DAADJ0 must be tied on non-GW2A IOLOGIC"
        );
        assert!(
            oser_c
                .ports
                .iter()
                .any(|p| packed.netlist.interner.resolve(p.port) == "DAADJ1"),
            "DAADJ1 must be tied on non-GW2A IOLOGIC"
        );
    }
}

#[test]
fn sdpb_inputs_left_unconnected_are_tied_to_gnd() {
    let db = GowinDevice::from_gwdb(
        "DEVICE GW2A-18C P QFN88 C8/I7 2 2 4 3 0\n\
         W 0 0 X0Y0/VCC\nW 0 0 X0Y0/VSS\nW 1 1 X1Y1/CLK0\nW 1 1 X1Y1/DO0\n\
         B 0 0 900 VCC VCC V=0\n\
         B 0 0 901 GND GND G=1\n\
         B 1 1 100 BSRAM BSRAM CLK=2 DO0=3\n",
    )
    .unwrap();
    let cst = GowinCst::default();
    let mut nl = Netlist::new("sdpb_sparse");
    let clk = nl.add_net("clk");
    let q = nl.add_net("q");
    let ram = nl.add_cell("u_ram", "SDPB");
    for (k, v) in [("BIT_WIDTH_0", "8"), ("BIT_WIDTH_1", "8")] {
        nl.cells[ram].params.insert(k.into(), v.into());
    }
    nl.connect(ram, "CLKA", PortDir::Input, clk).unwrap();
    nl.connect(ram, "CLKB", PortDir::Input, clk).unwrap();
    nl.connect(ram, "DO[0]", PortDir::Output, q).unwrap();
    let packed = GowinPacker {
        device: &db,
        cst: &cst,
    }
    .pack(&nl, &db)
    .unwrap();
    let pnl = &packed.netlist;
    let gnd = pnl
        .nets
        .iter()
        .find(|n| n.hier_name == "$PACKER_GND")
        .unwrap()
        .id;
    let cell = cell_named(pnl, "u_ram");
    for pin in [
        "CEA", "RESETB", "OCE", "OCEB", "ADA0", "ADB13", "BLKSELA2", "DI7",
    ] {
        assert_eq!(pnl.port_net(cell, pin), Some(gnd), "{pin}");
    }
    assert_eq!(pnl.port_net(cell, "CLKA"), Some(clk));
}

#[test]
fn shannon_infers_mux2_lut5_from_and_or_cone() {
    // 4:1 mux lowered by AIG mapping as OR2( !s1 & mux(s0,a,b), s1 & mux(s0,c,d) ):
    // 3 LUTs -> Shannon decomposition rewrites into 2 LUT4s + 1 MUX2_LUT5.
    let mut nl = Netlist::new("shannon_mux4");
    let a = nl.add_net("a");
    let b = nl.add_net("b");
    let c = nl.add_net("c");
    let d = nl.add_net("d");
    let s0 = nl.add_net("s0");
    let s1 = nl.add_net("s1");
    let lo = nl.add_net("lo");
    let hi = nl.add_net("hi");
    let y = nl.add_net("y");

    // lo = !s1 & (s0 ? b : a) over (I0=a, I1=b, I2=s0, I3=s1)
    let mut lo_init = 0u16;
    let mut hi_init = 0u16;
    for r in 0..16u16 {
        let (va, vb, vs0, vs1) = (r & 1, (r >> 1) & 1, (r >> 2) & 1, (r >> 3) & 1);
        if vs1 == 0 && ((vs0 == 0 && va == 1) || (vs0 == 1 && vb == 1)) {
            lo_init |= 1 << r;
        }
        if vs1 == 1 && ((vs0 == 0 && va == 1) || (vs0 == 1 && vb == 1)) {
            hi_init |= 1 << r;
        }
    }
    let c_lo = nl.add_cell("u_lo", "LUT4");
    nl.cells[c_lo]
        .params
        .insert("INIT".into(), format!("{lo_init:016b}"));
    nl.connect(c_lo, "I0", PortDir::Input, a).unwrap();
    nl.connect(c_lo, "I1", PortDir::Input, b).unwrap();
    nl.connect(c_lo, "I2", PortDir::Input, s0).unwrap();
    nl.connect(c_lo, "I3", PortDir::Input, s1).unwrap();
    nl.connect(c_lo, "F", PortDir::Output, lo).unwrap();

    let c_hi = nl.add_cell("u_hi", "LUT4");
    nl.cells[c_hi]
        .params
        .insert("INIT".into(), format!("{hi_init:016b}"));
    nl.connect(c_hi, "I0", PortDir::Input, c).unwrap();
    nl.connect(c_hi, "I1", PortDir::Input, d).unwrap();
    nl.connect(c_hi, "I2", PortDir::Input, s0).unwrap();
    nl.connect(c_hi, "I3", PortDir::Input, s1).unwrap();
    nl.connect(c_hi, "F", PortDir::Output, hi).unwrap();

    let c_or = nl.add_cell("u_or", "LUT2");
    nl.cells[c_or].params.insert("INIT".into(), "1110".into());
    nl.connect(c_or, "I0", PortDir::Input, lo).unwrap();
    nl.connect(c_or, "I1", PortDir::Input, hi).unwrap();
    nl.connect(c_or, "F", PortDir::Output, y).unwrap();

    // An `INS_LOC`-locked internal LUT (`u_lo`) must block Shannon rewriting of its cone.
    let mut nl_locked = nl.clone();
    let locked_set = rustc_hash::FxHashSet::from_iter([c_lo]);
    let mut locked_claimed = locked_set.clone();
    let empty_top = rustc_hash::FxHashSet::default();
    crate::shannon::infer_shannon_wide_muxes(
        &mut nl_locked,
        &mut locked_claimed,
        &locked_set,
        &empty_top,
        false,
    )
    .unwrap();
    assert_eq!(nl_locked.cells_of_kind("MUX2_LUT5").count(), 0);

    let mut claimed = rustc_hash::FxHashSet::default();
    let empty_locked = rustc_hash::FxHashSet::default();
    crate::shannon::infer_shannon_wide_muxes(
        &mut nl,
        &mut claimed,
        &empty_locked,
        &empty_top,
        false,
    )
    .unwrap();

    let mux5 = nl.cells_of_kind("MUX2_LUT5").count();
    let luts = nl.cells_of_kind("LUT4").count();
    assert_eq!(mux5, 1, "expected 1 reconstructed MUX2_LUT5");
    assert_eq!(luts, 2, "expected 2 leaf LUT4s");
}

#[test]
fn ddr3_phy_bottom_edge_dll_iobb_direction_and_shared_wire_checks() {
    use siloom_physdb::TileCoord;

    // 6x6 mock GW2A-18C with 4 corner DLLs, 2 bottom-edge DQS lanes (left & right halves),
    // 1 left-edge DQS lane, 1 top-edge DQS lane, and an IO tile with IOLOGICAO/I/BO/BI + IOBA/B.
    let mut db = GowinDevice::from_gwdb(
        "DEVICE GW2A-18C GW2A-LV18PG256C8/I7 PBGA256 C8/I7 6 6 31 24 2\n\
         W 0 0 X0Y0/CLK0\nW 0 0 X0Y0/F0\nW 0 0 X0Y0/LSR0\n\
         W 5 0 X5Y0/CLK0\nW 5 0 X5Y0/F0\nW 5 0 X5Y0/LSR0\n\
         W 0 5 X0Y5/CLK0\nW 0 5 X0Y5/F0\nW 0 5 X0Y5/LSR0\n\
         W 5 5 X5Y5/CLK0\nW 5 5 X5Y5/F0\nW 5 5 X5Y5/LSR0\n\
         W 1 5 X1Y5/PCLK\nW 1 5 X1Y5/O0\n\
         W 4 5 X4Y5/PCLK\nW 4 5 X4Y5/O1\n\
         W 0 1 X0Y1/PCLK\nW 0 1 X0Y1/O2\n\
         W 1 0 X1Y0/PCLK\nW 1 0 X1Y0/O3\n\
         W 2 5 X2Y5/PAD_A\nW 2 5 X2Y5/I_A\nW 2 5 X2Y5/O_A\nW 2 5 X2Y5/OEN_A\n\
         W 2 5 X2Y5/PAD_B\nW 2 5 X2Y5/I_B\nW 2 5 X2Y5/O_B\n\
         W 2 5 X2Y5/FCLKA\nW 2 5 X2Y5/CLK0\nW 2 5 X2Y5/LSR0\nW 2 5 X2Y5/D0\n\
         B 0 0 293 DLL DLL CLKIN=0 STEP0=1 RESET=2\n\
         B 5 0 293 DLL DLL CLKIN=3 STEP0=4 RESET=5\n\
         B 0 5 293 DLL DLL CLKIN=6 STEP0=7 RESET=8\n\
         B 5 5 293 DLL DLL CLKIN=9 STEP0=10 RESET=11\n\
         B 1 5 292 DQS DQS PCLK=12\n\
         B 1 5 0 IOB IOBA O=13\n\
         B 4 5 292 DQS DQS PCLK=14\n\
         B 4 5 0 IOB IOBA O=15\n\
         B 0 1 292 DQS DQS PCLK=16\n\
         B 0 1 0 IOB IOBA O=17\n\
         B 1 0 292 DQS DQS PCLK=18\n\
         B 1 0 0 IOB IOBA O=19\n\
         B 2 5 0 IOB IOBA I=21 O=22 OEN=23\n\
         B 2 5 1 IOB IOBB I=25 O=26\n\
         B 2 5 288 IOLOGICO IOLOGICAO FCLK=27 PCLK=28 RESET=29 SET=29 D0=30\n\
         B 2 5 289 IOLOGICI IOLOGICAI FCLK=27 PCLK=28 RESET=29 SET=29\n\
         B 2 5 290 IOLOGICO IOLOGICBO FCLK=27 PCLK=28\n\
         B 2 5 291 IOLOGICI IOLOGICBI FCLK=27 PCLK=28\n\
         B 2 2 0 LUT4 LUT0 I0=0 F=1\n\
         B 2 2 1 LUT4 LUT1 I0=0 F=1\n\
         B 2 2 2 LUT4 LUT2 I0=0 F=1\n\
         B 2 2 3 LUT4 LUT3 I0=0 F=1\n\
         B 0 0 900 VCC VCC V=0\n\
         B 0 0 901 GND GND G=2\n\
         P 0 1 0 0 F0 CLK0\n\
         P 9 10 5 5 F0 CLK0\n\
         PIN P_BL 1 5 IOBA\nPIN P_BR 4 5 IOBA\nPIN P_L 0 1 IOBA\nPIN P_T 1 0 IOBA\n\
         PIN DQ_A 2 5 IOBA\nPIN DQ_B 2 5 IOBB\n",
    )
    .unwrap();
    db.dqs_groups.insert(0, TileCoord { x: 1, y: 5 });
    db.dqs_groups.insert(1, TileCoord { x: 4, y: 5 });
    db.dqs_groups.insert(2, TileCoord { x: 0, y: 1 });
    db.dqs_groups.insert(3, TileCoord { x: 1, y: 0 });
    // BelIds: 0..3 DLLs, 4 DQS(1,5), 5 IOB(1,5), 6 DQS(4,5), 7 IOB(4,5),
    // 8 DQS(0,1), 9 IOB(0,1), 10 DQS(1,0), 11 IOB(1,0), 12 IOBA(2,5), 13 IOBB(2,5)
    db.dqs_pads.insert(BelId(5), (0, true));
    db.dqs_pads.insert(BelId(7), (1, true));
    db.dqs_pads.insert(BelId(9), (2, true));
    db.dqs_pads.insert(BelId(11), (3, true));
    db.dqs_pads.insert(BelId(12), (0, false));

    let push_top_port = |nl: &mut Netlist, name: &str, dir: PortDir, net: NetId| {
        nl.top_ports.push(siloom_ir::TopPort {
            name: name.into(),
            dir,
            bits: vec![siloom_ir::Signal::Net(net)],
            range: Default::default(),
        });
    };

    let make_dll_dqs_nl = |pins: &[&str]| {
        let mut nl = Netlist::new("dll_dqs");
        let n_clk = nl.add_net("clk");
        let n_fclk = nl.add_net("fclk");
        let dll = nl.add_cell("u_dll", "DLL");
        nl.connect(dll, "CLKIN", PortDir::Input, n_clk).unwrap();
        let mut steps = Vec::new();
        for bit in 0..8usize {
            let s = nl.add_net(format!("step{bit}"));
            nl.connect(dll, &format!("STEP{bit}"), PortDir::Output, s)
                .unwrap();
            steps.push(s);
        }
        let mut cst_src = String::new();
        for (i, &pin) in pins.iter().enumerate() {
            let np = nl.add_net(format!("p{i}"));
            let no = nl.add_net(format!("o{i}"));
            push_top_port(&mut nl, &format!("p{i}"), PortDir::Input, np);
            let ib = nl.add_cell(format!("ib{i}"), "IBUF");
            nl.connect(ib, "I", PortDir::Input, np).unwrap();
            nl.connect(ib, "O", PortDir::Output, no).unwrap();
            let dqs = nl.add_cell(format!("dqs{i}"), "DQS");
            nl.cells[dqs].params.insert("DQS_MODE".into(), "X4".into());
            nl.connect(dqs, "FCLK", PortDir::Input, n_fclk).unwrap();
            nl.connect(dqs, "DQSIN", PortDir::Input, no).unwrap();
            nl.connect(dqs, "PCLK", PortDir::Input, n_clk).unwrap();
            for (bit, &s) in steps.iter().enumerate() {
                nl.connect(dqs, &format!("DLLSTEP{bit}"), PortDir::Input, s)
                    .unwrap();
            }
            cst_src.push_str(&format!("IO_LOC \"p{i}\" {pin};\n"));
        }
        (nl, dll, cst_src)
    };

    // 1. Two bottom-edge DQS lanes (left + right halves) lock DLL to bottom-right (5,5).
    {
        let (nl, dll, cst_src) = make_dll_dqs_nl(&["P_BL", "P_BR"]);
        let cst = GowinCst::parse(&cst_src).unwrap();
        let packed = GowinPacker {
            device: &db,
            cst: &cst,
        }
        .pack(&nl, &db)
        .unwrap();
        let dll_bel = packed.fixed_bels[&dll];
        assert_eq!(db.bel_coord(dll_bel), Some(TileCoord { x: 5, y: 5 }));
    }

    // 2. Explicit INS_LOC on bottom-right (5,5) is legal for a single left-half bottom-edge lane.
    {
        let (nl, dll, mut cst_src) = make_dll_dqs_nl(&["P_BL"]);
        cst_src.push_str("INS_LOC \"u_dll\" R6C6;\n");
        let cst = GowinCst::parse(&cst_src).unwrap();
        let packed = GowinPacker {
            device: &db,
            cst: &cst,
        }
        .pack(&nl, &db)
        .unwrap();
        assert_eq!(
            db.bel_coord(packed.fixed_bels[&dll]),
            Some(TileCoord { x: 5, y: 5 })
        );
    }

    // 3. Perpendicular edges (left + top) sharing nearest corner (0,0) must fail closed.
    {
        let (nl, _, cst_src) = make_dll_dqs_nl(&["P_L", "P_T"]);
        let cst = GowinCst::parse(&cst_src).unwrap();
        let err = GowinPacker {
            device: &db,
            cst: &cst,
        }
        .pack(&nl, &db)
        .unwrap_err();
        assert!(
            err.to_string().contains("different chip edges"),
            "unexpected err: {err}"
        );
    }

    // 4. OSER8 on IOBA + opposite-direction IBUF on IOBB succeeds; OBUF on IOBB fails closed.
    let make_oser_iobb_nl = |iobb_is_out: bool| {
        let mut nl = Netlist::new("oser_iobb");
        let n_fclk = nl.add_net("fclk");
        let n_pclk = nl.add_net("pclk");
        let n_q0 = nl.add_net("q0");
        let n_pad_a = nl.add_net("pad_a");
        let n_pad_b = nl.add_net("pad_b");
        push_top_port(&mut nl, "pad_a", PortDir::Output, n_pad_a);
        let ob_a = nl.add_cell("ob_a", "OBUF");
        nl.connect(ob_a, "I", PortDir::Input, n_q0).unwrap();
        nl.connect(ob_a, "O", PortDir::Output, n_pad_a).unwrap();
        let oser = nl.add_cell("u_oser", "OSER8");
        nl.connect(oser, "FCLK", PortDir::Input, n_fclk).unwrap();
        nl.connect(oser, "PCLK", PortDir::Input, n_pclk).unwrap();
        nl.connect(oser, "Q0", PortDir::Output, n_q0).unwrap();
        if iobb_is_out {
            push_top_port(&mut nl, "pad_b", PortDir::Output, n_pad_b);
            let n_in = nl.add_net("in_b");
            let ob_b = nl.add_cell("ob_b", "OBUF");
            nl.connect(ob_b, "I", PortDir::Input, n_in).unwrap();
            nl.connect(ob_b, "O", PortDir::Output, n_pad_b).unwrap();
        } else {
            push_top_port(&mut nl, "pad_b", PortDir::Input, n_pad_b);
            let n_out = nl.add_net("out_b");
            let ib_b = nl.add_cell("ib_b", "IBUF");
            nl.connect(ib_b, "I", PortDir::Input, n_pad_b).unwrap();
            nl.connect(ib_b, "O", PortDir::Output, n_out).unwrap();
        }
        nl
    };
    let cst_ab = GowinCst::parse("IO_LOC \"pad_a\" DQ_A;\nIO_LOC \"pad_b\" DQ_B;\n").unwrap();
    GowinPacker {
        device: &db,
        cst: &cst_ab,
    }
    .pack(&make_oser_iobb_nl(false), &db)
    .expect("OSER8 on IOBA with IBUF on IOBB must succeed");
    let err_ob = GowinPacker {
        device: &db,
        cst: &cst_ab,
    }
    .pack(&make_oser_iobb_nl(true), &db)
    .unwrap_err();
    assert!(
        err_ob
            .to_string()
            .contains("conflicts with non-differential IOBB"),
        "unexpected err: {err_ob}"
    );

    // 5. Co-located OSER8 + IDES8 with conflicting pin aliases on LSR0 (RESET vs SET) must fail closed.
    {
        let mut nl = Netlist::new("shared_lsr0_alias");
        let n_fclk = nl.add_net("fclk");
        let n_pclk = nl.add_net("pclk");
        let n_rst_a = nl.add_net("rst_a");
        let n_rst_b = nl.add_net("rst_b");
        let n_q0 = nl.add_net("q0");
        let n_o = nl.add_net("o");
        let n_pad = nl.add_net("pad_a");
        push_top_port(&mut nl, "pad_a", PortDir::Inout, n_pad);
        let iob = nl.add_cell("u_iob", "IOBUF");
        nl.connect(iob, "I", PortDir::Input, n_q0).unwrap();
        nl.connect(iob, "O", PortDir::Output, n_o).unwrap();
        nl.connect(iob, "IO", PortDir::Inout, n_pad).unwrap();
        let oser = nl.add_cell("u_oser", "OSER8");
        nl.connect(oser, "FCLK", PortDir::Input, n_fclk).unwrap();
        nl.connect(oser, "PCLK", PortDir::Input, n_pclk).unwrap();
        nl.connect(oser, "RESET", PortDir::Input, n_rst_a).unwrap();
        nl.connect(oser, "Q0", PortDir::Output, n_q0).unwrap();
        let ides = nl.add_cell("u_ides", "IDES8");
        nl.connect(ides, "FCLK", PortDir::Input, n_fclk).unwrap();
        nl.connect(ides, "PCLK", PortDir::Input, n_pclk).unwrap();
        nl.connect(ides, "SET", PortDir::Input, n_rst_b).unwrap();
        nl.connect(ides, "D", PortDir::Input, n_o).unwrap();
        let cst_a = GowinCst::parse("IO_LOC \"pad_a\" DQ_A;\n").unwrap();
        let err = GowinPacker {
            device: &db,
            cst: &cst_a,
        }
        .pack(&nl, &db)
        .unwrap_err();
        assert!(
            err.to_string().contains("share physical wire"),
            "unexpected err: {err}"
        );
    }
}

#[test]
fn dhcen_pack_route_and_emit() {
    use siloom_route::{Criticality, RouteTarget, route_once};

    let db = GowinDevice::from_gwdb(
        "DEVICE GW2A-18C P QFN88 C8/I7 3 2 12 8 6\n\
         W 0 0 X0Y0/VCC\nW 0 0 X0Y0/VSS\n\
         W 0 0 X0Y0/PLL_OUT\n\
         W 1 0 X1Y0/DHCEN_HCLK_IN0_CLKIN\nW 1 0 X1Y0/HCLK_IN0\nW 1 0 X1Y0/A2\n\
         W 2 0 X2Y0/FCLKA\nW 2 0 X2Y0/PCLK\nW 2 0 X2Y0/Q0\nW 2 0 X2Y0/PAD\n\
         W 1 1 X1Y1/I0\nW 1 1 X1Y1/F0\n\
         B 0 0 900 VCC VCC V=0\n\
         B 0 0 901 GND GND G=1\n\
         B 0 0 275 rPLL PLL CLKOUT=2\n\
         B 1 0 294 DHCEN DHCEN0 CLKIN=3 CLKOUT=4 CE=5\n\
         B 2 0 288 IOLOGICO IOLOGICAO FCLK=6 PCLK=7 Q0=8\n\
         B 2 0 290 IOLOGICO IOLOGICBO PCLK=7\n\
         B 2 0 0 IOB IOBA I=8 O=9\n\
         B 1 1 0 LUT4 LUT0 I0=10 F=11\n\
         P 2 3 0 1 HCLK_IN0 PLL_OUT\n\
         P 4 6 0 1 FCLKA HCLK_OUT0\n\
         P 11 5 0 0 A2 F0\n\
         P 0 10 0 0 I0 VCC\n\
         P 1 5 0 0 A2 VSS\n\
         P 0 7 0 0 PCLK VCC\n\
         PIN DQ_A 2 0 IOBA\n",
    )
    .unwrap();
    let arch = GowinArch::default();
    assert_eq!(arch.clock_buffer_ports("DHCEN"), Some(("CLKIN", "CLKOUT")));
    assert!(arch.bel_accepts_cell("DHCEN", "DHCEN"));
    assert!(arch.setup_time("OSER8", "D0").0 > 0);
    assert_eq!(arch.setup_time("IDES8", "D").0, 0);
    assert!(arch.setup_time("DQS", "RESET").0 > 0);

    let mut nl = Netlist::new("dhcen_test");
    let n_fclk = nl.add_net("fclk");
    let n_fclk_g = nl.add_net("fclk_g");
    let n_pclk = nl.add_net("pclk");
    let n_q0 = nl.add_net("q0");
    let n_pad = nl.add_net("pad_a");
    nl.top_ports.push(siloom_ir::TopPort {
        name: "pad_a".into(),
        dir: PortDir::Output,
        bits: vec![siloom_ir::Signal::Net(n_pad)],
        range: Default::default(),
    });
    let pll = nl.add_cell("u_pll", "rPLL");
    nl.connect(pll, "CLKOUT", PortDir::Output, n_fclk).unwrap();
    let gnd = nl.add_cell("u_gnd", "GND");
    let n_ce = nl.add_net("ce_lo");
    nl.connect(gnd, "G", PortDir::Output, n_ce).unwrap();
    let dhcen = nl.add_cell("u_dhcen", "DHCEN");
    nl.connect(dhcen, "CLKIN", PortDir::Input, n_fclk).unwrap();
    nl.connect(dhcen, "CE", PortDir::Input, n_ce).unwrap();
    nl.connect(dhcen, "CLKOUT", PortDir::Output, n_fclk_g)
        .unwrap();
    let oser = nl.add_cell("u_oser", "OSER8");
    nl.connect(oser, "FCLK", PortDir::Input, n_fclk_g).unwrap();
    nl.connect(oser, "PCLK", PortDir::Input, n_pclk).unwrap();
    nl.connect(oser, "Q0", PortDir::Output, n_q0).unwrap();
    let obuf = nl.add_cell("u_obuf", "OBUF");
    nl.connect(obuf, "I", PortDir::Input, n_q0).unwrap();
    nl.connect(obuf, "O", PortDir::Output, n_pad).unwrap();
    let pclk_v = nl.add_cell("u_pclk", "VCC");
    nl.connect(pclk_v, "V", PortDir::Output, n_pclk).unwrap();

    let cst = GowinCst::parse("IO_LOC \"pad_a\" DQ_A;\n").unwrap();
    let packed = GowinPacker {
        device: &db,
        cst: &cst,
    }
    .pack(&nl, &db)
    .unwrap();
    let dhcen_id = cell_named(&packed.netlist, "u_dhcen");
    let dhcen_bel = packed.fixed_bels[&dhcen_id];
    assert_eq!(db.bel_name(dhcen_bel), "DHCEN0");
    // Per Gowin UG286 Table 4-1, DHCEN.CE is active-low (matches HCLKCIBSTOP* directly).
    // Constant CE=0 ($PACKER_GND) must pass through uninverted without spawning an inverter LUT.
    let ce_net = packed.netlist.port_net(dhcen_id, "CE").unwrap();
    assert_eq!(packed.netlist.nets[ce_net].hier_name, "$PACKER_GND");
    assert!(
        !packed
            .netlist
            .cells
            .iter()
            .any(|c| c.hier_name.contains("dhcen_ce_inv")),
        "DHCEN.CE must not insert an inverter LUT"
    );

    let mut pr = siloom_physdb::PlacedRouted {
        cell_to_bel: packed.fixed_bels.clone(),
        ..Default::default()
    };
    for cell in &packed.netlist.cells {
        if pr.cell_to_bel.contains_key(&cell.id) {
            continue;
        }
        let kind = packed.netlist.interner.resolve(cell.kind);
        let bel = (0..db.num_bels())
            .map(|i| BelId(i as u32))
            .find(|&b| arch.bel_accepts_cell(db.bel_kind(b).unwrap_or(""), kind))
            .unwrap_or_else(|| panic!("no BEL for cell `{}` ({kind})", cell.hier_name));
        pr.cell_to_bel.insert(cell.id, bel);
    }
    route_once(
        RouteTarget::new(&db, &arch, &packed),
        &mut pr,
        Criticality::NONE,
        1,
    )
    .unwrap();
    let emitted = GowinEmitter { device: &db }
        .emit_config(
            &db,
            &siloom_physdb::LegalDesign::unchecked(packed.clone(), pr.clone(), db.meta().clone()),
        )
        .unwrap();
    let json: serde_json::Value = serde_json::from_str(&emitted).unwrap();
    assert_eq!(
        json["modules"]["dhcen_test"]["cells"]["u_dhcen"]["attributes"]["DHCEN_USED"],
        serde_json::json!("1")
    );
}

/// `--ff-d-from-sel` on a real GW5A-25A: standalone `SEL->XD` DFFs must avoid
/// even slices, whose `SEL0/2/4/6` share `X05..X08` with `CE`/`LSR`.
#[test]
fn gw5a_real_ff_d_from_sel_keeps_standalone_dffs_on_odd_slices() {
    use siloom_place::{AnalyticalPlacer, Placer};
    use siloom_testkit::devices::{find_apycula_db, require_real_db, skip_or_fail};
    let Some(db_path) = find_apycula_db("GW5A-25A", "SILOOM_GOWIN_DB_GW5A25A") else {
        skip_or_fail(require_real_db(), "GW5A-25A.msgpack.xz not found");
        return;
    };
    let raw = std::fs::read(&db_path).expect("read GW5A-25A.msgpack.xz");
    let db = GowinDevice::from_apycula_msgpack_xz(&raw, "GW5A-25A", "GW5A-LV25MG121NC1/I0", None)
        .expect("load GW5A-25A.msgpack.xz");
    let sv = r#"
        module top(input clk, input d, output q);
            reg [7:0] s;
            always @(posedge clk) s <= {s[6:0], d};
            assign q = s[7];
        endmodule
    "#;
    let opts = siloom_frontend::FrontendOptions {
        top: Some("top".into()),
        lib: gowin_tech_library(),
        io_buffers: Some(("IBUF".into(), "OBUF".into())),
        ..Default::default()
    };
    let nl = siloom_frontend::elaborate_sv_source("top.v", sv, &opts).expect("elaborate");
    let mut pins: Vec<&str> = db.pin_to_bel.keys().map(String::as_str).collect();
    pins.sort_unstable();
    let mut cst = GowinCst::parse(&format!(
        "IO_LOC \"clk\" {};\nIO_LOC \"d\" {};\nIO_LOC \"q\" {};\n",
        pins[0], pins[1], pins[2]
    ))
    .unwrap();
    cst.ff_d_from_sel = true;
    let packed = GowinPacker {
        device: &db,
        cst: &cst,
    }
    .pack(&nl, &db)
    .expect("pack");
    let dffs: Vec<CellId> = packed
        .netlist
        .cells
        .iter()
        .filter(|c| packed.netlist.interner.resolve(c.kind) == "DFF")
        .map(|c| c.id)
        .collect();
    assert_eq!(dffs.len(), 8);
    assert!(
        packed.clusters.is_empty(),
        "`--ff-d-from-sel` must leave the shift-register DFFs standalone"
    );

    let arch = GowinArch::from_device(&db);
    // Apycula 0.36 and the local GW5A tables disagree. Check both edges
    // against the actual speed-grade record, independently of the importer.
    let mut bytes = Vec::new();
    lzma_rs::xz_decompress(&mut raw.as_slice(), &mut bytes).unwrap();
    let root = rmpv::decode::read_value(&mut bytes.as_slice()).unwrap();
    let dff = &root["timing"]["C1/I0"]["dff"];
    for (cell, pin, key, is_hold) in [
        ("DFFRE", "D", "di_clksetpos", false),
        ("DFFNE", "D", "di_clksetneg", false),
        ("DFFRE", "CE", "ce_clksetpos", false),
        ("DFFNE", "CE", "ce_clksteneg", false),
        ("DFFRE", "RESET", "lsr_clksetpos_syn", false),
        ("DFFNRE", "RESET", "lsr_clksetneg_syn", false),
        ("DFFRE", "D", "di_clkholdpos", true),
        ("DFFNE", "D", "di_clkholdneg", true),
        ("DFFRE", "CE", "ce_clkholdpos", true),
        ("DFFNE", "CE", "ce_clkholdneg", true),
        ("DFFRE", "RESET", "lsr_clkholdpos_syn", true),
        ("DFFNRE", "RESET", "lsr_clkholdneg_syn", true),
    ] {
        let expected = dff[key]
            .as_array()
            .unwrap()
            .iter()
            .map(|v| (v.as_f64().unwrap() * 1000.0).round() as i32)
            .max()
            .unwrap();
        let got = if is_hold {
            arch.hold_time(cell, pin).0
        } else {
            arch.setup_time(cell, pin).0
        };
        assert_eq!(got, expected, "{cell}.{pin} ({key})");
    }
    let pr = AnalyticalPlacer::default()
        .place(&db, &arch, &packed, 1)
        .expect("place")
        .to_placed_routed();
    for &ff in &dffs {
        let slice = db.bel_z(pr.cell_to_bel[&ff]).unwrap() / 2;
        assert_eq!(slice % 2, 1, "standalone DFF placed on even slice {slice}");
    }

    // Moving one DFF onto an even slice of its tile must be rejected.
    let odd = pr.cell_to_bel[&dffs[0]];
    let coord = db.bel_coord(odd).unwrap();
    let even = (0..db.num_bels())
        .map(|i| BelId(i as u32))
        .find(|&b| {
            db.bel_coord(b) == Some(coord)
                && db.bel_kind(b) == Some("DFF")
                && db.bel_z(b) == db.bel_z(odd).map(|z| z - 2)
        })
        .unwrap();
    let mut bad = pr.cell_to_bel.clone();
    if let Some((&other, _)) = bad.iter().find(|&(_, &b)| b == even) {
        bad.insert(other, odd);
    }
    bad.insert(dffs[0], even);
    let err = arch
        .check_placement_legality(&db, &packed, &bad)
        .unwrap_err();
    assert!(err.contains("contends with CE/LSR"), "{err}");
}

#[test]
fn promote_global_clocks_skips_pll_outputs_but_buffers_fabric_clocks() {
    let db = GowinDevice::from_gwdb(
        "DEVICE GW5A-25A GW5A-LV25MG121NC1/I0 MG121N C1/I0 2 2 6 3 0\n\
         W 0 0 X0Y0/W0\nW 0 0 X0Y0/W1\nW 0 0 X0Y0/W2\n\
         W 1 0 X1Y0/W0\nW 1 0 X1Y0/W1\nW 1 0 X1Y0/W2\n\
         B 0 0 275 PLLA PLL CLKOUT0=0 CLKOUT1=1\n\
         B 1 0 76 BUFG BUFG0 I=3 O=4\n\
         B 1 1 76 BUFG BUFG0 I=2 O=5\n",
    )
    .unwrap();

    let mut nl = Netlist::new("pll_and_spi_clk");
    let pll = nl.add_cell("u_pll", "PLLA");
    let pll_clk = nl.add_net("clk");
    nl.connect(pll, "CLKOUT0", PortDir::Output, pll_clk)
        .unwrap();
    let spi_buf = nl.add_cell("u_spi_ibuf", "IBUF");
    let spi_clk = nl.add_net("spi_clk");
    nl.connect(spi_buf, "O", PortDir::Output, spi_clk).unwrap();

    for i in 0..4 {
        let f_pll = nl.add_cell(format!("ff_pll_{i}"), "DFF");
        nl.connect(f_pll, "CLK", PortDir::Input, pll_clk).unwrap();
        let f_spi = nl.add_cell(format!("ff_spi_{i}"), "DFF");
        nl.connect(f_spi, "CLK", PortDir::Input, spi_clk).unwrap();
    }

    let promoted = crate::promote_global_clocks(&db, &mut nl).unwrap();
    assert_eq!(promoted, 1, "only non-PLL clock net should receive a BUFG");
    assert_eq!(nl.cells_of_kind("BUFG").count(), 1);
    assert!(
        !nl.nets[pll_clk]
            .users
            .iter()
            .any(|u| nl.cell_kind(u.cell) == "BUFG"),
        "PLLA CLKOUT0 must stay off BUFG"
    );
    assert!(
        nl.nets[spi_clk]
            .users
            .iter()
            .any(|u| nl.cell_kind(u.cell) == "BUFG"),
        "IBUF clock with >= 4 users should be buffered"
    );
}

#[test]
fn dff_setup_and_hold_times_match_pin_and_edge() {
    let mut timing = GowinTiming::gw1n9c_c6i5();
    assert_eq!(GowinArch::default().setup_time("DFF", "D").0, 400);
    assert_eq!(GowinArch::default().setup_time("DFFRE", "RESET").0, 43);
    assert_eq!(GowinArch::default().setup_time("DFFSE", "SET").0, 43);
    assert_eq!(GowinArch::default().setup_time("DFFRE", "CE").0, 43);
    assert_eq!(GowinArch::default().hold_time("DFF", "D").0, 0);
    assert_eq!(GowinArch::default().hold_time("DFFRE", "CE").0, 15);
    assert_eq!(GowinArch::default().hold_time("DFFRE", "RESET").0, 15);

    // Distinct falling-edge D setup/hold (e.g. GW2A-18C C8/I7: 35 ps pos vs 11 ps neg).
    timing.dff_setup_ps = 35;
    timing.dff_setup_neg_ps = 11;
    timing.dff_hold_ps = 11;
    timing.dff_hold_neg_ps = 7;
    timing.lsr_setup_pos_ps = 35;
    timing.lsr_setup_neg_ps = 29;
    timing.ce_hold_pos_ps = 11;
    timing.ce_hold_neg_ps = 9;
    timing.lsr_hold_pos_ps = 11;
    timing.lsr_hold_neg_ps = 8;
    let mut arch = GowinArch::default();
    arch.timing = timing;
    assert_eq!(arch.setup_time("DFF", "D").0, 35);
    assert_eq!(arch.setup_time("DFFN", "D").0, 11);
    assert_eq!(arch.setup_time("DFFNRE", "RESET").0, 29);
    assert_eq!(arch.hold_time("DFF", "D").0, 11);
    assert_eq!(arch.hold_time("DFFN", "D").0, 7);
    assert_eq!(arch.hold_time("DFFNE", "CE").0, 9);
    assert_eq!(arch.hold_time("DFFNRE", "RESET").0, 8);
}

#[test]
fn gw5a_clocks_follow_the_configuration() {
    let arch = GowinArch::default();
    let params = |list: &[(&str, &str)]| -> std::collections::BTreeMap<String, String> {
        list.iter().map(|&(k, v)| (k.into(), v.into())).collect()
    };
    let clocks = |kind: &str, list: &[(&str, &str)]| arch.generated_clocks(kind, &params(list));

    // The VCO runs at CLKIN * FBDIV * MDIV / IDIV. Both dividers matter.
    assert_eq!(clocks("PLLA", &[]), [("CLKIN", "CLKOUT0", 8, 8)]);
    assert_eq!(
        clocks(
            "PLLA",
            &[
                ("FBDIV_SEL", &format!("{:032b}", 2)),
                ("MDIV_SEL", &format!("{:032b}", 10))
            ]
        ),
        [("CLKIN", "CLKOUT0", 20, 8)]
    );
    assert_eq!(
        clocks("PLLA", &[("CLK0_OUT_SEL", "1")]),
        [("CLKIN", "CLKOUT0", 1, 1)]
    );
    assert_eq!(
        clocks("PLLA", &[("CLK0_IN_SEL", "1")]),
        [("CLKIN", "CLKOUT0", 1, 8)]
    );

    // The vendor wants an output that bypasses everything disabled.
    assert_eq!(
        clocks("PLLA", &[("CLKOUT0_EN", "FALSE"), ("CLK1_OUT_SEL", "1")]),
        [("CLKIN", "CLKOUT1", 1, 1)]
    );

    assert_eq!(clocks("DCS", &[("DCS_MODE", "GND")]), []);
    assert_eq!(
        clocks("DCS", &[("DCS_MODE", "CLK2_VCC")]),
        [("CLKIN2", "CLKOUT", 1, 1)]
    );
    assert_eq!(clocks("DCS", &[("DCS_MODE", "RISING")]).len(), 4);

    let mut nl = Netlist::new("top");
    let dsp = nl.add_cell("dsp", "MULTADDALU12X12");
    nl.cells[dsp].params = params(&[
        ("A0REG_CLK", "CLK1"),
        ("B0REG_CLK", "BYPASS"),
        ("PREG0_CLK", "CLK0"),
        ("OREG_CLK", "CLK1"),
        ("OREG_CE", "CE1"),
        ("A0REG_CE", "CE1"),
    ]);
    let clocks = |nl: &Netlist, pin| {
        arch.pin_clock_ports(&nl.cells[dsp], "MULTADDALU12X12", pin)
            .to_vec()
    };
    assert_eq!(clocks(&nl, "A03"), ["CLK1"]);
    assert_eq!(clocks(&nl, "B011"), ["CLK0"]);
    assert_eq!(clocks(&nl, "DOUT8"), ["CLK1"]);
    assert_eq!(clocks(&nl, "CE0"), ["CLK0"]);
    assert_eq!(clocks(&nl, "CE1"), ["CLK1"]);

    // The adder joins two multipliers that run on different clocks.
    nl.cells[dsp].params = params(&[("PREG0_CLK", "CLK0"), ("PREG1_CLK", "CLK1")]);
    assert_eq!(clocks(&nl, "B111"), ["CLK1"]);
    assert_eq!(clocks(&nl, "DOUT8"), ["CLK0", "CLK1"]);
    assert_eq!(clocks(&nl, "CE0"), ["CLK0", "CLK1"]);
    // `PREG0` hides `A0REG` from the output. Nothing hides `A1REG`.
    nl.cells[dsp].params = params(&[("A0REG_CLK", "CLK0"), ("PREG0_CLK", "CLK1")]);
    assert_eq!(clocks(&nl, "DOUT8"), ["CLK1"]);
    nl.cells[dsp]
        .params
        .insert("A1REG_CLK".into(), "CLK0".into());
    assert_eq!(clocks(&nl, "DOUT8"), ["CLK0", "CLK1"]);

    // Words cross at the slow clock of a serializer, not at the first clock pin.
    let serializer = nl.add_cell("ser", "OSER4");
    let pins = |kind, pin| arch.pin_clock_ports(&nl.cells[serializer], kind, pin);
    assert_eq!(pins("OSER4", "D3"), ["PCLK"]);
    assert_eq!(pins("IDES4", "Q12"), ["PCLK"]);
    assert_eq!(pins("ADC", "MDRP_WDATA4"), ["MDRP_CLK"]);
    // The packer names the read port of an SDP `DO0` to `DO35`.
    assert_eq!(pins("SDP", "DO31"), ["CLKB"]);
    assert_eq!(pins("DP", "DOA3"), ["CLKA"]);
    let register = nl.add_cell("reg", "IOLOGICO_EMPTY");
    nl.cells[register]
        .attrs
        .insert("OREG_TYPE".into(), "DFFN".into());
    assert_eq!(
        arch.clock_edge(&nl, &nl.cells[register], "CLK"),
        siloom_physdb::ClockEdge::Falling
    );
}
