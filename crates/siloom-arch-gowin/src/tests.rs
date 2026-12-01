use super::*;
use crate::pack::{port_net, promote_small_luts_to_fast_pins, rewire_port};
use rustc_hash::FxHashMap;
use serde_json::Value;
use siloom_archive::LoadedArchive;
use siloom_ir::{CellId, NetId, Netlist, PortDir, Signal};
use siloom_pack::{BitstreamEmitter, Packer};
use siloom_physdb::{
    Arch, BelId, DelayPair, DeviceView, PackedDesign, PipId, PlacedRouted, WireId,
};
use std::collections::BTreeMap;

#[test]
fn cst_parser_accepts_io_loc_and_rejects_duplicates() {
    let cst = GowinCst::parse("IO_LOC \"a\" 3;\nIO_LOC \"y\" 10; // comment").unwrap();
    assert_eq!(cst.port_to_pin["a"], "3");
    assert_eq!(cst.port_to_pin["y"], "10");
    assert!(GowinCst::parse("IO_LOC \"a\" 3;\nIO_LOC \"b\" 3;").is_err());
}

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
            .resolve(packed.netlist.cells[pass_root.0 as usize].kind),
        "LUT4"
    );
    assert_eq!(
        packed.netlist.cells[pass_root.0 as usize]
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
    let err = emitter.emit_config(&db, &packed, &pr).unwrap_err();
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

fn net_of(nl: &Netlist, cell: CellId, port: &str) -> Option<NetId> {
    port_net(nl, cell, port)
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
        nl.cells[a.0 as usize]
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
    assert_eq!(nl.cells[head.0 as usize].params["ALU_MODE"], "C2L");
    assert_eq!(net_of(nl, head, "COUT"), net_of(nl, a0, "CIN"));
    assert_eq!(net_of(nl, head, "I2"), Some(vcc));
    // ADDSUB with I0 = GND, I3 = VCC folds into RAW_ALU_LUT 0xc0c0 (as nextpnr).
    for a in [a0, a1] {
        let c = &nl.cells[a.0 as usize];
        assert_eq!(c.params["RAW_ALU_LUT"], format!("{:032b}", 0xc0c0_u32));
        assert_eq!(net_of(nl, a, "I0"), None);
        assert_eq!(net_of(nl, a, "I3"), None);
        assert_eq!(net_of(nl, a, "I2"), Some(vcc));
    }
    // Constant drivers are locked to the device VCC/GND BELs.
    let v = cell_named(nl, "u_vcc");
    assert_eq!(db.bel_kind(packed.fixed_bels[&v]), Some("VCC"));
    assert_eq!(packed.netlist.nets[vcc.0 as usize].hier_name, "$PACKER_VCC");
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
    let err = check_gowin_slice_legality(&db, &packed.netlist, &bad).unwrap_err();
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
    nl.cells[alu.0 as usize]
        .params
        .insert("ALU_MODE".into(), "2".into());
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
    assert_eq!(net_of(pnl, alu, "I3"), Some(vcc));
    let drv = pnl.nets[vcc.0 as usize].driver.as_ref().unwrap().cell;
    assert_eq!(db.bel_kind(packed.fixed_bels[&drv]), Some("VCC"));
    // Non-constant I0/I1 => no LUT folding.
    assert!(!pnl.cells[alu.0 as usize].params.contains_key("RAW_ALU_LUT"));
    // CIN from logic -> carry-in block passes I0 through to COUT.
    let head = cell_named(pnl, "u_alu_HEAD_ALULC");
    let hp = &pnl.cells[head.0 as usize].params;
    assert_eq!(hp["RAW_ALU_LUT"], format!("{:032b}", 0x000a_u32));
    assert_eq!(hp["CIN_NETTYPE"], "LOGIC");
    assert_eq!(net_of(pnl, head, "I0"), Some(ci));
    // COUT into fabric -> carry-out block re-drives the original `co` net from SUM.
    let tail = cell_named(pnl, "u_alu_TAIL_ALULC");
    assert_eq!(net_of(pnl, tail, "SUM"), Some(co));
    assert_eq!(net_of(pnl, tail, "CIN"), net_of(pnl, alu, "COUT"));
    assert_ne!(net_of(pnl, alu, "COUT"), Some(co));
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
    bad_raw.cells[alu_id.0 as usize]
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
    let e = check_gowin_slice_legality(&db, &nl, &map).unwrap_err();
    assert!(e.contains("share Gowin slice"), "{e}");
    map.insert(lut, bel_at("LUT1"));
    let e = check_gowin_slice_legality(&db, &nl, &map).unwrap_err();
    assert!(e.contains("ALU-mode CLS"), "{e}");
    map.insert(lut, bel_at("LUT2"));
    check_gowin_slice_legality(&db, &nl, &map).unwrap();
    assert!(GowinArch::default().bel_accepts_cell("ALU", "ALU"));
    assert!(!GowinArch::default().bel_accepts_cell("LUT4", "ALU"));
}

#[test]
fn names_archive_round_trips_and_archived_device_emits_identical_json() {
    let txt = logic_gwdb(2);
    let db = GowinDevice::from_gwdb(&txt).unwrap();
    let digest = siloom_archive::fnv1a_bytes(txt.as_bytes());
    let chip = siloom_archive::ChipArchive::from_device_view(&db, digest)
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
            let Some(d) = port_net(&packed.netlist, c, "D") else {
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
            .emit_config(dev, &packed, &pr)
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
        nl.cells[lut.0 as usize]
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
    let leaf_b = net_of(&nl, wide_leaf(&nl, level, "b"), "F").unwrap();
    let leaf_a = net_of(&nl, wide_leaf(&nl, level, "a"), "F").unwrap();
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
                let n = net_of(nl, cell.id, port).unwrap();
                let drv = nl.nets[n.0 as usize].driver.as_ref().unwrap();
                let dport = nl.interner.resolve(drv.port);
                assert_eq!(
                    db.bel_pin_wire(map[&cell.id], port),
                    db.bel_pin_wire(map[&drv.cell], dport),
                    "{}.{port} vs {}.{dport}",
                    cell.hier_name,
                    nl.cells[drv.cell.0 as usize].hier_name
                );
            }
        }
    }
    check_gowin_slice_legality(db, nl, map).unwrap();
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
        // The DFF on the mux output has no `OF -> XD` path: pass-through LUT1
        // (as is the DFF on the DFF-less LUT6 slice).
        let mut passed = vec![("u_dff_out$pass_lut", "u_dff_out")];
        if level == 7 {
            passed.push(("u_dff_hi$pass_lut", "u_dff_hi"));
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
    let i0_child = nl.nets[net_of(nl, root, "I0").unwrap().0 as usize]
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
        .emit_config(&db, &packed, &pr)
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
    let f = net_of(&nl, leaf, "F").unwrap();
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
    let f = net_of(&nl, leaf, "F").unwrap();
    let root_o = net_of(&nl, cell_named(&nl, "t_mux"), "O").unwrap();
    let o = nl.add_net("o6");
    let m6 = nl.add_cell("m6", "MUX2_LUT6");
    nl.connect(m6, "I0", PortDir::Input, root_o).unwrap();
    nl.connect(m6, "I1", PortDir::Input, f).unwrap();
    nl.connect(m6, "O", PortDir::Output, o).unwrap();
    let err = packer.pack(&nl, &db).unwrap_err().to_string();
    assert!(err.contains("must be driven by MUX2_LUT5.O"), "{err}");
}

#[test]
fn cst_parser_parses_io_port_and_rejects_bad_or_duplicate_keys() {
    let cst = GowinCst::parse(
        "IO_LOC \"a\" 3;\n\
             IO_PORT \"a\" IO_TYPE=LVCMOS33 PULL_MODE=UP DRIVE=8;\n\
             IO_PORT \"a\" slew_rate=fast; // second line with distinct key\n",
    )
    .unwrap();
    assert_eq!(cst.port_to_pin["a"], "3");
    let attrs = &cst.port_attrs["a"];
    assert_eq!(attrs["IO_TYPE"], "LVCMOS33");
    assert_eq!(attrs["PULL_MODE"], "UP");
    assert_eq!(attrs["DRIVE"], "8");
    assert_eq!(attrs["SLEW_RATE"], "FAST");

    // Duplicate key on same port fails closed.
    let err = GowinCst::parse("IO_PORT \"a\" IO_TYPE=LVCMOS33;\nIO_PORT \"a\" io_type=LVCMOS18;")
        .unwrap_err()
        .to_string();
    assert!(err.contains("duplicate IO_PORT key"), "{err}");

    // CLOCK_LOC is accepted (with or without trailing semicolon).
    let clk_cst =
        GowinCst::parse("CLOCK_LOC \"clk\" BUFG\nCLOCK_LOC \"spi_clk\" LOCAL_CLOCK;").unwrap();
    assert_eq!(clk_cst.clock_locs["clk"], "BUFG");
    assert_eq!(clk_cst.clock_locs["spi_clk"], "LOCAL_CLOCK");

    // Unknown statement or malformed KV fails closed.
    assert!(GowinCst::parse("INS_LOC \"u0\" R1C1;").is_err());
    assert!(GowinCst::parse("IO_PORT \"a\" BADTOKEN;").is_err());
    assert!(GowinCst::parse("IO_PORT \"a\" KEY=;").is_err());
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
    });
    nl.top_ports.push(siloom_ir::TopPort {
        name: "tri_o".into(),
        dir: PortDir::Output,
        bits: vec![Signal::Net(n_tri_pad)],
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
        .emit_config(&db, &packed, &pr)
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
    nl.cells[pll.0 as usize]
        .params
        .insert("FCLKIN".into(), "27".into());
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
    nl.cells[sp.0 as usize]
        .params
        .insert("BIT_WIDTH".into(), "16".into());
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
    assert_eq!(net_of(pnl, pll_id, "FBDSEL0"), Some(gnd));
    assert_eq!(net_of(pnl, pll_id, "IDSEL0"), Some(vcc));
    assert_eq!(net_of(pnl, sp_id, "AD0"), Some(n_ad0));
    assert_eq!(net_of(pnl, sp_id, "DI0"), Some(n_di0));
    assert_eq!(net_of(pnl, sp_id, "DI9"), Some(n_di8));
    assert_eq!(net_of(pnl, sp_id, "DO9"), Some(n_do8));
    assert_eq!(net_of(pnl, sp_id, "CE"), Some(vcc));
    assert_eq!(pnl.cells[sp_id.0 as usize].attrs["BSRAM_SUBTYPE"], "");
    assert_eq!(
        pnl.cells[sp_id.0 as usize].params["BIT_WIDTH"],
        format!("{:032b}", 16)
    );

    let mut pr = PlacedRouted::default();
    for (&c, &b) in &packed.fixed_bels {
        pr.cell_to_bel.insert(c, b);
    }
    pr.cell_to_bel.insert(sp_id, BelId(2));
    pr.cell_to_bel.insert(pll_id, BelId(3));

    let json = GowinEmitter { device: &db }
        .emit_config(&db, &packed, &pr)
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
    nl.cells[sp.0 as usize]
        .params
        .insert("BIT_WIDTH".into(), "8".into());
    nl.cells[sp.0 as usize]
        .params
        .insert("BLK_SEL".into(), "0".into());
    nl.connect(sp, "CLK", PortDir::Input, clk).unwrap();
    let packed = packer_2a.pack(&nl, &db_2a).unwrap();
    let pnl = &packed.netlist;
    let vcc = pnl
        .nets
        .iter()
        .find(|n| n.hier_name == "$PACKER_VCC")
        .unwrap()
        .id;
    assert_eq!(net_of(pnl, cell_named(pnl, "u_gsr"), "GSRI"), Some(vcc));
    assert_eq!(
        pnl.cells[cell_named(pnl, "u_sp").0 as usize].params["BLK_SEL"],
        "000"
    );

    // 2. Malformed BSRAM param fails closed.
    let mut bad_param = nl.clone();
    bad_param.cells[sp.0 as usize]
        .params
        .insert("BLK_SEL".into(), "bogus".into());
    assert!(packer_2a.pack(&bad_param, &db_2a).is_err());

    // 3. GW2A-18C READ_MODE=1 with BIT_WIDTH=8 fails closed (NEED_BSRAM_OUTREG_FIX).
    let mut outreg = nl.clone();
    outreg.cells[sp.0 as usize]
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
    sp32.cells[sp.0 as usize]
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
    sdp_nl.cells[sdp.0 as usize]
        .params
        .insert("BIT_WIDTH_0".into(), "8".into());
    sdp_nl.cells[sdp.0 as usize]
        .params
        .insert("BIT_WIDTH_1".into(), "8".into());
    sdp_nl.cells[sdp.0 as usize]
        .params
        .insert("BLK_SEL".into(), "011".into());
    assert!(
        packer_2a
            .pack(&sdp_nl, &db_2a)
            .unwrap_err()
            .to_string()
            .contains("NEED_BLKSEL_FIX")
    );
    sdp_nl.cells[sdp.0 as usize]
        .params
        .insert("BLK_SEL".into(), "000".into());
    sdp_nl.cells[sdp.0 as usize]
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
        GowinArch::default().cell_delay("BUFG", "I", "O"),
        DelayPair::uniform(0)
    );
    assert_eq!(
        GowinArch::default().cell_delay("OSCZ", "", "OSCOUT"),
        DelayPair::uniform(0)
    );

    let mut nl = Netlist::new("osc_bufg");
    let n_osc = nl.add_net("osc_raw");
    let n_clk = nl.add_net("clk_g");
    let n_q = nl.add_net("q");
    let n_f = nl.add_net("f");

    let osc = nl.add_cell("u_osc", "OSCZ");
    nl.cells[osc.0 as usize]
        .params
        .insert("FREQ_DIV".into(), "96".into());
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
    nl.cells[lut.0 as usize]
        .params
        .insert("INIT".into(), "01".into());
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
    assert_eq!(net_of(pnl, osc_id, "OSCEN"), Some(vcc));
    assert_eq!(
        pnl.cells[osc_id.0 as usize].params["FREQ_DIV"],
        format!("{:032b}", 96u32)
    );

    let state = AnalyticalPlacer::default()
        .place(&db, &GowinArch::default(), &packed, 1)
        .unwrap();
    let pr = state.to_placed_routed();
    let json = GowinEmitter { device: &db }
        .emit_config(&db, &packed, &pr)
        .unwrap();
    let doc: Value = serde_json::from_str(&json).unwrap();
    let cells = &doc["modules"]["osc_bufg"]["cells"];
    assert_eq!(cells["u_osc"]["type"], "OSCZ");
    assert_eq!(cells["u_osc"]["attributes"]["NEXTPNR_BEL"], "X0Y1/OSCZ");
    assert_eq!(cells["u_bufg"]["type"], "BUFG");
    assert_eq!(cells["u_bufg"]["attributes"]["NEXTPNR_BEL"], "X1Y0/BUFG0");

    // Odd FREQ_DIV fails closed.
    let mut bad_osc = nl.clone();
    bad_osc.cells[osc.0 as usize]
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
    nl.cells[malu.0 as usize]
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

    assert_eq!(net_of(pnl, mult_id, "A0"), Some(a0));
    assert_eq!(net_of(pnl, mult_id, "CLK0"), Some(clk));
    assert_eq!(net_of(pnl, mult_id, "CE0"), Some(vcc));
    assert_eq!(net_of(pnl, mult_id, "SIA0"), None);
    assert_eq!(pnl.cells[mult_id.0 as usize].attrs["NET_ASEL"], "GND");
    assert_eq!(pnl.cells[mult_id.0 as usize].attrs["NET_BSEL"], "VCC");
    assert_eq!(
        pnl.cells[mult_id.0 as usize].attrs["CLK"],
        format!("{:032b}", 0u32)
    );

    assert_eq!(net_of(pnl, malu_id, "A01"), Some(a0));
    assert_eq!(net_of(pnl, malu_id, "B01"), Some(b0));
    assert_eq!(net_of(pnl, malu_id, "C0"), Some(ma_c0));
    assert_eq!(net_of(pnl, malu_id, "D0"), None);
    assert_eq!(net_of(pnl, malu_id, "ASIGN0"), Some(gnd));
    assert_eq!(net_of(pnl, malu_id, "ACCLOAD0"), Some(gnd));
    assert_eq!(net_of(pnl, malu_id, "ACCLOAD1"), Some(gnd));
    assert_eq!(pnl.cells[malu_id.0 as usize].attrs["NET_ACCLOAD"], "GND");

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
        .emit_config(&db, &packed, &pr)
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
    nl.cells[pll.0 as usize]
        .params
        .insert("IDIV_SEL".into(), format!("{:032b}", 1u32));
    nl.cells[pll.0 as usize]
        .params
        .insert("MDIV_SEL".into(), format!("{:032b}", 24u32));
    nl.cells[pll.0 as usize]
        .params
        .insert("ODIV0_SEL".into(), format!("{:032b}", 10u32));
    nl.cells[pll.0 as usize]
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
    let derived = GowinArch::default().generated_clocks("PLLA", &nl.cells[pll.0 as usize].params);
    assert_eq!(derived, vec![("CLKIN", "CLKOUT0", 24, 10)]);

    // DPX9B (9-bit dual-port BSRAM).
    let dp = nl.add_cell("u_dp", "DPX9B");
    nl.cells[dp.0 as usize]
        .params
        .insert("BIT_WIDTH_0".into(), "9".into());
    nl.cells[dp.0 as usize]
        .params
        .insert("BIT_WIDTH_1".into(), "9".into());
    nl.connect(dp, "CLKA", PortDir::Input, clkout).unwrap();
    nl.connect(dp, "CLKB", PortDir::Input, clkout).unwrap();
    let dia0 = nl.add_net("dia0");
    let doa0 = nl.add_net("doa0");
    nl.connect(dp, "DIA[0]", PortDir::Input, dia0).unwrap();
    nl.connect(dp, "DOA[0]", PortDir::Output, doa0).unwrap();

    // 36-bit SDPX9B on GW5A must split into two 18-bit SDPs (`u_sdp` + `u_sdp_AUX`).
    let sdp = nl.add_cell("u_sdp", "SDPX9B");
    nl.cells[sdp.0 as usize]
        .params
        .insert("BIT_WIDTH_0".into(), "36".into());
    nl.cells[sdp.0 as usize]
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
    assert_eq!(net_of(pnl, pincfg_id, "UNK0_VCC"), Some(vcc));
    assert_eq!(net_of(pnl, pincfg_id, "I2C"), Some(vcc));
    assert_eq!(net_of(pnl, pincfg_id, "SSPI"), Some(vcc));
    assert_eq!(
        pnl.cells[pincfg_id.0 as usize].params["I2C"],
        "00000000000000000000000000000001"
    );
    assert_eq!(
        pnl.cells[pincfg_id.0 as usize].params["SSPI"],
        "00000000000000000000000000000001"
    );

    let dp_id = cell_named(pnl, "u_dp");
    assert_eq!(pnl.interner.resolve(pnl.cells[dp_id.0 as usize].kind), "DP");
    assert_eq!(pnl.cells[dp_id.0 as usize].attrs["BSRAM_SUBTYPE"], "X9");

    let sdp_id = cell_named(pnl, "u_sdp");
    let aux_id = cell_named(pnl, "u_sdp_AUX");
    assert_eq!(
        pnl.interner.resolve(pnl.cells[sdp_id.0 as usize].kind),
        "SDP"
    );
    assert_eq!(
        pnl.interner.resolve(pnl.cells[aux_id.0 as usize].kind),
        "SDP"
    );
    assert_eq!(
        pnl.cells[sdp_id.0 as usize].params["BIT_WIDTH_0"],
        format!("{:032b}", 18u32)
    );
    assert_eq!(
        pnl.cells[aux_id.0 as usize].params["BIT_WIDTH_0"],
        format!("{:032b}", 18u32)
    );
    assert_eq!(
        pnl.cells[aux_id.0 as usize].attrs["AUX"],
        "00000000000000000000000000000001"
    );
    assert_eq!(net_of(pnl, sdp_id, "RESETB"), Some(rst));
    assert_eq!(net_of(pnl, aux_id, "RESETB"), Some(rst));
    assert_eq!(net_of(pnl, sdp_id, "ADA4"), Some(gnd));
    assert_eq!(net_of(pnl, aux_id, "ADA4"), Some(vcc));
    assert_eq!(net_of(pnl, sdp_id, "DI0"), Some(di0));
    assert_eq!(net_of(pnl, aux_id, "DI0"), Some(di18));
    assert_eq!(net_of(pnl, sdp_id, "DO18"), Some(do0));
    assert_eq!(net_of(pnl, aux_id, "DO18"), Some(do18));

    let mut pr = PlacedRouted::default();
    for (&c, &b) in &packed.fixed_bels {
        pr.cell_to_bel.insert(c, b);
    }
    pr.cell_to_bel.insert(cell_named(pnl, "u_pll"), BelId(2));
    pr.cell_to_bel.insert(dp_id, BelId(4));
    pr.cell_to_bel.insert(sdp_id, BelId(5));
    pr.cell_to_bel.insert(aux_id, BelId(6));
    let json = GowinEmitter { device: &db }
        .emit_config(&db, &packed, &pr)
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
            "DEVICE GW1N-9C P QFN88P C6/I5 2 2 6 3 1\n\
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
    nl.cells[l1.0 as usize]
        .params
        .insert("INIT".into(), "01".into()); // !I0
    nl.connect(l1, "I0", PortDir::Input, a).unwrap();
    nl.connect(l1, "F", PortDir::Output, y1).unwrap();

    let l2 = nl.add_cell("l2", "LUT2");
    nl.cells[l2.0 as usize]
        .params
        .insert("INIT".into(), "1000".into()); // I0 & I1
    nl.connect(l2, "I0", PortDir::Input, a).unwrap();
    nl.connect(l2, "I1", PortDir::Input, b).unwrap();
    nl.connect(l2, "F", PortDir::Output, y2).unwrap();

    let l3 = nl.add_cell("l3", "LUT3");
    nl.cells[l3.0 as usize]
        .params
        .insert("INIT".into(), "10000000".into()); // I0 & I1 & I2
    nl.connect(l3, "I0", PortDir::Input, a).unwrap();
    nl.connect(l3, "I1", PortDir::Input, b).unwrap();
    nl.connect(l3, "I2", PortDir::Input, c).unwrap();
    nl.connect(l3, "F", PortDir::Output, y3).unwrap();

    promote_small_luts_to_fast_pins(&mut nl).unwrap();

    assert_eq!(nl.interner.resolve(nl.cells[l1.0 as usize].kind), "LUT4");
    assert_eq!(nl.cells[l1.0 as usize].params["INIT"], "0000000011111111");
    assert_eq!(port_net(&nl, l1, "I3"), Some(a));
    assert_eq!(port_net(&nl, l1, "I0"), None);

    assert_eq!(nl.interner.resolve(nl.cells[l2.0 as usize].kind), "LUT4");
    assert_eq!(nl.cells[l2.0 as usize].params["INIT"], "1111000000000000");
    assert_eq!(port_net(&nl, l2, "I2"), Some(a));
    assert_eq!(port_net(&nl, l2, "I3"), Some(b));

    assert_eq!(nl.interner.resolve(nl.cells[l3.0 as usize].kind), "LUT4");
    assert_eq!(nl.cells[l3.0 as usize].params["INIT"], "1100000000000000");
    assert_eq!(port_net(&nl, l3, "I1"), Some(a));
    assert_eq!(port_net(&nl, l3, "I2"), Some(b));
    assert_eq!(port_net(&nl, l3, "I3"), Some(c));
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
    });
    nl.top_ports.push(siloom_ir::TopPort {
        name: "clk".into(),
        dir: PortDir::Input,
        bits: vec![Signal::Net(n_clk_pad)],
    });
    nl.top_ports.push(siloom_ir::TopPort {
        name: "y".into(),
        dir: PortDir::Output,
        bits: vec![Signal::Net(n_y_pad)],
    });

    let ib_a = nl.add_cell("ib_a", "IBUF");
    nl.connect(ib_a, "I", PortDir::Input, n_a_pad).unwrap();
    nl.connect(ib_a, "O", PortDir::Output, n_a).unwrap();
    let ib_clk = nl.add_cell("ib_clk", "IBUF");
    nl.connect(ib_clk, "I", PortDir::Input, n_clk_pad).unwrap();
    nl.connect(ib_clk, "O", PortDir::Output, n_clk).unwrap();
    let lut = nl.add_cell("u_lut", "LUT4");
    nl.cells[lut.0 as usize]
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
        &arch,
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
    nl.cells[l.0 as usize]
        .params
        .insert("INIT".into(), "01".into());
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
    let ram_cell = &packed.netlist.cells[ram_id.0 as usize];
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
        check_gowin_slice_legality(&db, &packed.netlist, &bad_pr.cell_to_bel).is_err(),
        "RAM16SDP4 sharing tile with LUT4 must be rejected"
    );

    // Placing RAM16SDP4 alone on X1Y1 (and LUT on X1Y0) is legal and emits cleanly.
    let mut pr = PlacedRouted::default();
    for (&c, &b) in &packed.fixed_bels {
        pr.cell_to_bel.insert(c, b);
    }
    pr.cell_to_bel.insert(ram_id, BelId(2));
    pr.cell_to_bel.insert(lut_id, BelId(4));
    check_gowin_slice_legality(&db, &packed.netlist, &pr.cell_to_bel)
        .expect("standalone RAM16SDP4 is legal");
    let json_txt = GowinEmitter { device: &db }
        .emit_config(&db, &packed, &pr)
        .expect("emit PNR JSON");
    let v: Value = serde_json::from_str(&json_txt).unwrap();
    let u_ram = &v["modules"]["ram16_test"]["cells"]["u_ram"];
    assert_eq!(u_ram["type"], "RAM16SDP4");
    assert_eq!(u_ram["attributes"]["NEXTPNR_BEL"], "X1Y1/RAM16SDP4");
}
