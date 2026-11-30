use siloom_ir::{ConstBit, Netlist, PortDir, Signal, TopPort};
use siloom_synth::EquivalenceResult;
use siloom_verify::{GowinWireResolver, RoutingCoverage, verify_gowin_pnr_json};
use std::collections::BTreeMap;

/// Independent in-memory Gowin wire/PIP resolver modeling BOTH PIP endpoints.
struct TestGowinResolver {
    bel_pins: BTreeMap<(String, String), String>,
    pips: BTreeMap<String, (String, String)>,
    const_wires: BTreeMap<String, bool>,
}

impl TestGowinResolver {
    fn new() -> Self {
        Self {
            bel_pins: BTreeMap::new(),
            pips: BTreeMap::new(),
            const_wires: BTreeMap::new(),
        }
    }

    fn pin(&mut self, bel: &str, port: &str, wire: &str) {
        self.bel_pins
            .insert((bel.to_owned(), port.to_owned()), wire.to_owned());
    }

    fn pip(&mut self, pip_name: &str, src_wire: &str, dst_wire: &str) {
        self.pips.insert(
            pip_name.to_owned(),
            (src_wire.to_owned(), dst_wire.to_owned()),
        );
    }
}

impl GowinWireResolver for TestGowinResolver {
    fn bel_pin_wire(&self, bel: &str, port: &str) -> Option<String> {
        self.bel_pins
            .get(&(bel.to_owned(), port.to_owned()))
            .cloned()
    }

    fn pip_endpoints(&self, pip_name: &str) -> Option<(String, String)> {
        self.pips.get(pip_name).cloned()
    }

    fn const_wire(&self, wire_name: &str) -> Option<bool> {
        self.const_wires.get(wire_name).copied()
    }
}

fn make_gowin_inv_and_ref() -> Netlist {
    let mut nl = Netlist::new("top");
    let a = nl.add_net("a");
    let b = nl.add_net("b");
    let y = nl.add_net("y");
    let a_buf = nl.add_net("a_buf");
    let b_buf = nl.add_net("b_buf");
    let y_lut = nl.add_net("y_lut");

    nl.top_ports.push(TopPort {
        name: "a".into(),
        dir: PortDir::Input,
        bits: vec![Signal::Net(a)],
    });
    nl.top_ports.push(TopPort {
        name: "b".into(),
        dir: PortDir::Input,
        bits: vec![Signal::Net(b)],
    });
    nl.top_ports.push(TopPort {
        name: "y".into(),
        dir: PortDir::Output,
        bits: vec![Signal::Net(y)],
    });

    let ib_a = nl.add_cell("a_ibuf", "IBUF");
    nl.connect(ib_a, "I", PortDir::Input, a).unwrap();
    nl.connect(ib_a, "O", PortDir::Output, a_buf).unwrap();

    let ib_b = nl.add_cell("b_ibuf", "IBUF");
    nl.connect(ib_b, "I", PortDir::Input, b).unwrap();
    nl.connect(ib_b, "O", PortDir::Output, b_buf).unwrap();

    let lut = nl.add_cell("u_nand", "LUT2");
    nl.cells[lut.0 as usize]
        .params
        .insert("INIT".into(), "0111".into());
    nl.connect(lut, "I0", PortDir::Input, a_buf).unwrap();
    nl.connect(lut, "I1", PortDir::Input, b_buf).unwrap();
    nl.connect(lut, "F", PortDir::Output, y_lut).unwrap();

    let ob_y = nl.add_cell("y_obuf", "OBUF");
    nl.connect(ob_y, "I", PortDir::Input, y_lut).unwrap();
    nl.connect(ob_y, "O", PortDir::Output, y).unwrap();
    nl
}

#[test]
fn gowin_inv_and_pnr_json_verifies_endpoints_and_full_routing() {
    let ref_nl = make_gowin_inv_and_ref();
    let pnr_json = r#"{
      "creator": "siloom",
      "modules": {
        "top": {
          "attributes": { "top": "00000000000000000000000000000001" },
          "ports": {
            "a": { "direction": "input", "bits": [2] },
            "b": { "direction": "input", "bits": [3] },
            "y": { "direction": "output", "bits": [4] }
          },
          "cells": {
            "a_ibuf": {
              "type": "IBUF",
              "parameters": { "NET_I": "NET", "NET_O": "NET" },
              "attributes": { "NEXTPNR_BEL": "X0Y1/IOBA" },
              "port_directions": { "I": "input", "O": "output" },
              "connections": { "I": [2], "O": [5] }
            },
            "b_ibuf": {
              "type": "IBUF",
              "parameters": { "NET_I": "NET", "NET_O": "NET" },
              "attributes": { "NEXTPNR_BEL": "X0Y2/IOBA" },
              "port_directions": { "I": "input", "O": "output" },
              "connections": { "I": [3], "O": [6] }
            },
            "u_nand": {
              "type": "LUT4",
              "parameters": { "INIT": "0000111111111111" },
              "attributes": { "NEXTPNR_BEL": "X1Y1/LUT0" },
              "port_directions": { "I2": "input", "I3": "input", "F": "output" },
              "connections": { "I2": [5], "I3": [6], "F": [7] }
            },
            "y_obuf": {
              "type": "OBUF",
              "parameters": { "NET_I": "NET", "NET_O": "NET" },
              "attributes": { "NEXTPNR_BEL": "X0Y3/IOBA" },
              "port_directions": { "I": "input", "O": "output" },
              "connections": { "I": [7], "O": [4] }
            }
          },
          "netnames": {
            "a_buf": { "bits": [5], "attributes": { "ROUTING": "X0Y1/O;;1;X1Y1/C0;P_A_TO_C0;1" } },
            "b_buf": { "bits": [6], "attributes": { "ROUTING": "X0Y2/O;;1;X1Y1/D0;P_B_TO_D0;1" } },
            "y_lut": { "bits": [7], "attributes": { "ROUTING": "X1Y1/F0;;1;X0Y3/I;P_F0_TO_Y;1" } },
            "$PACKER_GND": { "bits": [0], "attributes": { "ROUTING": "" } },
            "$PACKER_VCC": { "bits": [1], "attributes": { "ROUTING": "" } }
          }
        }
      }
    }"#;

    let v_ep = verify_gowin_pnr_json(&ref_nl, pnr_json, None, None);
    assert!(v_ep.is_verified(), "{v_ep:?}");
    assert_eq!(v_ep.coverage, RoutingCoverage::EndpointsOnly);

    let mut resolver = TestGowinResolver::new();
    resolver.pin("X0Y1/IOBA", "O", "X0Y1/O");
    resolver.pin("X0Y2/IOBA", "O", "X0Y2/O");
    resolver.pin("X1Y1/LUT0", "I2", "X1Y1/C0");
    resolver.pin("X1Y1/LUT0", "I3", "X1Y1/D0");
    resolver.pin("X1Y1/LUT0", "F", "X1Y1/F0");
    resolver.pin("X0Y3/IOBA", "I", "X0Y3/I");
    resolver.pip("P_A_TO_C0", "X0Y1/O", "X1Y1/C0");
    resolver.pip("P_B_TO_D0", "X0Y2/O", "X1Y1/D0");
    resolver.pip("P_F0_TO_Y", "X1Y1/F0", "X0Y3/I");

    let v_full = verify_gowin_pnr_json(&ref_nl, pnr_json, None, Some(&resolver));
    assert!(v_full.is_fully_verified(), "{v_full:?}");
}

#[test]
fn gowin_asymmetric_mutations_and_routing_soundness_regressions() {
    // Reference: y = a & ~b (LUT2 INIT = "0010", I0=a, I1=b)
    let mut ref_nl = Netlist::new("top");
    let a = ref_nl.add_net("a");
    let b = ref_nl.add_net("b");
    let y = ref_nl.add_net("y");
    ref_nl.top_ports.push(TopPort {
        name: "a".into(),
        dir: PortDir::Input,
        bits: vec![Signal::Net(a)],
    });
    ref_nl.top_ports.push(TopPort {
        name: "b".into(),
        dir: PortDir::Input,
        bits: vec![Signal::Net(b)],
    });
    ref_nl.top_ports.push(TopPort {
        name: "y".into(),
        dir: PortDir::Output,
        bits: vec![Signal::Net(y)],
    });
    let lut = ref_nl.add_cell("u_andnot", "LUT2");
    ref_nl.cells[lut.0 as usize]
        .params
        .insert("INIT".into(), "0010".into());
    ref_nl.connect(lut, "I0", PortDir::Input, a).unwrap();
    ref_nl.connect(lut, "I1", PortDir::Input, b).unwrap();
    ref_nl.connect(lut, "F", PortDir::Output, y).unwrap();

    let base_json = r#"{
      "modules": {
        "top": {
          "ports": {
            "a": { "direction": "input", "bits": [2] },
            "b": { "direction": "input", "bits": [3] },
            "y": { "direction": "output", "bits": [4] }
          },
          "cells": {
            "a_ibuf": {
              "type": "IBUF",
              "attributes": { "NEXTPNR_BEL": "X0Y1/IOBA" },
              "port_directions": { "I": "input", "O": "output" },
              "connections": { "I": [2], "O": [5] }
            },
            "b_ibuf": {
              "type": "IBUF",
              "attributes": { "NEXTPNR_BEL": "X0Y2/IOBA" },
              "port_directions": { "I": "input", "O": "output" },
              "connections": { "I": [3], "O": [6] }
            },
            "u_andnot": {
              "type": "LUT2",
              "parameters": { "INIT": "0010" },
              "attributes": { "NEXTPNR_BEL": "X1Y1/LUT0" },
              "port_directions": { "I0": "input", "I1": "input", "F": "output" },
              "connections": { "I0": [5], "I1": [6], "F": [7] }
            },
            "y_obuf": {
              "type": "OBUF",
              "attributes": { "NEXTPNR_BEL": "X0Y3/IOBA" },
              "port_directions": { "I": "input", "O": "output" },
              "connections": { "I": [7], "O": [4] }
            }
          },
          "netnames": {
            "a_buf": { "bits": [5], "attributes": { "ROUTING": "X0Y1/O;;1;X1Y1/A0;P_A_TO_A0;1" } },
            "b_buf": { "bits": [6], "attributes": { "ROUTING": "X0Y2/O;;1;X1Y1/B0;P_B_TO_B0;1" } },
            "y_lut": { "bits": [7], "attributes": { "ROUTING": "X1Y1/F0;;1;X0Y3/I;P_F0_TO_Y;1" } }
          }
        }
      }
    }"#;

    let mut resolver = TestGowinResolver::new();
    resolver.pin("X0Y1/IOBA", "O", "X0Y1/O");
    resolver.pin("X0Y2/IOBA", "O", "X0Y2/O");
    resolver.pin("X1Y1/LUT0", "I0", "X1Y1/A0");
    resolver.pin("X1Y1/LUT0", "I1", "X1Y1/B0");
    resolver.pin("X1Y1/LUT0", "F", "X1Y1/F0");
    resolver.pin("X0Y3/IOBA", "I", "X0Y3/I");
    resolver.pip("P_A_TO_A0", "X0Y1/O", "X1Y1/A0");
    resolver.pip("P_B_TO_B0", "X0Y2/O", "X1Y1/B0");
    resolver.pip("P_A_TO_B0", "X0Y1/O", "X1Y1/B0");
    resolver.pip("P_B_TO_A0", "X0Y2/O", "X1Y1/A0");
    resolver.pip("P_F0_TO_Y", "X1Y1/F0", "X0Y3/I");

    assert!(verify_gowin_pnr_json(&ref_nl, base_json, None, Some(&resolver)).is_fully_verified());

    // Mutation 1: Flip LUT INIT bit 0 ("0010" -> "0011") -> Counterexample at a=0, b=0!
    let m_init = base_json.replace("\"INIT\": \"0010\"", "\"INIT\": \"0011\"");
    let v_init = verify_gowin_pnr_json(&ref_nl, &m_init, None, Some(&resolver));
    assert!(
        matches!(v_init.result, EquivalenceResult::Counterexample(ref msg)
            if msg.contains("y[0]") && msg.contains("a[0]=0") && msg.contains("b[0]=0")),
        "expected concrete witness (a=0, b=0) on INIT bit 0 flip, got: {v_init:?}"
    );

    // Mutation 2: ROUTING-ONLY swap (connections untouched!)
    // EndpointsOnly -> NotVerified; Full -> concrete Counterexample at (a=1,b=0) or (a=0,b=1)!
    let m_route_only = base_json
        .replace("X1Y1/A0;P_A_TO_A0;1", "X1Y1/B0;P_A_TO_B0;1")
        .replace("X1Y1/B0;P_B_TO_B0;1", "X1Y1/A0;P_B_TO_A0;1");
    let v_ep = verify_gowin_pnr_json(&ref_nl, &m_route_only, None, None);
    assert!(
        matches!(v_ep.result, EquivalenceResult::NotVerified(ref msg) if msg.contains("endpoint mismatch")),
        "expected NotVerified endpoint mismatch, got: {v_ep:?}"
    );
    let v_full = verify_gowin_pnr_json(&ref_nl, &m_route_only, None, Some(&resolver));
    assert!(
        matches!(v_full.result, EquivalenceResult::Counterexample(ref msg) if msg.contains("y[0]")),
        "expected Counterexample from full ROUTING reconstruction, got: {v_full:?}"
    );

    // Regression (Sol #1): PIP whose dst_wire != triple's wire (`X1Y1/A0;P_A_TO_B0;1`) MUST fail closed!
    let m_bad_pip_dst = base_json.replace("X1Y1/A0;P_A_TO_A0;1", "X1Y1/A0;P_A_TO_B0;1");
    let v_bad_dst = verify_gowin_pnr_json(&ref_nl, &m_bad_pip_dst, None, Some(&resolver));
    assert!(
        matches!(v_bad_dst.result, EquivalenceResult::NotVerified(_)),
        "expected NotVerified when PIP dst wire disagrees with ROUTING wire, got: {v_bad_dst:?}"
    );

    // Regression (Sol #1): Fabricated root wire (`X9Y9/FAKE;;1`) MUST fail closed!
    let m_fake_root = base_json.replace(
        "X0Y1/O;;1;X1Y1/A0;P_A_TO_A0;1",
        "X0Y1/O;;1;X9Y9/FAKE;;1;X1Y1/A0;P_A_TO_A0;1",
    );
    let v_fake = verify_gowin_pnr_json(&ref_nl, &m_fake_root, None, Some(&resolver));
    assert!(
        matches!(v_fake.result, EquivalenceResult::NotVerified(ref msg) if msg.contains("fabricated root")),
        "expected NotVerified on fabricated root wire, got: {v_fake:?}"
    );

    // Regression (Sol #3): Wrong-typed `ROUTING: []` MUST fail closed!
    let m_bad_routing_type = base_json.replace(
        "\"ROUTING\": \"X0Y1/O;;1;X1Y1/A0;P_A_TO_A0;1\"",
        "\"ROUTING\": []",
    );
    let v_bad_rt = verify_gowin_pnr_json(&ref_nl, &m_bad_routing_type, None, None);
    assert!(
        matches!(v_bad_rt.result, EquivalenceResult::NotVerified(ref msg) if msg.contains("non-string")),
        "expected NotVerified on non-string ROUTING, got: {v_bad_rt:?}"
    );

    // Regression (Sol #3): Empty `ROUTING: ""` on inter-tile net MUST fail closed in EndpointsOnly!
    let m_empty_rt = base_json.replace(
        "\"ROUTING\": \"X0Y1/O;;1;X1Y1/A0;P_A_TO_A0;1\"",
        "\"ROUTING\": \"\"",
    );
    let v_empty_rt = verify_gowin_pnr_json(&ref_nl, &m_empty_rt, None, None);
    assert!(
        matches!(v_empty_rt.result, EquivalenceResult::NotVerified(ref msg) if msg.contains("ROUTING")),
        "expected NotVerified on empty inter-tile ROUTING, got: {v_empty_rt:?}"
    );

    // Regression (Sol R2 #4): Deleting `ROUTING` on an inter-tile net MUST fail closed in EndpointsOnly!
    let m_del_rt = base_json.replace("\"ROUTING\": \"X0Y1/O;;1;X1Y1/A0;P_A_TO_A0;1\"", "");
    let v_del_rt = verify_gowin_pnr_json(&ref_nl, &m_del_rt, None, None);
    assert!(
        matches!(v_del_rt.result, EquivalenceResult::NotVerified(ref msg) if msg.contains("ROUTING")),
        "expected NotVerified on missing inter-tile ROUTING, got: {v_del_rt:?}"
    );

    // Regression (Sol R2 #1): Behavioral pad attribute `OPENDRAIN: "ON"` MUST fail closed!
    let m_od = base_json.replace(
        "\"NEXTPNR_BEL\": \"X0Y3/IOBA\"",
        "\"NEXTPNR_BEL\": \"X0Y3/IOBA\", \"OPENDRAIN\": \"ON\"",
    );
    let v_od = verify_gowin_pnr_json(&ref_nl, &m_od, None, Some(&resolver));
    assert!(
        matches!(v_od.result, EquivalenceResult::NotVerified(ref msg) if msg.contains("OPENDRAIN")),
        "expected NotVerified on OPENDRAIN=ON, got: {v_od:?}"
    );
}

#[test]
fn gowin_dff_reset_polarity_ce_sr_priority_latch_and_full_routing_mutations() {
    // Reference: DFFRE (positive-edge, CE + sync active-high RESET; Gowin SrOverridesCe!)
    let mut ref_nl = Netlist::new("top");
    let clk = ref_nl.add_net("clk");
    let d = ref_nl.add_net("d");
    let ce = ref_nl.add_net("ce");
    let rst = ref_nl.add_net("rst");
    let q = ref_nl.add_net("q");
    for (name, dir, net) in [
        ("clk", PortDir::Input, clk),
        ("d", PortDir::Input, d),
        ("ce", PortDir::Input, ce),
        ("rst", PortDir::Input, rst),
        ("q", PortDir::Output, q),
    ] {
        ref_nl.top_ports.push(TopPort {
            name: name.into(),
            dir,
            bits: vec![Signal::Net(net)],
        });
    }
    let ff = ref_nl.add_cell("u_ff", "DFFRE");
    ref_nl.connect(ff, "D", PortDir::Input, d).unwrap();
    ref_nl.connect(ff, "CLK", PortDir::Input, clk).unwrap();
    ref_nl.connect(ff, "CE", PortDir::Input, ce).unwrap();
    ref_nl.connect(ff, "RESET", PortDir::Input, rst).unwrap();
    ref_nl.connect(ff, "Q", PortDir::Output, q).unwrap();

    let base_json = r#"{
      "modules": {
        "top": {
          "ports": {
            "clk": { "direction": "input", "bits": [2] },
            "d": { "direction": "input", "bits": [3] },
            "ce": { "direction": "input", "bits": [4] },
            "rst": { "direction": "input", "bits": [5] },
            "q": { "direction": "output", "bits": [6] }
          },
          "cells": {
            "clk_ib": {
              "type": "IBUF",
              "attributes": { "NEXTPNR_BEL": "X0Y1/IOBA" },
              "port_directions": { "I": "input", "O": "output" },
              "connections": { "I": [2], "O": [10] }
            },
            "d_ib": {
              "type": "IBUF",
              "attributes": { "NEXTPNR_BEL": "X0Y2/IOBA" },
              "port_directions": { "I": "input", "O": "output" },
              "connections": { "I": [3], "O": [11] }
            },
            "ce_ib": {
              "type": "IBUF",
              "attributes": { "NEXTPNR_BEL": "X0Y3/IOBA" },
              "port_directions": { "I": "input", "O": "output" },
              "connections": { "I": [4], "O": [12] }
            },
            "rst_ib": {
              "type": "IBUF",
              "attributes": { "NEXTPNR_BEL": "X0Y4/IOBA" },
              "port_directions": { "I": "input", "O": "output" },
              "connections": { "I": [5], "O": [13] }
            },
            "u_rst_buf": {
              "type": "LUT1",
              "parameters": { "INIT": "10" },
              "attributes": { "NEXTPNR_BEL": "X1Y1/LUT0" },
              "port_directions": { "I0": "input", "F": "output" },
              "connections": { "I0": [13], "F": [14] }
            },
            "u_ff": {
              "type": "DFFRE",
              "attributes": { "NEXTPNR_BEL": "X1Y1/DFF0" },
              "port_directions": { "D": "input", "CLK": "input", "CE": "input", "RESET": "input", "Q": "output" },
              "connections": { "D": [11], "CLK": [10], "CE": [12], "RESET": [14], "Q": [15] }
            },
            "q_ob": {
              "type": "OBUF",
              "attributes": { "NEXTPNR_BEL": "X0Y5/IOBA" },
              "port_directions": { "I": "input", "O": "output" },
              "connections": { "I": [15], "O": [6] }
            }
          },
          "netnames": {
            "n_clk": { "bits": [10], "attributes": { "ROUTING": "X0Y1/O;;1;X1Y1/CLK0;P_CLK;1" } },
            "n_d":   { "bits": [11], "attributes": { "ROUTING": "X0Y2/O;;1;X1Y1/D0;P_D;1" } },
            "n_ce":  { "bits": [12], "attributes": { "ROUTING": "X0Y3/O;;1;X1Y1/CE0;P_CE;1" } },
            "n_rst": { "bits": [13], "attributes": { "ROUTING": "X0Y4/O;;1;X1Y1/A0;P_RST_IN;1" } },
            "n_rst2":{ "bits": [14], "attributes": { "ROUTING": "X1Y1/F0;;1;X1Y1/LSR0;P_LSR;1" } },
            "n_q":   { "bits": [15], "attributes": { "ROUTING": "X1Y1/Q0;;1;X0Y5/I;P_Q;1" } }
          }
        }
      }
    }"#;

    let mut resolver = TestGowinResolver::new();
    resolver.pin("X0Y1/IOBA", "O", "X0Y1/O");
    resolver.pin("X0Y2/IOBA", "O", "X0Y2/O");
    resolver.pin("X0Y3/IOBA", "O", "X0Y3/O");
    resolver.pin("X0Y4/IOBA", "O", "X0Y4/O");
    resolver.pin("X1Y1/LUT0", "I0", "X1Y1/A0");
    resolver.pin("X1Y1/LUT0", "F", "X1Y1/F0");
    resolver.pin("X1Y1/DFF0", "CLK", "X1Y1/CLK0");
    resolver.pin("X1Y1/DFF0", "D", "X1Y1/D0");
    resolver.pin("X1Y1/DFF0", "CE", "X1Y1/CE0");
    resolver.pin("X1Y1/DFF0", "RESET", "X1Y1/LSR0");
    resolver.pin("X1Y1/DFF0", "SET", "X1Y1/LSR0");
    resolver.pin("X1Y1/DFF0", "CLEAR", "X1Y1/LSR0");
    resolver.pin("X1Y1/DFF0", "Q", "X1Y1/Q0");
    resolver.pin("X0Y5/IOBA", "I", "X0Y5/I");
    resolver.pip("P_CLK", "X0Y1/O", "X1Y1/CLK0");
    resolver.pip("P_D", "X0Y2/O", "X1Y1/D0");
    resolver.pip("P_CE", "X0Y3/O", "X1Y1/CE0");
    resolver.pip("P_RST_IN", "X0Y4/O", "X1Y1/A0");
    resolver.pip("P_LSR", "X1Y1/F0", "X1Y1/LSR0");
    resolver.pip("P_Q", "X1Y1/Q0", "X0Y5/I");

    assert!(verify_gowin_pnr_json(&ref_nl, base_json, None, Some(&resolver)).is_fully_verified());

    // Mutation 1: DFFRE -> DFFCE (sync reset -> async clear) in FULL routing mode -> Counterexample on ARST!
    let m_async = base_json
        .replace("\"type\": \"DFFRE\"", "\"type\": \"DFFCE\"")
        .replace("\"RESET\"", "\"CLEAR\"");
    let v_async = verify_gowin_pnr_json(&ref_nl, &m_async, None, Some(&resolver));
    assert!(
        matches!(v_async.result, EquivalenceResult::Counterexample(ref msg)
            if msg.contains("u_ff.ARST") && msg.contains("rst[0]=1")),
        "expected concrete Counterexample on u_ff.ARST with rst[0]=1, got: {v_async:?}"
    );

    // Mutation 2: DFFRE -> DFFNRE (posedge -> negedge) in FULL routing mode -> Counterexample on CLK!
    let m_nclk = base_json.replace("\"type\": \"DFFRE\"", "\"type\": \"DFFNRE\"");
    let v_nclk = verify_gowin_pnr_json(&ref_nl, &m_nclk, None, Some(&resolver));
    assert!(
        matches!(v_nclk.result, EquivalenceResult::Counterexample(ref msg) if msg.contains("u_ff.CLK")),
        "expected Counterexample on u_ff.CLK for DFFRE->DFFNRE, got: {v_nclk:?}"
    );

    // Mutation 3: Invert reset polarity in driving LUT1 ("10" -> "01") -> Counterexample on u_ff.D!
    let m_pol = base_json.replace("\"INIT\": \"10\"", "\"INIT\": \"01\"");
    let v_pol = verify_gowin_pnr_json(&ref_nl, &m_pol, None, Some(&resolver));
    assert!(
        matches!(v_pol.result, EquivalenceResult::Counterexample(ref msg) if msg.contains("u_ff.D")),
        "expected Counterexample on u_ff.D for reset polarity inversion, got: {v_pol:?}"
    );

    // Regression (Sol #2): `LATCH=1` on DFF MUST fail closed (`NotVerified`)!
    let m_latch = base_json.replace(
        "\"NEXTPNR_BEL\": \"X1Y1/DFF0\"",
        "\"NEXTPNR_BEL\": \"X1Y1/DFF0\", \"LATCH\": \"1\"",
    );
    let v_latch = verify_gowin_pnr_json(&ref_nl, &m_latch, None, Some(&resolver));
    assert!(
        matches!(v_latch.result, EquivalenceResult::NotVerified(ref msg) if msg.contains("latch")),
        "expected NotVerified on LATCH=1, got: {v_latch:?}"
    );

    // Regression (Sol #3): Bogus BEL name `X65535Y65535/DFFbogus` MUST fail closed (`NotVerified`)!
    let m_bogus_bel = base_json.replace("X1Y1/DFF0", "X65535Y65535/DFFbogus");
    let v_bogus = verify_gowin_pnr_json(&ref_nl, &m_bogus_bel, None, None);
    assert!(
        matches!(v_bogus.result, EquivalenceResult::NotVerified(_)),
        "expected NotVerified on bogus BEL name, got: {v_bogus:?}"
    );
}

#[test]
fn gowin_alu_add_and_fail_closed_checks() {
    let mut ref_nl = Netlist::new("top");
    let a = ref_nl.add_net("a");
    let b = ref_nl.add_net("b");
    let s = ref_nl.add_net("s");
    let co = ref_nl.add_net("co");
    for (name, dir, net) in [
        ("a", PortDir::Input, a),
        ("b", PortDir::Input, b),
        ("s", PortDir::Output, s),
        ("co", PortDir::Output, co),
    ] {
        ref_nl.top_ports.push(TopPort {
            name: name.into(),
            dir,
            bits: vec![Signal::Net(net)],
        });
    }
    let alu = ref_nl.add_cell("u_add", "ALU");
    ref_nl.cells[alu.0 as usize]
        .params
        .insert("ALU_MODE".into(), "0".into());
    ref_nl.connect(alu, "I0", PortDir::Input, a).unwrap();
    ref_nl.connect(alu, "I1", PortDir::Input, b).unwrap();
    ref_nl
        .connect_signal(alu, "CIN", PortDir::Input, Signal::Const(ConstBit::One))
        .unwrap();
    ref_nl.connect(alu, "SUM", PortDir::Output, s).unwrap();
    ref_nl.connect(alu, "COUT", PortDir::Output, co).unwrap();

    let pnr_json = r#"{
      "modules": {
        "top": {
          "ports": {
            "a": { "direction": "input", "bits": [2] },
            "b": { "direction": "input", "bits": [3] },
            "s": { "direction": "output", "bits": [4] },
            "co": { "direction": "output", "bits": [5] }
          },
          "cells": {
            "u_cin": {
              "type": "ALU",
              "parameters": { "ALU_MODE": "ONE2C" },
              "attributes": { "NEXTPNR_BEL": "X1Y1/ALU0" },
              "port_directions": { "COUT": "output" },
              "connections": { "COUT": [6] }
            },
            "u_add": {
              "type": "ALU",
              "parameters": { "ALU_MODE": "0" },
              "attributes": { "NEXTPNR_BEL": "X1Y1/ALU1" },
              "port_directions": { "I0": "input", "I1": "input", "CIN": "input", "SUM": "output", "COUT": "output" },
              "connections": { "I0": [2], "I1": [3], "CIN": [6], "SUM": [4], "COUT": [7] }
            },
            "u_cout": {
              "type": "ALU",
              "parameters": { "ALU_MODE": "C2L" },
              "attributes": { "NEXTPNR_BEL": "X1Y1/ALU2" },
              "port_directions": { "CIN": "input", "SUM": "output" },
              "connections": { "CIN": [7], "SUM": [5] }
            }
          },
          "netnames": {}
        }
      }
    }"#;

    assert!(verify_gowin_pnr_json(&ref_nl, pnr_json, None, None).is_verified());

    // Mutation: ONE2C -> C2L (carry-in 1 -> 0) -> Counterexample!
    let m_cin = pnr_json.replace("\"ALU_MODE\": \"ONE2C\"", "\"ALU_MODE\": \"C2L\"");
    let v_cin = verify_gowin_pnr_json(&ref_nl, &m_cin, None, None);
    assert!(
        matches!(v_cin.result, EquivalenceResult::Counterexample(_)),
        "expected Counterexample on ALU carry-in flip, got: {v_cin:?}"
    );

    // Regression (Sol #2, R2 #2, R3 #1): test C2L RAW_ALU_LUT with valid 16/32-bit
    // binary controls and reject whitespace-padded, short binary, and hex strings.
    let mut c2l_ref = Netlist::new("top");
    let cin_in = c2l_ref.add_net("cin_in");
    let a2 = c2l_ref.add_net("a");
    let b2 = c2l_ref.add_net("b");
    let s2 = c2l_ref.add_net("s");
    for (name, dir, net) in [
        ("cin_in", PortDir::Input, cin_in),
        ("a", PortDir::Input, a2),
        ("b", PortDir::Input, b2),
        ("s", PortDir::Output, s2),
    ] {
        c2l_ref.top_ports.push(TopPort {
            name: name.into(),
            dir,
            bits: vec![Signal::Net(net)],
        });
    }
    let alu2 = c2l_ref.add_cell("u_add", "ALU");
    c2l_ref.cells[alu2.0 as usize]
        .params
        .insert("ALU_MODE".into(), "0".into());
    c2l_ref.connect(alu2, "I0", PortDir::Input, a2).unwrap();
    c2l_ref.connect(alu2, "I1", PortDir::Input, b2).unwrap();
    c2l_ref
        .connect(alu2, "CIN", PortDir::Input, cin_in)
        .unwrap();
    c2l_ref.connect(alu2, "SUM", PortDir::Output, s2).unwrap();

    let c2l_json_tpl = r#"{
      "modules": {
        "top": {
          "ports": {
            "cin_in": { "direction": "input", "bits": [2] },
            "a": { "direction": "input", "bits": [3] },
            "b": { "direction": "input", "bits": [4] },
            "s": { "direction": "output", "bits": [5] }
          },
          "cells": {
            "u_cin": {
              "type": "ALU",
              "parameters": { "ALU_MODE": "C2L", "CIN_NETTYPE": "LOGIC", "RAW_ALU_LUT": "__RAW__" },
              "attributes": { "NEXTPNR_BEL": "X1Y1/ALU0" },
              "port_directions": { "I0": "input", "COUT": "output" },
              "connections": { "I0": [2], "COUT": [6] }
            },
            "u_add": {
              "type": "ALU",
              "parameters": { "ALU_MODE": "0" },
              "attributes": { "NEXTPNR_BEL": "X1Y1/ALU1" },
              "port_directions": { "I0": "input", "I1": "input", "CIN": "input", "SUM": "output" },
              "connections": { "I0": [3], "I1": [4], "CIN": [6], "SUM": [5] }
            }
          },
          "netnames": {}
        }
      }
    }"#;

    for good_raw in ["0000000000001010", "00000000000000000000000000001010"] {
        let j = c2l_json_tpl.replace("__RAW__", good_raw);
        let v = verify_gowin_pnr_json(&c2l_ref, &j, None, None);
        assert!(
            v.is_verified(),
            "expected Verified for C2L RAW_ALU_LUT={good_raw}, got: {v:?}"
        );
    }
    for bad_raw in [" 0000000000001010 ", "1010", "0xA", "0000000000000000"] {
        let j = c2l_json_tpl.replace("__RAW__", bad_raw);
        let v = verify_gowin_pnr_json(&c2l_ref, &j, None, None);
        assert!(
            matches!(v.result, EquivalenceResult::NotVerified(_)),
            "expected NotVerified for C2L RAW_ALU_LUT=`{bad_raw}`, got: {v:?}"
        );
    }

    // Fail-closed: duplicate NEXTPNR_BEL -> NotVerified.
    let m_dup_bel = pnr_json.replace("X1Y1/ALU1", "X1Y1/ALU0");
    let v_dup = verify_gowin_pnr_json(&ref_nl, &m_dup_bel, None, None);
    assert!(
        matches!(v_dup.result, EquivalenceResult::NotVerified(ref msg) if msg.contains("duplicate")),
        "expected NotVerified on duplicate NEXTPNR_BEL, got: {v_dup:?}"
    );

    // Fail-closed: unsupported cell (BSRAM) -> NotVerified.
    let bad_cell = pnr_json.replace("\"type\": \"ALU\"", "\"type\": \"BSRAM\"");
    let v_bad = verify_gowin_pnr_json(&ref_nl, &bad_cell, None, None);
    assert!(
        matches!(v_bad.result, EquivalenceResult::NotVerified(_)),
        "expected NotVerified on unsupported primitive, got: {v_bad:?}"
    );
}
