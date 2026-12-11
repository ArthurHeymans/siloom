use siloom_ir::{ConstBit, Netlist, PortDir, Signal, TopPort};
use siloom_verify::{MapWireResolver, RoutingCoverage, VerdictOutcome, verify_gowin_pnr_json};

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
        range: Default::default(),
    });
    nl.top_ports.push(TopPort {
        name: "b".into(),
        dir: PortDir::Input,
        bits: vec![Signal::Net(b)],
        range: Default::default(),
    });
    nl.top_ports.push(TopPort {
        name: "y".into(),
        dir: PortDir::Output,
        bits: vec![Signal::Net(y)],
        range: Default::default(),
    });

    let ib_a = nl.add_cell("a_ibuf", "IBUF");
    nl.connect(ib_a, "I", PortDir::Input, a).unwrap();
    nl.connect(ib_a, "O", PortDir::Output, a_buf).unwrap();

    let ib_b = nl.add_cell("b_ibuf", "IBUF");
    nl.connect(ib_b, "I", PortDir::Input, b).unwrap();
    nl.connect(ib_b, "O", PortDir::Output, b_buf).unwrap();

    let lut = nl.add_cell("u_nand", "LUT2");
    nl.cells[lut].params.insert("INIT".into(), "0111".into());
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
    assert_eq!(v_ep.coverage(), Some(RoutingCoverage::EndpointsOnly));

    let mut resolver = MapWireResolver::default();
    resolver.add_bel_pin("X0Y1/IOBA", "O", "X0Y1/O");
    resolver.add_bel_pin("X0Y2/IOBA", "O", "X0Y2/O");
    resolver.add_bel_pin("X1Y1/LUT0", "I2", "X1Y1/C0");
    resolver.add_bel_pin("X1Y1/LUT0", "I3", "X1Y1/D0");
    resolver.add_bel_pin("X1Y1/LUT0", "F", "X1Y1/F0");
    resolver.add_bel_pin("X0Y3/IOBA", "I", "X0Y3/I");
    resolver.add_pip("P_A_TO_C0", "X0Y1/O", "X1Y1/C0");
    resolver.add_pip("P_B_TO_D0", "X0Y2/O", "X1Y1/D0");
    resolver.add_pip("P_F0_TO_Y", "X1Y1/F0", "X0Y3/I");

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
        range: Default::default(),
    });
    ref_nl.top_ports.push(TopPort {
        name: "b".into(),
        dir: PortDir::Input,
        bits: vec![Signal::Net(b)],
        range: Default::default(),
    });
    ref_nl.top_ports.push(TopPort {
        name: "y".into(),
        dir: PortDir::Output,
        bits: vec![Signal::Net(y)],
        range: Default::default(),
    });
    let lut = ref_nl.add_cell("u_andnot", "LUT2");
    ref_nl.cells[lut]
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

    let mut resolver = MapWireResolver::default();
    resolver.add_bel_pin("X0Y1/IOBA", "O", "X0Y1/O");
    resolver.add_bel_pin("X0Y2/IOBA", "O", "X0Y2/O");
    resolver.add_bel_pin("X1Y1/LUT0", "I0", "X1Y1/A0");
    resolver.add_bel_pin("X1Y1/LUT0", "I1", "X1Y1/B0");
    resolver.add_bel_pin("X1Y1/LUT0", "F", "X1Y1/F0");
    resolver.add_bel_pin("X0Y3/IOBA", "I", "X0Y3/I");
    resolver.add_pip("P_A_TO_A0", "X0Y1/O", "X1Y1/A0");
    resolver.add_pip("P_B_TO_B0", "X0Y2/O", "X1Y1/B0");
    resolver.add_pip("P_A_TO_B0", "X0Y1/O", "X1Y1/B0");
    resolver.add_pip("P_B_TO_A0", "X0Y2/O", "X1Y1/A0");
    resolver.add_pip("P_F0_TO_Y", "X1Y1/F0", "X0Y3/I");

    assert!(verify_gowin_pnr_json(&ref_nl, base_json, None, Some(&resolver)).is_fully_verified());

    // Mutation 1: Flip LUT INIT bit 0 ("0010" -> "0011") -> Counterexample at a=0, b=0!
    let m_init = base_json.replace("\"INIT\": \"0010\"", "\"INIT\": \"0011\"");
    let v_init = verify_gowin_pnr_json(&ref_nl, &m_init, None, Some(&resolver));
    assert!(
        matches!(v_init.outcome, VerdictOutcome::Refuted(ref msg)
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
        matches!(v_ep.outcome, VerdictOutcome::Inconclusive(ref msg) if msg.contains("endpoint mismatch")),
        "expected NotVerified endpoint mismatch, got: {v_ep:?}"
    );
    let v_full = verify_gowin_pnr_json(&ref_nl, &m_route_only, None, Some(&resolver));
    assert!(
        matches!(v_full.outcome, VerdictOutcome::Refuted(ref msg) if msg.contains("y[0]")),
        "expected Counterexample from full ROUTING reconstruction, got: {v_full:?}"
    );

    // Regression (Sol #1): PIP whose dst_wire != triple's wire (`X1Y1/A0;P_A_TO_B0;1`) MUST fail closed!
    let m_bad_pip_dst = base_json.replace("X1Y1/A0;P_A_TO_A0;1", "X1Y1/A0;P_A_TO_B0;1");
    let v_bad_dst = verify_gowin_pnr_json(&ref_nl, &m_bad_pip_dst, None, Some(&resolver));
    assert!(
        matches!(v_bad_dst.outcome, VerdictOutcome::Inconclusive(_)),
        "expected NotVerified when PIP dst wire disagrees with ROUTING wire, got: {v_bad_dst:?}"
    );

    // Regression (Sol #1): Fabricated root wire (`X9Y9/FAKE;;1`) MUST fail closed!
    let m_fake_root = base_json.replace(
        "X0Y1/O;;1;X1Y1/A0;P_A_TO_A0;1",
        "X0Y1/O;;1;X9Y9/FAKE;;1;X1Y1/A0;P_A_TO_A0;1",
    );
    let v_fake = verify_gowin_pnr_json(&ref_nl, &m_fake_root, None, Some(&resolver));
    assert!(
        matches!(v_fake.outcome, VerdictOutcome::Inconclusive(ref msg) if msg.contains("fabricated root")),
        "expected NotVerified on fabricated root wire, got: {v_fake:?}"
    );

    // Regression (Sol #3): Wrong-typed `ROUTING: []` MUST fail closed!
    let m_bad_routing_type = base_json.replace(
        "\"ROUTING\": \"X0Y1/O;;1;X1Y1/A0;P_A_TO_A0;1\"",
        "\"ROUTING\": []",
    );
    let v_bad_rt = verify_gowin_pnr_json(&ref_nl, &m_bad_routing_type, None, None);
    assert!(
        matches!(v_bad_rt.outcome, VerdictOutcome::Inconclusive(ref msg) if msg.contains("non-string")),
        "expected NotVerified on non-string ROUTING, got: {v_bad_rt:?}"
    );

    // Regression (Sol #3): Empty `ROUTING: ""` on inter-tile net MUST fail closed in EndpointsOnly!
    let m_empty_rt = base_json.replace(
        "\"ROUTING\": \"X0Y1/O;;1;X1Y1/A0;P_A_TO_A0;1\"",
        "\"ROUTING\": \"\"",
    );
    let v_empty_rt = verify_gowin_pnr_json(&ref_nl, &m_empty_rt, None, None);
    assert!(
        matches!(v_empty_rt.outcome, VerdictOutcome::Inconclusive(ref msg) if msg.contains("ROUTING")),
        "expected NotVerified on empty inter-tile ROUTING, got: {v_empty_rt:?}"
    );

    // Regression (Sol R2 #4): Deleting `ROUTING` on an inter-tile net MUST fail closed in EndpointsOnly!
    let m_del_rt = base_json.replace("\"ROUTING\": \"X0Y1/O;;1;X1Y1/A0;P_A_TO_A0;1\"", "");
    let v_del_rt = verify_gowin_pnr_json(&ref_nl, &m_del_rt, None, None);
    assert!(
        matches!(v_del_rt.outcome, VerdictOutcome::Inconclusive(ref msg) if msg.contains("ROUTING")),
        "expected NotVerified on missing inter-tile ROUTING, got: {v_del_rt:?}"
    );

    // Regression (Sol R2 #1): Behavioral pad attribute `OPENDRAIN: "ON"` MUST fail closed!
    let m_od = base_json.replace(
        "\"NEXTPNR_BEL\": \"X0Y3/IOBA\"",
        "\"NEXTPNR_BEL\": \"X0Y3/IOBA\", \"OPENDRAIN\": \"ON\"",
    );
    let v_od = verify_gowin_pnr_json(&ref_nl, &m_od, None, Some(&resolver));
    assert!(
        matches!(v_od.outcome, VerdictOutcome::Inconclusive(ref msg) if msg.contains("OPENDRAIN")),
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
            range: Default::default(),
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

    let mut resolver = MapWireResolver::default();
    resolver.add_bel_pin("X0Y1/IOBA", "O", "X0Y1/O");
    resolver.add_bel_pin("X0Y2/IOBA", "O", "X0Y2/O");
    resolver.add_bel_pin("X0Y3/IOBA", "O", "X0Y3/O");
    resolver.add_bel_pin("X0Y4/IOBA", "O", "X0Y4/O");
    resolver.add_bel_pin("X1Y1/LUT0", "I0", "X1Y1/A0");
    resolver.add_bel_pin("X1Y1/LUT0", "F", "X1Y1/F0");
    resolver.add_bel_pin("X1Y1/DFF0", "CLK", "X1Y1/CLK0");
    resolver.add_bel_pin("X1Y1/DFF0", "D", "X1Y1/D0");
    resolver.add_bel_pin("X1Y1/DFF0", "CE", "X1Y1/CE0");
    resolver.add_bel_pin("X1Y1/DFF0", "RESET", "X1Y1/LSR0");
    resolver.add_bel_pin("X1Y1/DFF0", "SET", "X1Y1/LSR0");
    resolver.add_bel_pin("X1Y1/DFF0", "CLEAR", "X1Y1/LSR0");
    resolver.add_bel_pin("X1Y1/DFF0", "Q", "X1Y1/Q0");
    resolver.add_bel_pin("X0Y5/IOBA", "I", "X0Y5/I");
    resolver.add_pip("P_CLK", "X0Y1/O", "X1Y1/CLK0");
    resolver.add_pip("P_D", "X0Y2/O", "X1Y1/D0");
    resolver.add_pip("P_CE", "X0Y3/O", "X1Y1/CE0");
    resolver.add_pip("P_RST_IN", "X0Y4/O", "X1Y1/A0");
    resolver.add_pip("P_LSR", "X1Y1/F0", "X1Y1/LSR0");
    resolver.add_pip("P_Q", "X1Y1/Q0", "X0Y5/I");

    assert!(verify_gowin_pnr_json(&ref_nl, base_json, None, Some(&resolver)).is_fully_verified());

    // Mutation 1: DFFRE -> DFFCE (sync reset -> async clear) in FULL routing mode -> Counterexample on ARST!
    let m_async = base_json
        .replace("\"type\": \"DFFRE\"", "\"type\": \"DFFCE\"")
        .replace("\"RESET\"", "\"CLEAR\"");
    let v_async = verify_gowin_pnr_json(&ref_nl, &m_async, None, Some(&resolver));
    assert!(
        matches!(v_async.outcome, VerdictOutcome::Refuted(ref msg)
            if msg.contains("u_ff.ARST") && msg.contains("rst[0]=1")),
        "expected concrete Counterexample on u_ff.ARST with rst[0]=1, got: {v_async:?}"
    );

    // Mutation 2: DFFRE -> DFFNRE (posedge -> negedge) in FULL routing mode -> Counterexample on CLK!
    let m_nclk = base_json.replace("\"type\": \"DFFRE\"", "\"type\": \"DFFNRE\"");
    let v_nclk = verify_gowin_pnr_json(&ref_nl, &m_nclk, None, Some(&resolver));
    assert!(
        matches!(v_nclk.outcome, VerdictOutcome::Refuted(ref msg) if msg.contains("u_ff.CLK")),
        "expected Counterexample on u_ff.CLK for DFFRE->DFFNRE, got: {v_nclk:?}"
    );

    // Mutation 3: Invert reset polarity in driving LUT1 ("10" -> "01") -> Counterexample on u_ff.D!
    let m_pol = base_json.replace("\"INIT\": \"10\"", "\"INIT\": \"01\"");
    let v_pol = verify_gowin_pnr_json(&ref_nl, &m_pol, None, Some(&resolver));
    assert!(
        matches!(v_pol.outcome, VerdictOutcome::Refuted(ref msg) if msg.contains("u_ff.D")),
        "expected Counterexample on u_ff.D for reset polarity inversion, got: {v_pol:?}"
    );

    // Regression (Sol #2): `LATCH=1` on DFF MUST fail closed (`NotVerified`)!
    let m_latch = base_json.replace(
        "\"NEXTPNR_BEL\": \"X1Y1/DFF0\"",
        "\"NEXTPNR_BEL\": \"X1Y1/DFF0\", \"LATCH\": \"1\"",
    );
    let v_latch = verify_gowin_pnr_json(&ref_nl, &m_latch, None, Some(&resolver));
    assert!(
        matches!(v_latch.outcome, VerdictOutcome::Inconclusive(ref msg) if msg.contains("latch")),
        "expected NotVerified on LATCH=1, got: {v_latch:?}"
    );

    // Regression (Sol #3): Bogus BEL name `X65535Y65535/DFFbogus` MUST fail closed (`NotVerified`)!
    let m_bogus_bel = base_json.replace("X1Y1/DFF0", "X65535Y65535/DFFbogus");
    let v_bogus = verify_gowin_pnr_json(&ref_nl, &m_bogus_bel, None, None);
    assert!(
        matches!(v_bogus.outcome, VerdictOutcome::Inconclusive(_)),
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
            range: Default::default(),
        });
    }
    let alu = ref_nl.add_cell("u_add", "ALU");
    ref_nl.cells[alu]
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
        matches!(v_cin.outcome, VerdictOutcome::Refuted(_)),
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
            range: Default::default(),
        });
    }
    let alu2 = c2l_ref.add_cell("u_add", "ALU");
    c2l_ref.cells[alu2]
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
            matches!(v.outcome, VerdictOutcome::Inconclusive(_)),
            "expected NotVerified for C2L RAW_ALU_LUT=`{bad_raw}`, got: {v:?}"
        );
    }

    // Fail-closed: duplicate NEXTPNR_BEL -> NotVerified.
    let m_dup_bel = pnr_json.replace("X1Y1/ALU1", "X1Y1/ALU0");
    let v_dup = verify_gowin_pnr_json(&ref_nl, &m_dup_bel, None, None);
    assert!(
        matches!(v_dup.outcome, VerdictOutcome::Inconclusive(ref msg) if msg.contains("duplicate")),
        "expected NotVerified on duplicate NEXTPNR_BEL, got: {v_dup:?}"
    );

    // Fail-closed: unsupported cell (BSRAM) -> NotVerified.
    let bad_cell = pnr_json.replace("\"type\": \"ALU\"", "\"type\": \"BSRAM\"");
    let v_bad = verify_gowin_pnr_json(&ref_nl, &bad_cell, None, None);
    assert!(
        matches!(v_bad.outcome, VerdictOutcome::Inconclusive(_)),
        "expected NotVerified on unsupported primitive, got: {v_bad:?}"
    );
}

/// Reference netlist with one `SDPB` of data width `width` (two address bits
/// per port, two data bits in and out), and the matching placed `SDP` as PNR
/// JSON. Top-level bits: clk=2, we=3, a=4..5, b=6..7, d=8..9, q=10..11.
fn sdp_fixture(width: u32) -> (Netlist, serde_json::Value) {
    use serde_json::json;
    let mut nl = Netlist::new("top");
    let port = |nl: &mut Netlist, name: &str, dir: PortDir, n: usize| {
        let nets: Vec<_> = (0..n).map(|i| nl.add_net(format!("{name}{i}"))).collect();
        nl.top_ports.push(TopPort {
            name: name.into(),
            dir,
            bits: nets.iter().copied().map(Signal::Net).collect(),
            range: Default::default(),
        });
        nets
    };
    let clk = port(&mut nl, "clk", PortDir::Input, 1)[0];
    let we = port(&mut nl, "we", PortDir::Input, 1)[0];
    let a = port(&mut nl, "a", PortDir::Input, 2);
    let b = port(&mut nl, "b", PortDir::Input, 2);
    let d = port(&mut nl, "d", PortDir::Input, 2);
    let q = port(&mut nl, "q", PortDir::Output, 2);
    let zero = Signal::Const(ConstBit::Zero);
    let one = Signal::Const(ConstBit::One);
    let ram = nl.add_cell("ram", "SDPB");
    for (k, v) in [
        ("BIT_WIDTH_0", width.to_string()),
        ("BIT_WIDTH_1", width.to_string()),
        ("READ_MODE", "0".into()),
        ("BLK_SEL_0", "000".into()),
        ("BLK_SEL_1", "000".into()),
        ("RESET_MODE", "SYNC".into()),
    ] {
        nl.cells[ram].params.insert(k.into(), v);
    }
    let mut inputs: Vec<(String, Signal)> = vec![
        ("CLKA".into(), Signal::Net(clk)),
        ("CEA".into(), Signal::Net(we)),
        ("RESETA".into(), zero),
        ("CLKB".into(), Signal::Net(clk)),
        ("CEB".into(), one),
        ("RESETB".into(), zero),
        ("OCE".into(), one),
    ];
    for i in 0..14 {
        let addr = |bits: &[siloom_ir::NetId]| match i {
            5 | 6 => Signal::Net(bits[i - 5]),
            _ => zero,
        };
        inputs.push((format!("ADA[{i}]"), addr(&a)));
        inputs.push((format!("ADB[{i}]"), addr(&b)));
    }
    for i in 0..3 {
        inputs.push((format!("BLKSELA[{i}]"), zero));
        inputs.push((format!("BLKSELB[{i}]"), zero));
    }
    for i in 0..width as usize {
        inputs.push((
            format!("DI[{i}]"),
            d.get(i).map_or(zero, |&n| Signal::Net(n)),
        ));
    }
    for (pin, sig) in &inputs {
        nl.connect_signal(ram, pin, PortDir::Input, *sig).unwrap();
    }
    for (i, &n) in q.iter().enumerate() {
        nl.connect(ram, &format!("DO[{i}]"), PortDir::Output, n)
            .unwrap();
    }

    // Placed block: physical pin names, data pins per the Gowin layout.
    let wide = matches!(width, 32 | 36);
    let parity = |i: u32| if matches!(width, 16 | 32) { i / 8 } else { 0 };
    let bit = |sig: Signal| match sig {
        Signal::Net(n) => json!(n.0 + 2),
        Signal::Const(ConstBit::One) => json!("1"),
        Signal::Const(_) => json!("0"),
    };
    let mut conns = serde_json::Map::new();
    let mut dirs = serde_json::Map::new();
    for (pin, sig) in &inputs {
        let phys = match pin.strip_prefix("DI[") {
            Some(rest) => {
                let i: u32 = rest.trim_end_matches(']').parse().unwrap();
                format!("DI{}", i + parity(i))
            }
            None => pin.replace(['[', ']'], ""),
        };
        conns.insert(phys.clone(), json!([bit(*sig)]));
        dirs.insert(phys, json!("input"));
    }
    for (pin, v) in [
        ("OCEB", "1"),
        ("WREA", "1"),
        ("WREB", if wide { "1" } else { "0" }),
    ] {
        conns.insert(pin.into(), json!([v]));
        dirs.insert(pin.into(), json!("input"));
    }
    for (i, &n) in q.iter().enumerate() {
        let i = i as u32;
        let phys = format!("DO{}", ((if wide { 0 } else { 18 }) + i + parity(i)) % 36);
        conns.insert(phys.clone(), json!([n.0 + 2]));
        dirs.insert(phys, json!("output"));
    }
    let w = format!("{width:032b}");
    let ports: serde_json::Map<String, serde_json::Value> = nl
        .top_ports
        .iter()
        .map(|p| {
            let dir = if p.dir == PortDir::Input {
                "input"
            } else {
                "output"
            };
            let bits: Vec<_> = p.bits.iter().map(|&s| bit(s)).collect();
            (p.name.clone(), json!({ "direction": dir, "bits": bits }))
        })
        .collect();
    let doc = json!({ "modules": { "top": {
        "ports": ports,
        "cells": { "ram": {
            "type": "SDP",
            "parameters": {
                "BIT_WIDTH_0": w, "BIT_WIDTH_1": w, "BLK_SEL_0": "000", "BLK_SEL_1": "000",
                "READ_MODE": "0", "RESET_MODE": "SYNC"
            },
            "attributes": { "NEXTPNR_BEL": "X10Y9/BSRAM", "BSRAM_SUBTYPE": "" },
            "port_directions": dirs,
            "connections": conns
        } },
        "netnames": {}
    } } });
    (nl, doc)
}

type Mutation<'a> = dyn Fn(&mut serde_json::Value) + 'a;

#[test]
fn gowin_block_ram_is_checked_as_an_opaque_box() {
    for width in [8, 32] {
        let (reference, doc) = sdp_fixture(width);
        let check = |mutate: &Mutation<'_>| {
            let mut d = doc.clone();
            mutate(&mut d["modules"]["top"]["cells"]["ram"]);
            verify_gowin_pnr_json(&reference, &d.to_string(), None, None).outcome
        };
        assert!(
            matches!(
                check(&|_| {}),
                VerdictOutcome::Proved {
                    ref unmodeled,
                    ..
                } if unmodeled.len() == 1
            ),
            "width {width}"
        );

        let (do0, do1) = if width == 32 {
            ("DO0", "DO1")
        } else {
            ("DO18", "DO19")
        };
        let swapped = check(&|c| {
            let conns = &mut c["connections"];
            let first = conns[do0].clone();
            conns[do0] = conns[do1].clone();
            conns[do1] = first;
        });
        assert!(matches!(swapped, VerdictOutcome::Refuted(_)), "{swapped:?}");
        let swapped_in = check(&|c| {
            let conns = &mut c["connections"];
            let first = conns["DI0"].clone();
            conns["DI0"] = conns["DI1"].clone();
            conns["DI1"] = first;
        });
        assert!(
            matches!(swapped_in, VerdictOutcome::Refuted(_)),
            "{swapped_in:?}"
        );

        let rejected: [(&str, &Mutation<'_>); 14] = [
            ("missing WREA", &|c| {
                c["connections"].as_object_mut().unwrap().remove("WREA");
            }),
            ("missing OCEB", &|c| {
                c["connections"].as_object_mut().unwrap().remove("OCEB");
            }),
            ("OCEB != OCE", &|c| {
                c["connections"]["OCEB"] = serde_json::json!(["0"])
            }),
            ("wrong WREB", &|c| {
                let v = if width == 32 { "0" } else { "1" };
                c["connections"]["WREB"] = serde_json::json!([v]);
            }),
            ("unconnected CEA", &|c| {
                c["connections"].as_object_mut().unwrap().remove("CEA");
            }),
            ("connection without direction", &|c| {
                c["connections"]["RESETX"] = serde_json::json!(["1"]);
            }),
            ("READ_MODE changed", &|c| {
                c["parameters"]["READ_MODE"] = "1".into()
            }),
            ("unknown subtype", &|c| {
                c["attributes"]["BSRAM_SUBTYPE"] = "X7".into()
            }),
            ("init without INIT_RAM_00", &|c| {
                c["parameters"]["INIT_RAM_01"] = "1".repeat(256).into();
            }),
            ("lower-case INIT_RAM key", &|c| {
                c["parameters"]["INIT_RAM_00"] = "0".repeat(256).into();
                c["parameters"]["INIT_RAM_0a"] = "1".repeat(256).into();
            }),
            ("RESET_MODE not literal", &|c| {
                c["parameters"]["RESET_MODE"] = "sync".into()
            }),
            ("BLK_SEL not raw binary", &|c| {
                c["parameters"]["BLK_SEL_0"] = "0x0".into()
            }),
            ("missing BSRAM_SUBTYPE", &|c| {
                c["attributes"]
                    .as_object_mut()
                    .unwrap()
                    .remove("BSRAM_SUBTYPE");
            }),
            ("leading-zero pin name", &|c| {
                let conns = c["connections"].as_object_mut().unwrap();
                let v = conns.remove("DI0").unwrap();
                conns.insert("DI00".into(), v);
                c["port_directions"]["DI00"] = "input".into();
            }),
        ];
        for (what, mutate) in rejected {
            let result = check(mutate);
            assert!(
                matches!(result, VerdictOutcome::Inconclusive(_)),
                "width {width}: {what} was not rejected: {result:?}"
            );
        }
    }
}

#[test]
fn gowin_dff_di_bridge_verifies_and_rejects_dual_xd_di_driver() {
    // Reference: MUX2_LUT5(LUT1(a), LUT1(b), s) -> DFF -> OBUF.
    let mut ref_nl = Netlist::new("top");
    let clk = ref_nl.add_net("clk");
    let a = ref_nl.add_net("a");
    let b = ref_nl.add_net("b");
    let s = ref_nl.add_net("s");
    let q = ref_nl.add_net("q");
    for (name, dir, net) in [
        ("clk", PortDir::Input, clk),
        ("a", PortDir::Input, a),
        ("b", PortDir::Input, b),
        ("s", PortDir::Input, s),
        ("q", PortDir::Output, q),
    ] {
        ref_nl.top_ports.push(TopPort {
            name: name.into(),
            dir,
            bits: vec![Signal::Net(net)],
            range: Default::default(),
        });
    }
    let n_f0 = ref_nl.add_net("n_f0");
    let n_f1 = ref_nl.add_net("n_f1");
    let n_of0 = ref_nl.add_net("n_of0");

    let l0 = ref_nl.add_cell("l0", "LUT1");
    ref_nl.cells[l0]
        .params
        .insert("INIT".into(), "2'b10".into());
    ref_nl.connect(l0, "I0", PortDir::Input, a).unwrap();
    ref_nl.connect(l0, "F", PortDir::Output, n_f0).unwrap();

    let l1 = ref_nl.add_cell("l1", "LUT1");
    ref_nl.cells[l1]
        .params
        .insert("INIT".into(), "2'b10".into());
    ref_nl.connect(l1, "I0", PortDir::Input, b).unwrap();
    ref_nl.connect(l1, "F", PortDir::Output, n_f1).unwrap();

    let m0 = ref_nl.add_cell("m0", "MUX2_LUT5");
    ref_nl.connect(m0, "I0", PortDir::Input, n_f0).unwrap();
    ref_nl.connect(m0, "I1", PortDir::Input, n_f1).unwrap();
    ref_nl.connect(m0, "S0", PortDir::Input, s).unwrap();
    ref_nl.connect(m0, "O", PortDir::Output, n_of0).unwrap();

    let ff = ref_nl.add_cell("u_ff", "DFF");
    ref_nl.connect(ff, "CLK", PortDir::Input, clk).unwrap();
    ref_nl.connect(ff, "D", PortDir::Input, n_of0).unwrap();
    ref_nl.connect(ff, "Q", PortDir::Output, q).unwrap();

    // PNR JSON omits the fuse-less `X1Y1/XD0/DI0` bridge (for upstream `gowin_pack`),
    // driving `X1Y1/DI0` via `X1Y1/DI0/OF0` instead.
    let base_json = r#"{
      "modules": {
        "top": {
          "ports": {
            "clk": { "direction": "input", "bits": [2] },
            "a":   { "direction": "input", "bits": [3] },
            "b":   { "direction": "input", "bits": [4] },
            "s":   { "direction": "input", "bits": [5] },
            "q":   { "direction": "output", "bits": [6] }
          },
          "cells": {
            "clk_ib": {
              "type": "IBUF",
              "attributes": { "NEXTPNR_BEL": "X0Y1/IOBA" },
              "port_directions": { "I": "input", "O": "output" },
              "connections": { "I": [2], "O": [10] }
            },
            "a_ib": {
              "type": "IBUF",
              "attributes": { "NEXTPNR_BEL": "X0Y2/IOBA" },
              "port_directions": { "I": "input", "O": "output" },
              "connections": { "I": [3], "O": [11] }
            },
            "b_ib": {
              "type": "IBUF",
              "attributes": { "NEXTPNR_BEL": "X0Y3/IOBA" },
              "port_directions": { "I": "input", "O": "output" },
              "connections": { "I": [4], "O": [12] }
            },
            "s_ib": {
              "type": "IBUF",
              "attributes": { "NEXTPNR_BEL": "X0Y4/IOBA" },
              "port_directions": { "I": "input", "O": "output" },
              "connections": { "I": [5], "O": [13] }
            },
            "l0": {
              "type": "LUT1",
              "parameters": { "INIT": "10" },
              "attributes": { "NEXTPNR_BEL": "X1Y1/LUT0" },
              "port_directions": { "I0": "input", "F": "output" },
              "connections": { "I0": [11], "F": [14] }
            },
            "l1": {
              "type": "LUT1",
              "parameters": { "INIT": "10" },
              "attributes": { "NEXTPNR_BEL": "X1Y1/LUT1" },
              "port_directions": { "I0": "input", "F": "output" },
              "connections": { "I0": [12], "F": [15] }
            },
            "m0": {
              "type": "MUX2_LUT5",
              "attributes": { "NEXTPNR_BEL": "X1Y1/MUX0" },
              "port_directions": { "I0": "input", "I1": "input", "S0": "input", "O": "output" },
              "connections": { "I0": [14], "I1": [15], "S0": [13], "O": [16] }
            },
            "u_ff": {
              "type": "DFF",
              "attributes": { "NEXTPNR_BEL": "X1Y1/DFF0" },
              "port_directions": { "CLK": "input", "D": "input", "Q": "output" },
              "connections": { "CLK": [10], "D": [16], "Q": [17] }
            },
            "q_ob": {
              "type": "OBUF",
              "attributes": { "NEXTPNR_BEL": "X0Y5/IOBA" },
              "port_directions": { "I": "input", "O": "output" },
              "connections": { "I": [17], "O": [6] }
            }
          },
          "netnames": {
            "n_clk": { "bits": [10], "attributes": { "ROUTING": "X0Y1/O;;1;X1Y1/CLK0;P_CLK;1" } },
            "n_a":   { "bits": [11], "attributes": { "ROUTING": "X0Y2/O;;1;X1Y1/A0;P_A;1" } },
            "n_b":   { "bits": [12], "attributes": { "ROUTING": "X0Y3/O;;1;X1Y1/A1;P_B;1" } },
            "n_s":   { "bits": [13], "attributes": { "ROUTING": "X0Y4/O;;1;X1Y1/SEL0;P_S;1" } },
            "n_f0":  { "bits": [14], "attributes": { "ROUTING": "X1Y1/F0;;1" } },
            "n_f1":  { "bits": [15], "attributes": { "ROUTING": "X1Y1/F1;;1" } },
            "n_of0": { "bits": [16], "attributes": { "ROUTING": "X1Y1/OF0;;1;X1Y1/DI0;X1Y1/DI0/OF0;1" } },
            "n_q":   { "bits": [17], "attributes": { "ROUTING": "X1Y1/Q0;;1;X0Y5/I;P_Q;1" } }
          }
        }
      }
    }"#;

    let mut resolver = MapWireResolver::default();
    resolver.add_bel_pin("X0Y1/IOBA", "O", "X0Y1/O");
    resolver.add_bel_pin("X0Y2/IOBA", "O", "X0Y2/O");
    resolver.add_bel_pin("X0Y3/IOBA", "O", "X0Y3/O");
    resolver.add_bel_pin("X0Y4/IOBA", "O", "X0Y4/O");
    resolver.add_bel_pin("X1Y1/LUT0", "I0", "X1Y1/A0");
    resolver.add_bel_pin("X1Y1/LUT0", "F", "X1Y1/F0");
    resolver.add_bel_pin("X1Y1/LUT1", "I0", "X1Y1/A1");
    resolver.add_bel_pin("X1Y1/LUT1", "F", "X1Y1/F1");
    resolver.add_bel_pin("X1Y1/MUX0", "I0", "X1Y1/F0");
    resolver.add_bel_pin("X1Y1/MUX0", "I1", "X1Y1/F1");
    resolver.add_bel_pin("X1Y1/MUX0", "S0", "X1Y1/SEL0");
    resolver.add_bel_pin("X1Y1/MUX0", "O", "X1Y1/OF0");
    resolver.add_bel_pin("X1Y1/DFF0", "CLK", "X1Y1/CLK0");
    resolver.add_bel_pin("X1Y1/DFF0", "D", "X1Y1/XD0");
    resolver.add_bel_pin("X1Y1/DFF0", "Q", "X1Y1/Q0");
    resolver.add_bel_pin("X0Y5/IOBA", "I", "X0Y5/I");
    resolver.add_pip("P_CLK", "X0Y1/O", "X1Y1/CLK0");
    resolver.add_pip("P_A", "X0Y2/O", "X1Y1/A0");
    resolver.add_pip("P_B", "X0Y3/O", "X1Y1/A1");
    resolver.add_pip("P_S", "X0Y4/O", "X1Y1/SEL0");
    resolver.add_pip("X1Y1/DI0/OF0", "X1Y1/OF0", "X1Y1/DI0");
    resolver.add_pip("X1Y1/XD0/F0", "X1Y1/F0", "X1Y1/XD0");
    resolver.add_pip("P_Q", "X1Y1/Q0", "X0Y5/I");

    assert!(
        verify_gowin_pnr_json(&ref_nl, base_json, None, Some(&resolver)).is_fully_verified(),
        "expected full ROUTING verification via OF0 -> DI0 bridge"
    );

    // Dual-driver mutation: driving both `X1Y1/XD0` and `X1Y1/DI0` must fail closed.
    let dual_json = base_json.replace("\"X1Y1/F0;;1\"", "\"X1Y1/F0;;1;X1Y1/XD0;X1Y1/XD0/F0;1\"");
    let dual_verdict = verify_gowin_pnr_json(&ref_nl, &dual_json, None, Some(&resolver));
    assert!(
        matches!(dual_verdict.outcome, VerdictOutcome::Inconclusive(ref msg)
            if msg.contains("X1Y1/XD0") && msg.contains("X1Y1/DI0")),
        "expected dual-driver rejection on XD0 + DI0, got: {dual_verdict:?}"
    );
}
