use super::*;
use siloom_ir::{CellId, ConstBit, NetId, Netlist, PortDir, Signal};
use siloom_testkit::netlist::{add_lut, add_top_port, input_design, lut_depth};

fn compare(a: &Netlist, b: &Netlist) -> EquivalenceResult {
    ConeEquivOracle::default().check_combinational(a, b)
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

#[test]
fn mapper_absorbs_the_late_input_into_the_output_lut() {
    use std::collections::BTreeMap;

    fn arrival(nl: &Netlist, net: NetId, late: NetId) -> i32 {
        match &nl.nets[net].driver {
            None => {
                if net == late {
                    900
                } else {
                    0
                }
            }
            Some(driver) => {
                100 + nl.cells[driver.cell]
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

    let (mut orig, x) = input_design(5);
    let (_, ab) = add_lut(&mut orig, "ab", &x[..2], "1000");
    let (_, cde) = add_lut(&mut orig, "cde", &x[2..], "10000000");
    let (_, y) = add_lut(&mut orig, "out", &[ab, cde], "1000");
    add_top_port(&mut orig, "y", PortDir::Output, &[y]);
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
    assert_eq!(lut_depth(&timing, y, &|_: &str| true), 2);
    assert_eq!(timing.cells.len(), 2);
    assert_eq!(compare(&orig, &timing), EquivalenceResult::Verified);
}

#[test]
fn balance_preserves_xor_phase_and_shared_outputs() {
    let mut aig = Aig::default();
    let inputs: Vec<_> = (0..6).map(|i| aig.add_pi(i)).collect();
    let shared = aig.add_lut(&inputs[..2], 0b0110);
    let mut parity = shared;
    for &x in &inputs[2..] {
        parity = aig.add_lut(&[parity.inv(), x], 0b0110);
    }
    aig.pos.extend([shared, parity.inv()]);
    let expected: Vec<_> = aig
        .pos
        .iter()
        .map(|&po| aig.truth_table(po, &inputs).unwrap())
        .collect();
    aig.balance();
    let actual: Vec<_> = aig
        .pos
        .iter()
        .map(|&po| aig.truth_table(po, &inputs).unwrap())
        .collect();
    assert_eq!(actual, expected);
    let mut levels = vec![0; aig.nodes.len()];
    for (i, &node) in aig.nodes.iter().enumerate() {
        if let AigNode::And(a, b) = node {
            levels[i] = 1 + levels[a.node_index()].max(levels[b.node_index()]);
        }
    }
    assert_eq!(levels[aig.pos[1].node_index()], 6);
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
        (
            &pis[..],
            vec![0, 1, 0x8000, 0xb319, 0x6996, u64::from(u16::MAX)],
        ),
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
    let (mut nl, x) = input_design(4);
    let (_, na) = add_lut(&mut nl, "not_a", &x[..1], "01");
    let (_, a) = add_lut(&mut nl, "recover_a", &[na], "01");
    let (_, mux) = add_lut(&mut nl, "mux_aa", &[a, x[0], x[2]], "8'hca");
    let (_, ab) = add_lut(&mut nl, "ab", &[mux, x[1]], "0x8");
    let (_, zero) = add_lut(&mut nl, "xor_self", &[x[3], x[3]], "0110");
    let (_, out) = add_lut(&mut nl, "out", &[ab, zero], "0110");
    add_top_port(&mut nl, "y", PortDir::Output, &[out]);
    let expected = nl.clone();
    AigLutMapper::default().run(&mut nl).unwrap();
    assert_eq!(
        (
            expected.cells.len(),
            lut_depth(&expected, out, &|_: &str| true)
        ),
        (6, 5)
    );
    assert_eq!(
        (nl.cells.len(), lut_depth(&nl, out, &|_: &str| true)),
        (1, 1)
    );
    assert_eq!(nl.interner.resolve(nl.cells[0].kind), "LUT2");
    assert_eq!(nl.cells[0].params["INIT"], "1000");
    assert_eq!(compare(&expected, &nl), EquivalenceResult::Verified);
}

#[test]
fn cut_mapper_collapses_cascades_to_minimum_depth_and_keeps_family_ports() {
    let (mut nl, x) = input_design(6);
    let mut y = x[0];
    for (i, &b) in x.iter().enumerate().skip(1) {
        (_, y) = add_lut(&mut nl, &format!("and{i}"), &[y, b], "1000");
    }
    add_top_port(&mut nl, "y", PortDir::Output, &[y]);
    let original = nl.clone();
    AigLutMapper::default().run(&mut nl).unwrap();
    assert_eq!(
        (
            original.cells.len(),
            lut_depth(&original, y, &|_: &str| true)
        ),
        (5, 5)
    );
    assert_eq!((nl.cells.len(), lut_depth(&nl, y, &|_: &str| true)), (2, 2));
    assert_eq!(compare(&original, &nl), EquivalenceResult::Verified);
    let root = &nl.nets[y].driver.as_ref().unwrap();
    assert_eq!(nl.interner.resolve(root.port), "F");
}

#[test]
fn cuts_cross_lut_port_conventions_and_reuse_a_boundary_driver() {
    let (mut nl, x) = input_design(6);
    let (_, tmp) = add_lut(&mut nl, "tmp", &x[..2], "1000");
    let (_, shared) = add_lut(&mut nl, "shared", &[tmp, x[2]], "1000");
    let (out, y) = add_lut(&mut nl, "out", &[shared, x[3], x[4], x[5]], "0x8000");
    let o = nl.interner.intern("O");
    nl.cells[out].ports.last_mut().unwrap().port = o;
    nl.nets[y].driver.as_mut().unwrap().port = o;
    add_top_port(&mut nl, "y", PortDir::Output, &[shared, y]);
    let original = nl.clone();
    AigLutMapper::default().run(&mut nl).unwrap();
    assert_eq!(nl.cells.len(), 2);
    assert_eq!(nl.nets[y].driver.as_ref().unwrap().port, o);
    assert_eq!(nl.nets[shared].users.len(), 1);
    assert_eq!(compare(&original, &nl), EquivalenceResult::Verified);
}

#[test]
fn custom_carry_and_flip_flop_are_fixed_boundaries() {
    let lib = custom_fixed4_library();
    let (mut nl, x) = input_design(4);
    let (_, tmp) = add_lut(&mut nl, "tmp", &x[..1], "01");
    let (_, carry_in) = add_lut(&mut nl, "carry_in", &[tmp], "01");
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
    add_top_port(&mut nl, "y", PortDir::Output, &[q]);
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
    let (mut nl, x) = input_design(1);
    let y = nl.add_net("y");
    let sb = nl.add_cell("sb", "CUSTOM_LUT4");
    nl.connect(sb, "O", PortDir::Output, y).unwrap();
    nl.connect(sb, "I0", PortDir::Input, x[0]).unwrap();
    for pin in ["I1", "I2", "I3"] {
        nl.connect_signal(sb, pin, PortDir::Input, Signal::Const(ConstBit::Zero))
            .unwrap();
    }
    nl.cells[sb]
        .params
        .insert("LUT_INIT".into(), "16'h5555".into());
    add_top_port(&mut nl, "y", PortDir::Output, &[y]);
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
    let (mut nl, x) = input_design(3);
    let ib = nl.add_cell("ibuf", "IBUF");
    let buffered = nl.add_net("buffered");
    nl.connect(ib, "I", PortDir::Input, x[0]).unwrap();
    nl.connect(ib, "O", PortDir::Output, buffered).unwrap();
    let (_, tmp) = add_lut(&mut nl, "tmp", &[buffered], "01");
    let (root, d) = add_lut(&mut nl, "d", &[tmp], "01");
    let q = nl.add_net("q");
    let ff = nl.add_cell("ff", "DFF");
    nl.connect(ff, "D", PortDir::Input, d).unwrap();
    nl.connect(ff, "CLK", PortDir::Input, x[1]).unwrap();
    nl.connect(ff, "Q", PortDir::Output, q).unwrap();
    nl.cells[ff].attrs.insert("keep".into(), "1".into());
    let (_, y) = add_lut(&mut nl, "y", &[q, x[2]], "0110");
    let ob = nl.add_cell("obuf", "OBUF");
    let pad = nl.add_net("pad");
    nl.connect(ob, "I", PortDir::Input, y).unwrap();
    nl.connect(ob, "O", PortDir::Output, pad).unwrap();
    add_top_port(&mut nl, "pad", PortDir::Output, &[pad]);
    let span = nl.provenance.parse_yosys_src("top.v:1.2-1.3")[0];
    nl.provenance.attach_cell_span(ff, span);
    nl.provenance.attach_cell_span(root, span);
    nl.provenance.attach_net_span(d, span);
    let expected = nl.clone();
    AigLutMapper::default().run(&mut nl).unwrap();
    assert_eq!(compare(&expected, &nl), EquivalenceResult::Verified);
    for &id in &[ff, ib, ob] {
        let mut original = expected.cells[id].clone();
        let after = nl
            .cells
            .iter()
            .find(|c| c.hier_name == original.hier_name)
            .unwrap();
        original.id = after.id;
        assert_eq!(&original, after);
    }
    let flop = nl.cells.iter().find(|c| c.hier_name == "ff").unwrap().id;
    let root = nl.nets[d].driver.as_ref().unwrap().cell;
    assert_eq!(
        nl.provenance.cell_spans(flop),
        nl.provenance.cell_spans(root)
    );
    assert_eq!(nl.provenance.cell_spans(root), nl.provenance.net_spans(d));
    nl.cells[root].params.insert("INIT".into(), "01".into());
    assert!(
        matches!(compare(&expected, &nl), EquivalenceResult::Counterexample(details) if details.contains("ff.D differs"))
    );
}

#[test]
fn unknown_cells_are_fixed_by_mapper_and_not_verified_by_oracle() {
    let (mut nl, x) = input_design(1);
    let (_, tmp) = add_lut(&mut nl, "tmp", &x, "01");
    let (_, in_net) = add_lut(&mut nl, "feed", &[tmp], "01");
    let opaque = nl.add_cell("opaque", "UNKNOWN");
    let out_net = nl.add_net("opaque.out");
    nl.connect(opaque, "IN", PortDir::Input, in_net).unwrap();
    nl.connect(opaque, "OUT", PortDir::Output, out_net).unwrap();
    nl.cells[opaque].params.insert("mode".into(), "2".into());
    let (_, y) = add_lut(&mut nl, "y", &[out_net], "01");
    add_top_port(&mut nl, "y", PortDir::Output, &[y]);
    let mut fixed = nl.cells[opaque].clone();
    AigLutMapper::default().run(&mut nl).unwrap();
    fixed.id = CellId(0);
    assert_eq!(nl.cells[0], fixed);
    assert!(nl.nets[in_net].driver.is_some());
    assert!(
        matches!(compare(&nl, &nl), EquivalenceResult::NotVerified(reason) if reason.contains("UNKNOWN"))
    );
}

#[test]
fn oracle_reports_init_flip_with_concrete_assignment() {
    let (mut a, x) = input_design(2);
    let (_, y) = add_lut(&mut a, "out", &x, "0110");
    add_top_port(&mut a, "y", PortDir::Output, &[y]);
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
    let (mut nl, x) = input_design(1);
    let y = nl.add_net("y");
    let c = nl.add_cell("loop", "LUT1");
    nl.cells[0].params.insert("INIT".into(), "00".into());
    nl.connect(c, "I0", PortDir::Input, y).unwrap();
    nl.connect(c, "F", PortDir::Output, y).unwrap();
    add_top_port(&mut nl, "y", PortDir::Output, &x);
    assert!(
        matches!(compare(&nl, &nl), EquivalenceResult::NotVerified(reason) if reason.contains("loop"))
    );
    assert!(AigLutMapper::default().run(&mut nl).is_err());
}

fn wide_and(n: usize, reverse: bool, last_init: &str) -> Netlist {
    let (mut nl, mut x) = input_design(n);
    if reverse {
        x.reverse();
    }
    let mut v = x[0];
    for (i, &b) in x.iter().enumerate().skip(1) {
        let init = if i + 1 == n { last_init } else { "1000" };
        (_, v) = add_lut(&mut nl, &format!("and{i}"), &[v, b], init);
    }
    add_top_port(&mut nl, "y", PortDir::Output, &[v]);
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
    let (mut a, x) = input_design(2);
    add_top_port(&mut a, "alias", PortDir::Input, &x[..1]);
    let (_, y) = add_lut(&mut a, "out", &x, "1000");
    add_top_port(&mut a, "y", PortDir::Output, &[y]);
    let mut b = Netlist::new("top");
    let b1 = b.add_net("x1");
    let b0 = b.add_net("x0");
    add_top_port(&mut b, "alias", PortDir::Input, &[b0]);
    add_top_port(&mut b, "x", PortDir::Input, &[b0, b1]);
    let (_, y) = add_lut(&mut b, "out", &[b0, b1], "1000");
    add_top_port(&mut b, "y", PortDir::Output, &[y]);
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
            let (mut nl, mut nets) = input_design(n);
            for i in 0..18 {
                let k = 1 + (random() % 4);
                let inputs: Vec<_> = (0..k).map(|_| nets[random() % nets.len()]).collect();
                let pattern = (random() as u64) & truth_mask(k);
                let (_, out) = add_lut(
                    &mut nl,
                    &format!("lut_{i}"),
                    &inputs,
                    &format!("{pattern:0width$b}", width = 1 << k),
                );
                nets.push(out);
            }
            add_top_port(&mut nl, "y", PortDir::Output, &nets[nets.len() - 3..]);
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
fn recover_area_caps_per_po_required_time_with_deep_unrelated_po() {
    // Build a fast 2-level PO (`fast_y`) alongside a much deeper 8-level chain PO (`deep_y`).
    // Per-PO required-time capping must prevent `deep_y` from leaking fake slack to `fast_y`.
    let (mut nl, x) = input_design(10);
    let (_, f0) = add_lut(&mut nl, "f0", &[x[0], x[1], x[2], x[3]], "1000000000000000");
    let (_, f1) = add_lut(&mut nl, "f1", &[x[4], x[5], x[6], x[7]], "1000000000000000");
    let (_, fast_y) = add_lut(&mut nl, "fast_y", &[f0, f1], "1000");

    let mut cur = x[8];
    for i in 0..8 {
        let (_, next) = add_lut(&mut nl, &format!("d{i}"), &[cur, x[9]], "0110");
        cur = next;
    }
    add_top_port(&mut nl, "fast_y", PortDir::Output, &[fast_y]);
    add_top_port(&mut nl, "deep_y", PortDir::Output, &[cur]);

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
    assert!(
        lut_depth(&nl, fast_net, &|k: &str| k.starts_with("LUT")) <= 3,
        "fast_y depth {} was degraded by deep_y",
        lut_depth(&nl, fast_net, &|k: &str| k.starts_with("LUT"))
    );
}

#[test]
fn oracle_checks_box_configuration_and_input_cones() {
    // y = box.Q ^ x1, with box.D = x0 & x1.
    let build = |init: &str, box_param: &str| {
        let (mut nl, x) = input_design(2);
        let (_, d) = add_lut(&mut nl, "d", &x, init);
        let q = nl.add_net("q");
        let bx = nl.add_cell("ram", "BOX");
        nl.cells[bx].params.insert("MODE".into(), box_param.into());
        nl.connect(bx, "D", PortDir::Input, d).unwrap();
        nl.connect(bx, "Q", PortDir::Output, q).unwrap();
        let (_, y) = add_lut(&mut nl, "y", &[q, x[1]], "0110");
        add_top_port(&mut nl, "y", PortDir::Output, &[y]);
        nl
    };
    let mut lib = TechLibrary::generic();
    lib.boxes.push("BOX");
    let oracle = ConeEquivOracle::default().with_library(lib);
    let base = build("1000", "a");
    assert_eq!(
        oracle.check_combinational(&base, &build("1000", "a")),
        EquivalenceResult::Verified
    );
    assert!(matches!(
        oracle.check_combinational(&base, &build("1000", "b")),
        EquivalenceResult::NotVerified(_)
    ));
    assert!(matches!(
        oracle.check_combinational(&base, &build("1110", "a")),
        EquivalenceResult::Counterexample(reason) if reason.contains("ram.D")
    ));
    // Without the box in the library the cell is rejected (fail closed).
    assert!(matches!(
        ConeEquivOracle::default().check_combinational(&base, &base),
        EquivalenceResult::NotVerified(_)
    ));
}

const MUX2_LUT5: HardMuxes = HardMuxes {
    mux5: "MUX2_LUT5",
    wider: &[],
};

#[test]
fn k5_mux5_mapping_emits_mux2_lut5_and_verifies_with_oracle() {
    // 5-input mux of two disjoint 4-input functions:
    // y = s ? (x0 ^ x1 ^ x2 ^ x3) : ((x0 & x1) | (x2 & x3) | (x0 & x2))
    let (mut nl, x) = input_design(5);
    let (_, f0) = add_lut(&mut nl, "f0", &[x[0], x[1], x[2], x[3]], "1111111011101000");
    let (_, f1) = add_lut(&mut nl, "f1", &[x[0], x[1], x[2], x[3]], "0110100110010110");
    let (_, y) = add_lut(&mut nl, "y", &[f0, f1, x[4]], "11001010");
    add_top_port(&mut nl, "y", PortDir::Output, &[y]);

    let mut lib = TechLibrary::generic();
    lib.wide_mux = WideMux::Enabled(MUX2_LUT5);
    lib.comb_cells.push(CombCellSpec {
        kind: "MUX2_LUT5",
        inputs: &["I0", "I1", "S0"],
        output: "O",
        table: 0xCA,
    });

    let before = nl.clone();
    // Make x[4] the latest-arriving input so timing-aware Shannon split puts x[4] on S0.
    let mut arrivals = std::collections::BTreeMap::new();
    arrivals.insert(x[4], 1000);
    AigLutMapper::with_library(lib.clone())
        .map_with_arrivals(&mut nl, &arrivals, 600)
        .unwrap();

    let mux_cells: Vec<_> = nl
        .cells
        .iter()
        .filter(|c| nl.interner.resolve(c.kind) == "MUX2_LUT5")
        .collect();
    let lut_count = nl
        .cells
        .iter()
        .filter(|c| lib.is_lut_kind(nl.interner.resolve(c.kind)))
        .count();
    assert_eq!(
        mux_cells.len(),
        1,
        "expected 1 native MUX2_LUT5 from K=5 cut"
    );
    assert_eq!(lut_count, 2, "expected 2 leaf LUTs instead of 3 LUT4s");
    assert!(
        mux_cells[0].params.is_empty(),
        "MUX2_LUT5 must have no params"
    );
    let s0_net = mux_cells[0]
        .ports
        .iter()
        .find_map(|p| (nl.interner.resolve(p.port) == "S0").then_some(p.signal))
        .unwrap();
    assert_eq!(
        s0_net,
        Signal::Net(x[4]),
        "late-arriving leaf should drive S0"
    );
    assert_eq!(
        ConeEquivOracle::default()
            .with_library(lib)
            .check_combinational(&before, &nl),
        EquivalenceResult::Verified
    );
}

#[test]
fn k5_mapper_protects_existing_mux5_data_pins_and_pack_luts_preserves_distinct_leaves() {
    // Existing MUX2_LUT5 whose I0 is driven by a 5-input cone and whose I1 is driven by a LUT
    // identical to another LUT. Neither pass may place a MUX2_LUT5 on I0/I1 or merge the leaves.
    let (mut nl, x) = input_design(6);
    let (_, a0) = add_lut(&mut nl, "a0", &[x[0], x[1], x[2], x[3]], "1111111011101000");
    let (_, a1) = add_lut(&mut nl, "a1", &[x[0], x[1], x[2], x[3]], "0110100110010110");
    let (_, i0_5var) = add_lut(&mut nl, "i0_5var", &[a0, a1, x[4]], "11001010");
    let (_, i1_leaf) = add_lut(&mut nl, "i1_leaf", &[x[0], x[1]], "1000");
    let (_, dup_leaf) = add_lut(&mut nl, "dup_leaf", &[x[0], x[1]], "1000");

    let mux_out = nl.add_net("mux_out");
    let mux = nl.add_cell("u_existing_mux", "MUX2_LUT5");
    nl.connect(mux, "I0", PortDir::Input, i0_5var).unwrap();
    nl.connect(mux, "I1", PortDir::Input, i1_leaf).unwrap();
    nl.connect(mux, "S0", PortDir::Input, x[5]).unwrap();
    nl.connect(mux, "O", PortDir::Output, mux_out).unwrap();
    add_top_port(&mut nl, "y", PortDir::Output, &[mux_out, dup_leaf]);

    let mut lib = TechLibrary::generic();
    lib.wide_mux = WideMux::Protected(MUX2_LUT5);
    lib.comb_cells.push(CombCellSpec {
        kind: "MUX2_LUT5",
        inputs: &["I0", "I1", "S0"],
        output: "O",
        table: 0xCA,
    });

    // Pass 1 (WideMux::Protected): pack_luts must NOT merge i1_leaf with dup_leaf.
    let before = nl.clone();
    let _ = crate::pack_luts(&mut nl, &lib);
    let i1_drv = nl.nets[i1_leaf].driver.as_ref().unwrap().cell;
    let dup_drv = nl.nets[dup_leaf].driver.as_ref().unwrap().cell;
    assert_ne!(
        i1_drv, dup_drv,
        "pack_luts must not merge a MUX2_LUT5 data leaf"
    );

    // Pass 2 (WideMux::Enabled): mapper must NOT emit a MUX2_LUT5 driving u_existing_mux.I0.
    lib.wide_mux = WideMux::Enabled(MUX2_LUT5);
    AigLutMapper::with_library(lib.clone())
        .run(&mut nl)
        .unwrap();
    let i0_drv = nl.nets[i0_5var].driver.as_ref().unwrap().cell;
    assert!(
        lib.is_lut_kind(nl.interner.resolve(nl.cells[i0_drv].kind)),
        "fixed MUX2_LUT5.I0 must remain driven by a LUT, got {}",
        nl.interner.resolve(nl.cells[i0_drv].kind)
    );
    assert_eq!(
        ConeEquivOracle::default()
            .with_library(lib)
            .check_combinational(&before, &nl),
        EquivalenceResult::Verified
    );
}

/// The generic library extended with `LUT5` and `LUT6` in the same family.
fn lut6_library() -> TechLibrary {
    let mut lib = TechLibrary::generic();
    for (kind, arity) in [("LUT5", 5), ("LUT6", 6)] {
        lib.luts.push(LutSpec {
            kind,
            arity,
            output_port: "F",
            init_param: "INIT",
            family: "generic_f",
        });
    }
    lib
}

/// Six-input parity: row `i` is set when `i` has an odd number of ones.
const PARITY6: u64 = 0x6996_9669_9669_6996;

#[test]
fn shannon_decomposes_five_and_six_input_tables() {
    let mut aig = Aig::default();
    let pis: Vec<AigLit> = (0..7).map(|i| aig.add_pi(i)).collect();
    let mut state = 0x9e37_79b9_7f4a_7c15_u64;
    for n in [5, 6] {
        let mut tables = vec![0, 1, truth_mask(n), PARITY6 & truth_mask(n)];
        for _ in 0..64 {
            state ^= state << 13;
            state ^= state >> 7;
            state ^= state << 17;
            tables.push(state & truth_mask(n));
        }
        for table in tables {
            let lit = aig.add_lut(&pis[..n], table);
            assert_eq!(
                aig.truth_table(lit, &pis[..n]),
                Some(table),
                "{n} inputs, table {table:#x}"
            );
        }
    }
    // Inputs four and five select the upper rows, in that order.
    assert_eq!(aig.add_lut(&pis[..6], 0xffff_0000_ffff_0000), pis[4]);
    assert_eq!(aig.add_lut(&pis[..6], 0xffff_ffff_0000_0000), pis[5]);
    assert_eq!(
        aig.truth_table(pis[5], &pis[..6]),
        Some(0xffff_ffff_0000_0000)
    );
    // A table of more than six leaves does not fit in 64 bits.
    let wide = aig.add_lut(&pis[..6], PARITY6);
    let seven = aig.add_and(wide, pis[6]);
    assert_eq!(aig.truth_table(seven, &pis), None);
}

#[test]
fn six_input_luts_parse_map_and_verify() {
    let lib = lut6_library();
    let (mut nl, x) = input_design(6);
    let init = format!("{:064b}", 0xdead_beef_cafe_babe_u64);
    let (wide, wide_out) = add_lut(&mut nl, "wide", &x, &init);
    let (_, parity) = add_lut(&mut nl, "parity", &x, &format!("{PARITY6:064b}"));
    let (_, y) = add_lut(&mut nl, "y", &[wide_out, parity], "0110");
    add_top_port(&mut nl, "y", PortDir::Output, &[y]);

    let (_, gate) = parse_lut(&nl, &nl.cells[wide], &lib).unwrap().unwrap();
    assert_eq!(gate.inputs.len(), 6);
    assert_eq!(gate.table, 0xdead_beef_cafe_babe);

    let oracle = ConeEquivOracle::default().with_library(lib.clone());
    let mut mapped = nl.clone();
    AigLutMapper::with_library(lib).run(&mut mapped).unwrap();
    assert_eq!(
        oracle.check_combinational(&nl, &mapped),
        EquivalenceResult::Verified
    );
    // The oracle really compares the wide tables: one flipped row is caught.
    let mut flipped = nl.clone();
    let init = format!("{:064b}", 0xdead_beef_cafe_babe_u64 ^ (1 << 40));
    flipped.cells[wide].params.insert("INIT".into(), init);
    assert!(matches!(
        oracle.check_combinational(&nl, &flipped),
        EquivalenceResult::Counterexample(_)
    ));
}

#[test]
fn four_input_passes_leave_wider_luts_alone() {
    let lib = TechLibrary {
        dff_control_factoring: crate::DffControlFactoring::Supported,
        dff_power_up: crate::DffPowerUp::MatchesResetValue,
        ..lut6_library()
    };
    let (mut nl, x) = input_design(8);
    let (wide, wide_out) = add_lut(&mut nl, "wide", &x[..6], &format!("{PARITY6:064b}"));
    // A chain of small LUTs around it that `pack_luts` can merge.
    let (_, a) = add_lut(&mut nl, "a", &[wide_out, x[0]], "1000");
    let (_, b) = add_lut(&mut nl, "b", &[a, x[1]], "0110");
    let (_, y) = add_lut(&mut nl, "y", &[b, x[2]], "1110");
    add_top_port(&mut nl, "y", PortDir::Output, &[y]);
    // A flip-flop fed straight from a wide LUT, and one fed through a small
    // LUT that takes it as an input.
    let (wide_d, wide_d_out) = add_lut(&mut nl, "wide_d", &x[..6], &format!("{PARITY6:064b}"));
    let (_, small_d) = add_lut(&mut nl, "small_d", &[wide_d_out, x[7]], "1000");
    let mut q = Vec::new();
    for (name, d) in [("ff_wide", wide_d_out), ("ff_small", small_d)] {
        let ff = nl.add_cell(name, "DFF");
        nl.connect(ff, "CLK", PortDir::Input, x[6]).unwrap();
        nl.connect(ff, "D", PortDir::Input, d).unwrap();
        let out = nl.add_net(format!("{name}.q"));
        nl.connect(ff, "Q", PortDir::Output, out).unwrap();
        q.push(out);
    }
    add_top_port(&mut nl, "q", PortDir::Output, &q);
    nl.nets[x[6]].is_clock = true;

    for cell in [wide, wide_d] {
        assert!(
            crate::cone::parse_lut4(&nl, &nl.cells[cell], &lib)
                .unwrap()
                .is_none()
        );
    }
    let reference = nl.clone();
    let before = [nl.cells[wide].clone(), nl.cells[wide_d].clone()];
    assert!(pack_luts(&mut nl, &lib) > 0, "the small LUTs still merge");
    factor_dff_controls(&mut nl, &lib);
    optimize_dffs_with_protected(
        &mut nl,
        &lib,
        &crate::ProtectedCells::default(),
        &mut crate::RegisterMap::default(),
    );
    simplify_dff_d_dont_cares(&mut nl, &lib);
    // The passes may renumber cells, so find the wide LUTs by name.
    for before in &before {
        let after = nl
            .cells
            .iter()
            .find(|c| c.hier_name == before.hier_name)
            .expect("wide LUT survives");
        assert_eq!(
            nl.interner.resolve(after.kind),
            reference.interner.resolve(before.kind)
        );
        assert_eq!(after.params, before.params);
        let signals = |cell: &siloom_ir::Cell| -> Vec<Signal> {
            cell.ports
                .iter()
                .filter(|p| p.dir == PortDir::Input)
                .map(|p| p.signal)
                .collect()
        };
        assert_eq!(signals(after).len(), 6);
        assert_eq!(signals(after), signals(before));
    }
    assert_eq!(
        ConeEquivOracle::default()
            .with_library(lib)
            .check_combinational(&reference, &nl),
        EquivalenceResult::Verified
    );
}

#[test]
fn four_input_passes_widen_small_tables_to_the_available_lut() {
    // A family without a four-input LUT: a merged four-input function lands
    // in the LUT6 and must fill all 64 rows.
    let mut lib = lut6_library();
    lib.luts.retain(|spec| !matches!(spec.arity, 4 | 5));
    let (mut nl, x) = input_design(4);
    let (_, m) = add_lut(&mut nl, "m", &[x[0], x[1]], "1000");
    let (_, y) = add_lut(&mut nl, "y", &[m, x[2], x[3]], "10000000");
    add_top_port(&mut nl, "y", PortDir::Output, &[y]);
    let reference = nl.clone();
    assert_eq!(pack_luts(&mut nl, &lib), 1);
    let merged = nl
        .cells
        .iter()
        .find(|c| nl.interner.resolve(c.kind) == "LUT6")
        .expect("merged into the LUT6");
    assert_eq!(
        merged.params["INIT"],
        format!("{:064b}", 0x8000_8000_8000_8000_u64)
    );
    assert_eq!(
        ConeEquivOracle::default()
            .with_library(lib)
            .check_combinational(&reference, &nl),
        EquivalenceResult::Verified
    );
}

/// A chain of two-input gates `init` over `n` inputs, mapped with `lib`:
/// `(cells, depth, widest LUT)` of the result, which must be equivalent.
fn map_chain(n: usize, init: &str, lib: &TechLibrary) -> (usize, usize, usize) {
    let (mut nl, x) = input_design(n);
    let mut y = x[0];
    for (i, &b) in x.iter().enumerate().skip(1) {
        (_, y) = add_lut(&mut nl, &format!("g{i}"), &[y, b], init);
    }
    add_top_port(&mut nl, "y", PortDir::Output, &[y]);
    let original = nl.clone();
    AigLutMapper::with_library(lib.clone())
        .run(&mut nl)
        .unwrap();
    assert_eq!(
        ConeEquivOracle::default()
            .with_library(lib.clone())
            .check_combinational(&original, &nl),
        EquivalenceResult::Verified
    );
    let widest = nl
        .cells
        .iter()
        .map(|c| c.ports.iter().filter(|p| p.dir == PortDir::Input).count())
        .max()
        .unwrap();
    (nl.cells.len(), lut_depth(&nl, y, &|_: &str| true), widest)
}

#[test]
fn mapper_uses_the_widest_lut_of_the_library() {
    let four = TechLibrary::generic();
    let six = lut6_library();
    // Six-input AND and parity: one LUT6, or two levels of LUT4.
    for init in ["1000", "0110"] {
        assert_eq!(map_chain(6, init, &six), (1, 1, 6), "{init}");
        assert_eq!(map_chain(6, init, &four), (2, 2, 4), "{init}");
    }
    // A wider function needs fewer and no deeper LUT6s than LUT4s.
    for n in [16, 36] {
        let (cells6, depth6, widest6) = map_chain(n, "0110", &six);
        let (cells4, depth4, widest4) = map_chain(n, "0110", &four);
        assert_eq!((widest6, widest4), (6, 4), "{n} inputs");
        assert!(
            cells6 < cells4 && depth6 <= depth4,
            "{n} inputs: {cells6} LUT6s in {depth6} levels, {cells4} LUT4s in {depth4} levels"
        );
    }
    // A library with a five-input LUT maps to that.
    let mut five = TechLibrary::generic();
    five.luts.push(LutSpec {
        kind: "LUT5",
        arity: 5,
        output_port: "F",
        init_param: "INIT",
        family: "generic_f",
    });
    assert_eq!(map_chain(5, "0110", &five), (1, 1, 5));
    assert_eq!(map_chain(6, "0110", &five).2, 5);
}

#[test]
fn mapper_fills_a_fixed_six_input_lut_with_a_small_cut() {
    // A family whose only LUT has six pins: a two-input function is repeated
    // over all 64 rows and the unused pins are tied off.
    let lib = TechLibrary {
        luts: vec![LutSpec {
            kind: "FIXED6",
            arity: 6,
            output_port: "O",
            init_param: "INIT",
            family: "fixed6",
        }],
        ..TechLibrary::generic()
    };
    let (mut nl, x) = input_design(2);
    let cell = nl.add_cell("xor", "FIXED6");
    nl.cells[cell]
        .params
        .insert("INIT".into(), "0110".repeat(16));
    for (i, sig) in [x[0], x[1]].into_iter().enumerate() {
        nl.connect(cell, &format!("I{i}"), PortDir::Input, sig)
            .unwrap();
    }
    for i in 2..6 {
        nl.connect_signal(
            cell,
            &format!("I{i}"),
            PortDir::Input,
            Signal::Const(ConstBit::Zero),
        )
        .unwrap();
    }
    let y = nl.add_net("y");
    nl.connect(cell, "O", PortDir::Output, y).unwrap();
    add_top_port(&mut nl, "y", PortDir::Output, &[y]);
    let original = nl.clone();
    AigLutMapper::with_library(lib.clone())
        .run(&mut nl)
        .unwrap();
    assert_eq!(nl.cells.len(), 1);
    assert_eq!(nl.cells[CellId(0)].params["INIT"], "0110".repeat(16));
    assert_eq!(
        ConeEquivOracle::default()
            .with_library(lib)
            .check_combinational(&original, &nl),
        EquivalenceResult::Verified
    );
}

/// `y = sel1 ? (sel0 ? d3 : d2) : (sel0 ? d1 : d0)` over inputs
/// `d0, d1, d2, d3, sel0, sel1`, built from three two-way muxes.
fn mux4_design(invert: bool) -> (Netlist, NetId) {
    let (mut nl, x) = input_design(6);
    // LUT3 `I2 ? I1 : I0`.
    let (_, lo) = add_lut(&mut nl, "lo", &[x[0], x[1], x[4]], "11001010");
    let (_, hi) = add_lut(&mut nl, "hi", &[x[2], x[3], x[4]], "11001010");
    let init = if invert { "00110101" } else { "11001010" };
    let (_, y) = add_lut(&mut nl, "y", &[lo, hi, x[5]], init);
    add_top_port(&mut nl, "y", PortDir::Output, &[y]);
    (nl, y)
}

#[test]
fn mapper_keeps_the_input_order_of_asymmetric_six_input_functions() {
    let lib = lut6_library();
    let oracle = ConeEquivOracle::default().with_library(lib.clone());
    for invert in [false, true] {
        let (reference, _) = mux4_design(invert);
        let mut mapped = reference.clone();
        AigLutMapper::with_library(lib.clone())
            .run(&mut mapped)
            .unwrap();
        assert_eq!(mapped.cells.len(), 1, "invert={invert}");
        let cell = &mapped.cells[CellId(0)];
        assert_eq!(mapped.interner.resolve(cell.kind), "LUT6");
        // Each data input is selected by its own pair of select values, so
        // any two swapped inputs change the function.
        let (_, gate) = parse_lut(&mapped, cell, &lib).unwrap().unwrap();
        let x = |i: usize| reference.top_ports[0].bits[i];
        for row in 0..64usize {
            let pin = |sig: Signal| gate.inputs.iter().position(|&s| s == sig).unwrap();
            let value = |i: usize| (row >> pin(x(i))) & 1;
            let selected = value(value(4) + 2 * value(5));
            assert_eq!(
                ((gate.table >> row) & 1) as usize,
                selected ^ usize::from(invert),
                "invert={invert} row={row}"
            );
        }
        assert_eq!(
            oracle.check_combinational(&reference, &mapped),
            EquivalenceResult::Verified
        );
    }
}

#[test]
fn mapper_cut_width_follows_families_and_ignores_the_wide_mux_on_wide_libraries() {
    // Two families in one cone, one of them four inputs wide: no cut may be
    // wider than what either family can implement.
    let mut mixed = lut6_library();
    mixed.luts.extend((1..=4).map(|arity| LutSpec {
        kind: ["", "OLUT1", "OLUT2", "OLUT3", "OLUT4"][arity],
        arity,
        output_port: "O",
        init_param: "INIT",
        family: "narrow",
    }));
    let (mut nl, x) = input_design(6);
    let narrow = nl.add_cell("narrow", "OLUT2");
    nl.cells[narrow].params.insert("INIT".into(), "0110".into());
    nl.connect(narrow, "I0", PortDir::Input, x[0]).unwrap();
    nl.connect(narrow, "I1", PortDir::Input, x[1]).unwrap();
    let mut y = nl.add_net("narrow.out");
    nl.connect(narrow, "O", PortDir::Output, y).unwrap();
    for (i, &b) in x.iter().enumerate().skip(2) {
        (_, y) = add_lut(&mut nl, &format!("g{i}"), &[y, b], "0110");
    }
    add_top_port(&mut nl, "y", PortDir::Output, &[y]);
    let reference = nl.clone();
    AigLutMapper::with_library(mixed.clone())
        .run(&mut nl)
        .unwrap();
    let widest = |nl: &Netlist| {
        nl.cells
            .iter()
            .map(|c| c.ports.iter().filter(|p| p.dir == PortDir::Input).count())
            .max()
            .unwrap()
    };
    assert_eq!(widest(&nl), 4);
    assert_eq!(
        ConeEquivOracle::default()
            .with_library(mixed)
            .check_combinational(&reference, &nl),
        EquivalenceResult::Verified
    );

    // A six-input library that also offers a wide mux has no use for it, and
    // the cone in front of an existing wide mux still gets a whole LUT6.
    let lib = TechLibrary {
        wide_mux: crate::WideMux::Enabled(crate::HardMuxes {
            mux5: "MUX2_LUT5",
            wider: &[],
        }),
        ..lut6_library()
    };
    let (mut nl, x) = input_design(8);
    let mut parity = x[0];
    for (i, &b) in x[..6].iter().enumerate().skip(1) {
        (_, parity) = add_lut(&mut nl, &format!("p{i}"), &[parity, b], "0110");
    }
    let mux = nl.add_cell("mux", "MUX2_LUT5");
    nl.connect(mux, "I0", PortDir::Input, parity).unwrap();
    nl.connect(mux, "I1", PortDir::Input, x[6]).unwrap();
    nl.connect(mux, "S0", PortDir::Input, x[7]).unwrap();
    let y = nl.add_net("y");
    nl.connect(mux, "O", PortDir::Output, y).unwrap();
    add_top_port(&mut nl, "y", PortDir::Output, &[y]);
    AigLutMapper::with_library(lib).run(&mut nl).unwrap();
    let kinds: Vec<&str> = nl
        .cells
        .iter()
        .map(|c| nl.interner.resolve(c.kind))
        .collect();
    assert_eq!(kinds.len(), 2, "{kinds:?}");
    assert!(
        kinds.contains(&"LUT6") && kinds.contains(&"MUX2_LUT5"),
        "{kinds:?}"
    );
}
