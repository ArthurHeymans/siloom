//! Shannon-cofactor wide-LUT (`MUX2_LUT5`, `MUX2_LUT6`, `MUX2_LUT7`)
//! reconstruction from mapped `LUT1..4` (and `MUX2_LUT5`) cones.
//!
//! AIG-based LUT mapping often lowers wide muxes (4:1, 8:1, 16:1) into AND-OR
//! LUT4 trees whose root is an `OR2` rather than a 2:1 mux `LUT3`, bypassing
//! direct `match_mux2_lut` matching. This pass collects fanout-free cones up to
//! 18 LUTs and 24 leaves, decomposes them via exact truth tables (for `<= 10`
//! leaves) or structural DAG cofactoring (for up to 24 leaves, supporting
//! `MUX2_LUT5`, `MUX2_LUT6`, and `MUX2_LUT7` with no `2^n` blowup), and
//! rewrites cones that strictly reduce LUT count into Gowin hardwired mux trees.

use crate::arch::{is_gowin_dff, is_gowin_lut};
use rustc_hash::{FxHashMap, FxHashSet};
use siloom_ir::{CellId, NetId, Netlist, PortDir};
use siloom_pack::PackError;
use std::collections::VecDeque;

const MAX_CONE_LUTS: usize = 18;
const MAX_TT_LEAVES: usize = 10;
const MAX_DAG_LEAVES: usize = 24;
const MAX_DAG_NODES: usize = 32;

#[derive(Clone)]
struct LeafLutSpec {
    vars: Vec<usize>,
    init: u16,
}

enum MuxTree {
    Leaf(LeafLutSpec),
    Mux {
        sel: usize,
        c0: Box<MuxTree>,
        c1: Box<MuxTree>,
    },
}

fn duplicate_leaf_to_depth(leaf: LeafLutSpec, depth: u8, dummy_sel: usize) -> MuxTree {
    if depth == 0 {
        return MuxTree::Leaf(leaf);
    }
    let c0 = duplicate_leaf_to_depth(leaf.clone(), depth - 1, dummy_sel);
    let c1 = duplicate_leaf_to_depth(leaf, depth - 1, dummy_sel);
    MuxTree::Mux {
        sel: dummy_sel,
        c0: Box::new(c0),
        c1: Box::new(c1),
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum DagSrc {
    Leaf(u8),
    Node(u8),
    Const(bool),
}

#[derive(Clone, Copy)]
struct DagNode {
    arity: u8,
    inputs: [DagSrc; 4],
    init: u16,
}

const EMPTY_DAG_NODE: DagNode = DagNode {
    arity: 0,
    inputs: [DagSrc::Const(false); 4],
    init: 0,
};

fn build_cone_dag(
    nl: &Netlist,
    cone: &[CellId],
    leaves: &[NetId],
    out_net: NetId,
) -> Option<Vec<DagNode>> {
    if leaves.len() > MAX_DAG_LEAVES || cone.len() > MAX_DAG_NODES {
        return None;
    }
    let mut net_src: FxHashMap<NetId, DagSrc> = FxHashMap::default();
    for (i, &nid) in leaves.iter().enumerate() {
        net_src.insert(nid, DagSrc::Leaf(i as u8));
    }
    let mut nodes: Vec<DagNode> = Vec::with_capacity(cone.len());
    for _ in 0..cone.len() {
        let mut progress = false;
        for &cid in cone {
            let ck = nl.interner.resolve(nl.cells[cid.0 as usize].kind);
            let (fnet, in_nets, init_val) = if ck == "MUX2_LUT5" {
                let (o, i0, i1, s0) = (
                    nl.port_net(cid, "O")?,
                    nl.port_net(cid, "I0")?,
                    nl.port_net(cid, "I1")?,
                    nl.port_net(cid, "S0")?,
                );
                (o, vec![i0, i1, s0], 0b1100_1010u16)
            } else {
                let fnet = nl.port_net(cid, "F")?;
                let init_s = nl.cells[cid.0 as usize].params.get("INIT")?.as_str();
                let (k, init_val) = parse_lut_tt(ck, init_s)?;
                let in_nets = lut_input_nets(nl, cid, k)?;
                (fnet, in_nets, init_val)
            };
            if net_src.contains_key(&fnet) {
                continue;
            }
            if in_nets.iter().all(|n| net_src.contains_key(n)) {
                let mut inputs = [DagSrc::Const(false); 4];
                for (i, n) in in_nets.iter().enumerate() {
                    inputs[i] = net_src[n];
                }
                let idx = nodes.len() as u8;
                nodes.push(DagNode {
                    arity: in_nets.len() as u8,
                    inputs,
                    init: init_val,
                });
                net_src.insert(fnet, DagSrc::Node(idx));
                progress = true;
            }
        }
        if !progress {
            break;
        }
    }
    match net_src.get(&out_net).copied() {
        Some(DagSrc::Node(root_idx)) if usize::from(root_idx) + 1 == nodes.len() => Some(nodes),
        _ => None,
    }
}

/// Structurally cofactor `dag` under `assign`, simplifying constants and
/// single-input buffers, and return `(root_src, simp_nodes, visited_mask, active_leaf_mask)`.
fn simplify_dag(
    dag: &[DagNode],
    assign: &[Option<bool>; MAX_DAG_LEAVES],
) -> (DagSrc, [DagNode; MAX_DAG_NODES], u32, u32) {
    let mut resolved = [DagSrc::Const(false); MAX_DAG_NODES];
    let mut simp = [EMPTY_DAG_NODE; MAX_DAG_NODES];
    for (i, node) in dag.iter().enumerate() {
        let arity = usize::from(node.arity);
        let mut r = [DagSrc::Const(false); 4];
        let mut rem = [DagSrc::Const(false); 4];
        let mut k_rem = 0usize;
        for (slot, &inp) in r.iter_mut().zip(&node.inputs).take(arity) {
            let src = match inp {
                DagSrc::Const(v) => DagSrc::Const(v),
                DagSrc::Leaf(v) => assign[usize::from(v)].map_or(DagSrc::Leaf(v), DagSrc::Const),
                DagSrc::Node(j) => resolved[usize::from(j)],
            };
            *slot = src;
            if !matches!(src, DagSrc::Const(_)) && !rem[..k_rem].contains(&src) {
                rem[k_rem] = src;
                k_rem += 1;
            }
        }
        let mut red_tt = 0u16;
        for m in 0..(1usize << k_rem) {
            let mut orig_row = 0usize;
            for (b, &src) in r.iter().enumerate().take(arity) {
                let bit_val = match src {
                    DagSrc::Const(v) => v,
                    _ => {
                        let p = rem[..k_rem].iter().position(|&x| x == src).unwrap();
                        ((m >> p) & 1) != 0
                    }
                };
                if bit_val {
                    orig_row |= 1 << b;
                }
            }
            if ((node.init >> orig_row) & 1) != 0 {
                red_tt |= 1u16 << m;
            }
        }
        // Prune non-essential inputs from `rem[..k_rem]`.
        let mut ess = [DagSrc::Const(false); 4];
        let mut ess_pos = [0usize; 4];
        let mut ess_k = 0usize;
        for (p, &rem_src) in rem.iter().enumerate().take(k_rem) {
            let step = 1usize << p;
            let mut dep = false;
            for m in 0..(1usize << k_rem) {
                if (m & step) == 0 && ((red_tt >> m) & 1) != ((red_tt >> (m | step)) & 1) {
                    dep = true;
                    break;
                }
            }
            if dep {
                ess[ess_k] = rem_src;
                ess_pos[ess_k] = p;
                ess_k += 1;
            }
        }
        let mut ess_tt = 0u16;
        for m in 0..(1usize << ess_k) {
            let mut old_m = 0usize;
            for (bit, &p) in ess_pos.iter().enumerate().take(ess_k) {
                if ((m >> bit) & 1) != 0 {
                    old_m |= 1 << p;
                }
            }
            if ((red_tt >> old_m) & 1) != 0 {
                ess_tt |= 1u16 << m;
            }
        }
        if ess_k == 0 {
            resolved[i] = DagSrc::Const((ess_tt & 1) != 0);
        } else if ess_k == 1 && (ess_tt & 0b11) == 0b10 {
            resolved[i] = ess[0];
        } else {
            simp[i] = DagNode {
                arity: ess_k as u8,
                inputs: ess,
                init: ess_tt,
            };
            resolved[i] = DagSrc::Node(i as u8);
        }
    }
    let root_src = resolved[dag.len() - 1];
    let mut visited = 0u32;
    let mut sup = 0u32;
    let mut stack = [0u8; MAX_DAG_NODES];
    let mut sp = 0usize;
    match root_src {
        DagSrc::Const(_) => {}
        DagSrc::Leaf(v) => sup |= 1u32 << v,
        DagSrc::Node(j) => {
            visited |= 1u32 << j;
            stack[sp] = j;
            sp += 1;
        }
    }
    while sp > 0 {
        sp -= 1;
        let cur = usize::from(stack[sp]);
        let node = &simp[cur];
        for &src in node.inputs.iter().take(usize::from(node.arity)) {
            match src {
                DagSrc::Const(_) => {}
                DagSrc::Leaf(v) => sup |= 1u32 << v,
                DagSrc::Node(j) => {
                    let bit = 1u32 << j;
                    if (visited & bit) == 0 {
                        visited |= bit;
                        stack[sp] = j;
                        sp += 1;
                    }
                }
            }
        }
    }
    (root_src, simp, visited, sup)
}

#[inline]
fn eval_lut16(init: u16, arity: usize, ins: &[u16; 4]) -> u16 {
    debug_assert!(arity <= 4);
    let mut out = 0u16;
    for row in 0..(1usize << arity) {
        if ((init >> row) & 1) == 0 {
            continue;
        }
        let mut term = u16::MAX;
        for (bit, &iv) in ins.iter().enumerate().take(arity) {
            term &= if ((row >> bit) & 1) != 0 { iv } else { !iv };
        }
        out |= term;
    }
    out
}

fn extract_dag_leaf(
    root_src: DagSrc,
    simp: &[DagNode; MAX_DAG_NODES],
    dag_len: usize,
    visited: u32,
    sup: u32,
) -> LeafLutSpec {
    const VAR_TT: [u16; 4] = [0xAAAA, 0xCCCC, 0xF0F0, 0xFF00];
    let mut vars = Vec::with_capacity(4);
    let mut m = sup;
    while m != 0 {
        let v = m.trailing_zeros() as usize;
        vars.push(v);
        m &= m - 1;
    }
    debug_assert!(vars.len() <= 4);
    let src_tt = |src: DagSrc, node_tt: &[u16; MAX_DAG_NODES]| -> u16 {
        match src {
            DagSrc::Const(false) => 0,
            DagSrc::Const(true) => u16::MAX,
            DagSrc::Leaf(v) => {
                let p = vars.iter().position(|&x| x == usize::from(v)).unwrap();
                VAR_TT[p]
            }
            DagSrc::Node(j) => node_tt[usize::from(j)],
        }
    };
    let mut node_tt = [0u16; MAX_DAG_NODES];
    for i in 0..dag_len {
        if ((visited >> i) & 1) == 0 {
            continue;
        }
        let node = &simp[i];
        let arity = usize::from(node.arity);
        let mut ins = [0u16; 4];
        for (slot, &inp) in ins.iter_mut().zip(&node.inputs).take(arity) {
            *slot = src_tt(inp, &node_tt);
        }
        node_tt[i] = eval_lut16(node.init, arity, &ins);
    }
    let root_tt = src_tt(root_src, &node_tt);
    // Prune any reconvergent non-essential variables and build canonical 16-bit LUT4 init.
    let mut ess_vars = Vec::with_capacity(vars.len());
    let mut ess_pos = [0usize; 4];
    for (p, &v) in vars.iter().enumerate() {
        let step = 1usize << p;
        let mut dep = false;
        for row in 0..16usize {
            if (row & step) == 0 && ((root_tt >> row) & 1) != ((root_tt >> (row | step)) & 1) {
                dep = true;
                break;
            }
        }
        if dep {
            ess_pos[ess_vars.len()] = p;
            ess_vars.push(v);
        }
    }
    let mut init = 0u16;
    for r in 0..16usize {
        let mut old_r = 0usize;
        for (i, &p) in ess_pos.iter().enumerate().take(ess_vars.len()) {
            if ((r >> i) & 1) != 0 {
                old_r |= 1 << p;
            }
        }
        if ((root_tt >> old_r) & 1) != 0 {
            init |= 1u16 << r;
        }
    }
    LeafLutSpec {
        vars: ess_vars,
        init,
    }
}

fn try_split_dag(
    dag: &[DagNode],
    assign: &mut [Option<bool>; MAX_DAG_LEAVES],
    depth: u8,
    fallback_sel: usize,
) -> Option<MuxTree> {
    let (root_src, simp, visited, sup) = simplify_dag(dag, assign);
    let sup_cnt = sup.count_ones();
    if sup_cnt <= 4 {
        let leaf = extract_dag_leaf(root_src, &simp, dag.len(), visited, sup);
        let dummy_sel = if sup != 0 {
            sup.trailing_zeros() as usize
        } else {
            fallback_sel
        };
        return Some(duplicate_leaf_to_depth(leaf, depth, dummy_sel));
    }
    if depth == 0 {
        return None;
    }
    // Score each active leaf by how much splitting on it shrinks active support.
    let mut scored: Vec<(u32, u32, usize)> = Vec::with_capacity(sup_cnt as usize);
    let mut m = sup;
    while m != 0 {
        let v = m.trailing_zeros() as usize;
        m &= m - 1;
        assign[v] = Some(false);
        let (_, _, _, sup0) = simplify_dag(dag, assign);
        let c0 = sup0.count_ones();
        if depth == 1 && c0 > 4 {
            assign[v] = None;
            continue;
        }
        assign[v] = Some(true);
        let (_, _, _, sup1) = simplify_dag(dag, assign);
        let c1 = sup1.count_ones();
        assign[v] = None;
        if depth == 1 && c1 > 4 {
            continue;
        }
        scored.push((c0.max(c1), c0 + c1, v));
    }
    scored.sort_unstable();
    let max_try = if depth >= 2 { 6 } else { scored.len() };
    for &(_, _, sel) in scored.iter().take(max_try) {
        let next_fallback = if sel == fallback_sel {
            (sup & !(1u32 << sel)).trailing_zeros() as usize
        } else {
            fallback_sel
        };
        assign[sel] = Some(false);
        let c0 = try_split_dag(dag, assign, depth - 1, next_fallback);
        if let Some(c0) = c0 {
            assign[sel] = Some(true);
            let c1 = try_split_dag(dag, assign, depth - 1, next_fallback);
            assign[sel] = None;
            if let Some(c1) = c1 {
                return Some(MuxTree::Mux {
                    sel,
                    c0: Box::new(c0),
                    c1: Box::new(c1),
                });
            }
        } else {
            assign[sel] = None;
        }
    }
    None
}

fn parse_lut_tt(kind: &str, init: &str) -> Option<(usize, u16)> {
    let k = match kind {
        "LUT1" => 1,
        "LUT2" => 2,
        "LUT3" => 3,
        "LUT4" => 4,
        _ => return None,
    };
    let expected_len = 1usize << k;
    if init.len() != expected_len || !init.bytes().all(|b| b == b'0' || b == b'1') {
        return None;
    }
    let val = u16::from_str_radix(init, 2).ok()?;
    Some((k, val))
}

fn lut_input_nets(nl: &Netlist, cid: CellId, k: usize) -> Option<Vec<NetId>> {
    const PORTS: [&str; 4] = ["I0", "I1", "I2", "I3"];
    let mut nets = Vec::with_capacity(k);
    for &p in &PORTS[..k] {
        nets.push(nl.port_net(cid, p)?);
    }
    Some(nets)
}

fn leaf_table(n_leaves: usize, var: usize) -> Vec<u64> {
    let total = 1usize << n_leaves;
    let words = total.div_ceil(64);
    let mut out = vec![0u64; words];
    for m in 0..total {
        if ((m >> var) & 1) != 0 {
            out[m >> 6] |= 1u64 << (m & 63);
        }
    }
    out
}

fn eval_lut_table(n_leaves: usize, inputs: &[&[u64]], init: u16) -> Vec<u64> {
    let total = 1usize << n_leaves;
    let words = total.div_ceil(64);
    let k = inputs.len();
    let mut out = vec![0u64; words];
    let last_mask = if total.is_multiple_of(64) {
        u64::MAX
    } else {
        (1u64 << (total & 63)) - 1
    };
    for w in 0..words {
        let valid = if w + 1 == words { last_mask } else { u64::MAX };
        let mut acc = 0u64;
        for row in 0..(1usize << k) {
            if ((init >> row) & 1) == 0 {
                continue;
            }
            let mut term = valid;
            for (bit, inp) in inputs.iter().enumerate() {
                if ((row >> bit) & 1) != 0 {
                    term &= inp[w];
                } else {
                    term &= !inp[w];
                }
            }
            acc |= term;
        }
        out[w] = acc;
    }
    out
}

fn get_bit(tt: &[u64], m: usize) -> bool {
    ((tt[m >> 6] >> (m & 63)) & 1) != 0
}

fn cofactor(tt: &[u64], n_leaves: usize, var: usize, val: bool) -> Vec<u64> {
    let total = 1usize << n_leaves;
    let words = tt.len();
    let mut out = vec![0u64; words];
    let bit_mask = 1usize << var;
    for m in 0..total {
        let src = if val { m | bit_mask } else { m & !bit_mask };
        if get_bit(tt, src) {
            out[m >> 6] |= 1u64 << (m & 63);
        }
    }
    out
}

fn support_vars(tt: &[u64], n_leaves: usize) -> Vec<usize> {
    let total = 1usize << n_leaves;
    let mut vars = Vec::new();
    for v in 0..n_leaves {
        let bit_mask = 1usize << v;
        let mut depends = false;
        for m in 0..total {
            if (m & bit_mask) == 0 && get_bit(tt, m) != get_bit(tt, m | bit_mask) {
                depends = true;
                break;
            }
        }
        if depends {
            vars.push(v);
        }
    }
    vars
}

fn build_leaf_lut(tt: &[u64], vars: Vec<usize>) -> LeafLutSpec {
    debug_assert!(vars.len() <= 4);
    let mut init = 0u16;
    for r in 0..16usize {
        let mut m = 0usize;
        for (i, &v) in vars.iter().enumerate() {
            if ((r >> i) & 1) != 0 {
                m |= 1usize << v;
            }
        }
        if get_bit(tt, m) {
            init |= 1u16 << r;
        }
    }
    LeafLutSpec { vars, init }
}

fn try_split_lut5(tt: &[u64], n_leaves: usize) -> Option<(usize, LeafLutSpec, LeafLutSpec)> {
    let sup = support_vars(tt, n_leaves);
    if sup.len() <= 4 {
        return None;
    }
    for &s in &sup {
        let f0 = cofactor(tt, n_leaves, s, false);
        let sup0 = support_vars(&f0, n_leaves);
        if sup0.len() > 4 {
            continue;
        }
        let f1 = cofactor(tt, n_leaves, s, true);
        let sup1 = support_vars(&f1, n_leaves);
        if sup1.len() <= 4 {
            return Some((s, build_leaf_lut(&f0, sup0), build_leaf_lut(&f1, sup1)));
        }
    }
    None
}

fn try_split_lut6(tt: &[u64], n_leaves: usize) -> Option<MuxTree> {
    let sup = support_vars(tt, n_leaves);
    if sup.len() <= 5 {
        return None;
    }
    for &s_top in &sup {
        let f0 = cofactor(tt, n_leaves, s_top, false);
        let sup0 = support_vars(&f0, n_leaves);
        let c0 = if sup0.len() <= 4 {
            let leaf = build_leaf_lut(&f0, sup0);
            let dummy_s = sup.iter().copied().find(|&v| v != s_top).unwrap_or(s_top);
            duplicate_leaf_to_depth(leaf, 1, dummy_s)
        } else if let Some((sel0, c00, c01)) = try_split_lut5(&f0, n_leaves) {
            MuxTree::Mux {
                sel: sel0,
                c0: Box::new(MuxTree::Leaf(c00)),
                c1: Box::new(MuxTree::Leaf(c01)),
            }
        } else {
            continue;
        };

        let f1 = cofactor(tt, n_leaves, s_top, true);
        let sup1 = support_vars(&f1, n_leaves);
        let c1 = if sup1.len() <= 4 {
            let leaf = build_leaf_lut(&f1, sup1);
            let dummy_s = sup.iter().copied().find(|&v| v != s_top).unwrap_or(s_top);
            duplicate_leaf_to_depth(leaf, 1, dummy_s)
        } else if let Some((sel1, c10, c11)) = try_split_lut5(&f1, n_leaves) {
            MuxTree::Mux {
                sel: sel1,
                c0: Box::new(MuxTree::Leaf(c10)),
                c1: Box::new(MuxTree::Leaf(c11)),
            }
        } else {
            continue;
        };

        return Some(MuxTree::Mux {
            sel: s_top,
            c0: Box::new(c0),
            c1: Box::new(c1),
        });
    }
    None
}

#[expect(
    clippy::too_many_arguments,
    reason = "existing signature; bundle into a struct if touched further"
)]
fn emit_mux_tree(
    nl: &mut Netlist,
    tree: &MuxTree,
    depth: u8,
    target_cell: CellId,
    out_net: NetId,
    leaves: &[NetId],
    root_name: &str,
    tag: &str,
    pool: &mut Vec<CellId>,
) -> Result<(), PackError> {
    match tree {
        MuxTree::Leaf(spec) => {
            debug_assert_eq!(depth, 0);
            connect_leaf_lut(nl, target_cell, spec, leaves, out_net)
        }
        MuxTree::Mux { sel, c0, c1 } => {
            let kind = match depth {
                1 => "MUX2_LUT5",
                2 => "MUX2_LUT6",
                3 => "MUX2_LUT7",
                _ => return Err(PackError::Failed(format!("unsupported mux depth {depth}"))),
            };
            let child_kind = match depth {
                1 => "LUT4",
                2 => "MUX2_LUT5",
                3 => "MUX2_LUT6",
                _ => unreachable!(),
            };
            let mut alloc = |nl: &mut Netlist, suffix: &str| -> CellId {
                if let Some(c) = pool.pop() {
                    nl.cells[c.0 as usize].kind = nl.interner.intern(child_kind);
                    c
                } else {
                    nl.add_cell(format!("{root_name}$sh_{suffix}"), child_kind)
                }
            };
            let t0 = format!("{tag}0");
            let t1 = format!("{tag}1");
            let child0 = alloc(nl, &t0);
            let child1 = alloc(nl, &t1);
            let n0 = nl.add_net(format!("{root_name}$sh_n{t0}"));
            let n1 = nl.add_net(format!("{root_name}$sh_n{t1}"));
            emit_mux_tree(nl, c0, depth - 1, child0, n0, leaves, root_name, &t0, pool)?;
            emit_mux_tree(nl, c1, depth - 1, child1, n1, leaves, root_name, &t1, pool)?;
            nl.cells[target_cell.0 as usize].kind = nl.interner.intern(kind);
            nl.connect(target_cell, "I0", PortDir::Input, n0)
                .map_err(|e| PackError::Failed(e.to_string()))?;
            nl.connect(target_cell, "I1", PortDir::Input, n1)
                .map_err(|e| PackError::Failed(e.to_string()))?;
            nl.connect(target_cell, "S0", PortDir::Input, leaves[*sel])
                .map_err(|e| PackError::Failed(e.to_string()))?;
            nl.connect(target_cell, "O", PortDir::Output, out_net)
                .map_err(|e| PackError::Failed(e.to_string()))?;
            Ok(())
        }
    }
}

fn connect_leaf_lut(
    nl: &mut Netlist,
    cid: CellId,
    spec: &LeafLutSpec,
    leaves: &[NetId],
    out_net: NetId,
) -> Result<(), PackError> {
    const PORTS: [&str; 4] = ["I0", "I1", "I2", "I3"];
    nl.cells[cid.0 as usize].kind = nl.interner.intern("LUT4");
    nl.cells[cid.0 as usize]
        .params
        .insert("INIT".into(), format!("{:016b}", spec.init));
    for (i, &var) in spec.vars.iter().enumerate() {
        nl.connect(cid, PORTS[i], PortDir::Input, leaves[var])
            .map_err(|e| PackError::Failed(e.to_string()))?;
    }
    nl.connect(cid, "F", PortDir::Output, out_net)
        .map_err(|e| PackError::Failed(e.to_string()))?;
    Ok(())
}

/// Extract `(l0, l1, external_inputs)` for a single-fanout `MUX2_LUT5` whose
/// `I0` and `I1` are driven by two distinct single-fanout, unlocked, non-top-port
/// `LUT1..4` cells.
fn mux5_macro_inputs(
    nl: &Netlist,
    mux_id: CellId,
    cone_set: &FxHashSet<CellId>,
    locked_cells: &FxHashSet<CellId>,
    top_port_nets: &FxHashSet<NetId>,
) -> Option<(CellId, CellId, Vec<NetId>)> {
    if nl.interner.resolve(nl.cells[mux_id.0 as usize].kind) != "MUX2_LUT5" {
        return None;
    }
    let n0 = nl.port_net(mux_id, "I0")?;
    let n1 = nl.port_net(mux_id, "I1")?;
    let ns = nl.port_net(mux_id, "S0")?;
    if nl.nets[n0.0 as usize].users.len() != 1
        || nl.nets[n1.0 as usize].users.len() != 1
        || top_port_nets.contains(&n0)
        || top_port_nets.contains(&n1)
    {
        return None;
    }
    let l0 = nl.nets[n0.0 as usize].driver.as_ref()?.cell;
    let l1 = nl.nets[n1.0 as usize].driver.as_ref()?.cell;
    if l0 == l1 || cone_set.contains(&l0) || cone_set.contains(&l1) {
        return None;
    }
    let mut ext = Vec::with_capacity(9);
    ext.push(ns);
    for lc in [l0, l1] {
        let lk = nl.interner.resolve(nl.cells[lc.0 as usize].kind);
        if !is_gowin_lut(lk)
            || locked_cells.contains(&lc)
            || nl.cells[lc.0 as usize].attrs.contains_key("INS_LOC")
            || siloom_synth::is_keep_attr(&nl.cells[lc.0 as usize])
        {
            return None;
        }
        let linit = nl.cells[lc.0 as usize].params.get("INIT")?.as_str();
        let (k, _) = parse_lut_tt(lk, linit)?;
        ext.extend(lut_input_nets(nl, lc, k)?);
    }
    Some((l0, l1, ext))
}

/// Greedily expand a fanout-free `LUT1..4` (and `MUX2_LUT5`) cone rooted at
/// `root` by always absorbing the single-fanout child that adds the fewest new
/// external leaves, while staying within `max_leaves` and `MAX_CONE_LUTS`.
fn collect_greedy_cone(
    nl: &Netlist,
    root: CellId,
    claimed: &FxHashSet<CellId>,
    locked_cells: &FxHashSet<CellId>,
    top_port_nets: &FxHashSet<NetId>,
    max_leaves: usize,
) -> Option<(Vec<CellId>, Vec<NetId>)> {
    let ck = nl.interner.resolve(nl.cells[root.0 as usize].kind);
    let mut cone: Vec<CellId> = vec![root];
    let mut cone_set: FxHashSet<CellId> = FxHashSet::default();
    cone_set.insert(root);
    let (mut cone_luts, root_inputs) = if ck == "MUX2_LUT5" {
        let (l0, l1, ext) = mux5_macro_inputs(nl, root, &cone_set, locked_cells, top_port_nets)?;
        cone.push(l0);
        cone.push(l1);
        cone_set.insert(l0);
        cone_set.insert(l1);
        (2usize, ext)
    } else {
        let init_s = nl.cells[root.0 as usize]
            .params
            .get("INIT")
            .map(String::as_str)?;
        let (k, _) = parse_lut_tt(ck, init_s)?;
        (1usize, lut_input_nets(nl, root, k)?)
    };

    let mut leaves: Vec<NetId> = Vec::new();
    let mut leaf_set: FxHashSet<NetId> = FxHashSet::default();
    for nid in root_inputs {
        if leaf_set.insert(nid) {
            leaves.push(nid);
        }
    }

    struct GreedyStep {
        delta: isize,
        leaf_idx: usize,
        cell: CellId,
        mux_leaves: Option<(CellId, CellId)>,
        inputs: Vec<NetId>,
    }
    while cone_luts < MAX_CONE_LUTS {
        let mut best: Option<GreedyStep> = None;
        for (li, &nid) in leaves.iter().enumerate() {
            if nl.nets[nid.0 as usize].users.len() != 1 || top_port_nets.contains(&nid) {
                continue;
            }
            let Some(drv) = nl.nets[nid.0 as usize].driver.as_ref() else {
                continue;
            };
            let dc = drv.cell;
            if cone_set.contains(&dc)
                || claimed.contains(&dc)
                || locked_cells.contains(&dc)
                || siloom_synth::is_keep_attr(&nl.cells[dc.0 as usize])
            {
                continue;
            }
            let dck = nl.interner.resolve(nl.cells[dc.0 as usize].kind);
            let (extra_luts, mux_leaves, din): (usize, Option<(CellId, CellId)>, Vec<NetId>) =
                if is_gowin_lut(dck) {
                    let Some(dinit) = nl.cells[dc.0 as usize]
                        .params
                        .get("INIT")
                        .map(String::as_str)
                    else {
                        continue;
                    };
                    let Some((dk, _)) = parse_lut_tt(dck, dinit) else {
                        continue;
                    };
                    let Some(din) = lut_input_nets(nl, dc, dk) else {
                        continue;
                    };
                    (1, None, din)
                } else if dck == "MUX2_LUT5" && cone_luts + 2 <= MAX_CONE_LUTS {
                    let Some((l0, l1, ext)) =
                        mux5_macro_inputs(nl, dc, &cone_set, locked_cells, top_port_nets)
                    else {
                        continue;
                    };
                    (2, Some((l0, l1)), ext)
                } else {
                    continue;
                };
            let mut added = 0usize;
            let mut seen_new = [NetId(u32::MAX); 9];
            let mut n_seen = 0usize;
            for &in_n in &din {
                if !leaf_set.contains(&in_n) && !seen_new[..n_seen].contains(&in_n) {
                    seen_new[n_seen] = in_n;
                    n_seen += 1;
                    added += 1;
                }
            }
            let new_total = leaves.len() - 1 + added;
            if new_total > max_leaves {
                continue;
            }
            let _ = extra_luts;
            let delta = added as isize - 1;
            if best
                .as_ref()
                .is_none_or(|b| (delta, dc) < (b.delta, b.cell))
            {
                best = Some(GreedyStep {
                    delta,
                    leaf_idx: li,
                    cell: dc,
                    mux_leaves,
                    inputs: din,
                });
            }
        }
        let Some(GreedyStep {
            leaf_idx: li,
            cell: dc,
            mux_leaves,
            inputs: din,
            ..
        }) = best
        else {
            break;
        };
        let removed = leaves.remove(li);
        leaf_set.remove(&removed);
        cone_set.insert(dc);
        cone.push(dc);
        if let Some((l0, l1)) = mux_leaves {
            cone_set.insert(l0);
            cone_set.insert(l1);
            cone.push(l0);
            cone.push(l1);
            cone_luts += 2;
        } else {
            cone_luts += 1;
        }
        for in_n in din {
            if leaf_set.insert(in_n) {
                leaves.push(in_n);
            }
        }
    }

    if cone_luts < 3 || leaves.len() < 5 || leaves.len() > max_leaves {
        return None;
    }
    Some((cone, leaves))
}

/// Collect a fanout-free LUT cone rooted at `root` up to `max_depth` BFS hops
/// and `MAX_CONE_LUTS` total LUTs, together with its external leaf nets.
fn collect_cone_and_leaves(
    nl: &Netlist,
    root: CellId,
    claimed: &FxHashSet<CellId>,
    locked_cells: &FxHashSet<CellId>,
    top_port_nets: &FxHashSet<NetId>,
    max_depth: usize,
) -> Option<(Vec<CellId>, Vec<NetId>)> {
    let mut cone: Vec<CellId> = vec![root];
    let mut cone_set: FxHashSet<CellId> = FxHashSet::default();
    cone_set.insert(root);
    let mut queue: VecDeque<(CellId, usize)> = VecDeque::new();
    queue.push_back((root, 0));

    while let Some((cur, depth)) = queue.pop_front() {
        let ck = nl.interner.resolve(nl.cells[cur.0 as usize].kind);
        let init_s = nl.cells[cur.0 as usize]
            .params
            .get("INIT")
            .map(String::as_str)?;
        let (k, _) = parse_lut_tt(ck, init_s)?;
        let in_nets = lut_input_nets(nl, cur, k)?;
        if depth >= max_depth {
            continue;
        }
        for nid in in_nets {
            if nl.nets[nid.0 as usize].users.len() != 1 || top_port_nets.contains(&nid) {
                continue;
            }
            if let Some(drv) = nl.nets[nid.0 as usize].driver.as_ref() {
                let dc = drv.cell;
                if !cone_set.contains(&dc)
                    && !claimed.contains(&dc)
                    && !locked_cells.contains(&dc)
                    && !siloom_synth::is_keep_attr(&nl.cells[dc.0 as usize])
                    && is_gowin_lut(nl.interner.resolve(nl.cells[dc.0 as usize].kind))
                    && cone.len() < MAX_CONE_LUTS
                {
                    cone_set.insert(dc);
                    cone.push(dc);
                    queue.push_back((dc, depth + 1));
                }
            }
        }
    }
    if cone.len() < 3 {
        return None;
    }

    let mut leaves: Vec<NetId> = Vec::new();
    let mut leaf_set: FxHashSet<NetId> = FxHashSet::default();
    for &cid in &cone {
        let ck = nl.interner.resolve(nl.cells[cid.0 as usize].kind);
        let init_s = nl.cells[cid.0 as usize]
            .params
            .get("INIT")
            .map(String::as_str)?;
        let (k, _) = parse_lut_tt(ck, init_s)?;
        let in_nets = lut_input_nets(nl, cid, k)?;
        for nid in in_nets {
            let driven_inside = nl.nets[nid.0 as usize]
                .driver
                .as_ref()
                .is_some_and(|d| cone_set.contains(&d.cell));
            if !driven_inside && leaf_set.insert(nid) {
                leaves.push(nid);
            }
        }
    }
    if leaves.len() < 5 || leaves.len() > MAX_DAG_LEAVES {
        return None;
    }
    Some((cone, leaves))
}

/// Reconstruct `MUX2_LUT5` / `MUX2_LUT6` / `MUX2_LUT7` trees from fanout-free
/// `LUT1..4` (and `MUX2_LUT5`) cones via Shannon cofactor decomposition, then
/// compact any freed LUT cells.
///
/// Returns `Some(remap)` from `Netlist::remove_cells` when compaction ran.
pub(crate) fn infer_shannon_wide_muxes(
    nl: &mut Netlist,
    claimed: &mut FxHashSet<CellId>,
    locked_cells: &FxHashSet<CellId>,
    top_port_nets: &FxHashSet<NetId>,
    ff_d_from_sel: bool,
) -> Result<Option<Vec<Option<CellId>>>, PackError> {
    // Nets that directly feed a DFF `D` port: on GW2A a MUX2_LUT* output cannot
    // drive DFF.D without a `$pass_lut`, so account for that +1 LUT cost.
    let mut dff_d_nets: FxHashSet<NetId> = FxHashSet::default();
    for cell in &nl.cells {
        if is_gowin_dff(nl.interner.resolve(cell.kind))
            && let Some(n) = nl.port_net(cell.id, "D")
        {
            dff_d_nets.insert(n);
        }
    }

    // Collect greedy cones (up to 24 leaves for MUX2_LUT6/7 and 10 leaves for
    // exact-TT MUX2_LUT5/6) plus depth-1/2 BFS subcones. Sorting by cone size
    // descending ensures larger outer cones win when they decompose, while still
    // letting inner subcones match when a leaf-heavy grandchild poisons the outer cone.
    let mut candidates: Vec<(usize, CellId, Vec<CellId>, Vec<NetId>)> = Vec::new();
    let num_cells = nl.cells.len();
    for ci in 0..num_cells {
        let root = CellId(ci as u32);
        if claimed.contains(&root)
            || locked_cells.contains(&root)
            || siloom_synth::is_keep_attr(&nl.cells[ci])
        {
            continue;
        }
        let kind = nl.interner.resolve(nl.cells[ci].kind);
        let is_mux5_root = kind == "MUX2_LUT5";
        if !is_gowin_lut(kind) && !is_mux5_root {
            continue;
        }
        if nl
            .port_net(root, if is_mux5_root { "O" } else { "F" })
            .is_none()
        {
            continue;
        }
        let mut seen_lens: [usize; 5] = [0; 5];
        let mut n_seen = 0usize;
        let mut push_cand = |cand: Option<(Vec<CellId>, Vec<NetId>)>| {
            if let Some((cone, leaves)) = cand {
                let sz = cone.len();
                if !seen_lens[..n_seen].contains(&sz) {
                    if n_seen < seen_lens.len() {
                        seen_lens[n_seen] = sz;
                        n_seen += 1;
                    }
                    candidates.push((sz, root, cone, leaves));
                }
            }
        };
        push_cand(collect_greedy_cone(
            nl,
            root,
            claimed,
            locked_cells,
            top_port_nets,
            MAX_DAG_LEAVES,
        ));
        push_cand(collect_greedy_cone(
            nl,
            root,
            claimed,
            locked_cells,
            top_port_nets,
            MAX_TT_LEAVES,
        ));
        push_cand(collect_greedy_cone(
            nl,
            root,
            claimed,
            locked_cells,
            top_port_nets,
            8,
        ));
        if !is_mux5_root {
            push_cand(collect_cone_and_leaves(
                nl,
                root,
                claimed,
                locked_cells,
                top_port_nets,
                2,
            ));
            push_cand(collect_cone_and_leaves(
                nl,
                root,
                claimed,
                locked_cells,
                top_port_nets,
                1,
            ));
        }
    }

    candidates.sort_by_key(|(sz, root, _, _)| (std::cmp::Reverse(*sz), *root));

    let mut dead_cells: FxHashSet<CellId> = FxHashSet::default();
    let mut rewritten: FxHashSet<CellId> = FxHashSet::default();
    for (_, root, cone, leaves) in candidates {
        // Skip if any cell was already rewritten in this pass, is CST-locked or
        // marked `keep`, or if any non-MUX2_LUT5-leaf cell is in `claimed` (note
        // `claimed` holds the `I0`/`I1` leaf LUTs of pre-existing `MUX2_LUT5`s,
        // which ARE allowed when their parent `MUX2_LUT5` is in `cone` and the
        // leaf is not CST-locked).
        let cone_has_mux5 = cone
            .iter()
            .any(|&c| nl.interner.resolve(nl.cells[c.0 as usize].kind) == "MUX2_LUT5");
        if cone.iter().any(|c| {
            rewritten.contains(c)
                || locked_cells.contains(c)
                || siloom_synth::is_keep_attr(&nl.cells[c.0 as usize])
        }) {
            continue;
        }
        if !cone_has_mux5 && cone.iter().any(|c| claimed.contains(c)) {
            continue;
        }
        if cone_has_mux5 {
            let mut owned_by_cone_mux: FxHashSet<CellId> = FxHashSet::default();
            for &c in &cone {
                if nl.interner.resolve(nl.cells[c.0 as usize].kind) == "MUX2_LUT5" {
                    for p in ["I0", "I1"] {
                        if let Some(n) = nl.port_net(c, p)
                            && let Some(d) = nl.nets[n.0 as usize].driver.as_ref()
                        {
                            owned_by_cone_mux.insert(d.cell);
                        }
                    }
                }
            }
            if cone
                .iter()
                .any(|c| claimed.contains(c) && !owned_by_cone_mux.contains(c))
            {
                continue;
            }
        }
        let root_kind = nl.interner.resolve(nl.cells[root.0 as usize].kind);
        let Some(out_net) = nl.port_net(root, if root_kind == "MUX2_LUT5" { "O" } else { "F" })
        else {
            continue;
        };
        let feeds_dff = dff_d_nets.contains(&out_net);
        let pass_penalty = usize::from(feeds_dff && !ff_d_from_sel);
        let cone_lut_count = cone
            .iter()
            .filter(|&&c| is_gowin_lut(nl.interner.resolve(nl.cells[c.0 as usize].kind)))
            .count();

        let n_leaves = leaves.len();
        let mut plan: Option<(u8, MuxTree)> = None;

        // Fast exact truth-table path for `<= MAX_TT_LEAVES` (catches reconvergent
        // cancellations in small/dense cones).
        if n_leaves <= MAX_TT_LEAVES {
            let mut net_tt: FxHashMap<NetId, Vec<u64>> = FxHashMap::default();
            for (i, &nid) in leaves.iter().enumerate() {
                net_tt.insert(nid, leaf_table(n_leaves, i));
            }
            let mut eval_ok = true;
            for _ in 0..cone.len() {
                let mut progress = false;
                for &cid in &cone {
                    let ck = nl.interner.resolve(nl.cells[cid.0 as usize].kind);
                    let (fnet, in_nets, init_val) = if ck == "MUX2_LUT5" {
                        let (Some(o), Some(i0), Some(i1), Some(s0)) = (
                            nl.port_net(cid, "O"),
                            nl.port_net(cid, "I0"),
                            nl.port_net(cid, "I1"),
                            nl.port_net(cid, "S0"),
                        ) else {
                            eval_ok = false;
                            break;
                        };
                        (o, vec![i0, i1, s0], 0b1100_1010u16)
                    } else {
                        let Some(fnet) = nl.port_net(cid, "F") else {
                            eval_ok = false;
                            break;
                        };
                        let init_s = nl.cells[cid.0 as usize].params["INIT"].as_str();
                        let Some((k, init_val)) = parse_lut_tt(ck, init_s) else {
                            eval_ok = false;
                            break;
                        };
                        let Some(in_nets) = lut_input_nets(nl, cid, k) else {
                            eval_ok = false;
                            break;
                        };
                        (fnet, in_nets, init_val)
                    };
                    if net_tt.contains_key(&fnet) {
                        continue;
                    }
                    if in_nets.iter().all(|n| net_tt.contains_key(n)) {
                        let refs: Vec<&[u64]> =
                            in_nets.iter().map(|n| net_tt[n].as_slice()).collect();
                        let tt = eval_lut_table(n_leaves, &refs, init_val);
                        net_tt.insert(fnet, tt);
                        progress = true;
                    }
                }
                if !eval_ok || !progress {
                    break;
                }
            }
            if let Some(root_tt) = net_tt.get(&out_net) {
                if 2 + pass_penalty < cone_lut_count
                    && let Some((sel, c0, c1)) = try_split_lut5(root_tt, n_leaves)
                {
                    plan = Some((
                        1,
                        MuxTree::Mux {
                            sel,
                            c0: Box::new(MuxTree::Leaf(c0)),
                            c1: Box::new(MuxTree::Leaf(c1)),
                        },
                    ));
                } else if 4 + pass_penalty < cone_lut_count
                    && let Some(tree) = try_split_lut6(root_tt, n_leaves)
                {
                    plan = Some((2, tree));
                }
            }
        }

        // Structural DAG-cofactor path: handles up to 24 leaves (MUX2_LUT5/6/7)
        // with zero exponential truth-table blowup.
        if plan.is_none()
            && let Some(dag) = build_cone_dag(nl, &cone, &leaves, out_net)
        {
            let mut assign = [None; MAX_DAG_LEAVES];
            if 2 + pass_penalty < cone_lut_count
                && let Some(tree) = try_split_dag(&dag, &mut assign, 1, 0)
            {
                plan = Some((1, tree));
            } else if 4 + pass_penalty < cone_lut_count
                && let Some(tree) = try_split_dag(&dag, &mut assign, 2, 0)
            {
                plan = Some((2, tree));
            } else if 8 + pass_penalty < cone_lut_count
                && let Some(tree) = try_split_dag(&dag, &mut assign, 3, 0)
            {
                plan = Some((3, tree));
            }
        }

        let Some((depth, tree)) = plan else {
            continue;
        };

        // Commit rewrite: disconnect all cone cells first.
        for &cid in &cone {
            claimed.insert(cid);
            rewritten.insert(cid);
            for p in ["I0", "I1", "I2", "I3", "S0", "F", "O"] {
                nl.disconnect_port(cid, p);
            }
            nl.cells[cid.0 as usize].params.remove("INIT");
        }
        let root_name = nl.cells[root.0 as usize].hier_name.clone();
        let mut pool: Vec<CellId> = cone.iter().copied().filter(|&c| c != root).collect();
        emit_mux_tree(
            nl, &tree, depth, root, out_net, &leaves, &root_name, "", &mut pool,
        )?;
        dead_cells.extend(pool);
    }

    let remap = if !dead_cells.is_empty() {
        Some(nl.remove_cells(|c| dead_cells.contains(&c.id)))
    } else {
        None
    };
    Ok(remap)
}

#[cfg(test)]
mod tests {
    use super::*;
    use siloom_ir::Signal;

    fn add_lut(
        nl: &mut Netlist,
        name: &str,
        kind: &str,
        ins: &[NetId],
        out: NetId,
        init: &str,
    ) -> CellId {
        const PORTS: [&str; 4] = ["I0", "I1", "I2", "I3"];
        let c = nl.add_cell(name, kind);
        nl.cells[c.0 as usize]
            .params
            .insert("INIT".into(), init.into());
        for (i, &n) in ins.iter().enumerate() {
            nl.connect(c, PORTS[i], PortDir::Input, n).unwrap();
        }
        nl.connect(c, "F", PortDir::Output, out).unwrap();
        c
    }

    #[test]
    fn shannon_dag_reconstructs_20_leaf_16to1_mux_into_mux2_lut7() {
        // Build a 16:1 mux (20 leaves: s0..s3 + d0..d15) as a 15-LUT4 tree
        // using 2:1 mux LUT3s (8 + 4 + 2 + 1 = 15 LUTs) with an OR-gate root
        // so direct match_mux2_lut wouldn't even see a mux root.
        let mut nl = Netlist::new("top");
        let sels: Vec<NetId> = (0..4).map(|i| nl.add_net(format!("s{i}"))).collect();
        let data: Vec<NetId> = (0..16).map(|i| nl.add_net(format!("d{i}"))).collect();
        // Level 0: 8 LUT3 2:1 muxes on s0 (`I2 ? I1 : I0` -> 0b1100_1010)
        let mut l0 = Vec::new();
        for i in 0..8 {
            let o = nl.add_net(format!("m0_{i}"));
            add_lut(
                &mut nl,
                &format!("u0_{i}"),
                "LUT3",
                &[data[2 * i], data[2 * i + 1], sels[0]],
                o,
                "11001010",
            );
            l0.push(o);
        }
        // Level 1: 4 LUT3 2:1 muxes on s1
        let mut l1 = Vec::new();
        for i in 0..4 {
            let o = nl.add_net(format!("m1_{i}"));
            add_lut(
                &mut nl,
                &format!("u1_{i}"),
                "LUT3",
                &[l0[2 * i], l0[2 * i + 1], sels[1]],
                o,
                "11001010",
            );
            l1.push(o);
        }
        // Level 2: 2 LUT3 2:1 muxes on s2
        let mut l2 = Vec::new();
        for i in 0..2 {
            let o = nl.add_net(format!("m2_{i}"));
            add_lut(
                &mut nl,
                &format!("u2_{i}"),
                "LUT3",
                &[l1[2 * i], l1[2 * i + 1], sels[2]],
                o,
                "11001010",
            );
            l2.push(o);
        }
        // Level 3: root LUT3 on s3
        let y = nl.add_net("y");
        add_lut(
            &mut nl,
            "u3",
            "LUT3",
            &[l2[0], l2[1], sels[3]],
            y,
            "11001010",
        );
        for &n in sels.iter().chain(data.iter()) {
            nl.top_ports.push(siloom_ir::TopPort {
                name: nl.nets[n.0 as usize].hier_name.clone(),
                dir: PortDir::Input,
                bits: vec![Signal::Net(n)],
                range: siloom_ir::PortRange::default(),
            });
        }
        nl.top_ports.push(siloom_ir::TopPort {
            name: "y".into(),
            dir: PortDir::Output,
            bits: vec![Signal::Net(y)],
            range: siloom_ir::PortRange::default(),
        });

        let mut claimed = FxHashSet::default();
        let locked = FxHashSet::default();
        let top_nets: FxHashSet<NetId> = nl
            .top_ports
            .iter()
            .flat_map(|p| p.bits.iter())
            .filter_map(|s| match *s {
                Signal::Net(n) => Some(n),
                _ => None,
            })
            .collect();
        infer_shannon_wide_muxes(&mut nl, &mut claimed, &locked, &top_nets, true).unwrap();

        let n_lut = nl
            .cells
            .iter()
            .filter(|c| is_gowin_lut(nl.interner.resolve(c.kind)))
            .count();
        let n_m5 = nl.cells_of_kind("MUX2_LUT5").count();
        let n_m6 = nl.cells_of_kind("MUX2_LUT6").count();
        let n_m7 = nl.cells_of_kind("MUX2_LUT7").count();
        assert_eq!(n_m7, 1, "expected 1 MUX2_LUT7");
        assert_eq!(n_m6, 2, "expected 2 MUX2_LUT6");
        assert_eq!(n_m5, 4, "expected 4 MUX2_LUT5");
        assert_eq!(n_lut, 8, "expected 8 leaf LUT4s (down from 15)");

        // Exhaustively verify all 16 select values with one-hot and zero/all-ones data vectors.
        let eval_netlist = |sel_val: usize, data_mask: u16| -> bool {
            let mut vals: FxHashMap<NetId, bool> = FxHashMap::default();
            for (i, &n) in sels.iter().enumerate() {
                vals.insert(n, ((sel_val >> i) & 1) != 0);
            }
            for (i, &n) in data.iter().enumerate() {
                vals.insert(n, ((data_mask >> i) & 1) != 0);
            }
            for _ in 0..nl.cells.len() {
                for cell in &nl.cells {
                    let ck = nl.interner.resolve(cell.kind);
                    if ck.starts_with("MUX2_LUT") {
                        let o = nl.port_net(cell.id, "O").unwrap();
                        if vals.contains_key(&o) {
                            continue;
                        }
                        let (i0, i1, s0) = (
                            nl.port_net(cell.id, "I0").unwrap(),
                            nl.port_net(cell.id, "I1").unwrap(),
                            nl.port_net(cell.id, "S0").unwrap(),
                        );
                        if let (Some(&v0), Some(&v1), Some(&vs)) =
                            (vals.get(&i0), vals.get(&i1), vals.get(&s0))
                        {
                            vals.insert(o, if vs { v1 } else { v0 });
                        }
                    } else if is_gowin_lut(ck) {
                        let f = nl.port_net(cell.id, "F").unwrap();
                        if vals.contains_key(&f) {
                            continue;
                        }
                        let (_, init) = parse_lut_tt(ck, &cell.params["INIT"]).unwrap();
                        let mut row = 0usize;
                        let mut ready = true;
                        for (bit, p) in ["I0", "I1", "I2", "I3"].iter().enumerate() {
                            if let Some(n) = nl.port_net(cell.id, p) {
                                if let Some(&v) = vals.get(&n) {
                                    if v {
                                        row |= 1 << bit;
                                    }
                                } else {
                                    ready = false;
                                    break;
                                }
                            }
                        }
                        if ready {
                            vals.insert(f, ((init >> row) & 1) != 0);
                        }
                    }
                }
            }
            vals[&y]
        };

        for s in 0..16usize {
            assert!(!eval_netlist(s, 0));
            assert!(eval_netlist(s, u16::MAX));
            for d in 0..16usize {
                assert_eq!(eval_netlist(s, 1u16 << d), s == d);
                assert_eq!(eval_netlist(s, !(1u16 << d)), s != d);
            }
        }
    }

    #[test]
    fn shannon_preserves_tapped_intermediate_top_port() {
        // 8:1 mux tree (7 LUT3s) where an intermediate net `m1_0` is also a top
        // output port. Reconstruction must not disconnect `m1_0`.
        let mut nl = Netlist::new("tapped_mux");
        let s: Vec<NetId> = (0..3).map(|i| nl.add_net(format!("s{i}"))).collect();
        let d: Vec<NetId> = (0..8).map(|i| nl.add_net(format!("d{i}"))).collect();
        let l0: Vec<NetId> = (0..4)
            .map(|i| {
                let o = nl.add_net(format!("m0_{i}"));
                add_lut(
                    &mut nl,
                    &format!("u0_{i}"),
                    "LUT3",
                    &[d[2 * i], d[2 * i + 1], s[0]],
                    o,
                    "11001010",
                );
                o
            })
            .collect();
        let l1: Vec<NetId> = (0..2)
            .map(|i| {
                let o = nl.add_net(format!("m1_{i}"));
                add_lut(
                    &mut nl,
                    &format!("u1_{i}"),
                    "LUT3",
                    &[l0[2 * i], l0[2 * i + 1], s[1]],
                    o,
                    "11001010",
                );
                o
            })
            .collect();
        let y = nl.add_net("y");
        add_lut(&mut nl, "u2", "LUT3", &[l1[0], l1[1], s[2]], y, "11001010");

        let mut top_nets = FxHashSet::default();
        for &n in s.iter().chain(d.iter()).chain([&y, &l1[0]]) {
            top_nets.insert(n);
        }
        let mut claimed = FxHashSet::default();
        let locked = FxHashSet::default();
        infer_shannon_wide_muxes(&mut nl, &mut claimed, &locked, &top_nets, true).unwrap();

        assert!(
            nl.nets[l1[0].0 as usize].driver.is_some(),
            "tapped intermediate top-port net `m1_0` must remain driven"
        );
        assert!(
            nl.nets[y.0 as usize].driver.is_some(),
            "root output net `y` must remain driven"
        );
    }

    #[test]
    fn shannon_preserves_cst_locked_mux5_leaf() {
        // Pre-existing MUX2_LUT5 whose I0 leaf LUT is CST-locked (no INS_LOC attr
        // on the cell itself) feeding a root LUT3 together with another LUT3.
        let mut nl = Netlist::new("locked_leaf");
        let a = nl.add_net("a");
        let b = nl.add_net("b");
        let c = nl.add_net("c");
        let d = nl.add_net("d");
        let s0 = nl.add_net("s0");
        let s1 = nl.add_net("s1");
        let n0 = nl.add_net("n0");
        let n1 = nl.add_net("n1");
        let m5_out = nl.add_net("m5_out");
        let other = nl.add_net("other");
        let y = nl.add_net("y");

        let leaf0 = add_lut(
            &mut nl,
            "u_locked_leaf",
            "LUT4",
            &[a, b, c, d],
            n0,
            "1000000000000000",
        );
        let leaf1 = add_lut(
            &mut nl,
            "u_leaf1",
            "LUT4",
            &[a, b, c, d],
            n1,
            "1111111111111110",
        );
        let mux5 = nl.add_cell("u_mux5", "MUX2_LUT5");
        nl.connect(mux5, "I0", PortDir::Input, n0).unwrap();
        nl.connect(mux5, "I1", PortDir::Input, n1).unwrap();
        nl.connect(mux5, "S0", PortDir::Input, s0).unwrap();
        nl.connect(mux5, "O", PortDir::Output, m5_out).unwrap();
        add_lut(
            &mut nl,
            "u_other",
            "LUT4",
            &[a, b, c, d],
            other,
            "0110100110010110",
        );
        add_lut(
            &mut nl,
            "u_root",
            "LUT3",
            &[m5_out, other, s1],
            y,
            "11001010",
        );

        let mut locked = FxHashSet::default();
        locked.insert(leaf0);
        let mut claimed = locked.clone();
        claimed.insert(leaf1);
        let top_nets = FxHashSet::default();

        infer_shannon_wide_muxes(&mut nl, &mut claimed, &locked, &top_nets, true).unwrap();

        let kept = nl
            .cells
            .iter()
            .find(|c| c.hier_name == "u_locked_leaf")
            .expect("CST-locked leaf LUT must not be absorbed or deleted");
        assert_eq!(
            kept.params.get("INIT").map(String::as_str),
            Some("1000000000000000")
        );
    }
}

#[cfg(kani)]
mod kani_proofs {
    use super::*;

    #[kani::proof]
    #[kani::unwind(17)]
    fn prove_eval_lut16_matches_lookup() {
        const ARITY: usize = 4;
        let init: u16 = kani::any();
        let ins: [u16; 4] = [kani::any(), kani::any(), kani::any(), kani::any()];
        let out = eval_lut16(init, ARITY, &ins);
        let bit: u32 = kani::any();
        kani::assume(bit < 16);
        let row = usize::from(((ins[0] >> bit) & 1) != 0)
            | (usize::from(((ins[1] >> bit) & 1) != 0) << 1)
            | (usize::from(((ins[2] >> bit) & 1) != 0) << 2)
            | (usize::from(((ins[3] >> bit) & 1) != 0) << 3);
        assert_eq!((out >> bit) & 1, (init >> row) & 1);
    }

    #[kani::proof]
    #[kani::unwind(9)]
    fn prove_eval_lut16_arity_0_to_3() {
        let init: u16 = kani::any();
        let ins: [u16; 4] = [kani::any(), kani::any(), kani::any(), kani::any()];
        let bit: u32 = kani::any();
        kani::assume(bit < 16);
        let b0 = usize::from(((ins[0] >> bit) & 1) != 0);
        let b1 = usize::from(((ins[1] >> bit) & 1) != 0);
        let b2 = usize::from(((ins[2] >> bit) & 1) != 0);
        assert_eq!((eval_lut16(init, 0, &ins) >> bit) & 1, init & 1);
        assert_eq!((eval_lut16(init, 1, &ins) >> bit) & 1, (init >> b0) & 1);
        assert_eq!(
            (eval_lut16(init, 2, &ins) >> bit) & 1,
            (init >> (b0 | (b1 << 1))) & 1
        );
        assert_eq!(
            (eval_lut16(init, 3, &ins) >> bit) & 1,
            (init >> (b0 | (b1 << 1) | (b2 << 2))) & 1
        );
    }
}
