//! Sequential signal correspondence (`&scorr`) via 1-induction.
//!
//! Proves and applies:
//! 1. **Inductively constant flip-flops**: `Q(0) = c` and `Q = c => D_next = c`
//!    (with matching async reset polarity if any).
//! 2. **Inductively equivalent / inverted flip-flops** within the same clock
//!    and async-reset domain: `Q_a(0) = Q_b(0) ^ pol` and
//!    `(all classes hold at t) => (D_a(t+1) = D_b(t+1) ^ pol)`.
//!
//! Candidate classes are discovered by 256-bit parallel sequential simulation
//! from hardware power-up state and proved by simultaneous 1-induction using
//! [`crate::sat::solve`] (fail-closed on budget exhaustion).

use rustc_hash::{FxHashMap, FxHashSet};
use siloom_ir::{CellId, ConstBit, NetId, Netlist, PortDir, Signal};

use crate::cone::{INPUTS, lower_gate, parse_lut, topological};
use crate::generic::{DffReset, GenericDff};
use crate::mapper::is_keep_attr;
use crate::sat;
use crate::{Aig, AigLit, AigNode, TechLibrary};

const MAX_MERGED_FANOUT: usize = 32;
const SIM_BATCHES: usize = 4;
const SIM_CYCLES: usize = 64;
const MAX_INDUCTION_ROUNDS: usize = 16;
const SAT_STEP_BUDGET: u64 = 20_000;

#[inline]
fn aig_mux(aig: &mut Aig, s: AigLit, t: AigLit, f: AigLit) -> AigLit {
    let a = aig.add_and(s, t);
    let b = aig.add_and(s.inv(), f);
    aig.add_and(a.inv(), b.inv()).inv()
}

fn top_port_nets(nl: &Netlist) -> FxHashSet<NetId> {
    let mut set = FxHashSet::default();
    for tp in &nl.top_ports {
        for sig in &tp.bits {
            if let Signal::Net(nid) = *sig {
                set.insert(nid);
            }
        }
    }
    set
}

fn cell_port_signal(nl: &Netlist, cid: CellId, port: &str) -> Option<Signal> {
    nl.cells[cid]
        .ports
        .iter()
        .find(|p| nl.interner.resolve(p.port) == port)
        .map(|p| p.signal)
}

fn matches_protected_name(hier_name: &str, protected: &[String]) -> bool {
    protected.iter().any(|inst| {
        let dot_inst = inst.replace('/', ".");
        hier_name == inst
            || hier_name == dot_inst
            || hier_name.ends_with(&format!("/{inst}"))
            || hier_name.ends_with(&format!(".{dot_inst}"))
    })
}

fn is_protected_dff(nl: &Netlist, cid: CellId, protected: &[String]) -> bool {
    let cell = &nl.cells[cid];
    is_keep_attr(cell)
        || cell.attrs.contains_key("LOC")
        || cell.attrs.contains_key("BEL")
        || cell.attrs.contains_key("NEXTPNR_BEL")
        || cell.attrs.contains_key("LATCH")
        || cell.params.contains_key("LATCH")
        || matches_protected_name(&cell.hier_name, protected)
}

fn has_inout_user(nl: &Netlist, net: NetId) -> bool {
    nl.nets[net].users.iter().any(|u| {
        nl.cells[u.cell]
            .ports
            .iter()
            .any(|p| p.port == u.port && p.dir == PortDir::Inout && p.signal == Signal::Net(net))
    })
}

fn dff_init_value(nl: &Netlist, cid: CellId, dff: GenericDff, lib: &TechLibrary) -> Option<bool> {
    let hw_default = if lib.supports_dff_control_factoring {
        dff.reset.value().unwrap_or(false)
    } else {
        false
    };
    match nl.cells[cid].params.get("INIT").map(String::as_str) {
        Some("0" | "1'b0") => {
            if lib.supports_dff_control_factoring && hw_default {
                None
            } else {
                Some(false)
            }
        }
        Some("1" | "1'b1") => {
            if lib.supports_dff_control_factoring && hw_default {
                Some(true)
            } else {
                None
            }
        }
        Some(_) => None,
        None => Some(hw_default),
    }
}

#[derive(Clone, Copy, PartialEq, Eq, Hash)]
struct AsyncKey {
    /// `None` = no async reset; `Some((target_val, rst_sig))` = async clear/preset.
    inner: Option<(bool, Signal)>,
}

impl AsyncKey {
    /// Normalize async reset polarity relative to `pol` so inverted-pair DFFs
    /// (`Q_a == ~Q_b`, one `AsyncClear(r)` and one `AsyncPreset(r)`) share a key.
    fn normalized(self, pol: bool) -> Self {
        Self {
            inner: self.inner.map(|(v, s)| (v ^ pol, s)),
        }
    }
}

struct EligibleDff {
    cid: CellId,
    q_net: NetId,
    init: bool,
    async_key: AsyncKey,
    q_lit: AigLit,
    next_lit: AigLit,
    is_top_port: bool,
}

#[inline]
fn xorshift64(state: &mut u64) -> u64 {
    let mut x = *state;
    x ^= x << 13;
    x ^= x >> 7;
    x ^= x << 17;
    *state = x;
    x
}

#[inline]
fn eval_lit_u64(vals: &[u64], lit: AigLit) -> u64 {
    let v = vals[lit.node_index()];
    if lit.is_inverted() { !v } else { v }
}

/// Check via SAT whether `a != b` in `aig` (returns `true` iff UNSAT, i.e. `a == b`).
fn prove_aig_lits_equal(aig: &Aig, a: AigLit, b: AigLit) -> bool {
    if a == b {
        return true;
    }
    if a == b.inv() {
        return false;
    }
    // Collect Cone of Influence (COI) of `a` and `b`.
    let mut coi_var: FxHashMap<usize, i32> = FxHashMap::default();
    let mut stack: Vec<usize> = Vec::new();
    let mut order: Vec<usize> = Vec::new();
    for lit in [a, b] {
        let idx = lit.node_index();
        if idx != 0 && !coi_var.contains_key(&idx) {
            coi_var.insert(idx, 0);
            stack.push(idx);
        }
    }
    while let Some(idx) = stack.pop() {
        order.push(idx);
        if let AigNode::And(l, r) = aig.nodes()[idx] {
            for child in [l, r] {
                let ci = child.node_index();
                if ci != 0 && !coi_var.contains_key(&ci) {
                    coi_var.insert(ci, 0);
                    stack.push(ci);
                }
            }
        }
    }
    order.sort_unstable();
    let mut num_vars = 0i32;
    for &idx in &order {
        num_vars += 1;
        coi_var.insert(idx, num_vars);
    }

    let lit_to_dimacs = |lit: AigLit, map: &FxHashMap<usize, i32>| -> Option<i32> {
        let idx = lit.node_index();
        if idx == 0 {
            return None;
        }
        let v = map[&idx];
        Some(if lit.is_inverted() { -v } else { v })
    };

    let mut clause_buf: Vec<[i32; 3]> = Vec::with_capacity(order.len() * 3 + 4);
    let mut clause_lens: Vec<u8> = Vec::with_capacity(order.len() * 3 + 4);

    for &idx in &order {
        if let AigNode::And(l, r) = aig.nodes()[idx] {
            let v = coi_var[&idx];
            match (lit_to_dimacs(l, &coi_var), lit_to_dimacs(r, &coi_var)) {
                (Some(vl), Some(vr)) => {
                    // v <=> vl & vr
                    clause_buf.push([-v, vl, 0]);
                    clause_lens.push(2);
                    clause_buf.push([-v, vr, 0]);
                    clause_lens.push(2);
                    clause_buf.push([v, -vl, -vr]);
                    clause_lens.push(3);
                }
                _ => {
                    // Constant child should have been folded by Aig::add_and.
                    return false;
                }
            }
        }
    }

    // Assert `a != b`.
    match (lit_to_dimacs(a, &coi_var), lit_to_dimacs(b, &coi_var)) {
        (Some(va), Some(vb)) => {
            clause_buf.push([va, vb, 0]);
            clause_lens.push(2);
            clause_buf.push([-va, -vb, 0]);
            clause_lens.push(2);
        }
        (Some(va), None) => {
            // b is Const0 (FALSE) or Const1 (TRUE): assert `a == !b`.
            let assert_lit = if b.is_inverted() { -va } else { va };
            clause_buf.push([assert_lit, 0, 0]);
            clause_lens.push(1);
        }
        (None, Some(vb)) => {
            let assert_lit = if a.is_inverted() { -vb } else { vb };
            clause_buf.push([assert_lit, 0, 0]);
            clause_lens.push(1);
        }
        (None, None) => return a == b,
    }

    let refs: Vec<&[i32]> = clause_buf
        .iter()
        .zip(&clause_lens)
        .map(|(arr, &len)| &arr[..usize::from(len)])
        .collect();
    let mut budget = SAT_STEP_BUDGET;
    matches!(sat::solve(num_vars as usize, &refs, &mut budget), Ok(None))
}

fn fresh_name(used: &mut FxHashSet<String>, counter: &mut usize, prefix: &str) -> String {
    loop {
        let name = format!("$scorr${prefix}${}", *counter);
        *counter += 1;
        if used.insert(name.clone()) {
            return name;
        }
    }
}

/// Run 1-induction sequential signal correspondence (`&scorr`) on `nl`.
///
/// Returns `(const_dffs_removed, equiv_dffs_merged)`.
pub fn scorr_dffs_with_protected(
    nl: &mut Netlist,
    lib: &TechLibrary,
    protected_instances: &[String],
) -> (usize, usize) {
    let top_nets = top_port_nets(nl);

    // 1. Parse all combinational LUTs and build a shared combinational AIG.
    let mut gates = Vec::new();
    let mut lut_spec_sample: Option<usize> = None;
    for cell in &nl.cells {
        if let Ok(Some((spec_idx, gate))) = parse_lut(nl, cell, lib) {
            if lut_spec_sample.is_none() {
                lut_spec_sample = Some(spec_idx);
            }
            gates.push(gate);
        }
    }
    let Ok(order) = topological(&gates, nl.nets.len()) else {
        return (0, 0);
    };
    let mut aig = Aig::default();
    let mut net_lits: std::collections::BTreeMap<NetId, AigLit> = std::collections::BTreeMap::new();
    // Lower combinational LUTs; any non-LUT net becomes a free AIG PI (sound over-approximation).
    for i in order {
        for &input in &gates[i].inputs {
            if let Signal::Net(net) = input {
                net_lits.entry(net).or_insert_with(|| aig.add_pi(net.0));
            }
        }
        if lower_gate(&mut aig, &gates[i], &mut net_lits).is_err() {
            return (0, 0);
        }
    }

    let sig_to_lit = |aig: &mut Aig,
                      net_lits: &mut std::collections::BTreeMap<NetId, AigLit>,
                      sig: Signal|
     -> Option<AigLit> {
        match sig {
            Signal::Const(ConstBit::Zero) => Some(AigLit::FALSE),
            Signal::Const(ConstBit::One) => Some(AigLit::TRUE),
            Signal::Const(_) => None,
            Signal::Net(n) => Some(*net_lits.entry(n).or_insert_with(|| aig.add_pi(n.0))),
        }
    };

    // 2. Collect eligible DFFs partitioned by `(clk_net, negedge)`.
    let mut by_domain: FxHashMap<(NetId, bool), Vec<EligibleDff>> = FxHashMap::default();
    for cell in &nl.cells {
        if is_protected_dff(nl, cell.id, protected_instances) {
            continue;
        }
        let Some(dff) = GenericDff::parse(nl.interner.resolve(cell.kind)) else {
            continue;
        };
        // Fail closed on combined CE + reset flops when the target library does not
        // support Gowin-style reset-overrides-CE semantics (e.g. iCE40).
        if !lib.supports_dff_control_factoring && dff.enable && dff.reset != DffReset::None {
            continue;
        }
        let Some(init) = dff_init_value(nl, cell.id, dff, lib) else {
            continue;
        };
        let Some(Signal::Net(clk_net)) = cell_port_signal(nl, cell.id, "CLK") else {
            continue;
        };
        let Some(Signal::Net(q_net)) = cell_port_signal(nl, cell.id, "Q") else {
            continue;
        };
        if has_inout_user(nl, q_net)
            || nl.nets[q_net].is_clock
            || nl.nets[q_net]
                .users
                .iter()
                .any(|u| nl.interner.resolve(u.port) == "CLK")
        {
            continue;
        }
        let Some(d_sig) = cell_port_signal(nl, cell.id, "D") else {
            continue;
        };
        let Some(d_lit) = sig_to_lit(&mut aig, &mut net_lits, d_sig) else {
            continue;
        };
        let q_lit = *net_lits.entry(q_net).or_insert_with(|| aig.add_pi(q_net.0));
        // Only eligible if `q_lit` is a PI (un-aliased register output).
        if !matches!(aig.nodes()[q_lit.node_index()], AigNode::Pi(_)) {
            continue;
        }
        let d_eff = if dff.enable {
            let Some(ce_sig) = cell_port_signal(nl, cell.id, "CE") else {
                continue;
            };
            let Some(ce_lit) = sig_to_lit(&mut aig, &mut net_lits, ce_sig) else {
                continue;
            };
            aig_mux(&mut aig, ce_lit, d_lit, q_lit)
        } else {
            d_lit
        };
        let (next_lit, async_key) = match dff.reset {
            DffReset::None => (d_eff, AsyncKey { inner: None }),
            DffReset::SyncReset => {
                let Some(rst_sig) = cell_port_signal(nl, cell.id, "RESET") else {
                    continue;
                };
                let Some(rst_lit) = sig_to_lit(&mut aig, &mut net_lits, rst_sig) else {
                    continue;
                };
                (
                    aig_mux(&mut aig, rst_lit, AigLit::FALSE, d_eff),
                    AsyncKey { inner: None },
                )
            }
            DffReset::SyncSet => {
                let Some(set_sig) = cell_port_signal(nl, cell.id, "SET") else {
                    continue;
                };
                let Some(set_lit) = sig_to_lit(&mut aig, &mut net_lits, set_sig) else {
                    continue;
                };
                (
                    aig_mux(&mut aig, set_lit, AigLit::TRUE, d_eff),
                    AsyncKey { inner: None },
                )
            }
            DffReset::AsyncClear => {
                let Some(clr_sig) = cell_port_signal(nl, cell.id, "CLEAR") else {
                    continue;
                };
                (
                    d_eff,
                    AsyncKey {
                        inner: Some((false, clr_sig)),
                    },
                )
            }
            DffReset::AsyncPreset => {
                let Some(pre_sig) = cell_port_signal(nl, cell.id, "PRESET") else {
                    continue;
                };
                (
                    d_eff,
                    AsyncKey {
                        inner: Some((true, pre_sig)),
                    },
                )
            }
        };
        by_domain
            .entry((clk_net, dff.negedge))
            .or_default()
            .push(EligibleDff {
                cid: cell.id,
                q_net,
                init,
                async_key,
                q_lit,
                next_lit,
                is_top_port: top_nets.contains(&q_net),
            });
    }

    // Actions collected across all clock domains:
    // - `const_folds`: (cid, q_net, const_val)
    // - `equiv_merges`: (cid, q_net, rep_q_net, inverted)
    let mut const_folds: Vec<(CellId, NetId, bool)> = Vec::new();
    let mut equiv_merges: Vec<(CellId, NetId, NetId, bool)> = Vec::new();

    let mut domains: Vec<((NetId, bool), Vec<EligibleDff>)> = by_domain.into_iter().collect();
    domains.sort_by_key(|(k, _)| *k);

    let num_nodes = aig.nodes().len();
    let mut sim_vals = vec![0u64; num_nodes];
    let mut next_vals = Vec::new();

    for (_dom_key, dffs) in domains {
        if dffs.is_empty() {
            continue;
        }
        let m = dffs.len();
        let dff_pi_set: FxHashSet<usize> = dffs.iter().map(|d| d.q_lit.node_index()).collect();
        let free_pis: Vec<usize> = (1..num_nodes)
            .filter(|&i| matches!(aig.nodes()[i], AigNode::Pi(_)) && !dff_pi_set.contains(&i))
            .collect();

        // 3. 256-bit parallel sequential simulation from initial state, tracking
        //    both positive and complemented signatures for inverted-pair detection.
        let mut pos_sigs: Vec<[u64; SIM_BATCHES]> = vec![[0u64; SIM_BATCHES]; m];
        let mut neg_sigs: Vec<[u64; SIM_BATCHES]> = vec![[0u64; SIM_BATCHES]; m];
        let mut stayed_init = vec![true; m];
        next_vals.resize(m, 0u64);
        for batch in 0..SIM_BATCHES {
            let mut rng =
                0x9E37_79B9_7F4A_7C15u64 ^ ((batch as u64 + 1).wrapping_mul(0xBF58_476D_1CE4_E5B9));
            sim_vals[0] = 0;
            for d in &dffs {
                sim_vals[d.q_lit.node_index()] = if d.init { !0u64 } else { 0u64 };
            }
            for cyc in 0..SIM_CYCLES {
                for &pi in &free_pis {
                    sim_vals[pi] = xorshift64(&mut rng);
                }
                for idx in 1..num_nodes {
                    if let AigNode::And(l, r) = aig.nodes()[idx] {
                        sim_vals[idx] = eval_lit_u64(&sim_vals, l) & eval_lit_u64(&sim_vals, r);
                    }
                }
                let mix = (cyc as u64 + 1).wrapping_mul(0x517C_C1B7_2722_0A95);
                for (di, d) in dffs.iter().enumerate() {
                    let nv = eval_lit_u64(&sim_vals, d.next_lit);
                    next_vals[di] = nv;
                    let init_mask = if d.init { !0u64 } else { 0u64 };
                    if nv != init_mask {
                        stayed_init[di] = false;
                    }
                    pos_sigs[di][batch] = pos_sigs[di][batch].rotate_left(5) ^ nv.wrapping_mul(mix);
                    neg_sigs[di][batch] =
                        neg_sigs[di][batch].rotate_left(5) ^ (!nv).wrapping_mul(mix);
                }
                for (di, d) in dffs.iter().enumerate() {
                    sim_vals[d.q_lit.node_index()] = next_vals[di];
                }
            }
        }

        // 4. Build initial candidate partition:
        //    `in_const[di]` = true if `di` is a constant candidate (`Q == init`).
        //    `rep_of[di]` = `(rep_di, inverted_relative_to_rep)` for non-const candidates.
        let mut in_const: Vec<bool> = (0..m)
            .map(|di| {
                stayed_init[di]
                    && dffs[di]
                        .async_key
                        .inner
                        .is_none_or(|(v, _)| v == dffs[di].init)
            })
            .collect();

        // Group non-const DFFs by `(canonical_sig, canonical_init, canonical_async)`.
        type SimBucketKey = ([u64; SIM_BATCHES], bool, AsyncKey);
        let mut buckets: FxHashMap<SimBucketKey, Vec<(usize, bool)>> = FxHashMap::default();
        for di in 0..m {
            if in_const[di] {
                continue;
            }
            let (canon_sig, pol) = if pos_sigs[di] <= neg_sigs[di] {
                (pos_sigs[di], false)
            } else {
                (neg_sigs[di], true)
            };
            let key = (
                canon_sig,
                dffs[di].init ^ pol,
                dffs[di].async_key.normalized(pol),
            );
            buckets.entry(key).or_default().push((di, pol));
        }

        // `rep_of[di] = (rep_idx, rel_pol)` where `Q[di] == Q[rep_idx] ^ rel_pol`.
        let mut rep_of: Vec<(usize, bool)> = (0..m).map(|di| (di, false)).collect();
        for mut members in buckets.into_values() {
            if members.len() < 2 {
                continue;
            }
            // Prefer a top-port DFF as representative so top-port nets are never removed.
            members.sort_by_key(|&(di, _)| (!dffs[di].is_top_port, di));
            let (rep, rep_pol) = members[0];
            for &(di, pol) in &members {
                rep_of[di] = (rep, pol ^ rep_pol);
            }
        }

        // 5. Simultaneous 1-induction fixpoint refinement.
        let has_any_cand = |in_const: &[bool], rep_of: &[(usize, bool)]| -> bool {
            in_const.iter().any(|&c| c) || rep_of.iter().enumerate().any(|(di, &(r, _))| r != di)
        };
        if !has_any_cand(&in_const, &rep_of) {
            continue;
        }

        for _round in 0..MAX_INDUCTION_ROUNDS {
            // Build hypothesis AIG substituting each DFF PI with its assumed class rep / const.
            let mut hyp_aig = Aig::default();
            let mut lit_map: Vec<AigLit> = vec![AigLit::FALSE; num_nodes];
            let mut dff_by_pi: FxHashMap<usize, usize> = FxHashMap::default();
            for (di, d) in dffs.iter().enumerate() {
                dff_by_pi.insert(d.q_lit.node_index(), di);
            }
            // First create PIs for free inputs and class representatives.
            for (idx, slot) in lit_map.iter_mut().enumerate().take(num_nodes).skip(1) {
                if let AigNode::Pi(pi_id) = aig.nodes()[idx] {
                    if let Some(&di) = dff_by_pi.get(&idx) {
                        if in_const[di] {
                            *slot = if dffs[di].init {
                                AigLit::TRUE
                            } else {
                                AigLit::FALSE
                            };
                        } else if rep_of[di].0 == di {
                            *slot = hyp_aig.add_pi(pi_id);
                        }
                    } else {
                        *slot = hyp_aig.add_pi(pi_id);
                    }
                }
            }
            // Now map non-rep DFF PIs to their rep's PI (with polarity).
            for (di, d) in dffs.iter().enumerate() {
                if !in_const[di] && rep_of[di].0 != di {
                    let (rep, pol) = rep_of[di];
                    let rep_lit = lit_map[dffs[rep].q_lit.node_index()];
                    lit_map[d.q_lit.node_index()] = if pol { rep_lit.inv() } else { rep_lit };
                }
            }
            // Rebuild AND nodes under the inductive hypothesis.
            let map_lit = |lm: &[AigLit], l: AigLit| -> AigLit {
                let base = lm[l.node_index()];
                if l.is_inverted() { base.inv() } else { base }
            };
            for idx in 1..num_nodes {
                if let AigNode::And(l, r) = aig.nodes()[idx] {
                    let ml = map_lit(&lit_map, l);
                    let mr = map_lit(&lit_map, r);
                    lit_map[idx] = hyp_aig.add_and(ml, mr);
                }
            }

            let mut changed = false;
            // Verify constant candidates.
            for di in 0..m {
                if !in_const[di] {
                    continue;
                }
                let hyp_next = map_lit(&lit_map, dffs[di].next_lit);
                let target = if dffs[di].init {
                    AigLit::TRUE
                } else {
                    AigLit::FALSE
                };
                if !prove_aig_lits_equal(&hyp_aig, hyp_next, target) {
                    in_const[di] = false;
                    rep_of[di] = (di, false);
                    changed = true;
                }
            }
            // Verify equivalence candidates.
            for di in 0..m {
                if in_const[di] || rep_of[di].0 == di {
                    continue;
                }
                let (rep, pol) = rep_of[di];
                let hyp_d = map_lit(&lit_map, dffs[di].next_lit);
                let hyp_r = map_lit(&lit_map, dffs[rep].next_lit);
                let target = if pol { hyp_r.inv() } else { hyp_r };
                if !prove_aig_lits_equal(&hyp_aig, hyp_d, target) {
                    rep_of[di] = (di, false);
                    changed = true;
                }
            }
            if !changed {
                // Fixpoint reached: every remaining candidate is formally proved by 1-induction!
                for di in 0..m {
                    if in_const[di] {
                        if !dffs[di].is_top_port {
                            const_folds.push((dffs[di].cid, dffs[di].q_net, dffs[di].init));
                        }
                    } else if rep_of[di].0 != di && !dffs[di].is_top_port {
                        let (rep, pol) = rep_of[di];
                        equiv_merges.push((dffs[di].cid, dffs[di].q_net, dffs[rep].q_net, pol));
                    }
                }
                break;
            }
            if !has_any_cand(&in_const, &rep_of) {
                break;
            }
        }
    }

    if const_folds.is_empty() && equiv_merges.is_empty() {
        return (0, 0);
    }

    // 6. Apply proven rewrites to `nl`.
    let mut dead: FxHashSet<CellId> = FxHashSet::default();
    let mut const_removed = 0usize;
    let mut equiv_merged = 0usize;

    for (cid, q_net, cval) in const_folds {
        // Only substitute `Signal::Const` when every live sink is a LUT input or
        // a DFF `D` pin (never `CLK`, control pins, I/O buffers, ALUs, or boxes
        // that require a `Signal::Net` during packing).
        let all_safe_sinks = nl.nets[q_net].users.iter().all(|u| {
            if dead.contains(&u.cell) || u.cell == cid {
                return true;
            }
            let kind = nl.interner.resolve(nl.cells[u.cell].kind);
            if lib.is_lut_kind(kind) {
                return true;
            }
            GenericDff::parse(kind).is_some() && nl.interner.resolve(u.port) == "D"
        });
        if !all_safe_sinks {
            continue;
        }
        let csig = Signal::Const(if cval { ConstBit::One } else { ConstBit::Zero });
        let users = std::mem::take(&mut nl.nets[q_net].users);
        for u in users {
            if dead.contains(&u.cell) {
                continue;
            }
            for p in &mut nl.cells[u.cell].ports {
                if p.dir == PortDir::Input && p.port == u.port && p.signal == Signal::Net(q_net) {
                    p.signal = csig;
                }
            }
        }
        nl.nets[q_net].driver = None;
        for p in &nl.cells[cid].ports {
            if p.dir == PortDir::Input
                && let Signal::Net(in_n) = p.signal
            {
                nl.nets[in_n].users.retain(|u| u.cell != cid);
            }
        }
        dead.insert(cid);
        const_removed += 1;
    }

    let mut used_cell_names: FxHashSet<String> =
        nl.cells.iter().map(|c| c.hier_name.clone()).collect();
    let mut used_net_names: FxHashSet<String> =
        nl.nets.iter().map(|n| n.hier_name.clone()).collect();
    let mut counter = 0usize;
    let mut inv_net_cache: FxHashMap<NetId, NetId> = FxHashMap::default();

    for (cid, q_net, rep_q_net, inverted) in equiv_merges {
        if dead.contains(&cid) {
            continue;
        }
        let live_q_users = nl.nets[q_net]
            .users
            .iter()
            .filter(|u| !dead.contains(&u.cell) && u.cell != cid)
            .count();
        let target_net = if !inverted {
            if nl.nets[rep_q_net].users.len() + live_q_users > MAX_MERGED_FANOUT {
                continue;
            }
            rep_q_net
        } else if let Some(&inv_n) = inv_net_cache.get(&rep_q_net) {
            if nl.nets[inv_n].users.len() + live_q_users > MAX_MERGED_FANOUT {
                continue;
            }
            inv_n
        } else {
            let Some(spec_idx) = lut_spec_sample else {
                continue;
            };
            if live_q_users > MAX_MERGED_FANOUT
                || nl.nets[rep_q_net].users.len() + 1 > MAX_MERGED_FANOUT
            {
                continue;
            }
            let spec = lib.select_lut(spec_idx, 1);
            let inv_cname = fresh_name(&mut used_cell_names, &mut counter, "inv");
            let inv_nname = fresh_name(&mut used_net_names, &mut counter, "inv");
            let inv_net = nl.add_net(inv_nname);
            let inv_cid = nl.add_cell(inv_cname, spec.kind);
            let width = 1usize << spec.arity;
            let mut init = 0u64;
            for m in 0..width {
                if (m & 1) == 0 {
                    init |= 1u64 << m;
                }
            }
            nl.cells[inv_cid]
                .params
                .insert(spec.init_param.into(), format!("{init:0width$b}"));
            let _ = nl.connect_signal(inv_cid, INPUTS[0], PortDir::Input, Signal::Net(rep_q_net));
            for pin in &INPUTS[1..spec.arity] {
                let _ =
                    nl.connect_signal(inv_cid, pin, PortDir::Input, Signal::Const(ConstBit::Zero));
            }
            let _ = nl.connect_signal(
                inv_cid,
                spec.output_port,
                PortDir::Output,
                Signal::Net(inv_net),
            );
            inv_net_cache.insert(rep_q_net, inv_net);
            inv_net
        };

        let users = std::mem::take(&mut nl.nets[q_net].users);
        for u in users {
            if dead.contains(&u.cell) {
                continue;
            }
            for p in &mut nl.cells[u.cell].ports {
                if p.dir == PortDir::Input && p.port == u.port && p.signal == Signal::Net(q_net) {
                    p.signal = Signal::Net(target_net);
                }
            }
            nl.nets[target_net].users.push(u);
        }
        nl.nets[q_net].driver = None;
        for p in &nl.cells[cid].ports {
            if p.dir == PortDir::Input
                && let Signal::Net(in_n) = p.signal
            {
                nl.nets[in_n].users.retain(|u| u.cell != cid);
            }
        }
        dead.insert(cid);
        equiv_merged += 1;
    }

    if !dead.is_empty() {
        nl.remove_cells(|c| dead.contains(&c.id));
    }
    (const_removed, equiv_merged)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn add_lut1(nl: &mut Netlist, name: &str, i0: NetId, init: &str) -> NetId {
        let out = nl.add_net(format!("{name}_out"));
        let c = nl.add_cell(name, "LUT1");
        nl.cells[c].params.insert("INIT".into(), init.into());
        nl.connect(c, "I0", PortDir::Input, i0).unwrap();
        nl.connect(c, "F", PortDir::Output, out).unwrap();
        out
    }

    fn add_lut2(nl: &mut Netlist, name: &str, i0: NetId, i1: NetId, init: &str) -> NetId {
        let out = nl.add_net(format!("{name}_out"));
        let c = nl.add_cell(name, "LUT2");
        nl.cells[c].params.insert("INIT".into(), init.into());
        nl.connect(c, "I0", PortDir::Input, i0).unwrap();
        nl.connect(c, "I1", PortDir::Input, i1).unwrap();
        nl.connect(c, "F", PortDir::Output, out).unwrap();
        out
    }

    #[test]
    fn scorr_proves_inductive_const_equiv_and_inverted_dffs_and_refutes_non_equiv() {
        let mut nl = Netlist::new("scorr_test");
        let clk = nl.add_net("clk");
        let x = nl.add_net("x");
        let q_c = nl.add_net("q_c");
        let q_a = nl.add_net("q_a");
        let q_b = nl.add_net("q_b");
        let q_inv = nl.add_net("q_inv");
        let q_bad = nl.add_net("q_bad");

        // 1. Inductively constant: q_c(0) = 0, D = q_c & x => q_c == 0 for all t.
        let d_c = add_lut2(&mut nl, "dc", q_c, x, "1000");
        let f_c = nl.add_cell("ff_c", "DFF");
        nl.connect(f_c, "CLK", PortDir::Input, clk).unwrap();
        nl.connect(f_c, "D", PortDir::Input, d_c).unwrap();
        nl.connect(f_c, "Q", PortDir::Output, q_c).unwrap();

        // 2. Inductively equivalent pair: q_a(0)=0, D_a = q_a ^ x; q_b(0)=0, D_b = q_b ^ x.
        let d_a = add_lut2(&mut nl, "da", q_a, x, "0110");
        let f_a = nl.add_cell("ff_a", "DFF");
        nl.connect(f_a, "CLK", PortDir::Input, clk).unwrap();
        nl.connect(f_a, "D", PortDir::Input, d_a).unwrap();
        nl.connect(f_a, "Q", PortDir::Output, q_a).unwrap();

        let d_b = add_lut2(&mut nl, "db", q_b, x, "0110");
        let f_b = nl.add_cell("ff_b", "DFF");
        nl.connect(f_b, "CLK", PortDir::Input, clk).unwrap();
        nl.connect(f_b, "D", PortDir::Input, d_b).unwrap();
        nl.connect(f_b, "Q", PortDir::Output, q_b).unwrap();

        // 3. Inductively inverted pair: q_inv(0)=1 (DFFS on Gowin), D_inv = q_inv ^ x => q_inv == ~q_a.
        let d_inv = add_lut2(&mut nl, "dinv", q_inv, x, "0110");
        let f_inv = nl.add_cell("ff_inv", "DFFS");
        nl.connect(f_inv, "CLK", PortDir::Input, clk).unwrap();
        nl.connect_signal(f_inv, "SET", PortDir::Input, Signal::Const(ConstBit::Zero))
            .unwrap();
        nl.connect(f_inv, "D", PortDir::Input, d_inv).unwrap();
        nl.connect(f_inv, "Q", PortDir::Output, q_inv).unwrap();

        // 4. Non-equivalent: q_bad(0)=0, D_bad = ~q_bad (toggles regardless of x).
        let d_bad = add_lut1(&mut nl, "dbad", q_bad, "01");
        let f_bad = nl.add_cell("ff_bad", "DFF");
        nl.connect(f_bad, "CLK", PortDir::Input, clk).unwrap();
        nl.connect(f_bad, "D", PortDir::Input, d_bad).unwrap();
        nl.connect(f_bad, "Q", PortDir::Output, q_bad).unwrap();

        // Observe all 5 via downstream LUTs so none are dead.
        let y0 = add_lut2(&mut nl, "y0", q_c, q_a, "1110");
        let y1 = add_lut2(&mut nl, "y1", q_b, q_inv, "0110");
        let y2 = add_lut2(&mut nl, "y2", y0, q_bad, "1000");
        nl.top_ports.push(siloom_ir::TopPort {
            name: "y".into(),
            dir: PortDir::Output,
            bits: vec![Signal::Net(y1), Signal::Net(y2)],
            range: Default::default(),
        });

        let mut lib = TechLibrary::generic();
        lib.supports_dff_control_factoring = true;
        let (const_rem, equiv_merged) = scorr_dffs_with_protected(&mut nl, &lib, &[]);
        assert_eq!(const_rem, 1, "ff_c must fold to constant 0");
        assert_eq!(equiv_merged, 2, "ff_b and ff_inv must merge into ff_a");
        // Only ff_a and ff_bad should remain.
        let rem_dffs = nl
            .cells
            .iter()
            .filter(|c| GenericDff::parse(nl.interner.resolve(c.kind)).is_some())
            .count();
        assert_eq!(rem_dffs, 2);
    }

    #[test]
    fn scorr_respects_async_reset_clock_nets_safe_sinks_and_base_case_init() {
        let mut nl = Netlist::new("scorr_guards");
        let clk = nl.add_net("clk");
        let arst1 = nl.add_net("arst1");
        let arst2 = nl.add_net("arst2");
        let x = nl.add_net("x");

        // 1. Async CLEAR + Async PRESET inverted pair on SAME reset net -> MUST merge.
        let qc = nl.add_net("qc");
        let qp = nl.add_net("qp");
        let dc = add_lut2(&mut nl, "dc_a", qc, x, "0110");
        let dp = add_lut2(&mut nl, "dp_a", qp, x, "0110");
        let fc = nl.add_cell("ff_clr", "DFFC");
        nl.connect(fc, "CLK", PortDir::Input, clk).unwrap();
        nl.connect(fc, "CLEAR", PortDir::Input, arst1).unwrap();
        nl.connect(fc, "D", PortDir::Input, dc).unwrap();
        nl.connect(fc, "Q", PortDir::Output, qc).unwrap();
        let fp = nl.add_cell("ff_pre", "DFFP");
        nl.connect(fp, "CLK", PortDir::Input, clk).unwrap();
        nl.connect(fp, "PRESET", PortDir::Input, arst1).unwrap();
        nl.connect(fp, "D", PortDir::Input, dp).unwrap();
        nl.connect(fp, "Q", PortDir::Output, qp).unwrap();

        // 2. Async PRESET on DIFFERENT reset net `arst2` -> MUST NOT merge.
        let qp2 = nl.add_net("qp2");
        let dp2 = add_lut2(&mut nl, "dp2_a", qp2, x, "0110");
        let fp2 = nl.add_cell("ff_pre2", "DFFP");
        nl.connect(fp2, "CLK", PortDir::Input, clk).unwrap();
        nl.connect(fp2, "PRESET", PortDir::Input, arst2).unwrap();
        nl.connect(fp2, "D", PortDir::Input, dp2).unwrap();
        nl.connect(fp2, "Q", PortDir::Output, qp2).unwrap();

        // 3. Inductively constant DFF driving an OBUF (unsafe sink) -> MUST NOT fold to Const.
        let q_io = nl.add_net("q_io");
        let d_io = add_lut2(&mut nl, "dio", q_io, x, "1000");
        let fio = nl.add_cell("ff_io", "DFF");
        nl.connect(fio, "CLK", PortDir::Input, clk).unwrap();
        nl.connect(fio, "D", PortDir::Input, d_io).unwrap();
        nl.connect(fio, "Q", PortDir::Output, q_io).unwrap();
        let io_pad = nl.add_net("io_pad");
        let obuf = nl.add_cell("u_obuf", "OBUF");
        nl.connect(obuf, "I", PortDir::Input, q_io).unwrap();
        nl.connect(obuf, "O", PortDir::Output, io_pad).unwrap();

        // 4. Inductively constant DFF driving another DFF's CLK -> MUST NOT fold or merge.
        let q_divclk = nl.add_net("q_divclk");
        let d_divclk = add_lut2(&mut nl, "ddiv", q_divclk, x, "1000");
        let fdiv = nl.add_cell("ff_divclk", "DFF");
        nl.connect(fdiv, "CLK", PortDir::Input, clk).unwrap();
        nl.connect(fdiv, "D", PortDir::Input, d_divclk).unwrap();
        nl.connect(fdiv, "Q", PortDir::Output, q_divclk).unwrap();
        let q_sub = nl.add_net("q_sub");
        let fsub = nl.add_cell("ff_sub", "DFF");
        nl.connect(fsub, "CLK", PortDir::Input, q_divclk).unwrap();
        nl.connect(fsub, "D", PortDir::Input, x).unwrap();
        nl.connect(fsub, "Q", PortDir::Output, q_sub).unwrap();

        // 5. Same transition `D = x` but different init (`DFF` init=0 vs `DFFS` init=1) -> MUST NOT merge.
        let q_i0 = nl.add_net("q_i0");
        let q_i1 = nl.add_net("q_i1");
        let fi0 = nl.add_cell("ff_i0", "DFF");
        nl.connect(fi0, "CLK", PortDir::Input, clk).unwrap();
        nl.connect(fi0, "D", PortDir::Input, x).unwrap();
        nl.connect(fi0, "Q", PortDir::Output, q_i0).unwrap();
        let fi1 = nl.add_cell("ff_i1", "DFFS");
        nl.connect(fi1, "CLK", PortDir::Input, clk).unwrap();
        nl.connect_signal(fi1, "SET", PortDir::Input, Signal::Const(ConstBit::Zero))
            .unwrap();
        nl.connect(fi1, "D", PortDir::Input, x).unwrap();
        nl.connect(fi1, "Q", PortDir::Output, q_i1).unwrap();

        let y0 = add_lut2(&mut nl, "y0", qc, qp, "0110");
        let y1 = add_lut2(&mut nl, "y1", qp2, q_sub, "0110");
        let y2 = add_lut2(&mut nl, "y2", q_i0, q_i1, "0110");
        nl.top_ports.push(siloom_ir::TopPort {
            name: "y".into(),
            dir: PortDir::Output,
            bits: vec![
                Signal::Net(y0),
                Signal::Net(y1),
                Signal::Net(y2),
                Signal::Net(io_pad),
            ],
            range: Default::default(),
        });

        let mut lib = TechLibrary::generic();
        lib.supports_dff_control_factoring = true;
        let (const_rem, equiv_merged) = scorr_dffs_with_protected(&mut nl, &lib, &[]);
        assert_eq!(const_rem, 0, "OBUF and CLK sinks must not fold to Const");
        assert_eq!(
            equiv_merged, 1,
            "only matching async CLEAR/PRESET inverted pair should merge"
        );
    }

    #[test]
    fn scorr_skips_combined_ce_reset_when_target_lacks_control_factoring() {
        let mut nl = Netlist::new("scorr_ice40_guard");
        let clk = nl.add_net("clk");
        let ce = nl.add_net("ce");
        let rst = nl.add_net("rst");
        let x = nl.add_net("x");
        let q = nl.add_net("q");
        let d = add_lut2(&mut nl, "d0", q, x, "1000");
        let f = nl.add_cell("ff_re", "DFFRE");
        nl.connect(f, "CLK", PortDir::Input, clk).unwrap();
        nl.connect(f, "CE", PortDir::Input, ce).unwrap();
        nl.connect(f, "RESET", PortDir::Input, rst).unwrap();
        nl.connect(f, "D", PortDir::Input, d).unwrap();
        nl.connect(f, "Q", PortDir::Output, q).unwrap();
        let y = add_lut2(&mut nl, "y0", q, x, "1110");
        nl.top_ports.push(siloom_ir::TopPort {
            name: "y".into(),
            dir: PortDir::Output,
            bits: vec![Signal::Net(y)],
            range: Default::default(),
        });

        let mut lib_ice = TechLibrary::generic();
        lib_ice.supports_dff_control_factoring = false;
        assert_eq!(scorr_dffs_with_protected(&mut nl, &lib_ice, &[]), (0, 0));

        let mut lib_gowin = TechLibrary::generic();
        lib_gowin.supports_dff_control_factoring = true;
        assert_eq!(scorr_dffs_with_protected(&mut nl, &lib_gowin, &[]), (1, 0));
    }
}
