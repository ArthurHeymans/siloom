//! SAT-based windowed LUT resubstitution and pin removal (`mfs2`).
//!
//! Builds a structural TFI+TFO window (up to 24 TFI LUTs across 3 levels and
//! 1..=2 levels of TFO, with no 10-leaf cap), runs 1024-bit random simulation
//! to filter candidate simplifications, and uses `sat::IncrementalSolver` to
//! prove SDC+ODC feasibility and extract exact `<= 4`-input truth tables.

use crate::cone::{Gate4 as Gate, INPUTS, parse_lut4 as parse_lut};
use crate::mapper::is_keep_attr;
use crate::netlist_query::{has_inout_user, top_port_nets};
use crate::sat;
use crate::tech::TechLibrary;
use rustc_hash::{FxHashMap, FxHashSet};
use siloom_ir::{CellId, ConstBit, NetId, Netlist, PinRef, PortConn, PortDir, Signal};
use std::collections::VecDeque;

const MAX_TFI_LUTS: usize = 24;
const MAX_TFI_DEPTH: usize = 3;
const MAX_SIDE_DIVISORS: usize = 20;
const SAT_BUDGET_PER_CALL: u64 = 2_000;
const MAX_SAT_CALLS_PER_NODE: usize = 48;
const SIM_WORDS: usize = 16;

#[inline]
fn truth_mask(arity: usize) -> u16 {
    if arity >= 4 {
        u16::MAX
    } else {
        (1u16 << (1usize << arity)) - 1
    }
}

type SimVec = [u64; SIM_WORDS];

#[inline]
fn splitmix64(mut x: u64) -> u64 {
    x = x.wrapping_add(0x9E37_79B9_7F4A_7C15);
    x = (x ^ (x >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    x = (x ^ (x >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    x ^ (x >> 31)
}

#[inline]
fn random_sim(seed: u64) -> SimVec {
    let mut out = [0u64; SIM_WORDS];
    let mut x = seed;
    for slot in &mut out {
        x = splitmix64(x);
        *slot = x;
    }
    out
}

#[inline]
fn eval_lut_sim(table: u16, arity: usize, in_sims: &[SimVec]) -> SimVec {
    let mut out = [0u64; SIM_WORDS];
    for row in 0..(1usize << arity) {
        if ((table >> row) & 1) == 0 {
            continue;
        }
        let mut term = [u64::MAX; SIM_WORDS];
        for (bit, ins) in in_sims.iter().enumerate().take(arity) {
            if ((row >> bit) & 1) != 0 {
                for w in 0..SIM_WORDS {
                    term[w] &= ins[w];
                }
            } else {
                for w in 0..SIM_WORDS {
                    term[w] &= !ins[w];
                }
            }
        }
        for w in 0..SIM_WORDS {
            out[w] |= term[w];
        }
    }
    out
}

/// Fast 1024-bit simulation feasibility check: returns `Some((seen_zero, seen_one))`
/// bitmasks over `0..(1 << k)` if no simulated care pattern has conflicting `u`
/// values for the same minterm of `cand_sims`, else `None`.
#[inline]
fn sim_check_feasible(u_sim: SimVec, care: SimVec, cand_sims: &[SimVec]) -> Option<(u16, u16)> {
    let k = cand_sims.len();
    let mut seen_zero = 0u16;
    let mut seen_one = 0u16;
    for m in 0..(1usize << k) {
        let mut mask = care;
        for (bit, cs) in cand_sims.iter().enumerate() {
            if ((m >> bit) & 1) != 0 {
                for w in 0..SIM_WORDS {
                    mask[w] &= cs[w];
                }
            } else {
                for w in 0..SIM_WORDS {
                    mask[w] &= !cs[w];
                }
            }
        }
        let has_1 = (0..SIM_WORDS).any(|w| (mask[w] & u_sim[w]) != 0);
        let has_0 = (0..SIM_WORDS).any(|w| (mask[w] & !u_sim[w]) != 0);
        if has_1 && has_0 {
            return None;
        }
        if has_1 {
            seen_one |= 1u16 << m;
        }
        if has_0 {
            seen_zero |= 1u16 << m;
        }
    }
    Some((seen_zero, seen_one))
}

/// Encode `out_var = LUT(in_vars, table)` into CNF clauses.
fn encode_lut_cnf(clauses: &mut Vec<Vec<i32>>, out_var: i32, in_vars: &[i32], table: u16) {
    let k = in_vars.len();
    for m in 0..(1usize << k) {
        let mut cl = Vec::with_capacity(k + 1);
        for (bit, &v) in in_vars.iter().enumerate() {
            if v == 0 {
                // Constant 0 input: if minterm expects 1, clause is trivially satisfied.
                if ((m >> bit) & 1) != 0 {
                    cl.clear();
                    break;
                }
                continue;
            }
            if v == i32::MAX {
                // Constant 1 input: if minterm expects 0, clause is trivially satisfied.
                if ((m >> bit) & 1) == 0 {
                    cl.clear();
                    break;
                }
                continue;
            }
            if ((m >> bit) & 1) != 0 {
                cl.push(-v);
            } else {
                cl.push(v);
            }
        }
        if cl.is_empty() && k > 0 {
            // Check if skipped due to constant mismatch.
            let mut skipped = false;
            for (bit, &v) in in_vars.iter().enumerate() {
                if (v == 0 && ((m >> bit) & 1) != 0) || (v == i32::MAX && ((m >> bit) & 1) == 0) {
                    skipped = true;
                    break;
                }
            }
            if skipped {
                continue;
            }
        }
        let bit_out = ((table >> m) & 1) != 0;
        cl.push(if bit_out { out_var } else { -out_var });
        clauses.push(cl);
    }
}

fn encode_xor_cnf(clauses: &mut Vec<Vec<i32>>, out: i32, a: i32, b: i32) {
    clauses.push(vec![-out, a, b]);
    clauses.push(vec![-out, -a, -b]);
    clauses.push(vec![out, -a, b]);
    clauses.push(vec![out, a, -b]);
}

struct WindowCnf {
    solver: sat::IncrementalSolver,
    sig_var: FxHashMap<Signal, i32>,
    u_var: i32,
}

impl WindowCnf {
    fn build(
        u_gate: &Gate,
        tfi_luts: &[(CellId, Gate)],
        side_luts: &[(CellId, Gate)],
        tfo_cells: &[(CellId, Gate)],
        tfo2_cells: &[(CellId, Gate)],
    ) -> Self {
        let mut next_var = 1i32;
        let mut sig_var: FxHashMap<Signal, i32> = FxHashMap::default();
        let alloc_var = |nv: &mut i32| -> i32 {
            let v = *nv;
            *nv += 1;
            v
        };
        let get_var = |sig: Signal, sv: &mut FxHashMap<Signal, i32>, nv: &mut i32| -> i32 {
            match sig {
                Signal::Const(ConstBit::Zero) => 0,
                Signal::Const(ConstBit::One) => i32::MAX,
                _ => *sv.entry(sig).or_insert_with(|| alloc_var(nv)),
            }
        };

        let mut base_clauses: Vec<Vec<i32>> = Vec::new();
        // Encode TFI LUTs in topological order (tfi_luts is in BFS reverse-topo order).
        for (_, g) in tfi_luts.iter().rev() {
            let in_vars: Vec<i32> = g
                .inputs
                .iter()
                .map(|&s| get_var(s, &mut sig_var, &mut next_var))
                .collect();
            let out_v = get_var(Signal::Net(g.output), &mut sig_var, &mut next_var);
            encode_lut_cnf(&mut base_clauses, out_v, &in_vars, g.table);
        }
        // Encode side divisors (already in topological order).
        for (_, g) in side_luts {
            let in_vars: Vec<i32> = g
                .inputs
                .iter()
                .map(|&s| get_var(s, &mut sig_var, &mut next_var))
                .collect();
            let out_v = get_var(Signal::Net(g.output), &mut sig_var, &mut next_var);
            encode_lut_cnf(&mut base_clauses, out_v, &in_vars, g.table);
        }
        // Encode `u` itself.
        let u_in_vars: Vec<i32> = u_gate
            .inputs
            .iter()
            .map(|&s| get_var(s, &mut sig_var, &mut next_var))
            .collect();
        let u_var = get_var(Signal::Net(u_gate.output), &mut sig_var, &mut next_var);
        encode_lut_cnf(&mut base_clauses, u_var, &u_in_vars, u_gate.table);

        // Encode TFO observability miter (`care == 1`) when TFO is present.
        if !tfo2_cells.is_empty() {
            let (_, ref w_gate) = tfo_cells[0];
            let w_out_sig = Signal::Net(w_gate.output);
            let u_out_sig = Signal::Net(u_gate.output);
            let w_pos = alloc_var(&mut next_var);
            let w_neg = alloc_var(&mut next_var);
            let w_in_pos: Vec<i32> = w_gate
                .inputs
                .iter()
                .map(|&s| {
                    if s == u_out_sig {
                        u_var
                    } else {
                        get_var(s, &mut sig_var, &mut next_var)
                    }
                })
                .collect();
            let w_in_neg: Vec<i32> = w_gate
                .inputs
                .iter()
                .map(|&s| {
                    if s == u_out_sig {
                        -u_var
                    } else {
                        get_var(s, &mut sig_var, &mut next_var)
                    }
                })
                .collect();
            encode_lut_cnf(&mut base_clauses, w_pos, &w_in_pos, w_gate.table);
            encode_lut_cnf(&mut base_clauses, w_neg, &w_in_neg, w_gate.table);

            let mut care_lits = Vec::with_capacity(tfo2_cells.len());
            for (_, z_gate) in tfo2_cells {
                let z_pos = alloc_var(&mut next_var);
                let z_neg = alloc_var(&mut next_var);
                let diff = alloc_var(&mut next_var);
                let z_in_pos: Vec<i32> = z_gate
                    .inputs
                    .iter()
                    .map(|&s| {
                        if s == w_out_sig {
                            w_pos
                        } else if s == u_out_sig {
                            u_var
                        } else {
                            get_var(s, &mut sig_var, &mut next_var)
                        }
                    })
                    .collect();
                let z_in_neg: Vec<i32> = z_gate
                    .inputs
                    .iter()
                    .map(|&s| {
                        if s == w_out_sig {
                            w_neg
                        } else if s == u_out_sig {
                            -u_var
                        } else {
                            get_var(s, &mut sig_var, &mut next_var)
                        }
                    })
                    .collect();
                encode_lut_cnf(&mut base_clauses, z_pos, &z_in_pos, z_gate.table);
                encode_lut_cnf(&mut base_clauses, z_neg, &z_in_neg, z_gate.table);
                encode_xor_cnf(&mut base_clauses, diff, z_pos, z_neg);
                care_lits.push(diff);
            }
            base_clauses.push(care_lits);
        } else if !tfo_cells.is_empty() {
            let u_out_sig = Signal::Net(u_gate.output);
            let mut care_lits = Vec::with_capacity(tfo_cells.len());
            for (_, w_gate) in tfo_cells {
                let w_pos = alloc_var(&mut next_var);
                let w_neg = alloc_var(&mut next_var);
                let diff = alloc_var(&mut next_var);
                let w_in_pos: Vec<i32> = w_gate
                    .inputs
                    .iter()
                    .map(|&s| {
                        if s == u_out_sig {
                            u_var
                        } else {
                            get_var(s, &mut sig_var, &mut next_var)
                        }
                    })
                    .collect();
                let w_in_neg: Vec<i32> = w_gate
                    .inputs
                    .iter()
                    .map(|&s| {
                        if s == u_out_sig {
                            -u_var
                        } else {
                            get_var(s, &mut sig_var, &mut next_var)
                        }
                    })
                    .collect();
                encode_lut_cnf(&mut base_clauses, w_pos, &w_in_pos, w_gate.table);
                encode_lut_cnf(&mut base_clauses, w_neg, &w_in_neg, w_gate.table);
                encode_xor_cnf(&mut base_clauses, diff, w_pos, w_neg);
                care_lits.push(diff);
            }
            base_clauses.push(care_lits);
        }

        let num_vars = (next_var - 1) as usize;
        let solver = sat::IncrementalSolver::new(num_vars, &base_clauses);
        WindowCnf {
            solver,
            sig_var,
            u_var,
        }
    }

    fn is_sat_with(&mut self, extra_units: &[i32], calls_left: &mut usize) -> Result<bool, ()> {
        if *calls_left == 0 {
            return Err(());
        }
        *calls_left -= 1;
        let mut budget = SAT_BUDGET_PER_CALL;
        self.solver.solve_assumptions(extra_units, &mut budget)
    }

    /// Formally verify whether `u` (under `care == 1`) is a Boolean function of
    /// `support` (`len <= 4`) and extract its exact `u16` truth table.
    /// Uses `seen_zero` / `seen_one` from simulation to skip half the SAT calls.
    fn extract_lut(
        &mut self,
        support: &[Signal],
        seen_zero: u16,
        seen_one: u16,
        calls_left: &mut usize,
    ) -> Option<u16> {
        let k = support.len();
        let mut s_vars = [0i32; 4];
        for (i, &sig) in support.iter().enumerate() {
            s_vars[i] = match sig {
                Signal::Const(ConstBit::Zero) => 0,
                Signal::Const(ConstBit::One) => i32::MAX,
                _ => *self.sig_var.get(&sig)?,
            };
        }
        let mut tt = 0u16;
        let mut units = Vec::with_capacity(k + 1);
        for m in 0..(1usize << k) {
            units.clear();
            let mut impossible = false;
            for (bit, &v) in s_vars.iter().enumerate().take(k) {
                let want_1 = ((m >> bit) & 1) != 0;
                if v == 0 {
                    if want_1 {
                        impossible = true;
                        break;
                    }
                    continue;
                }
                if v == i32::MAX {
                    if !want_1 {
                        impossible = true;
                        break;
                    }
                    continue;
                }
                units.push(if want_1 { v } else { -v });
            }
            if impossible {
                continue;
            }
            let sim_has_1 = ((seen_one >> m) & 1) != 0;
            let sim_has_0 = ((seen_zero >> m) & 1) != 0;
            let can_be_1 = if sim_has_1 {
                true
            } else {
                units.push(self.u_var);
                let r = self.is_sat_with(&units, calls_left).ok()?;
                units.pop();
                r
            };
            let can_be_0 = if sim_has_0 {
                true
            } else {
                units.push(-self.u_var);
                let r = self.is_sat_with(&units, calls_left).ok()?;
                units.pop();
                r
            };
            if can_be_1 && can_be_0 {
                return None;
            }
            if can_be_1 {
                tt |= 1u16 << m;
            }
        }
        Some(tt)
    }
}

/// Whether `net` drives a hard wide-mux data pin (`I0`/`I1`) or a flop `D` pin
/// where collapsing to a constant or merging across flops is illegal or breaks
/// LUT-flop pairing.
fn is_protected_sink_net(
    nl: &Netlist,
    lib: &TechLibrary,
    dead: &FxHashSet<CellId>,
    net: NetId,
) -> bool {
    nl.nets[net].users.iter().any(|u| {
        if dead.contains(&u.cell) {
            return false;
        }
        let kind = nl.interner.resolve(nl.cells[u.cell].kind);
        let pname = nl.interner.resolve(u.port);
        if lib.wide_mux.is_hard_mux(kind) && matches!(pname, "I0" | "I1") {
            return true;
        }
        if pname == "D" && lib.flops.iter().any(|f| kind.starts_with(f.kind_prefix)) {
            return true;
        }
        false
    })
}

fn reduce_lut4_inputs(inputs: &[Signal], table: u16) -> (Vec<Signal>, u16) {
    let n = inputs.len();
    let mut ess = Vec::with_capacity(n);
    for v in 0..n {
        let step = 1usize << v;
        let mut dep = false;
        for m in 0..(1usize << n) {
            if (m & step) == 0 && ((table >> m) & 1) != ((table >> (m | step)) & 1) {
                dep = true;
                break;
            }
        }
        if dep {
            ess.push(v);
        }
    }
    let mut out_tt = 0u16;
    for row in 0..(1usize << ess.len()) {
        let mut old_row = 0usize;
        for (bit, &v) in ess.iter().enumerate() {
            if ((row >> bit) & 1) != 0 {
                old_row |= 1 << v;
            }
        }
        if ((table >> old_row) & 1) != 0 {
            out_tt |= 1 << row;
        }
    }
    let out_in = ess.into_iter().map(|v| inputs[v]).collect();
    (out_in, out_tt)
}

fn rewrite_lut_cell(
    nl: &mut Netlist,
    lib: &TechLibrary,
    cid: CellId,
    family: &str,
    out_net: NetId,
    inputs: &[Signal],
    table: u16,
) -> bool {
    let target_arity = inputs.len().max(1);
    let Some(spec) = lib
        .luts
        .iter()
        .filter(|s| s.family == family && s.arity >= target_arity)
        .min_by_key(|s| s.arity)
    else {
        return false;
    };
    let mut expanded_tt = table & truth_mask(inputs.len());
    let mut k = inputs.len();
    while k < spec.arity {
        expanded_tt |= expanded_tt << (1 << k);
        k += 1;
    }
    let width = 1usize << spec.arity;
    let old_inputs: Vec<NetId> = nl.cells[cid]
        .ports
        .iter()
        .filter(|p| p.dir == PortDir::Input)
        .filter_map(|p| match p.signal {
            Signal::Net(n) => Some(n),
            _ => None,
        })
        .collect();
    for old_n in old_inputs {
        nl.nets[old_n].users.retain(|u| u.cell != cid);
    }
    let out_port_sym = nl.interner.intern(spec.output_port);
    nl.cells[cid].kind = nl.interner.intern(spec.kind);
    nl.cells[cid]
        .params
        .insert(spec.init_param.into(), format!("{expanded_tt:0width$b}"));
    nl.cells[cid].ports.clear();
    for (idx, &sig) in inputs.iter().enumerate() {
        let psym = nl.interner.intern(INPUTS[idx]);
        nl.cells[cid].ports.push(PortConn {
            port: psym,
            dir: PortDir::Input,
            signal: sig,
        });
        if let Signal::Net(nid) = sig {
            nl.nets[nid].users.push(PinRef {
                cell: cid,
                port: psym,
            });
        }
    }
    for &pin in INPUTS.iter().take(spec.arity).skip(inputs.len()) {
        let psym = nl.interner.intern(pin);
        nl.cells[cid].ports.push(PortConn {
            port: psym,
            dir: PortDir::Input,
            signal: Signal::Const(ConstBit::Zero),
        });
    }
    nl.cells[cid].ports.push(PortConn {
        port: out_port_sym,
        dir: PortDir::Output,
        signal: Signal::Net(out_net),
    });
    if let Some(drv) = nl.nets[out_net].driver.as_mut() {
        drv.port = out_port_sym;
    }
    true
}

fn kill_lut_cell(nl: &mut Netlist, dead: &mut FxHashSet<CellId>, cid: CellId, out_net: NetId) {
    let inputs: Vec<NetId> = nl.cells[cid]
        .ports
        .iter()
        .filter(|p| p.dir == PortDir::Input)
        .filter_map(|p| match p.signal {
            Signal::Net(n) => Some(n),
            _ => None,
        })
        .collect();
    for in_n in inputs {
        nl.nets[in_n].users.retain(|u| u.cell != cid);
    }
    nl.nets[out_net].driver = None;
    nl.cells[cid].ports.clear();
    dead.insert(cid);
}

fn compute_levels_and_req(
    nl: &Netlist,
    lib: &TechLibrary,
    dead: &FxHashSet<CellId>,
) -> (Vec<u16>, Vec<u16>) {
    let mut levels = vec![0u16; nl.nets.len()];
    let mut lut_cells: Vec<CellId> = Vec::new();
    let mut lut_idx_by_cell: Vec<Option<usize>> = vec![None; nl.cells.len()];
    for cell in &nl.cells {
        if !dead.contains(&cell.id) && lib.is_lut_kind(nl.interner.resolve(cell.kind)) {
            lut_idx_by_cell[cell.id.0 as usize] = Some(lut_cells.len());
            lut_cells.push(cell.id);
        }
    }
    if lut_cells.is_empty() {
        return (levels.clone(), levels);
    }
    let n = lut_cells.len();
    let mut indeg = vec![0u32; n];
    let mut succs: Vec<Vec<usize>> = vec![Vec::new(); n];
    for (li, &cid) in lut_cells.iter().enumerate() {
        for p in &nl.cells[cid].ports {
            if p.dir == PortDir::Input
                && let Signal::Net(nid) = p.signal
                && let Some(drv) = &nl.nets[nid].driver
                && let Some(drv_li) = lut_idx_by_cell[drv.cell.0 as usize]
                && drv_li != li
            {
                indeg[li] += 1;
                succs[drv_li].push(li);
            }
        }
    }
    let mut q: VecDeque<usize> = (0..n).filter(|&i| indeg[i] == 0).collect();
    let mut topo: Vec<usize> = Vec::with_capacity(n);
    while let Some(li) = q.pop_front() {
        topo.push(li);
        let cid = lut_cells[li];
        let mut max_in = 0u16;
        let mut out_net = None;
        for p in &nl.cells[cid].ports {
            match (p.dir, p.signal) {
                (PortDir::Input, Signal::Net(nid)) => {
                    max_in = max_in.max(levels[nid.0 as usize]);
                }
                (PortDir::Output, Signal::Net(nid)) => {
                    out_net = Some(nid);
                }
                _ => {}
            }
        }
        if let Some(nid) = out_net {
            levels[nid.0 as usize] = max_in.saturating_add(1);
        }
        for &s in &succs[li] {
            indeg[s] -= 1;
            if indeg[s] == 0 {
                q.push_back(s);
            }
        }
    }
    let max_lvl = levels.iter().copied().max().unwrap_or(0);
    let mut req = vec![max_lvl; nl.nets.len()];
    for port in &nl.top_ports {
        if port.dir != PortDir::Input {
            for &sig in &port.bits {
                if let Signal::Net(nid) = sig {
                    let cap = levels[nid.0 as usize].saturating_add(3).min(max_lvl);
                    req[nid.0 as usize] = req[nid.0 as usize].min(cap);
                }
            }
        }
    }
    for cell in &nl.cells {
        if dead.contains(&cell.id) || lut_idx_by_cell[cell.id.0 as usize].is_some() {
            continue;
        }
        for p in &cell.ports {
            if p.dir != PortDir::Output
                && let Signal::Net(nid) = p.signal
            {
                let cap = levels[nid.0 as usize].saturating_add(3).min(max_lvl);
                req[nid.0 as usize] = req[nid.0 as usize].min(cap);
            }
        }
    }
    for &li in topo.iter().rev() {
        let cid = lut_cells[li];
        let mut out_net = None;
        for p in &nl.cells[cid].ports {
            if p.dir == PortDir::Output
                && let Signal::Net(nid) = p.signal
            {
                out_net = Some(nid);
                break;
            }
        }
        let Some(onid) = out_net else { continue };
        let r_in = req[onid.0 as usize].saturating_sub(1);
        for p in &nl.cells[cid].ports {
            if p.dir == PortDir::Input
                && let Signal::Net(nid) = p.signal
            {
                req[nid.0 as usize] = req[nid.0 as usize].min(r_in);
            }
        }
    }
    for (r, &l) in req.iter_mut().zip(&levels) {
        if *r < l {
            *r = l;
        }
    }
    (levels, req)
}

/// Fail-closed cycle check: returns `true` iff `cand` is guaranteed not to
/// transitively depend on `u_out` through any non-flop combinational cell.
pub(crate) fn is_cycle_free_divisor(
    nl: &Netlist,
    lib: &TechLibrary,
    dead: &FxHashSet<CellId>,
    u_out: NetId,
    cand: NetId,
) -> bool {
    if cand == u_out {
        return false;
    }
    let mut seen: FxHashSet<NetId> = FxHashSet::default();
    let mut stack = vec![cand];
    let mut steps = 0usize;
    while let Some(cur) = stack.pop() {
        if cur == u_out {
            return false;
        }
        if !seen.insert(cur) {
            continue;
        }
        steps += 1;
        if steps > 64 {
            return false;
        }
        if let Some(drv) = nl.nets[cur].driver.as_ref()
            && !dead.contains(&drv.cell)
        {
            let kind = nl.interner.resolve(nl.cells[drv.cell].kind);
            let is_flop = lib.flops.iter().any(|f| kind.starts_with(f.kind_prefix));
            if !is_flop {
                for p in &nl.cells[drv.cell].ports {
                    if p.dir == PortDir::Input
                        && let Signal::Net(in_n) = p.signal
                    {
                        stack.push(in_n);
                    }
                }
            }
        }
    }
    true
}

/// Summary of an `mfs2` optimization run.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Mfs2Outcome {
    /// Number of LUT cells eliminated.
    pub removed: usize,
    /// Whether any cell was removed or rewritten (including pin-only reductions).
    pub changed: bool,
}

/// Run SAT-based windowed `mfs2` LUT resubstitution and pin removal.
/// Returns the number of LUT cells eliminated.
pub fn optimize_mfs2(nl: &mut Netlist, lib: &TechLibrary) -> usize {
    optimize_mfs2_with_protected(nl, lib, &[]).removed
}

/// Same as [`optimize_mfs2`], while leaving every cell whose `hier_name` is in
/// `protected_instances` (in addition to `keep`-attributed cells) untouched.
pub fn optimize_mfs2_with_protected(
    nl: &mut Netlist,
    lib: &TechLibrary,
    protected_instances: &[String],
) -> Mfs2Outcome {
    if lib.luts.is_empty() || nl.cells.is_empty() {
        return Mfs2Outcome::default();
    }
    let protected_names: FxHashSet<&str> = protected_instances.iter().map(String::as_str).collect();
    let is_protected = |nl: &Netlist, cid: CellId| -> bool {
        let cell = &nl.cells[cid];
        is_keep_attr(cell) || protected_names.contains(cell.hier_name.as_str())
    };
    let top_nets = top_port_nets(nl);
    let mut dead: FxHashSet<CellId> = FxHashSet::default();
    let mut total_removed = 0usize;
    let mut any_changed = false;
    let mut dirty = vec![true; nl.cells.len()];

    for _round in 0..2 {
        let mut round_removed = 0usize;
        let mut round_changed = 0usize;
        let mut next_dirty = vec![false; nl.cells.len()];
        let (mut levels, req_levels) = compute_levels_and_req(nl, lib, &dead);
        let mut any_lvl_increased = false;
        let mark_dirty = |nl: &Netlist,
                          dead: &FxHashSet<CellId>,
                          nd: &mut [bool],
                          cid: CellId,
                          out_net: NetId| {
            if let Some(s) = nd.get_mut(cid.0 as usize) {
                *s = true;
            }
            for u in &nl.nets[out_net].users {
                if !dead.contains(&u.cell)
                    && let Some(s) = nd.get_mut(u.cell.0 as usize)
                {
                    *s = true;
                }
            }
            for p in &nl.cells[cid].ports {
                if p.dir == PortDir::Input
                    && let Signal::Net(in_n) = p.signal
                    && let Some(drv) = &nl.nets[in_n].driver
                    && !dead.contains(&drv.cell)
                    && let Some(s) = nd.get_mut(drv.cell.0 as usize)
                {
                    *s = true;
                }
            }
        };

        for (cid_idx, &is_dirty) in dirty.iter().enumerate().take(nl.cells.len()) {
            if !is_dirty {
                continue;
            }
            let u_id = CellId(cid_idx as u32);
            if dead.contains(&u_id) || is_protected(nl, u_id) {
                continue;
            }
            let Ok(Some((u_spec, u_gate))) = parse_lut(nl, &nl.cells[u_id], lib) else {
                continue;
            };
            let u_out = u_gate.output;
            if has_inout_user(nl, &dead, u_out) {
                continue;
            }
            let is_top_out = top_nets.contains(&u_out);
            let u_fam = lib.luts[u_spec].family;
            let u_lvl = levels[u_out.0 as usize];
            let u_req = req_levels[u_out.0 as usize].min(u_lvl.saturating_add(1));

            // 1. Collect TFO (1..=4 LUT users, optionally 2nd level when fanout == 1).
            //    If `u` is a primary output, drives non-LUTs, or has >4 users, run in
            //    deep TFI-SDC-only mode (`tfo_cells` empty, so `care == 1` everywhere).
            let mut tfo_cells: Vec<(CellId, Gate)> = Vec::new();
            let mut tfo_ok = !is_top_out;
            if tfo_ok {
                for usr in &nl.nets[u_out].users {
                    if dead.contains(&usr.cell) {
                        continue;
                    }
                    if usr.cell == u_id || tfo_cells.len() >= 4 {
                        tfo_ok = false;
                        break;
                    }
                    if tfo_cells.iter().any(|(c, _)| *c == usr.cell) {
                        continue;
                    }
                    if let Ok(Some((_, w_gate))) = parse_lut(nl, &nl.cells[usr.cell], lib) {
                        tfo_cells.push((usr.cell, w_gate));
                    } else {
                        tfo_ok = false;
                        break;
                    }
                }
            }
            if !tfo_ok {
                tfo_cells.clear();
            }

            // Guard against reconvergent TFO for 1st-level TFO side inputs.
            if !tfo_cells.is_empty() {
                let mut reconv = false;
                'reconv1: for &sig in tfo_cells.iter().flat_map(|(_, wg)| wg.inputs.iter()) {
                    let Signal::Net(sn) = sig else { continue };
                    if sn == u_out || (!any_lvl_increased && levels[sn.0 as usize] <= u_lvl) {
                        continue;
                    }
                    let mut seen: FxHashSet<NetId> = FxHashSet::default();
                    let mut stack = vec![sn];
                    let mut steps = 0usize;
                    while let Some(cur) = stack.pop() {
                        if cur == u_out {
                            reconv = true;
                            break 'reconv1;
                        }
                        if (!any_lvl_increased && levels[cur.0 as usize] <= u_lvl)
                            || !seen.insert(cur)
                        {
                            continue;
                        }
                        steps += 1;
                        if steps > 64 {
                            reconv = true;
                            break 'reconv1;
                        }
                        if let Some(drv) = nl.nets[cur].driver.as_ref()
                            && let Ok(Some((_, g))) = parse_lut(nl, &nl.cells[drv.cell], lib)
                        {
                            for &inp in &g.inputs {
                                if let Signal::Net(in_n) = inp {
                                    stack.push(in_n);
                                }
                            }
                        }
                    }
                }
                if reconv {
                    tfo_cells.clear();
                }
            }

            // Optional 2nd-level TFO when fanout == 1.
            let mut tfo2_cells: Vec<(CellId, Gate)> = Vec::new();
            if tfo_cells.len() == 1 {
                let (w_id, ref w_gate) = tfo_cells[0];
                let w_out = w_gate.output;
                if !top_nets.contains(&w_out) && !has_inout_user(nl, &dead, w_out) {
                    let mut cand2: Vec<(CellId, Gate)> = Vec::new();
                    let mut ok2 = true;
                    for usr in &nl.nets[w_out].users {
                        if dead.contains(&usr.cell) {
                            continue;
                        }
                        if usr.cell == u_id || usr.cell == w_id || cand2.len() >= 2 {
                            ok2 = false;
                            break;
                        }
                        if cand2.iter().any(|(c, _)| *c == usr.cell) {
                            continue;
                        }
                        if let Ok(Some((_, z_gate))) = parse_lut(nl, &nl.cells[usr.cell], lib) {
                            cand2.push((usr.cell, z_gate));
                        } else {
                            ok2 = false;
                            break;
                        }
                    }
                    if ok2 && !cand2.is_empty() {
                        let w_lvl = levels[w_out.0 as usize];
                        'chk2: for &sig in cand2.iter().flat_map(|(_, zg)| zg.inputs.iter()) {
                            let Signal::Net(sn) = sig else { continue };
                            if sn == w_out || (!any_lvl_increased && levels[sn.0 as usize] <= u_lvl)
                            {
                                continue;
                            }
                            let mut seen: FxHashSet<NetId> = FxHashSet::default();
                            let mut stack = vec![sn];
                            let mut steps = 0usize;
                            while let Some(cur) = stack.pop() {
                                if cur == u_out || cur == w_out {
                                    ok2 = false;
                                    break 'chk2;
                                }
                                if (!any_lvl_increased
                                    && levels[cur.0 as usize] <= u_lvl.min(w_lvl))
                                    || !seen.insert(cur)
                                {
                                    continue;
                                }
                                steps += 1;
                                if steps > 64 {
                                    ok2 = false;
                                    break 'chk2;
                                }
                                if let Some(drv) = nl.nets[cur].driver.as_ref()
                                    && let Ok(Some((_, g))) =
                                        parse_lut(nl, &nl.cells[drv.cell], lib)
                                {
                                    for &inp in &g.inputs {
                                        if let Signal::Net(in_n) = inp {
                                            stack.push(in_n);
                                        }
                                    }
                                }
                            }
                        }
                        if ok2 {
                            tfo2_cells = cand2;
                        }
                    }
                }
            }

            // 2. Collect TFI window via BFS up to MAX_TFI_DEPTH and MAX_TFI_LUTS.
            let mut tfi_luts: Vec<(CellId, Gate)> = Vec::new();
            let mut tfi_seen_nets: FxHashSet<NetId> = FxHashSet::default();
            tfi_seen_nets.insert(u_out);
            for (_, g) in tfo_cells.iter().chain(&tfo2_cells) {
                tfi_seen_nets.insert(g.output);
            }
            let mut bfs: VecDeque<(NetId, usize)> = VecDeque::new();
            for &sig in u_gate
                .inputs
                .iter()
                .chain(tfo_cells.iter().flat_map(|(_, g)| g.inputs.iter()))
                .chain(tfo2_cells.iter().flat_map(|(_, g)| g.inputs.iter()))
            {
                if let Signal::Net(nid) = sig
                    && tfi_seen_nets.insert(nid)
                {
                    bfs.push_back((nid, 0));
                }
            }
            let mut tfi_cell_set: FxHashSet<CellId> = FxHashSet::default();
            tfi_cell_set.insert(u_id);
            for &(c, _) in tfo_cells.iter().chain(&tfo2_cells) {
                tfi_cell_set.insert(c);
            }
            let mut pi_nets: Vec<NetId> = Vec::new();
            while let Some((nid, depth)) = bfs.pop_front() {
                if depth < MAX_TFI_DEPTH
                    && tfi_luts.len() < MAX_TFI_LUTS
                    && let Some(drv) = nl.nets[nid].driver.as_ref()
                    && !dead.contains(&drv.cell)
                    && !tfi_cell_set.contains(&drv.cell)
                    && let Ok(Some((_, g))) = parse_lut(nl, &nl.cells[drv.cell], lib)
                {
                    // Guard against cycles if any TFO side input had deeper path.
                    if g.inputs.contains(&Signal::Net(u_out)) {
                        pi_nets.push(nid);
                        continue;
                    }
                    tfi_cell_set.insert(drv.cell);
                    for &inp in &g.inputs {
                        if let Signal::Net(in_n) = inp
                            && tfi_seen_nets.insert(in_n)
                        {
                            bfs.push_back((in_n, depth + 1));
                        }
                    }
                    tfi_luts.push((drv.cell, g));
                } else {
                    pi_nets.push(nid);
                }
            }
            // If there's neither TFO nor any TFI LUTs, no SDC/ODC exists.
            if tfo_cells.is_empty() && tfi_luts.is_empty() {
                continue;
            }

            // Topologically order `tfi_luts` (inputs before outputs); any net not
            // driven by `tfi_luts` is a window PI.
            let tfi_out_map: FxHashMap<NetId, usize> = tfi_luts
                .iter()
                .enumerate()
                .map(|(i, (_, g))| (g.output, i))
                .collect();
            let mut tfi_indeg = vec![0u32; tfi_luts.len()];
            let mut tfi_adj: Vec<Vec<usize>> = vec![Vec::new(); tfi_luts.len()];
            for (i, (_, g)) in tfi_luts.iter().enumerate() {
                for &sig in &g.inputs {
                    if let Signal::Net(nid) = sig
                        && let Some(&di) = tfi_out_map.get(&nid)
                        && di != i
                    {
                        tfi_indeg[i] += 1;
                        tfi_adj[di].push(i);
                    }
                }
            }
            let mut tq: VecDeque<usize> =
                (0..tfi_luts.len()).filter(|&i| tfi_indeg[i] == 0).collect();
            let mut tfi_topo: Vec<(CellId, Gate)> = Vec::with_capacity(tfi_luts.len());
            while let Some(i) = tq.pop_front() {
                tfi_topo.push((tfi_luts[i].0, tfi_luts[i].1.clone()));
                for &s in &tfi_adj[i] {
                    tfi_indeg[s] -= 1;
                    if tfi_indeg[s] == 0 {
                        tq.push_back(s);
                    }
                }
            }
            // Store `tfi_topo` in reverse so `tfi_luts.iter().rev()` is topological.
            tfi_topo.reverse();
            tfi_luts = tfi_topo;

            // 3. 1024-bit random simulation of the window.
            let mut sim: FxHashMap<Signal, SimVec> = FxHashMap::default();
            sim.insert(Signal::Const(ConstBit::Zero), [0u64; SIM_WORDS]);
            sim.insert(Signal::Const(ConstBit::One), [u64::MAX; SIM_WORDS]);
            for &nid in &pi_nets {
                let base = u64::from(nid.0).wrapping_mul(0x9E37_79B9_7F4A_7C15) ^ 0xA5A5_5A5A;
                sim.insert(Signal::Net(nid), random_sim(base));
            }
            for (_, g) in tfi_luts.iter().rev() {
                let mut ins = [[0u64; SIM_WORDS]; 4];
                for (k, s) in g.inputs.iter().enumerate() {
                    ins[k] = *sim.entry(*s).or_insert_with(|| {
                        let id = match *s {
                            Signal::Net(n) => u64::from(n.0),
                            _ => 0,
                        };
                        random_sim(id ^ 0x1234_5678_9ABC_DEF0)
                    });
                }
                let out_s = eval_lut_sim(g.table, g.inputs.len(), &ins[..g.inputs.len()]);
                sim.insert(Signal::Net(g.output), out_s);
            }

            // 4. Collect up to MAX_SIDE_DIVISORS existing LUTs whose inputs are in `sim`
            //    and whose depth is strictly `< u_lvl` (100% cycle-free).
            let mut side_luts: Vec<(CellId, Gate)> = Vec::new();
            let mut side_seen: FxHashSet<CellId> = tfi_cell_set.clone();
            let mut frontier: Vec<NetId> = sim
                .keys()
                .filter_map(|s| match *s {
                    Signal::Net(n) => Some(n),
                    _ => None,
                })
                .collect();
            for _hop in 0..2 {
                if side_luts.len() >= MAX_SIDE_DIVISORS || frontier.is_empty() {
                    break;
                }
                let mut next_frontier = Vec::new();
                for nid in frontier {
                    let users = &nl.nets[nid].users;
                    if users.len() > 32 {
                        continue;
                    }
                    for usr in users {
                        if side_luts.len() >= MAX_SIDE_DIVISORS {
                            break;
                        }
                        let d_id = usr.cell;
                        if dead.contains(&d_id) || !side_seen.insert(d_id) {
                            continue;
                        }
                        let Ok(Some((_, d_gate))) = parse_lut(nl, &nl.cells[d_id], lib) else {
                            continue;
                        };
                        let d_out = d_gate.output;
                        if d_out == u_out
                            || levels[d_out.0 as usize] >= u_req
                            || sim.contains_key(&Signal::Net(d_out))
                            || !is_cycle_free_divisor(nl, lib, &dead, u_out, d_out)
                        {
                            continue;
                        }
                        if d_gate.inputs.iter().all(|s| sim.contains_key(s)) {
                            let mut ins = [[0u64; SIM_WORDS]; 4];
                            for (k, s) in d_gate.inputs.iter().enumerate() {
                                ins[k] = sim[s];
                            }
                            let d_sim = eval_lut_sim(
                                d_gate.table,
                                d_gate.inputs.len(),
                                &ins[..d_gate.inputs.len()],
                            );
                            sim.insert(Signal::Net(d_out), d_sim);
                            next_frontier.push(d_out);
                            side_luts.push((d_id, d_gate));
                        }
                    }
                }
                frontier = next_frontier;
            }

            // Evaluate `u` and TFO care set in simulation.
            let mut u_in_sims = [[0u64; SIM_WORDS]; 4];
            for (k, s) in u_gate.inputs.iter().enumerate() {
                u_in_sims[k] = sim.get(s).copied().unwrap_or([0u64; SIM_WORDS]);
            }
            let u_sim = eval_lut_sim(
                u_gate.table,
                u_gate.inputs.len(),
                &u_in_sims[..u_gate.inputs.len()],
            );
            let mut u_sim_inv = [0u64; SIM_WORDS];
            for w in 0..SIM_WORDS {
                u_sim_inv[w] = !u_sim[w];
            }

            let mut care_sim = if tfo_cells.is_empty() {
                [u64::MAX; SIM_WORDS]
            } else {
                [0u64; SIM_WORDS]
            };
            if !tfo2_cells.is_empty() {
                let (_, ref w_gate) = tfo_cells[0];
                let w_out_sig = Signal::Net(w_gate.output);
                let u_out_sig = Signal::Net(u_out);
                let mut wp = [[0u64; SIM_WORDS]; 4];
                let mut wn = [[0u64; SIM_WORDS]; 4];
                for (k, &s) in w_gate.inputs.iter().enumerate() {
                    if s == u_out_sig {
                        wp[k] = u_sim;
                        wn[k] = u_sim_inv;
                    } else {
                        let t = sim.get(&s).copied().unwrap_or([0u64; SIM_WORDS]);
                        wp[k] = t;
                        wn[k] = t;
                    }
                }
                let w_pos = eval_lut_sim(
                    w_gate.table,
                    w_gate.inputs.len(),
                    &wp[..w_gate.inputs.len()],
                );
                let w_neg = eval_lut_sim(
                    w_gate.table,
                    w_gate.inputs.len(),
                    &wn[..w_gate.inputs.len()],
                );
                for (_, z_gate) in &tfo2_cells {
                    let mut zp = [[0u64; SIM_WORDS]; 4];
                    let mut zn = [[0u64; SIM_WORDS]; 4];
                    for (k, &s) in z_gate.inputs.iter().enumerate() {
                        if s == w_out_sig {
                            zp[k] = w_pos;
                            zn[k] = w_neg;
                        } else if s == u_out_sig {
                            zp[k] = u_sim;
                            zn[k] = u_sim_inv;
                        } else {
                            let t = sim.get(&s).copied().unwrap_or([0u64; SIM_WORDS]);
                            zp[k] = t;
                            zn[k] = t;
                        }
                    }
                    let z_pos = eval_lut_sim(
                        z_gate.table,
                        z_gate.inputs.len(),
                        &zp[..z_gate.inputs.len()],
                    );
                    let z_neg = eval_lut_sim(
                        z_gate.table,
                        z_gate.inputs.len(),
                        &zn[..z_gate.inputs.len()],
                    );
                    for w in 0..SIM_WORDS {
                        care_sim[w] |= z_pos[w] ^ z_neg[w];
                    }
                }
            } else if !tfo_cells.is_empty() {
                let u_out_sig = Signal::Net(u_out);
                for (_, w_gate) in &tfo_cells {
                    let mut wp = [[0u64; SIM_WORDS]; 4];
                    let mut wn = [[0u64; SIM_WORDS]; 4];
                    for (k, &s) in w_gate.inputs.iter().enumerate() {
                        if s == u_out_sig {
                            wp[k] = u_sim;
                            wn[k] = u_sim_inv;
                        } else {
                            let t = sim.get(&s).copied().unwrap_or([0u64; SIM_WORDS]);
                            wp[k] = t;
                            wn[k] = t;
                        }
                    }
                    let w_pos = eval_lut_sim(
                        w_gate.table,
                        w_gate.inputs.len(),
                        &wp[..w_gate.inputs.len()],
                    );
                    let w_neg = eval_lut_sim(
                        w_gate.table,
                        w_gate.inputs.len(),
                        &wn[..w_gate.inputs.len()],
                    );
                    for w in 0..SIM_WORDS {
                        care_sim[w] |= w_pos[w] ^ w_neg[w];
                    }
                }
            }

            let mut calls_left = MAX_SAT_CALLS_PER_NODE;
            let care_pop: u32 = care_sim.iter().map(|w| w.count_ones()).sum();
            let mut lazy_cnf: Option<WindowCnf> = None;
            macro_rules! get_cnf {
                () => {
                    lazy_cnf.get_or_insert_with(|| {
                        WindowCnf::build(&u_gate, &tfi_luts, &side_luts, &tfo_cells, &tfo2_cells)
                    })
                };
            }

            let can_remove_u = !is_top_out && !is_protected_sink_net(nl, lib, &dead, u_out);

            // (a) Constant collapse (only when not feeding DFF.D or MUX2_LUT5.I0/I1).
            if can_remove_u {
                let zero_sim = (0..SIM_WORDS).all(|w| (u_sim[w] & care_sim[w]) == 0);
                let one_sim = (0..SIM_WORDS).all(|w| (!u_sim[w] & care_sim[w]) == 0);
                if zero_sim || one_sim {
                    let cnf = get_cnf!();
                    let u_var = cnf.u_var;
                    let const_bit = if zero_sim
                        && cnf.is_sat_with(&[u_var], &mut calls_left) == Ok(false)
                    {
                        Some(ConstBit::Zero)
                    } else if one_sim && cnf.is_sat_with(&[-u_var], &mut calls_left) == Ok(false) {
                        Some(ConstBit::One)
                    } else {
                        None
                    };
                    if let Some(cb) = const_bit {
                        let const_sig = Signal::Const(cb);
                        let users = nl.nets[u_out].users.clone();
                        for u_ref in users {
                            let cell = &mut nl.cells[u_ref.cell];
                            for p in &mut cell.ports {
                                if p.dir == PortDir::Input && p.signal == Signal::Net(u_out) {
                                    p.signal = const_sig;
                                }
                            }
                        }
                        mark_dirty(nl, &dead, &mut next_dirty, u_id, u_out);
                        nl.nets[u_out].users.clear();
                        kill_lut_cell(nl, &mut dead, u_id, u_out);
                        round_removed += 1;
                        round_changed += 1;
                        continue;
                    }
                }
            }

            // Skip multi-input SAT searches when `care_sim` is too sparse to filter
            // candidates (prevents false-positive SAT bursts on rare care cones).
            if care_pop < 16 {
                continue;
            }

            // (b) Single-wire bypass (only when not feeding DFF.D or MUX2_LUT5.I0/I1).
            if can_remove_u {
                let mut bypassed = false;
                let mut cand_nets: Vec<Signal> = sim
                    .iter()
                    .filter_map(|(&sig, &sv)| {
                        let Signal::Net(cn) = sig else { return None };
                        if cn == u_out
                            || levels[cn.0 as usize] > u_req
                            || !is_cycle_free_divisor(nl, lib, &dead, u_out, cn)
                        {
                            return None;
                        }
                        if (0..SIM_WORDS).all(|w| ((sv[w] ^ u_sim[w]) & care_sim[w]) == 0) {
                            Some(sig)
                        } else {
                            None
                        }
                    })
                    .collect();
                cand_nets.sort_unstable_by_key(|&sig| match sig {
                    Signal::Net(n) => (levels[n.0 as usize], n.0),
                    _ => (0, u32::MAX),
                });
                cand_nets.truncate(8);
                for cand_sig in cand_nets {
                    let Signal::Net(cand_net) = cand_sig else {
                        continue;
                    };
                    let cnf = get_cnf!();
                    let Some(&cv) = cnf.sig_var.get(&cand_sig) else {
                        continue;
                    };
                    let u_var = cnf.u_var;
                    if cnf.is_sat_with(&[cv, -u_var], &mut calls_left) == Ok(false)
                        && cnf.is_sat_with(&[-cv, u_var], &mut calls_left) == Ok(false)
                    {
                        let users = nl.nets[u_out].users.clone();
                        for u_ref in users {
                            let cell = &mut nl.cells[u_ref.cell];
                            for p in &mut cell.ports {
                                if p.dir == PortDir::Input && p.signal == Signal::Net(u_out) {
                                    p.signal = cand_sig;
                                }
                            }
                            nl.nets[cand_net].users.push(u_ref);
                        }
                        mark_dirty(nl, &dead, &mut next_dirty, u_id, u_out);
                        nl.nets[u_out].users.clear();
                        kill_lut_cell(nl, &mut dead, u_id, u_out);
                        round_removed += 1;
                        round_changed += 1;
                        bypassed = true;
                        break;
                    }
                }
                if bypassed {
                    continue;
                }
            }

            // (c) Pin removal on `u` (frees a real net pin and immediately kills
            //     fanout-1 child if dead, or bypasses `u` if it collapses to a buffer).
            let mut pin_dropped = false;
            if u_gate.inputs.len() >= 2 {
                let arity = u_gate.inputs.len();
                let mut sub_sigs = [Signal::Const(ConstBit::Zero); 4];
                let mut sub_sims = [[0u64; SIM_WORDS]; 4];
                for drop_idx in 0..arity {
                    let dropped_sig = u_gate.inputs[drop_idx];
                    if !matches!(dropped_sig, Signal::Net(_)) {
                        continue;
                    }
                    let mut bi = 0;
                    for (j, (&inp, &sim)) in
                        u_gate.inputs.iter().zip(&u_in_sims).enumerate().take(arity)
                    {
                        if j != drop_idx {
                            sub_sigs[bi] = inp;
                            sub_sims[bi] = sim;
                            bi += 1;
                        }
                    }
                    let Some((sz, so)) = sim_check_feasible(u_sim, care_sim, &sub_sims[..bi])
                    else {
                        continue;
                    };
                    let cnf = get_cnf!();
                    if let Some(new_tt) = cnf.extract_lut(&sub_sigs[..bi], sz, so, &mut calls_left)
                    {
                        let (red_in, red_tt) = reduce_lut4_inputs(&sub_sigs[..bi], new_tt);
                        if red_in.len() == 1
                            && red_tt == 0b10
                            && can_remove_u
                            && let Signal::Net(cand_net) = red_in[0]
                            && cand_net != u_out
                        {
                            let users = nl.nets[u_out].users.clone();
                            for u_ref in users {
                                let cell = &mut nl.cells[u_ref.cell];
                                for p in &mut cell.ports {
                                    if p.dir == PortDir::Input && p.signal == Signal::Net(u_out) {
                                        p.signal = red_in[0];
                                    }
                                }
                                nl.nets[cand_net].users.push(u_ref);
                            }
                            nl.nets[u_out].users.clear();
                            kill_lut_cell(nl, &mut dead, u_id, u_out);
                            round_removed += 1;
                            round_changed += 1;
                            pin_dropped = true;
                            if let Signal::Net(dn) = dropped_sig
                                && !top_nets.contains(&dn)
                                && !has_inout_user(nl, &dead, dn)
                                && nl.nets[dn].users.iter().all(|ur| dead.contains(&ur.cell))
                                && let Some(drv) = nl.nets[dn].driver.as_ref()
                                && !dead.contains(&drv.cell)
                                && !is_protected(nl, drv.cell)
                                && lib.is_lut_kind(nl.interner.resolve(nl.cells[drv.cell].kind))
                            {
                                kill_lut_cell(nl, &mut dead, drv.cell, dn);
                                round_removed += 1;
                            }
                            break;
                        }
                        if red_in.len() < arity
                            && rewrite_lut_cell(nl, lib, u_id, u_fam, u_out, &red_in, red_tt)
                        {
                            round_changed += 1;
                            pin_dropped = true;
                            if let Signal::Net(dn) = dropped_sig
                                && !top_nets.contains(&dn)
                                && !has_inout_user(nl, &dead, dn)
                                && nl.nets[dn].users.iter().all(|ur| dead.contains(&ur.cell))
                                && let Some(drv) = nl.nets[dn].driver.as_ref()
                                && !dead.contains(&drv.cell)
                                && !is_protected(nl, drv.cell)
                                && lib.is_lut_kind(nl.interner.resolve(nl.cells[drv.cell].kind))
                            {
                                kill_lut_cell(nl, &mut dead, drv.cell, dn);
                                round_removed += 1;
                            }
                            break;
                        }
                    }
                }
            }
            if pin_dropped {
                mark_dirty(nl, &dead, &mut next_dirty, u_id, u_out);
                continue;
            }

            // (d) Fanout-1 child absorption (5->4 / 6->4) under deep SAT SDC+ODC.
            let mut absorbed = false;
            for &sig in &u_gate.inputs {
                let Signal::Net(c_out) = sig else { continue };
                if top_nets.contains(&c_out) || has_inout_user(nl, &dead, c_out) {
                    continue;
                }
                let Some(drv) = nl.nets[c_out].driver.as_ref() else {
                    continue;
                };
                let c_id = drv.cell;
                if dead.contains(&c_id) || c_id == u_id || is_protected(nl, c_id) {
                    continue;
                }
                if nl.nets[c_out]
                    .users
                    .iter()
                    .filter(|ur| !dead.contains(&ur.cell))
                    .any(|ur| ur.cell != u_id)
                {
                    continue;
                }
                let Ok(Some((c_spec, c_gate))) = parse_lut(nl, &nl.cells[c_id], lib) else {
                    continue;
                };
                if lib.luts[c_spec].family != u_fam {
                    continue;
                }
                let mut combined: Vec<Signal> = Vec::with_capacity(6);
                let mut ok_comb = true;
                for &s in u_gate.inputs.iter().chain(c_gate.inputs.iter()) {
                    if s == Signal::Net(c_out)
                        || matches!(s, Signal::Const(ConstBit::Zero | ConstBit::One))
                    {
                        continue;
                    }
                    if !sim.contains_key(&s) {
                        ok_comb = false;
                        break;
                    }
                    if !combined.contains(&s) {
                        combined.push(s);
                    }
                }
                if !ok_comb || combined.len() > 6 {
                    continue;
                }
                let mut try_sub = |sub: &[Signal]| -> bool {
                    let new_lvl = sub
                        .iter()
                        .filter_map(|s| match *s {
                            Signal::Net(n) => Some(levels[n.0 as usize]),
                            _ => None,
                        })
                        .max()
                        .unwrap_or(0)
                        .saturating_add(1);
                    if new_lvl > u_req {
                        return false;
                    }
                    let mut s_sims = [[0u64; SIM_WORDS]; 4];
                    for (k, s) in sub.iter().enumerate() {
                        s_sims[k] = sim[s];
                    }
                    let Some((sz, so)) = sim_check_feasible(u_sim, care_sim, &s_sims[..sub.len()])
                    else {
                        return false;
                    };
                    let cnf = get_cnf!();
                    if let Some(new_tt) = cnf.extract_lut(sub, sz, so, &mut calls_left) {
                        let (red_in, red_tt) = reduce_lut4_inputs(sub, new_tt);
                        if rewrite_lut_cell(nl, lib, u_id, u_fam, u_out, &red_in, red_tt)
                            && nl.nets[c_out]
                                .users
                                .iter()
                                .all(|ur| dead.contains(&ur.cell))
                        {
                            if new_lvl > u_lvl {
                                any_lvl_increased = true;
                            }
                            levels[u_out.0 as usize] = new_lvl;
                            kill_lut_cell(nl, &mut dead, c_id, c_out);
                            round_removed += 1;
                            round_changed += 1;
                            return true;
                        }
                    }
                    false
                };
                match combined.len() {
                    0..=4 => absorbed = try_sub(&combined),
                    5 => {
                        let mut buf = [Signal::Const(ConstBit::Zero); 4];
                        for d0 in 0..5 {
                            let mut bi = 0;
                            for (j, &s) in combined.iter().enumerate() {
                                if j != d0 {
                                    buf[bi] = s;
                                    bi += 1;
                                }
                            }
                            if try_sub(&buf) {
                                absorbed = true;
                                break;
                            }
                        }
                    }
                    6 => {
                        let mut buf = [Signal::Const(ConstBit::Zero); 4];
                        'drop2: for d0 in 0..6 {
                            for d1 in (d0 + 1)..6 {
                                let mut bi = 0;
                                for (j, &s) in combined.iter().enumerate() {
                                    if j != d0 && j != d1 {
                                        buf[bi] = s;
                                        bi += 1;
                                    }
                                }
                                if try_sub(&buf) {
                                    absorbed = true;
                                    break 'drop2;
                                }
                            }
                        }
                    }
                    _ => {}
                }
                if absorbed {
                    break;
                }
            }
            if absorbed {
                mark_dirty(nl, &dead, &mut next_dirty, u_id, u_out);
                continue;
            }

            // (e) 1-divisor and 2-divisor resubstitution replacing a fanout-1 child LUT `c`.
            let arity = u_gate.inputs.len();
            let mut resub_done = false;
            let mut cands: Vec<(Signal, SimVec)> = sim
                .iter()
                .filter_map(|(&sig, &sv)| {
                    let Signal::Net(cn) = sig else { return None };
                    if cn == u_out
                        || u_gate.inputs.contains(&sig)
                        || levels[cn.0 as usize] >= u_req
                        || !is_cycle_free_divisor(nl, lib, &dead, u_out, cn)
                    {
                        return None;
                    }
                    Some((sig, sv))
                })
                .collect();
            if cands.is_empty() {
                continue;
            }
            cands.sort_unstable_by_key(|&(sig, _)| match sig {
                Signal::Net(n) => (levels[n.0 as usize], n.0),
                _ => (0, u32::MAX),
            });
            cands.truncate(12);

            for (rep_idx, &sig) in u_gate.inputs.iter().enumerate() {
                let Signal::Net(c_out) = sig else { continue };
                if top_nets.contains(&c_out) || has_inout_user(nl, &dead, c_out) {
                    continue;
                }
                let Some(drv) = nl.nets[c_out].driver.as_ref() else {
                    continue;
                };
                let c_id = drv.cell;
                if dead.contains(&c_id)
                    || c_id == u_id
                    || is_protected(nl, c_id)
                    || !lib.is_lut_kind(nl.interner.resolve(nl.cells[c_id].kind))
                {
                    continue;
                }
                if nl.nets[c_out]
                    .users
                    .iter()
                    .filter(|ur| !dead.contains(&ur.cell))
                    .any(|ur| ur.cell != u_id)
                {
                    continue;
                }
                let mut sub_sigs = [Signal::Const(ConstBit::Zero); 4];
                let mut sub_sims = [[0u64; SIM_WORDS]; 4];
                sub_sigs[..arity].copy_from_slice(&u_gate.inputs);
                sub_sims[..arity].copy_from_slice(&u_in_sims[..arity]);

                // 1-divisor replacement.
                for &(cand_sig, cand_sim) in &cands {
                    if cand_sig == Signal::Net(c_out) {
                        continue;
                    }
                    sub_sigs[rep_idx] = cand_sig;
                    sub_sims[rep_idx] = cand_sim;
                    let Some((sz, so)) = sim_check_feasible(u_sim, care_sim, &sub_sims[..arity])
                    else {
                        continue;
                    };
                    let cnf = get_cnf!();
                    if let Some(new_tt) =
                        cnf.extract_lut(&sub_sigs[..arity], sz, so, &mut calls_left)
                    {
                        let (red_in, red_tt) = reduce_lut4_inputs(&sub_sigs[..arity], new_tt);
                        if rewrite_lut_cell(nl, lib, u_id, u_fam, u_out, &red_in, red_tt)
                            && nl.nets[c_out]
                                .users
                                .iter()
                                .all(|ur| dead.contains(&ur.cell))
                        {
                            let new_lvl = red_in
                                .iter()
                                .filter_map(|s| match *s {
                                    Signal::Net(n) => Some(levels[n.0 as usize]),
                                    _ => None,
                                })
                                .max()
                                .unwrap_or(0)
                                .saturating_add(1);
                            if new_lvl > u_lvl {
                                any_lvl_increased = true;
                            }
                            levels[u_out.0 as usize] = new_lvl;
                            kill_lut_cell(nl, &mut dead, c_id, c_out);
                            round_removed += 1;
                            round_changed += 1;
                            resub_done = true;
                            break;
                        }
                    }
                }
                // 2-divisor replacement when `u` has a free pin (`arity <= 3`)
                // and simulation has enough care patterns to filter pairs cleanly.
                if !resub_done && arity <= 3 && care_pop >= 64 && cands.len() >= 2 && calls_left > 0
                {
                    let cap = cands.len().min(6);
                    let new_arity = arity + 1;
                    'resub2: for i0 in 0..cap {
                        if calls_left == 0 {
                            break 'resub2;
                        }
                        if cands[i0].0 == Signal::Net(c_out) {
                            continue;
                        }
                        sub_sigs[rep_idx] = cands[i0].0;
                        sub_sims[rep_idx] = cands[i0].1;
                        for &(sig1, sim1) in cands[..cap].iter().skip(i0 + 1) {
                            if calls_left == 0 {
                                break 'resub2;
                            }
                            if sig1 == Signal::Net(c_out) {
                                continue;
                            }
                            sub_sigs[arity] = sig1;
                            sub_sims[arity] = sim1;
                            let Some((sz, so)) =
                                sim_check_feasible(u_sim, care_sim, &sub_sims[..new_arity])
                            else {
                                continue;
                            };
                            let cnf = get_cnf!();
                            if let Some(new_tt) =
                                cnf.extract_lut(&sub_sigs[..new_arity], sz, so, &mut calls_left)
                            {
                                let (red_in, red_tt) =
                                    reduce_lut4_inputs(&sub_sigs[..new_arity], new_tt);
                                if rewrite_lut_cell(nl, lib, u_id, u_fam, u_out, &red_in, red_tt)
                                    && nl.nets[c_out]
                                        .users
                                        .iter()
                                        .all(|ur| dead.contains(&ur.cell))
                                {
                                    let new_lvl = red_in
                                        .iter()
                                        .filter_map(|s| match *s {
                                            Signal::Net(n) => Some(levels[n.0 as usize]),
                                            _ => None,
                                        })
                                        .max()
                                        .unwrap_or(0)
                                        .saturating_add(1);
                                    if new_lvl > u_lvl {
                                        any_lvl_increased = true;
                                    }
                                    levels[u_out.0 as usize] = new_lvl;
                                    kill_lut_cell(nl, &mut dead, c_id, c_out);
                                    round_removed += 1;
                                    round_changed += 1;
                                    resub_done = true;
                                    break 'resub2;
                                }
                            }
                        }
                    }
                }
                if resub_done {
                    mark_dirty(nl, &dead, &mut next_dirty, u_id, u_out);
                    break;
                }
            }

            // (f) 2-child replacement (`-2 LUTs`): replace TWO fanout-1 child LUTs
            //     with 1 or 2 existing window divisors.
            if !resub_done && arity >= 2 && care_pop >= 64 && calls_left > 0 {
                let mut fo1_children: Vec<(usize, CellId, NetId)> = Vec::with_capacity(4);
                for (idx, &sig) in u_gate.inputs.iter().enumerate() {
                    let Signal::Net(c_out) = sig else { continue };
                    if top_nets.contains(&c_out) || has_inout_user(nl, &dead, c_out) {
                        continue;
                    }
                    let Some(drv) = nl.nets[c_out].driver.as_ref() else {
                        continue;
                    };
                    let c_id = drv.cell;
                    if dead.contains(&c_id)
                        || c_id == u_id
                        || is_protected(nl, c_id)
                        || !lib.is_lut_kind(nl.interner.resolve(nl.cells[c_id].kind))
                        || fo1_children.iter().any(|&(_, id, _)| id == c_id)
                    {
                        continue;
                    }
                    if nl.nets[c_out]
                        .users
                        .iter()
                        .filter(|ur| !dead.contains(&ur.cell))
                        .any(|ur| ur.cell != u_id)
                    {
                        continue;
                    }
                    fo1_children.push((idx, c_id, c_out));
                }
                if fo1_children.len() >= 2 {
                    let cap = cands.len().min(6);
                    'two_child: for a in 0..fo1_children.len() {
                        for b in (a + 1)..fo1_children.len() {
                            if calls_left == 0 {
                                break 'two_child;
                            }
                            let (i1, c1_id, c1_out) = fo1_children[a];
                            let (i2, c2_id, c2_out) = fo1_children[b];
                            let mut sub_sigs = [Signal::Const(ConstBit::Zero); 4];
                            let mut sub_sims = [[0u64; SIM_WORDS]; 4];
                            sub_sigs[..arity].copy_from_slice(&u_gate.inputs);
                            sub_sims[..arity].copy_from_slice(&u_in_sims[..arity]);
                            for c0_idx in 0..cap {
                                if calls_left == 0 {
                                    break 'two_child;
                                }
                                let (sig0, sim0) = cands[c0_idx];
                                if sig0 == Signal::Net(c1_out) || sig0 == Signal::Net(c2_out) {
                                    continue;
                                }
                                sub_sigs[i1] = sig0;
                                sub_sims[i1] = sim0;
                                for &(sig1, sim1) in cands[..cap].iter().skip(c0_idx + 1) {
                                    if calls_left == 0 {
                                        break 'two_child;
                                    }
                                    if sig1 == Signal::Net(c1_out) || sig1 == Signal::Net(c2_out) {
                                        continue;
                                    }
                                    sub_sigs[i2] = sig1;
                                    sub_sims[i2] = sim1;
                                    let Some((sz, so)) =
                                        sim_check_feasible(u_sim, care_sim, &sub_sims[..arity])
                                    else {
                                        continue;
                                    };
                                    let cnf = get_cnf!();
                                    if let Some(new_tt) =
                                        cnf.extract_lut(&sub_sigs[..arity], sz, so, &mut calls_left)
                                    {
                                        let (red_in, red_tt) =
                                            reduce_lut4_inputs(&sub_sigs[..arity], new_tt);
                                        if rewrite_lut_cell(
                                            nl, lib, u_id, u_fam, u_out, &red_in, red_tt,
                                        ) && nl.nets[c1_out]
                                            .users
                                            .iter()
                                            .all(|ur| dead.contains(&ur.cell))
                                            && nl.nets[c2_out]
                                                .users
                                                .iter()
                                                .all(|ur| dead.contains(&ur.cell))
                                        {
                                            let new_lvl = red_in
                                                .iter()
                                                .filter_map(|s| match *s {
                                                    Signal::Net(n) => Some(levels[n.0 as usize]),
                                                    _ => None,
                                                })
                                                .max()
                                                .unwrap_or(0)
                                                .saturating_add(1);
                                            if new_lvl > u_lvl {
                                                any_lvl_increased = true;
                                            }
                                            if new_lvl > u_lvl {
                                                any_lvl_increased = true;
                                            }
                                            levels[u_out.0 as usize] = new_lvl;
                                            kill_lut_cell(nl, &mut dead, c1_id, c1_out);
                                            kill_lut_cell(nl, &mut dead, c2_id, c2_out);
                                            round_removed += 2;
                                            round_changed += 1;
                                            mark_dirty(nl, &dead, &mut next_dirty, u_id, u_out);
                                            break 'two_child;
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }

        total_removed += round_removed;
        if round_removed > 0 || round_changed > 0 {
            any_changed = true;
        } else {
            break;
        }
        dirty = next_dirty;
    }

    if !dead.is_empty() {
        nl.remove_cells(|c| dead.contains(&c.id));
    }
    Mfs2Outcome {
        removed: total_removed,
        changed: any_changed,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::EquivalenceResult;
    use crate::equiv::ConeEquivOracle;

    fn make_lut4(nl: &mut Netlist, name: &str, ins: &[NetId], out: NetId, tt: u16) -> CellId {
        let cid = nl.add_cell(name, "LUT4");
        nl.cells[cid]
            .params
            .insert("INIT".into(), format!("{tt:016b}"));
        for (i, &n) in ins.iter().enumerate() {
            nl.connect(cid, INPUTS[i], PortDir::Input, n).unwrap();
        }
        for pin in INPUTS[..4].iter().skip(ins.len()) {
            let psym = nl.interner.intern(pin);
            nl.cells[cid].ports.push(PortConn {
                port: psym,
                dir: PortDir::Input,
                signal: Signal::Const(ConstBit::Zero),
            });
        }
        nl.connect(cid, "F", PortDir::Output, out).unwrap();
        cid
    }

    #[test]
    fn mfs2_eliminates_redundant_deep_sdc_child_and_verifies_equiv() {
        // Build a 12-input network (exceeds 10-leaf truth-table limit of lut_pack!)
        // where `c` is redundant under deep TFI SDC and `u` feeds a top output.
        let mut nl = Netlist::new("top");
        let pis: Vec<NetId> = (0..12)
            .map(|i| {
                let n = nl.add_net(format!("x{i}"));
                nl.top_ports.push(siloom_ir::TopPort {
                    name: format!("x{i}"),
                    dir: PortDir::Input,
                    bits: vec![Signal::Net(n)],
                    range: siloom_ir::PortRange::default(),
                });
                n
            })
            .collect();
        let a = nl.add_net("a");
        let b = nl.add_net("b");
        let c = nl.add_net("c");
        let d = nl.add_net("d");
        let y = nl.add_net("y");
        // a = x0 & x1 & x2 & x3
        make_lut4(&mut nl, "l_a", &pis[0..4], a, 0x8000);
        // b = x4 & x5 & x6 & x7
        make_lut4(&mut nl, "l_b", &pis[4..8], b, 0x8000);
        // d = x8 & x9 & x10 & x11
        make_lut4(&mut nl, "l_d", &pis[8..12], d, 0x8000);
        // c = a & x0 (redundant because a already implies x0!)
        make_lut4(&mut nl, "l_c", &[a, pis[0]], c, 0x8888);
        // y = (c & b) | d  -> under SDC (c == a), simplifies to (a & b) | d, killing l_c!
        make_lut4(&mut nl, "l_y", &[c, b, d], y, 0xF8F8);
        nl.top_ports.push(siloom_ir::TopPort {
            name: "y".into(),
            dir: PortDir::Output,
            bits: vec![Signal::Net(y)],
            range: siloom_ir::PortRange::default(),
        });

        let before = nl.clone();
        let lib = TechLibrary::generic();
        let removed = optimize_mfs2(&mut nl, &lib);
        assert!(removed >= 1, "expected mfs2 to remove redundant LUT l_c");
        let oracle = ConeEquivOracle::default();
        assert_eq!(
            oracle.check_combinational(&before, &nl),
            EquivalenceResult::Verified,
            "mfs2 must preserve exact combinational equivalence"
        );
    }

    #[test]
    fn mfs2_fuzz_verified_by_cone_equiv_oracle() {
        let lib = TechLibrary::generic();
        let oracle = ConeEquivOracle::default();
        let mut total_removed = 0usize;
        for seed in 1u64..=24 {
            let mut st = splitmix64(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15));
            let mut next_u64 = || {
                st = splitmix64(st);
                st
            };
            let n_pis = 8 + (next_u64() as usize % 7); // 8..=14 PIs (tests >10-leaf windows)
            let n_luts = 12 + (next_u64() as usize % 12); // 12..=23 LUT4s
            let mut nl = Netlist::new("fuzz");
            let mut avail: Vec<NetId> = Vec::with_capacity(n_pis + n_luts);
            for i in 0..n_pis {
                let n = nl.add_net(format!("p{i}"));
                nl.top_ports.push(siloom_ir::TopPort {
                    name: format!("p{i}"),
                    dir: PortDir::Input,
                    bits: vec![Signal::Net(n)],
                    range: siloom_ir::PortRange::default(),
                });
                avail.push(n);
            }
            for i in 0..n_luts {
                let arity = 2 + (next_u64() as usize % 3); // 2..=4
                let mut ins = Vec::with_capacity(arity);
                for _ in 0..arity {
                    let pick = avail[next_u64() as usize % avail.len()];
                    if !ins.contains(&pick) {
                        ins.push(pick);
                    }
                }
                if ins.is_empty() {
                    ins.push(avail[0]);
                }
                let out = nl.add_net(format!("n{i}"));
                let mut tt = (next_u64() as u16) & truth_mask(ins.len());
                // Expand truth table to 4-input LUT4 init
                let mut k = ins.len();
                while k < 4 {
                    tt |= tt << (1 << k);
                    k += 1;
                }
                make_lut4(&mut nl, &format!("u{i}"), &ins, out, tt);
                avail.push(out);
            }
            // Expose last 2..=3 nets as primary outputs.
            let n_pos = 2 + (next_u64() as usize % 2);
            for j in 0..n_pos {
                let po_net = avail[avail.len() - 1 - j];
                nl.top_ports.push(siloom_ir::TopPort {
                    name: format!("y{j}"),
                    dir: PortDir::Output,
                    bits: vec![Signal::Net(po_net)],
                    range: siloom_ir::PortRange::default(),
                });
            }

            let before = nl.clone();
            total_removed += optimize_mfs2(&mut nl, &lib);
            assert_eq!(
                oracle.check_combinational(&before, &nl),
                EquivalenceResult::Verified,
                "mfs2 failed equivalence on seed {seed}"
            );
        }
        assert!(
            total_removed > 0,
            "expected mfs2 fuzz suite to simplify at least one LUT"
        );
    }

    #[test]
    fn odc_bypass_does_not_form_cycle_through_non_lut_cell() {
        // Non-LUT buffer resets LUT depth; neither `pack_luts` nor `optimize_mfs2`
        // may bypass `u` onto `q` when `q` depends on `u` through a non-LUT cell.
        let lib = TechLibrary::generic();
        let mut nl = Netlist::new("non_lut_cycle");
        let mut add_pi = |name: &str| {
            let n = nl.add_net(name);
            nl.top_ports.push(siloom_ir::TopPort {
                name: name.into(),
                dir: PortDir::Input,
                bits: vec![Signal::Net(n)],
                range: siloom_ir::PortRange::default(),
            });
            n
        };
        let a = add_pi("a");
        let b = add_pi("b");
        let e = add_pi("e");
        let f = add_pi("f");
        let g = add_pi("g");
        let s = add_pi("s");
        let u = nl.add_net("u");
        let v = nl.add_net("v");
        let d = nl.add_net("d");
        let q = nl.add_net("q");
        let w = nl.add_net("w");

        // u = a ^ b (with a LUT buffer on a so u has depth 2 > q's depth 1)
        let a_buf = nl.add_net("a_buf");
        make_lut4(&mut nl, "u_abuf", &[a], a_buf, 0xAAAA);
        make_lut4(&mut nl, "u_u", &[a_buf, b], u, 0x6666);
        // v = s & (u ^ e ^ f)
        let mut tt_v = 0u16;
        for m in 0..16usize {
            let s_bit = m & 1;
            let u_bit = (m >> 1) & 1;
            let e_bit = (m >> 2) & 1;
            let f_bit = (m >> 3) & 1;
            if (s_bit & (u_bit ^ e_bit ^ f_bit)) != 0 {
                tt_v |= 1 << m;
            }
        }
        make_lut4(&mut nl, "u_v", &[s, u, e, f], v, tt_v);
        // d = BUF(v) (non-LUT combinational cell)
        let buf = nl.add_cell("u_buf", "BUF");
        nl.connect(buf, "I", PortDir::Input, v).unwrap();
        nl.connect(buf, "O", PortDir::Output, d).unwrap();
        // q = s ? (a ^ b) : d
        let mut tt_q = 0u16;
        for m in 0..16usize {
            let s_bit = m & 1;
            let a_bit = (m >> 1) & 1;
            let b_bit = (m >> 2) & 1;
            let d_bit = (m >> 3) & 1;
            let out = if s_bit != 0 { a_bit ^ b_bit } else { d_bit };
            if out != 0 {
                tt_q |= 1 << m;
            }
        }
        make_lut4(&mut nl, "u_q", &[s, a, b, d], q, tt_q);
        // w = s & (u ^ q ^ g)
        make_lut4(&mut nl, "u_w", &[s, u, q, g], w, tt_v);
        nl.top_ports.push(siloom_ir::TopPort {
            name: "y".into(),
            dir: PortDir::Output,
            bits: vec![Signal::Net(w)],
            range: siloom_ir::PortRange::default(),
        });

        let mut nl_pack = nl.clone();
        crate::pack_luts(&mut nl_pack, &lib);
        assert!(
            !has_combinational_cycle(&nl_pack),
            "pack_luts introduced a combinational cycle through BUF"
        );

        let mut nl_mfs2 = nl.clone();
        optimize_mfs2(&mut nl_mfs2, &lib);
        assert!(
            !has_combinational_cycle(&nl_mfs2),
            "optimize_mfs2 introduced a combinational cycle through BUF"
        );
    }

    fn has_combinational_cycle(nl: &Netlist) -> bool {
        let mut state = vec![0u8; nl.nets.len()]; // 0=unvisited, 1=visiting, 2=done
        fn dfs(nl: &Netlist, n: NetId, state: &mut [u8]) -> bool {
            let idx = n.0 as usize;
            if state[idx] == 1 {
                return true;
            }
            if state[idx] == 2 {
                return false;
            }
            state[idx] = 1;
            if let Some(drv) = nl.nets[n].driver.as_ref() {
                for p in &nl.cells[drv.cell].ports {
                    if p.dir == PortDir::Input
                        && let Signal::Net(in_n) = p.signal
                        && dfs(nl, in_n, state)
                    {
                        return true;
                    }
                }
            }
            state[idx] = 2;
            false
        }
        (0..nl.nets.len()).any(|i| dfs(nl, NetId(i as u32), &mut state))
    }
}
