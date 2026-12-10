//! Post-mapping LUT packing: exact LUT CSE, 2-LUT collapsing (up to 6 combined
//! variables with reconvergent-fanout support reduction), exact local 1/2-divisor
//! Boolean resubstitution, and exact 3-LUT to 2-LUT Ashenhurst-Curtis MFFC
//! decomposition.
//!
//! Runs after AIG technology mapping (both before and after `factor_dff_controls`).
//! Every rewrite strictly reduces LUT count without increasing logic depth and is
//! exact by truth-table evaluation over two-state signals (X/Z cones are skipped).

use std::collections::VecDeque;

use rustc_hash::{FxHashMap, FxHashSet};
use siloom_ir::param::widen_lut_table;
use siloom_ir::{CellId, ConstBit, NetId, Netlist, PortDir, Signal};

use crate::TechLibrary;
use crate::cone::{INPUTS, parse_lut, parse_lut4};
use crate::mapper::is_keep_attr;
use crate::netlist_query::{has_inout_user, top_port_nets};

const MAX_COMPOSE_VARS: usize = 6;
const MAX_COLLAPSE_FANOUT: usize = 8;
const MAX_COLLAPSE_FANOUT_LUT1: usize = 16;
const MAX_LOCAL_DIVISORS: usize = 24;
const MAX_PAIR_DIVISORS: usize = 12;
const MAX_DIVISOR_SCAN_FANOUT: usize = 256;

const VAR_TT_6: [u64; 6] = [
    0xAAAA_AAAA_AAAA_AAAA,
    0xCCCC_CCCC_CCCC_CCCC,
    0xF0F0_F0F0_F0F0_F0F0,
    0xFF00_FF00_FF00_FF00,
    0xFFFF_0000_FFFF_0000,
    0xFFFF_FFFF_0000_0000,
];

/// Evaluate an `arity`-input truth table (`arity <= 4`) over 6-variable `u64`
/// input truth tables.
fn eval_lut_on_6vars(table: u16, arity: usize, input_tts: &[u64]) -> u64 {
    let mut out = 0u64;
    for row in 0..(1usize << arity) {
        if ((table >> row) & 1) == 0 {
            continue;
        }
        let mut term = u64::MAX;
        for (bit, &itt) in input_tts.iter().enumerate().take(arity) {
            if ((row >> bit) & 1) != 0 {
                term &= itt;
            } else {
                term &= !itt;
            }
        }
        out |= term;
    }
    out
}

/// Extract the reduced `(signals, table_u16)` from a 6-variable `u64` truth
/// table over `vars[..n_vars]`, returning `Some` iff the essential support has
/// `<= 4` variables.
fn extract_lut4_from_6var(tt: u64, vars: &[Signal]) -> Option<(Vec<Signal>, u16)> {
    let mut essential: Vec<usize> = Vec::with_capacity(4);
    for (v, &mask) in VAR_TT_6.iter().enumerate().take(vars.len()) {
        let shift = 1usize << v;
        // Check if `tt` depends on variable `v`: `f|_{v=0} != f|_{v=1}`.
        let lo = tt & !mask;
        let hi = (tt & mask) >> shift;
        if lo != hi {
            if essential.len() >= 4 {
                return None;
            }
            essential.push(v);
        }
    }
    let out_arity = essential.len();
    let mut out_tt = 0u16;
    for row in 0..(1usize << out_arity) {
        let mut idx6 = 0usize;
        for (bit, &v) in essential.iter().enumerate() {
            if ((row >> bit) & 1) != 0 {
                idx6 |= 1 << v;
            }
        }
        if ((tt >> idx6) & 1) != 0 {
            out_tt |= 1 << row;
        }
    }
    let out_vars: Vec<Signal> = essential.into_iter().map(|v| vars[v]).collect();
    Some((out_vars, out_tt))
}

/// Rewrite a LUT cell in-place to implement `(inputs, table)` in `family`.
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

    let expanded_tt = widen_lut_table(u64::from(table), inputs.len(), spec.arity);
    let width = 1usize << spec.arity;

    // Detach old inputs.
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
        nl.cells[cid].ports.push(siloom_ir::PortConn {
            port: psym,
            dir: PortDir::Input,
            signal: sig,
        });
        if let Signal::Net(nid) = sig {
            nl.nets[nid].users.push(siloom_ir::PinRef {
                cell: cid,
                port: psym,
            });
        }
    }
    for &pin in INPUTS.iter().take(spec.arity).skip(inputs.len()) {
        let psym = nl.interner.intern(pin);
        nl.cells[cid].ports.push(siloom_ir::PortConn {
            port: psym,
            dir: PortDir::Input,
            signal: Signal::Const(ConstBit::Zero),
        });
    }
    nl.cells[cid].ports.push(siloom_ir::PortConn {
        port: out_port_sym,
        dir: PortDir::Output,
        signal: Signal::Net(out_net),
    });
    if let Some(drv) = nl.nets[out_net].driver.as_mut() {
        drv.port = out_port_sym;
    }
    true
}

/// Canonicalize a LUT's `(inputs, table)` by sorting its essential inputs so
/// functionally identical LUTs hash to the exact same key.
fn canonical_lut_key(
    family: &'static str,
    inputs: &[Signal],
    table: u16,
) -> Option<(&'static str, Vec<u64>, u16)> {
    // Encode `Signal` as a sortable `u64` key.
    let encode_sig = |s: Signal| -> Option<u64> {
        match s {
            Signal::Net(n) => Some((u64::from(n.0) << 2) | 3),
            Signal::Const(ConstBit::Zero) => Some(0),
            Signal::Const(ConstBit::One) => Some(1),
            Signal::Const(_) => None,
        }
    };
    let mut pairs: Vec<(u64, usize)> = Vec::with_capacity(inputs.len());
    for (i, &s) in inputs.iter().enumerate() {
        pairs.push((encode_sig(s)?, i));
    }
    pairs.sort_unstable();
    let k = pairs.len();
    let mut new_tt = 0u16;
    for new_row in 0..(1usize << k) {
        let mut old_row = 0usize;
        for (new_bit, &(_, old_bit)) in pairs.iter().enumerate() {
            if ((new_row >> new_bit) & 1) != 0 {
                old_row |= 1 << old_bit;
            }
        }
        if ((table >> old_row) & 1) != 0 {
            new_tt |= 1 << new_row;
        }
    }
    let keys: Vec<u64> = pairs.into_iter().map(|(code, _)| code).collect();
    Some((family, keys, new_tt))
}

/// Compute combinational LUT depth (`levels`) and backward required depth
/// (`req_levels`, allowing up to +2 levels of slack on non-critical cones
/// without increasing global max LUT depth) of every net in `nl`.
fn compute_lut_levels(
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
    // Seed required levels at non-LUT sinks (DFFs, ALUs, BSRAMs, MUX2_LUT*, top ports).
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
    // Propagate required levels backwards in reverse topological order.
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

/// Strip redundant variables from a `<= 4`-input `(inputs, table)`.
fn reduce_lut4_inputs(inputs: &[Signal], table: u16) -> (Vec<Signal>, u16) {
    let mut ess: Vec<usize> = Vec::with_capacity(inputs.len());
    let n = inputs.len();
    for v in 0..n {
        let step = 1usize << v;
        let mut depends = false;
        for m in 0..(1usize << n) {
            if (m & step) == 0 && ((table >> m) & 1) != ((table >> (m | step)) & 1) {
                depends = true;
                break;
            }
        }
        if depends {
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
    let out_vars = ess.into_iter().map(|v| inputs[v]).collect();
    (out_vars, out_tt)
}

/// Check whether `target` (over `n_vars <= 6` variables) can be realized as a
/// LUT over `cand_tts` (`1..=4` truth tables over the same `n_vars` variables).
fn fit_lut4_over_tts(target: u64, n_vars: usize, cand_tts: &[u64]) -> Option<u16> {
    let domain = if n_vars >= 6 {
        u64::MAX
    } else {
        (1u64 << (1usize << n_vars)) - 1
    };
    let k = cand_tts.len();
    let mut out_tt = 0u16;
    for m in 0..(1usize << k) {
        let mut mask = domain;
        for (bit, &ctt) in cand_tts.iter().enumerate() {
            if ((m >> bit) & 1) != 0 {
                mask &= ctt;
            } else {
                mask &= !ctt;
            }
        }
        if mask == 0 {
            continue;
        }
        let has_one = (target & mask) != 0;
        let has_zero = (!target & mask) != 0;
        if has_one && has_zero {
            return None;
        }
        if has_one {
            out_tt |= 1 << m;
        }
    }
    Some(out_tt)
}

/// Remove a dead LUT cell's driver and fanin user links and record it in `dead`.
fn kill_lut_cell(nl: &mut Netlist, dead: &mut FxHashSet<CellId>, cid: CellId, out_net: NetId) {
    nl.nets[out_net].driver = None;
    for p in &nl.cells[cid].ports {
        if p.dir == PortDir::Input
            && let Signal::Net(in_n) = p.signal
        {
            nl.nets[in_n].users.retain(|u| u.cell != cid);
        }
    }
    dead.insert(cid);
}

/// Try exact Ashenhurst-Curtis 2-LUT4 decomposition of a 7-variable Boolean
/// function `f_tt7` (`H(G(b0,b1,b2,b3), f0, f1, f2)`) without increasing depth
/// beyond `max_level`.
#[allow(clippy::type_complexity)]
fn ashenhurst_decompose_2lut_7var(
    f_tt7: u128,
    vars: &[Signal],
    var_levels: &[u16],
    max_level: u16,
) -> Option<(Vec<Signal>, u16, Vec<Signal>, u16, u16, u16)> {
    if vars.len() != 7 {
        return None;
    }
    for f0 in 0..7 {
        for f1 in (f0 + 1)..7 {
            for f2 in (f1 + 1)..7 {
                let mut bound = [0usize; 4];
                let mut bi = 0usize;
                for v in 0..7 {
                    if v != f0 && v != f1 && v != f2 {
                        bound[bi] = v;
                        bi += 1;
                    }
                }
                let g_lvl = bound
                    .iter()
                    .map(|&v| var_levels[v])
                    .max()
                    .unwrap_or(0)
                    .saturating_add(1);
                let free_max = var_levels[f0].max(var_levels[f1]).max(var_levels[f2]);
                let h_lvl = g_lvl.max(free_max).saturating_add(1);
                if h_lvl > max_level {
                    continue;
                }
                let mut pat0: Option<u8> = None;
                let mut pat1: Option<u8> = None;
                let mut g_tt = 0u16;
                let mut ok = true;
                for r in 0..16usize {
                    let mut b_idx = 0usize;
                    for (b, &v) in bound.iter().enumerate() {
                        if ((r >> b) & 1) != 0 {
                            b_idx |= 1 << v;
                        }
                    }
                    let mut pat = 0u8;
                    for fr in 0..8usize {
                        let mut idx = b_idx;
                        if (fr & 1) != 0 {
                            idx |= 1 << f0;
                        }
                        if (fr & 2) != 0 {
                            idx |= 1 << f1;
                        }
                        if (fr & 4) != 0 {
                            idx |= 1 << f2;
                        }
                        if ((f_tt7 >> idx) & 1) != 0 {
                            pat |= 1 << fr;
                        }
                    }
                    if let Some(p0) = pat0 {
                        if pat == p0 {
                            // g bit = 0
                        } else if let Some(p1) = pat1 {
                            if pat == p1 {
                                g_tt |= 1 << r;
                            } else {
                                ok = false;
                                break;
                            }
                        } else {
                            pat1 = Some(pat);
                            g_tt |= 1 << r;
                        }
                    } else {
                        pat0 = Some(pat);
                    }
                }
                if !ok {
                    continue;
                }
                let p0 = pat0.unwrap_or(0);
                let p1 = pat1.unwrap_or(p0);
                // H(G, f0, f1, f2): bit `fr * 2 + g`
                let mut h_tt = 0u16;
                for fr in 0..8usize {
                    if ((p0 >> fr) & 1) != 0 {
                        h_tt |= 1 << (fr << 1);
                    }
                    if ((p1 >> fr) & 1) != 0 {
                        h_tt |= 1 << ((fr << 1) | 1);
                    }
                }
                let raw_bound: [Signal; 4] = [
                    vars[bound[0]],
                    vars[bound[1]],
                    vars[bound[2]],
                    vars[bound[3]],
                ];
                let (g_in, g_red_tt) = reduce_lut4_inputs(&raw_bound, g_tt);
                let g_actual_lvl = g_in
                    .iter()
                    .filter_map(|s| vars.iter().position(|v| v == s).map(|p| var_levels[p]))
                    .max()
                    .unwrap_or(0)
                    .saturating_add(1);
                let h_actual_lvl = g_actual_lvl.max(free_max).saturating_add(1);
                if h_actual_lvl > max_level {
                    continue;
                }
                return Some((
                    g_in,
                    g_red_tt,
                    vec![vars[f0], vars[f1], vars[f2]],
                    h_tt,
                    g_actual_lvl,
                    h_actual_lvl,
                ));
            }
        }
    }
    None
}

fn eval_lut_on_7vars(table: u16, arity: usize, in_tts: &[u128]) -> u128 {
    let mut out = 0u128;
    for row in 0..(1usize << arity) {
        if ((table >> row) & 1) == 0 {
            continue;
        }
        let mut prod = u128::MAX;
        for (bit, &tt) in in_tts.iter().take(arity).enumerate() {
            prod &= if ((row >> bit) & 1) != 0 { tt } else { !tt };
        }
        out |= prod;
    }
    out
}

const MAX_ODC_LEAVES: usize = 10;
pub(crate) type Tt10 = [u64; 16];

pub(crate) fn var_tt10(v: usize) -> Tt10 {
    let mut t = [0u64; 16];
    match v {
        0..=5 => {
            let w = VAR_TT_6[v];
            t.fill(w);
        }
        6..=9 => {
            let bit = 1usize << (v - 6);
            for (i, slot) in t.iter_mut().enumerate() {
                if (i & bit) != 0 {
                    *slot = u64::MAX;
                }
            }
        }
        _ => unreachable!(),
    }
    t
}

pub(crate) fn eval_lut_on_10vars(table: u16, arity: usize, in_tts: &[Tt10]) -> Tt10 {
    let mut out = [0u64; 16];
    for row in 0..(1usize << arity) {
        if ((table >> row) & 1) == 0 {
            continue;
        }
        let mut prod = [u64::MAX; 16];
        for (bit, tt) in in_tts.iter().take(arity).enumerate() {
            let pos = ((row >> bit) & 1) != 0;
            for w in 0..16 {
                prod[w] &= if pos { tt[w] } else { !tt[w] };
            }
        }
        for w in 0..16 {
            out[w] |= prod[w];
        }
    }
    out
}

/// Fit a `<= 4`-input truth table to `(f_tt, care)` using `cand_tts` (up to 4 inputs).
/// Returns `Some(table)` iff no care-set minterms conflict on any input assignment.
pub(crate) fn fit_lut_under_care(f_tt: &Tt10, care: &Tt10, cand_tts: &[Tt10]) -> Option<u16> {
    let k = cand_tts.len();
    debug_assert!(k <= 4);
    let mut table = 0u16;
    for row in 0..(1usize << k) {
        let mut mask = *care;
        for (bit, tt) in cand_tts.iter().enumerate() {
            let pos = ((row >> bit) & 1) != 0;
            for w in 0..16 {
                mask[w] &= if pos { tt[w] } else { !tt[w] };
            }
        }
        let mut has_one = false;
        let mut has_zero = false;
        for w in 0..16 {
            if (mask[w] & f_tt[w]) != 0 {
                has_one = true;
            }
            if (mask[w] & !f_tt[w]) != 0 {
                has_zero = true;
            }
        }
        if has_one && has_zero {
            return None;
        }
        if has_one {
            table |= 1u16 << row;
        }
    }
    Some(table)
}

/// Try exact Ashenhurst-Curtis 2-LUT4 decomposition of a 5- or 6-variable
/// Boolean function `f_tt6` without increasing combinational LUT depth beyond
/// `max_level`.
///
/// Returns `Some((bound_vars, g_tt, free_vars, h_tt, g_lvl, h_lvl))` where:
/// - `G(bound_vars)` has `<= 4` inputs and depth `g_lvl`
/// - `H(G, free_vars[0], free_vars[1], free_vars[2])` has `<= 4` inputs and
///   depth `h_lvl <= max_level`
/// - `H(G(bound_vars), free_vars) == f_tt6` identically over all `2^n_vars`
///   assignments.
#[allow(clippy::type_complexity)]
fn ashenhurst_decompose_2lut(
    f_tt6: u64,
    vars: &[Signal],
    var_levels: &[u16],
    max_level: u16,
) -> Option<(Vec<Signal>, u16, Vec<Signal>, u16, u16, u16)> {
    let n = vars.len();
    if !(5..=6).contains(&n) {
        return None;
    }

    // Enumerate all 3-subsets `free = [f0, f1, f2]` of `0..n`.
    for f0 in 0..n {
        for f1 in (f0 + 1)..n {
            for f2 in (f1 + 1)..n {
                let mut strict_bound = [0usize; 3];
                let mut sb_len = 0usize;
                for v in 0..n {
                    if v != f0 && v != f1 && v != f2 {
                        strict_bound[sb_len] = v;
                        sb_len += 1;
                    }
                }
                // `shared_count = 4 - sb_len` (2 for n=5, 1 for n=6); always 3 choices.
                let shared_choices: [([usize; 2], usize, [usize; 2], usize); 3] = if n == 6 {
                    [
                        ([f0, 0], 1, [f1, f2], 2),
                        ([f1, 0], 1, [f0, f2], 2),
                        ([f2, 0], 1, [f0, f1], 2),
                    ]
                } else {
                    [
                        ([f0, f1], 2, [f2, 0], 1),
                        ([f0, f2], 2, [f1, 0], 1),
                        ([f1, f2], 2, [f0, 0], 1),
                    ]
                };

                for (sh_arr, sh_len, uf_arr, uf_len) in shared_choices {
                    let mut bound = [0usize; 4];
                    bound[..sb_len].copy_from_slice(&strict_bound[..sb_len]);
                    bound[sb_len..(sb_len + sh_len)].copy_from_slice(&sh_arr[..sh_len]);

                    let mut g_tt = 0u16;
                    let mut h_tt = 0u16;
                    let mut ok = true;

                    for sh_val in 0..(1usize << sh_len) {
                        let mut sh_idx = 0usize;
                        for (b, &v) in sh_arr[..sh_len].iter().enumerate() {
                            if ((sh_val >> b) & 1) != 0 {
                                sh_idx |= 1 << v;
                            }
                        }

                        let mut pat0: Option<u8> = None;
                        let mut pat1: Option<u8> = None;
                        for r in 0..(1usize << sb_len) {
                            let mut r_idx = sh_idx;
                            for (b, &v) in strict_bound[..sb_len].iter().enumerate() {
                                if ((r >> b) & 1) != 0 {
                                    r_idx |= 1 << v;
                                }
                            }
                            let mut pat = 0u8;
                            for uf_val in 0..(1usize << uf_len) {
                                let mut idx6 = r_idx;
                                for (b, &v) in uf_arr[..uf_len].iter().enumerate() {
                                    if ((uf_val >> b) & 1) != 0 {
                                        idx6 |= 1 << v;
                                    }
                                }
                                if ((f_tt6 >> idx6) & 1) != 0 {
                                    pat |= 1 << uf_val;
                                }
                            }
                            let g_bit = match (pat0, pat1) {
                                (None, _) => {
                                    pat0 = Some(pat);
                                    0u16
                                }
                                (Some(p0), _) if p0 == pat => 0u16,
                                (Some(_), None) => {
                                    pat1 = Some(pat);
                                    1u16
                                }
                                (Some(_), Some(p1)) if p1 == pat => 1u16,
                                _ => {
                                    ok = false;
                                    break;
                                }
                            };
                            // `bound` has `strict_bound` in bits `0..sb_len`, `shared` in `sb_len..4`.
                            let g_row = r | (sh_val << sb_len);
                            g_tt |= g_bit << g_row;
                        }
                        if !ok {
                            break;
                        }
                        let p0 = pat0.unwrap_or(0);
                        let p1 = pat1.unwrap_or(p0);
                        // `H` inputs: bit 0 = G, bits 1..1+sh_len = shared, bits 1+sh_len..4 = uf.
                        for uf_val in 0..(1usize << uf_len) {
                            let base_row = (sh_val << 1) | (uf_val << (1 + sh_len));
                            if ((p0 >> uf_val) & 1) != 0 {
                                h_tt |= 1 << base_row;
                            }
                            if ((p1 >> uf_val) & 1) != 0 {
                                h_tt |= 1 << (base_row | 1);
                            }
                        }
                    }

                    if ok {
                        // Compute depths on the reduced essential supports of `G` and `H`
                        // so redundant shared bound variables don't falsely inflate depth.
                        let bound_sigs: Vec<Signal> = bound.iter().map(|&i| vars[i]).collect();
                        let (g_in, g_red_tt) = reduce_lut4_inputs(&bound_sigs, g_tt);
                        let mut g_lvl = 1u16;
                        for &sig in &g_in {
                            if let Some(idx) = vars.iter().position(|&v| v == sig) {
                                g_lvl = g_lvl.max(var_levels[idx].saturating_add(1));
                            }
                        }
                        let mut free_ordered: Vec<Signal> = Vec::with_capacity(3);
                        for &v in &sh_arr[..sh_len] {
                            free_ordered.push(vars[v]);
                        }
                        for &v in &uf_arr[..uf_len] {
                            free_ordered.push(vars[v]);
                        }
                        // Check `H` essential support levels (`bit 0` = G, `bits 1..4` = free_ordered).
                        let mut h_lvl = 1u16;
                        for bit in 0..4usize {
                            let step = 1usize << bit;
                            let depends = (0..16usize).any(|m| {
                                (m & step) == 0 && ((h_tt >> m) & 1) != ((h_tt >> (m | step)) & 1)
                            });
                            if depends {
                                let in_lvl = if bit == 0 {
                                    g_lvl
                                } else {
                                    let sig = free_ordered[bit - 1];
                                    vars.iter()
                                        .position(|&v| v == sig)
                                        .map_or(0, |idx| var_levels[idx])
                                };
                                h_lvl = h_lvl.max(in_lvl.saturating_add(1));
                            }
                        }
                        if h_lvl > max_level {
                            continue;
                        }
                        return Some((g_in, g_red_tt, free_ordered, h_tt, g_lvl, h_lvl));
                    }
                }
            }
        }
    }
    None
}

type Tt9 = [u64; 8];

#[inline]
fn var_tt9(v: usize) -> Tt9 {
    match v {
        0..=5 => [VAR_TT_6[v]; 8],
        6 => [0, u64::MAX, 0, u64::MAX, 0, u64::MAX, 0, u64::MAX],
        7 => [0, 0, u64::MAX, u64::MAX, 0, 0, u64::MAX, u64::MAX],
        8 => [0, 0, 0, 0, u64::MAX, u64::MAX, u64::MAX, u64::MAX],
        _ => [0; 8],
    }
}

#[inline]
fn get_bit9(tt: &Tt9, m: usize) -> bool {
    ((tt[m >> 6] >> (m & 63)) & 1) != 0
}

fn eval_lut_on_9vars(table: u16, arity: usize, in_tts: &[Tt9], words: usize) -> Tt9 {
    let mut out = [0u64; 8];
    for row in 0..(1usize << arity) {
        if ((table >> row) & 1) == 0 {
            continue;
        }
        let mut term = [u64::MAX; 8];
        for (bit, iv) in in_tts.iter().enumerate().take(arity) {
            if ((row >> bit) & 1) != 0 {
                for w in 0..words {
                    term[w] &= iv[w];
                }
            } else {
                for w in 0..words {
                    term[w] &= !iv[w];
                }
            }
        }
        for w in 0..words {
            out[w] |= term[w];
        }
    }
    out
}

fn reduce_9var_tt(tt: &Tt9, vars: &[Signal]) -> (Vec<Signal>, Tt9) {
    let n = vars.len();
    let total = 1usize << n;
    let mut ess = Vec::with_capacity(n);
    for v in 0..n {
        let step = 1usize << v;
        let mut dep = false;
        for m in 0..total {
            if (m & step) == 0 && get_bit9(tt, m) != get_bit9(tt, m | step) {
                dep = true;
                break;
            }
        }
        if dep {
            ess.push(v);
        }
    }
    let mut out = [0u64; 8];
    let new_total = 1usize << ess.len();
    for m in 0..new_total {
        let mut old_m = 0usize;
        for (bit, &v) in ess.iter().enumerate() {
            if ((m >> bit) & 1) != 0 {
                old_m |= 1 << v;
            }
        }
        if get_bit9(tt, old_m) {
            out[m >> 6] |= 1u64 << (m & 63);
        }
    }
    let out_vars = ess.into_iter().map(|v| vars[v]).collect();
    (out_vars, out)
}

#[allow(clippy::type_complexity)]
fn ashenhurst_decompose_3lut_9var(
    f_tt: &Tt9,
    vars: &[Signal],
    var_levels: &[u16],
    g_out_sig: Signal,
    max_level: u16,
) -> Option<(
    Vec<Signal>,
    u16,
    u16,
    Vec<Signal>,
    u16,
    u16,
    Vec<Signal>,
    u16,
    u16,
)> {
    let n = vars.len();
    if !(5..=9).contains(&n) {
        return None;
    }
    // Try 4-variable disjoint bound sets first (reduces n -> n-3 <= 6),
    // then 3-variable bound sets when n <= 8 (reduces n -> n-2 <= 6).
    let try_bound = |bound: &[usize]| -> Option<(
        Vec<Signal>,
        u16,
        u16,
        Vec<Signal>,
        u16,
        u16,
        Vec<Signal>,
        u16,
        u16,
    )> {
        let b_len = bound.len();
        let f_len = n - b_len;
        if f_len + 1 > 6 {
            return None;
        }
        let g_lvl = bound
            .iter()
            .map(|&v| var_levels[v])
            .max()
            .unwrap_or(0)
            .saturating_add(1);
        if g_lvl >= max_level {
            return None;
        }
        let mut free = [0usize; 5];
        let mut fi = 0usize;
        for v in 0..n {
            if !bound.contains(&v) {
                free[fi] = v;
                fi += 1;
            }
        }
        let col_mask = if b_len >= 4 {
            u16::MAX
        } else {
            (1u16 << (1usize << b_len)) - 1
        };
        let mut g_col: Option<u16> = None;
        let mut h_tt6 = 0u64;
        for fy in 0..(1usize << f_len) {
            let mut base = 0usize;
            for (bit, &fv) in free.iter().enumerate().take(f_len) {
                if ((fy >> bit) & 1) != 0 {
                    base |= 1 << fv;
                }
            }
            let mut col = 0u16;
            for bm in 0..(1usize << b_len) {
                let mut m = base;
                for (bit, &bv) in bound.iter().enumerate() {
                    if ((bm >> bit) & 1) != 0 {
                        m |= 1 << bv;
                    }
                }
                if get_bit9(f_tt, m) {
                    col |= 1u16 << bm;
                }
            }
            let (h0, h1) = if col == 0 {
                (false, false)
            } else if col == col_mask {
                (true, true)
            } else {
                let g = *g_col.get_or_insert(col);
                if col == g {
                    (false, true)
                } else if col == (g ^ col_mask) {
                    (true, false)
                } else {
                    return None;
                }
            };
            if h0 {
                h_tt6 |= 1u64 << (fy << 1);
            }
            if h1 {
                h_tt6 |= 1u64 << ((fy << 1) | 1);
            }
        }
        let g_raw_in: Vec<Signal> = bound.iter().map(|&v| vars[v]).collect();
        let (g_in, g_red_tt) = reduce_lut4_inputs(&g_raw_in, g_col.unwrap_or(0));
        let mut h_vars = Vec::with_capacity(f_len + 1);
        let mut h_lvls = Vec::with_capacity(f_len + 1);
        h_vars.push(g_out_sig);
        h_lvls.push(g_lvl);
        for &fv in free.iter().take(f_len) {
            h_vars.push(vars[fv]);
            h_lvls.push(var_levels[fv]);
        }
        // Expand h_tt6 to full 64 bits so `ashenhurst_decompose_2lut` sees valid bits.
        let mut k = h_vars.len();
        while k < 6 {
            h_tt6 |= h_tt6 << (1 << k);
            k += 1;
        }
        let (h1_in, h1_tt, h2_free, h2_tt, h1_lvl, h2_lvl) =
            ashenhurst_decompose_2lut(h_tt6, &h_vars, &h_lvls, max_level)?;
        Some((
            g_in, g_red_tt, g_lvl, h1_in, h1_tt, h1_lvl, h2_free, h2_tt, h2_lvl,
        ))
    };

    for b0 in 0..n {
        for b1 in (b0 + 1)..n {
            for b2 in (b1 + 1)..n {
                for b3 in (b2 + 1)..n {
                    if let Some(res) = try_bound(&[b0, b1, b2, b3]) {
                        return Some(res);
                    }
                }
            }
        }
    }
    if n <= 8 {
        for b0 in 0..n {
            for b1 in (b0 + 1)..n {
                for b2 in (b1 + 1)..n {
                    if let Some(res) = try_bound(&[b0, b1, b2]) {
                        return Some(res);
                    }
                }
            }
        }
    }
    None
}

/// Shannon 3-LUT decomposition for a `5..=9`-variable function:
/// find a select variable `s` such that both `f|s=0` and `f|s=1` depend on
/// `<= 4` variables, yielding `c1 = f|s=0`, `c2 = f|s=1`, `top = s ? c2 : c1`.
/// On Gowin, `match_mux2_lut` subsequently folds `top` into a hard `MUX2_LUT5` (2 LUT4s).
#[allow(clippy::type_complexity)]
fn shannon_decompose_3lut_9var(
    f_tt: &Tt9,
    vars: &[Signal],
    var_levels: &[u16],
    max_level: u16,
) -> Option<(Vec<Signal>, u16, u16, Vec<Signal>, u16, u16, Signal, u16)> {
    let n = vars.len();
    if !(5..=9).contains(&n) {
        return None;
    }
    let total = 1usize << n;
    for s in 0..n {
        let s_bit = 1usize << s;
        let mut e0 = [0usize; 4];
        let mut n0 = 0usize;
        let mut ok0 = true;
        for v in 0..n {
            if v == s {
                continue;
            }
            let step = 1usize << v;
            let mut dep = false;
            for m in 0..total {
                if (m & s_bit) == 0
                    && (m & step) == 0
                    && get_bit9(f_tt, m) != get_bit9(f_tt, m | step)
                {
                    dep = true;
                    break;
                }
            }
            if dep {
                if n0 >= 4 {
                    ok0 = false;
                    break;
                }
                e0[n0] = v;
                n0 += 1;
            }
        }
        if !ok0 {
            continue;
        }
        let mut e1 = [0usize; 4];
        let mut n1 = 0usize;
        let mut ok1 = true;
        for v in 0..n {
            if v == s {
                continue;
            }
            let step = 1usize << v;
            let mut dep = false;
            for m in 0..total {
                if (m & s_bit) != 0
                    && (m & step) == 0
                    && get_bit9(f_tt, m) != get_bit9(f_tt, m | step)
                {
                    dep = true;
                    break;
                }
            }
            if dep {
                if n1 >= 4 {
                    ok1 = false;
                    break;
                }
                e1[n1] = v;
                n1 += 1;
            }
        }
        if !ok1 {
            continue;
        }
        let l0_lvl = e0[..n0]
            .iter()
            .map(|&v| var_levels[v])
            .max()
            .unwrap_or(0)
            .saturating_add(1);
        let l1_lvl = e1[..n1]
            .iter()
            .map(|&v| var_levels[v])
            .max()
            .unwrap_or(0)
            .saturating_add(1);
        let top_lvl = l0_lvl.max(l1_lvl).max(var_levels[s]).saturating_add(1);
        if top_lvl > max_level {
            continue;
        }
        let mut t0 = 0u16;
        for r in 0..(1usize << n0) {
            let mut m = 0usize;
            for (bit, &v) in e0[..n0].iter().enumerate() {
                if ((r >> bit) & 1) != 0 {
                    m |= 1 << v;
                }
            }
            if get_bit9(f_tt, m) {
                t0 |= 1u16 << r;
            }
        }
        let mut t1 = 0u16;
        for r in 0..(1usize << n1) {
            let mut m = s_bit;
            for (bit, &v) in e1[..n1].iter().enumerate() {
                if ((r >> bit) & 1) != 0 {
                    m |= 1 << v;
                }
            }
            if get_bit9(f_tt, m) {
                t1 |= 1u16 << r;
            }
        }
        let s0: Vec<Signal> = e0[..n0].iter().map(|&v| vars[v]).collect();
        let s1: Vec<Signal> = e1[..n1].iter().map(|&v| vars[v]).collect();
        return Some((s0, t0, l0_lvl, s1, t1, l1_lvl, vars[s], top_lvl));
    }
    None
}

fn is_mux5_data_net(nl: &Netlist, lib: &TechLibrary, dead: &FxHashSet<CellId>, net: NetId) -> bool {
    nl.nets[net].users.iter().any(|u| {
        if dead.contains(&u.cell) || !matches!(nl.interner.resolve(u.port), "I0" | "I1") {
            return false;
        }
        lib.wide_mux
            .is_hard_mux(nl.interner.resolve(nl.cells[u.cell].kind))
    })
}

/// Collapse 2-LUT pairs, perform exact local 1/2-divisor resubstitution,
/// re-decompose 3-LUT MFFCs into 2 LUTs via Ashenhurst-Curtis decomposition,
/// and merge exact duplicate LUTs. Returns total LUTs eliminated.
pub fn pack_luts(nl: &mut Netlist, lib: &TechLibrary) -> usize {
    pack_luts_with_protected(nl, lib, &[])
}

/// Same as [`pack_luts`], while leaving every cell whose `hier_name` is in
/// `protected_instances` (in addition to `keep`-attributed cells) untouched.
pub fn pack_luts_with_protected(
    nl: &mut Netlist,
    lib: &TechLibrary,
    protected_instances: &[String],
) -> usize {
    let protected_names: FxHashSet<&str> = protected_instances.iter().map(String::as_str).collect();
    let is_protected = |nl: &Netlist, cid: CellId| -> bool {
        let cell = &nl.cells[cid];
        is_keep_attr(cell) || protected_names.contains(cell.hier_name.as_str())
    };
    let top_nets = top_port_nets(nl);
    let mut dead: FxHashSet<CellId> = FxHashSet::default();
    let mut total_removed = 0usize;
    let mut dirty_odc = vec![true; nl.cells.len()];

    for round in 0..6 {
        let mut round_removed = 0usize;
        let mut next_dirty = vec![false; nl.cells.len()];
        let mark_neighborhood = |nl: &Netlist,
                                 dead: &FxHashSet<CellId>,
                                 dirty: &mut [bool],
                                 cid: CellId,
                                 out_net: NetId| {
            if let Some(slot) = dirty.get_mut(cid.0 as usize) {
                *slot = true;
            }
            for u in &nl.nets[out_net].users {
                if !dead.contains(&u.cell)
                    && let Some(slot) = dirty.get_mut(u.cell.0 as usize)
                {
                    *slot = true;
                }
            }
            for p in &nl.cells[cid].ports {
                if p.dir == PortDir::Input
                    && let Signal::Net(in_n) = p.signal
                    && let Some(drv) = &nl.nets[in_n].driver
                    && !dead.contains(&drv.cell)
                    && let Some(slot) = dirty.get_mut(drv.cell.0 as usize)
                {
                    *slot = true;
                }
            }
        };

        // 1. Exact LUT CSE.
        let mut seen: FxHashMap<(&'static str, Vec<u64>, u16), NetId> = FxHashMap::default();
        let cell_count = nl.cells.len();
        for ci in 0..cell_count {
            let cid = CellId(ci as u32);
            if dead.contains(&cid) || is_protected(nl, cid) {
                continue;
            }
            let Ok(Some((spec_idx, gate))) = parse_lut4(nl, &nl.cells[cid], lib) else {
                continue;
            };
            if top_nets.contains(&gate.output)
                || has_inout_user(nl, &dead, gate.output)
                || is_mux5_data_net(nl, lib, &dead, gate.output)
            {
                continue;
            }
            let family = lib.luts[spec_idx].family;
            let Some(key) = canonical_lut_key(family, &gate.inputs, gate.table) else {
                continue;
            };
            if let Some(&rep_net) = seen.get(&key) {
                if rep_net == gate.output {
                    continue;
                }
                let users = std::mem::take(&mut nl.nets[gate.output].users);
                for u in users {
                    if dead.contains(&u.cell) {
                        continue;
                    }
                    for p in &mut nl.cells[u.cell].ports {
                        if p.dir == PortDir::Input
                            && p.port == u.port
                            && p.signal == Signal::Net(gate.output)
                        {
                            p.signal = Signal::Net(rep_net);
                        }
                    }
                    nl.nets[rep_net].users.push(u);
                }
                nl.nets[gate.output].driver = None;
                for p in &nl.cells[cid].ports {
                    if p.dir == PortDir::Input
                        && let Signal::Net(in_n) = p.signal
                    {
                        nl.nets[in_n].users.retain(|u| u.cell != cid);
                    }
                }
                dead.insert(cid);
                round_removed += 1;
            } else {
                seen.insert(key, gate.output);
            }
        }

        // 2. Exact 2-LUT collapsing (fanout 1..=2, combined support <= 6,
        //    essential composed support <= 4).
        for ci in 0..cell_count {
            let child_id = CellId(ci as u32);
            if dead.contains(&child_id) || is_protected(nl, child_id) {
                continue;
            }
            let Ok(Some((child_spec, child_gate))) = parse_lut4(nl, &nl.cells[child_id], lib)
            else {
                continue;
            };
            let child_out = child_gate.output;
            if top_nets.contains(&child_out) {
                continue;
            }
            let users: Vec<CellId> = nl.nets[child_out]
                .users
                .iter()
                .map(|u| u.cell)
                .filter(|c| !dead.contains(c))
                .collect();
            let max_fo = if child_gate.inputs.len() <= 1 {
                MAX_COLLAPSE_FANOUT_LUT1
            } else {
                MAX_COLLAPSE_FANOUT
            };
            if users.is_empty() || users.len() > max_fo {
                continue;
            }
            // Deduplicate parent cell IDs (a parent might reference `child_out` on 2 pins).
            let mut parents: Vec<CellId> = users;
            parents.sort_unstable();
            parents.dedup();
            if parents.contains(&child_id) {
                continue;
            }

            let child_fam = lib.luts[child_spec].family;
            let mut plans: Vec<(CellId, &str, NetId, Vec<Signal>, u16)> =
                Vec::with_capacity(parents.len());
            let mut all_fit = true;

            for &par_id in &parents {
                if is_protected(nl, par_id) {
                    all_fit = false;
                    break;
                }
                let Ok(Some((par_spec, par_gate))) = parse_lut4(nl, &nl.cells[par_id], lib) else {
                    all_fit = false;
                    break;
                };
                if lib.luts[par_spec].family != child_fam {
                    all_fit = false;
                    break;
                }

                // Collect combined variable list (excluding `child_out`).
                let mut vars: Vec<Signal> = Vec::with_capacity(MAX_COMPOSE_VARS);
                let mut overflow = false;
                for &sig in par_gate
                    .inputs
                    .iter()
                    .filter(|&&s| s != Signal::Net(child_out))
                    .chain(child_gate.inputs.iter())
                {
                    if matches!(sig, Signal::Const(ConstBit::Zero | ConstBit::One)) {
                        continue;
                    }
                    if matches!(sig, Signal::Const(_)) {
                        overflow = true;
                        break;
                    }
                    if !vars.contains(&sig) {
                        if vars.len() >= MAX_COMPOSE_VARS {
                            overflow = true;
                            break;
                        }
                        vars.push(sig);
                    }
                }
                if overflow {
                    all_fit = false;
                    break;
                }

                let sig_tt = |s: Signal| -> u64 {
                    match s {
                        Signal::Const(ConstBit::Zero) => 0,
                        Signal::Const(ConstBit::One) => u64::MAX,
                        _ => {
                            let idx = vars.iter().position(|&v| v == s).unwrap();
                            VAR_TT_6[idx]
                        }
                    }
                };
                let child_in_tts: Vec<u64> = child_gate.inputs.iter().map(|&s| sig_tt(s)).collect();
                let child_tt6 =
                    eval_lut_on_6vars(child_gate.table, child_gate.inputs.len(), &child_in_tts);

                let par_in_tts: Vec<u64> = par_gate
                    .inputs
                    .iter()
                    .map(|&s| {
                        if s == Signal::Net(child_out) {
                            child_tt6
                        } else {
                            sig_tt(s)
                        }
                    })
                    .collect();
                let composed_tt6 =
                    eval_lut_on_6vars(par_gate.table, par_gate.inputs.len(), &par_in_tts);

                let Some((red_vars, red_tt)) = extract_lut4_from_6var(composed_tt6, &vars) else {
                    all_fit = false;
                    break;
                };
                plans.push((
                    par_id,
                    lib.luts[par_spec].family,
                    par_gate.output,
                    red_vars,
                    red_tt,
                ));
            }

            if !all_fit {
                continue;
            }

            // Apply all parent rewrites and remove `child_id`.
            let mut ok = true;
            for (par_id, fam, par_out, red_vars, red_tt) in plans {
                if !rewrite_lut_cell(nl, lib, par_id, fam, par_out, &red_vars, red_tt) {
                    ok = false;
                    break;
                }
            }
            if ok && nl.nets[child_out].users.is_empty() {
                kill_lut_cell(nl, &mut dead, child_id, child_out);
                round_removed += 1;
            }
        }

        // Compute LUT levels once per round for depth-safe resub & 3->2 packing.
        let (mut levels, mut req_levels) = compute_lut_levels(nl, lib, &dead);

        // 3. Exact local 1/2-divisor Boolean resubstitution: eliminate a fanout-1
        //    child LUT by replacing it with 1 or 2 existing strictly shallower
        //    divisor LUTs over the same <= 6 combined support variables.
        for ci in 0..cell_count {
            let child_id = CellId(ci as u32);
            if dead.contains(&child_id) || is_protected(nl, child_id) {
                continue;
            }
            let Ok(Some((child_spec, child_gate))) = parse_lut4(nl, &nl.cells[child_id], lib)
            else {
                continue;
            };
            let child_out = child_gate.output;
            if top_nets.contains(&child_out) {
                continue;
            }
            let mut parents: Vec<CellId> = nl.nets[child_out]
                .users
                .iter()
                .map(|u| u.cell)
                .filter(|c| !dead.contains(c))
                .collect();
            parents.sort_unstable();
            parents.dedup();
            if parents.len() != 1 {
                continue;
            }
            let par_id = parents[0];
            if par_id == child_id || is_protected(nl, par_id) {
                continue;
            }
            let Ok(Some((par_spec, par_gate))) = parse_lut4(nl, &nl.cells[par_id], lib) else {
                continue;
            };
            if lib.luts[par_spec].family != lib.luts[child_spec].family {
                continue;
            }
            let par_out = par_gate.output;
            let par_lvl = levels[par_out.0 as usize];
            let par_req = req_levels[par_out.0 as usize].min(par_lvl.saturating_add(1));
            if par_lvl <= 1 {
                continue;
            }

            let mut vars: Vec<Signal> = Vec::with_capacity(MAX_COMPOSE_VARS);
            let mut overflow = false;
            for &sig in par_gate
                .inputs
                .iter()
                .filter(|&&s| s != Signal::Net(child_out))
                .chain(child_gate.inputs.iter())
            {
                if matches!(sig, Signal::Const(ConstBit::Zero | ConstBit::One)) {
                    continue;
                }
                if matches!(sig, Signal::Const(_)) {
                    overflow = true;
                    break;
                }
                if !vars.contains(&sig) {
                    if vars.len() >= MAX_COMPOSE_VARS {
                        overflow = true;
                        break;
                    }
                    vars.push(sig);
                }
            }
            if overflow || vars.len() < 5 {
                continue;
            }

            let sig_tt = |s: Signal| -> u64 {
                match s {
                    Signal::Const(ConstBit::Zero) => 0,
                    Signal::Const(ConstBit::One) => u64::MAX,
                    _ => {
                        let idx = vars.iter().position(|&v| v == s).unwrap();
                        VAR_TT_6[idx]
                    }
                }
            };
            let child_in_tts: Vec<u64> = child_gate.inputs.iter().map(|&s| sig_tt(s)).collect();
            let child_tt6 =
                eval_lut_on_6vars(child_gate.table, child_gate.inputs.len(), &child_in_tts);
            let par_in_tts: Vec<u64> = par_gate
                .inputs
                .iter()
                .map(|&s| {
                    if s == Signal::Net(child_out) {
                        child_tt6
                    } else {
                        sig_tt(s)
                    }
                })
                .collect();
            let composed_tt6 =
                eval_lut_on_6vars(par_gate.table, par_gate.inputs.len(), &par_in_tts);

            // Collect strictly shallower divisor LUTs whose inputs are all in `vars`.
            let mut seen_divs: FxHashSet<CellId> = FxHashSet::default();
            let mut divisors: Vec<(Signal, u64, u16)> = Vec::new();
            'collect: for &vsig in &vars {
                let Signal::Net(vn) = vsig else {
                    continue;
                };
                if nl.nets[vn].users.len() > MAX_DIVISOR_SCAN_FANOUT {
                    continue;
                }
                for u in &nl.nets[vn].users {
                    let did = u.cell;
                    if did == par_id
                        || did == child_id
                        || dead.contains(&did)
                        || !seen_divs.insert(did)
                    {
                        continue;
                    }
                    let Ok(Some((_, dgate))) = parse_lut4(nl, &nl.cells[did], lib) else {
                        continue;
                    };
                    if dgate.output == par_out || dgate.output == child_out {
                        continue;
                    }
                    let dlvl = levels[dgate.output.0 as usize];
                    if dlvl >= par_req {
                        continue;
                    }
                    let mut all_in_vars = true;
                    let mut d_in_tts = Vec::with_capacity(dgate.inputs.len());
                    for &dsig in &dgate.inputs {
                        match dsig {
                            Signal::Const(ConstBit::Zero) => d_in_tts.push(0),
                            Signal::Const(ConstBit::One) => d_in_tts.push(u64::MAX),
                            _ => {
                                if let Some(idx) = vars.iter().position(|&v| v == dsig) {
                                    d_in_tts.push(VAR_TT_6[idx]);
                                } else {
                                    all_in_vars = false;
                                    break;
                                }
                            }
                        }
                    }
                    if !all_in_vars {
                        continue;
                    }
                    let d_tt6 = eval_lut_on_6vars(dgate.table, dgate.inputs.len(), &d_in_tts);
                    if d_tt6 == 0 || d_tt6 == u64::MAX {
                        continue;
                    }
                    divisors.push((Signal::Net(dgate.output), d_tt6, dlvl));
                    if divisors.len() >= MAX_LOCAL_DIVISORS {
                        break 'collect;
                    }
                }
            }
            if divisors.is_empty() {
                continue;
            }

            let nv = vars.len();
            let mut found: Option<(Vec<Signal>, u16)> = None;

            // 3a. 1-divisor + up to 3 variables from `vars`.
            'resub1: for &(dsig, dtt, _) in &divisors {
                for i in 0..nv {
                    for j in (i + 1)..nv {
                        for k in (j + 1)..nv {
                            if let Some(tt) = fit_lut4_over_tts(
                                composed_tt6,
                                nv,
                                &[dtt, VAR_TT_6[i], VAR_TT_6[j], VAR_TT_6[k]],
                            ) {
                                let (rin, rtt) =
                                    reduce_lut4_inputs(&[dsig, vars[i], vars[j], vars[k]], tt);
                                found = Some((rin, rtt));
                                break 'resub1;
                            }
                        }
                    }
                }
            }

            // 3b. 2-divisors + up to 2 variables from `vars`.
            if found.is_none() && divisors.len() >= 2 {
                let lim = divisors.len().min(MAX_PAIR_DIVISORS);
                'resub2: for a in 0..lim {
                    for b in (a + 1)..lim {
                        for i in 0..nv {
                            for j in (i + 1)..nv {
                                if let Some(tt) = fit_lut4_over_tts(
                                    composed_tt6,
                                    nv,
                                    &[divisors[a].1, divisors[b].1, VAR_TT_6[i], VAR_TT_6[j]],
                                ) {
                                    let (rin, rtt) = reduce_lut4_inputs(
                                        &[divisors[a].0, divisors[b].0, vars[i], vars[j]],
                                        tt,
                                    );
                                    found = Some((rin, rtt));
                                    break 'resub2;
                                }
                            }
                        }
                    }
                }
            }

            if let Some((new_in, new_tt)) = found
                && rewrite_lut_cell(
                    nl,
                    lib,
                    par_id,
                    lib.luts[par_spec].family,
                    par_out,
                    &new_in,
                    new_tt,
                )
                && nl.nets[child_out].users.is_empty()
            {
                let new_lvl = new_in
                    .iter()
                    .filter_map(|s| match *s {
                        Signal::Net(n) => Some(levels[n.0 as usize]),
                        _ => None,
                    })
                    .max()
                    .unwrap_or(0)
                    .saturating_add(1);
                levels[par_out.0 as usize] = new_lvl;
                kill_lut_cell(nl, &mut dead, child_id, child_out);
                round_removed += 1;
            }
        }

        // 4. Exact 3-LUT -> 2-LUT (or 1-LUT) Ashenhurst-Curtis MFFC decomposition.
        for ci in 0..cell_count {
            let par_id = CellId(ci as u32);
            if dead.contains(&par_id) || is_protected(nl, par_id) {
                continue;
            }
            let Ok(Some((par_spec, par_gate))) = parse_lut4(nl, &nl.cells[par_id], lib) else {
                continue;
            };
            let par_fam = lib.luts[par_spec].family;
            let par_out = par_gate.output;
            let par_lvl = levels[par_out.0 as usize];
            let par_req = req_levels[par_out.0 as usize].min(par_lvl.saturating_add(1));

            // Helper: check if `net` is driven by a live non-keep same-family LUT
            // whose only live users are within `allowed_users` and not a top port.
            let mffc_child = |nl: &Netlist,
                              dead: &FxHashSet<CellId>,
                              net: NetId,
                              allowed_users: &[CellId]|
             -> Option<(CellId, crate::cone::Gate4)> {
                if top_nets.contains(&net) {
                    return None;
                }
                let drv = nl.nets[net].driver.as_ref()?;
                let cid = drv.cell;
                if dead.contains(&cid) || allowed_users.contains(&cid) || is_protected(nl, cid) {
                    return None;
                }
                let Ok(Some((cspec, cgate))) = parse_lut4(nl, &nl.cells[cid], lib) else {
                    return None;
                };
                if lib.luts[cspec].family != par_fam {
                    return None;
                }
                if nl.nets[net]
                    .users
                    .iter()
                    .filter(|u| !dead.contains(&u.cell))
                    .any(|u| !allowed_users.contains(&u.cell))
                {
                    return None;
                }
                Some((cid, cgate))
            };

            // Collect direct MFFC children of `par_id`.
            let mut direct_children: Vec<(CellId, crate::cone::Gate4)> = Vec::new();
            for &sig in &par_gate.inputs {
                if let Signal::Net(nid) = sig
                    && let Some((cid, cgate)) = mffc_child(nl, &dead, nid, &[par_id])
                    && !direct_children.iter().any(|(id, _)| *id == cid)
                {
                    direct_children.push((cid, cgate));
                }
            }

            // Build candidate 3-LUT MFFCs: `(c1_id, c1_gate, c2_id, c2_gate, is_chain)`.
            let mut candidates: Vec<(
                CellId,
                crate::cone::Gate4,
                CellId,
                crate::cone::Gate4,
                bool,
            )> = Vec::new();
            // Shape A: tree `par(c1, c2)`.
            for a in 0..direct_children.len() {
                for b in (a + 1)..direct_children.len() {
                    let (c1_id, ref c1_gate) = direct_children[a];
                    let (c2_id, ref c2_gate) = direct_children[b];
                    if c1_gate.inputs.contains(&Signal::Net(c2_gate.output))
                        || c2_gate.inputs.contains(&Signal::Net(c1_gate.output))
                    {
                        continue;
                    }
                    candidates.push((c1_id, c1_gate.clone(), c2_id, c2_gate.clone(), false));
                }
            }
            // Shape B: chain `par -> c1 -> c2` (c2 may also feed par).
            for (c1_id, c1_gate) in &direct_children {
                for &sig in &c1_gate.inputs {
                    if let Signal::Net(nid) = sig
                        && let Some((c2_id, c2_gate)) =
                            mffc_child(nl, &dead, nid, &[*c1_id, par_id])
                    {
                        candidates.push((*c1_id, c1_gate.clone(), c2_id, c2_gate, true));
                    }
                }
            }

            for (c1_id, c1_gate, c2_id, c2_gate, is_chain) in candidates {
                let c1_out = c1_gate.output;
                let c2_out = c2_gate.output;
                let mut vars: Vec<Signal> = Vec::with_capacity(7);
                let mut overflow = false;
                for &sig in par_gate
                    .inputs
                    .iter()
                    .chain(c1_gate.inputs.iter())
                    .chain(c2_gate.inputs.iter())
                {
                    if sig == Signal::Net(c1_out)
                        || sig == Signal::Net(c2_out)
                        || matches!(sig, Signal::Const(ConstBit::Zero | ConstBit::One))
                    {
                        continue;
                    }
                    if matches!(sig, Signal::Const(_)) {
                        overflow = true;
                        break;
                    }
                    if !vars.contains(&sig) {
                        if vars.len() >= 7 {
                            overflow = true;
                            break;
                        }
                        vars.push(sig);
                    }
                }
                if overflow {
                    continue;
                }

                if vars.len() == 7 {
                    let var_tts7: [u128; 7] = [
                        (VAR_TT_6[0] as u128) | ((VAR_TT_6[0] as u128) << 64),
                        (VAR_TT_6[1] as u128) | ((VAR_TT_6[1] as u128) << 64),
                        (VAR_TT_6[2] as u128) | ((VAR_TT_6[2] as u128) << 64),
                        (VAR_TT_6[3] as u128) | ((VAR_TT_6[3] as u128) << 64),
                        (VAR_TT_6[4] as u128) | ((VAR_TT_6[4] as u128) << 64),
                        (VAR_TT_6[5] as u128) | ((VAR_TT_6[5] as u128) << 64),
                        u128::MAX << 64,
                    ];
                    let sig_tt7 = |s: Signal| -> u128 {
                        match s {
                            Signal::Const(ConstBit::Zero) => 0,
                            Signal::Const(ConstBit::One) => u128::MAX,
                            _ => var_tts7[vars.iter().position(|&v| v == s).unwrap()],
                        }
                    };
                    let c2_in_tts: Vec<u128> = c2_gate.inputs.iter().map(|&s| sig_tt7(s)).collect();
                    let c2_tt7 = eval_lut_on_7vars(c2_gate.table, c2_gate.inputs.len(), &c2_in_tts);
                    let c1_in_tts: Vec<u128> = c1_gate
                        .inputs
                        .iter()
                        .map(|&s| {
                            if is_chain && s == Signal::Net(c2_out) {
                                c2_tt7
                            } else {
                                sig_tt7(s)
                            }
                        })
                        .collect();
                    let c1_tt7 = eval_lut_on_7vars(c1_gate.table, c1_gate.inputs.len(), &c1_in_tts);
                    let par_in_tts: Vec<u128> = par_gate
                        .inputs
                        .iter()
                        .map(|&s| {
                            if s == Signal::Net(c1_out) {
                                c1_tt7
                            } else if s == Signal::Net(c2_out) {
                                c2_tt7
                            } else {
                                sig_tt7(s)
                            }
                        })
                        .collect();
                    let f_tt7 =
                        eval_lut_on_7vars(par_gate.table, par_gate.inputs.len(), &par_in_tts);
                    let var_levels: Vec<u16> = vars
                        .iter()
                        .map(|s| match *s {
                            Signal::Net(n) => levels[n.0 as usize],
                            _ => 0,
                        })
                        .collect();
                    let Some((g_in, g_red_tt, free_sigs, h_tt, g_lvl, h_lvl)) =
                        ashenhurst_decompose_2lut_7var(f_tt7, &vars, &var_levels, par_req)
                    else {
                        continue;
                    };
                    let h_raw_in = [
                        Signal::Net(c1_out),
                        free_sigs[0],
                        free_sigs[1],
                        free_sigs[2],
                    ];
                    let (h_in, h_red_tt) = reduce_lut4_inputs(&h_raw_in, h_tt);
                    let max_arity = g_in.len().max(h_in.len()).max(1);
                    if !lib
                        .luts
                        .iter()
                        .any(|s| s.family == par_fam && s.arity >= max_arity)
                    {
                        continue;
                    }
                    if rewrite_lut_cell(nl, lib, c1_id, par_fam, c1_out, &g_in, g_red_tt)
                        && rewrite_lut_cell(nl, lib, par_id, par_fam, par_out, &h_in, h_red_tt)
                        && nl.nets[c2_out].users.iter().all(|u| dead.contains(&u.cell))
                    {
                        levels[c1_out.0 as usize] = g_lvl;
                        levels[par_out.0 as usize] = h_lvl;
                        kill_lut_cell(nl, &mut dead, c2_id, c2_out);
                        round_removed += 1;
                        break;
                    }
                    continue;
                }

                let sig_tt = |s: Signal| -> u64 {
                    match s {
                        Signal::Const(ConstBit::Zero) => 0,
                        Signal::Const(ConstBit::One) => u64::MAX,
                        _ => {
                            let idx = vars.iter().position(|&v| v == s).unwrap();
                            VAR_TT_6[idx]
                        }
                    }
                };
                let c2_in_tts: Vec<u64> = c2_gate.inputs.iter().map(|&s| sig_tt(s)).collect();
                let c2_tt6 = eval_lut_on_6vars(c2_gate.table, c2_gate.inputs.len(), &c2_in_tts);
                let c1_in_tts: Vec<u64> = c1_gate
                    .inputs
                    .iter()
                    .map(|&s| {
                        if is_chain && s == Signal::Net(c2_out) {
                            c2_tt6
                        } else {
                            sig_tt(s)
                        }
                    })
                    .collect();
                let c1_tt6 = eval_lut_on_6vars(c1_gate.table, c1_gate.inputs.len(), &c1_in_tts);
                let par_in_tts: Vec<u64> = par_gate
                    .inputs
                    .iter()
                    .map(|&s| {
                        if s == Signal::Net(c1_out) {
                            c1_tt6
                        } else if s == Signal::Net(c2_out) {
                            c2_tt6
                        } else {
                            sig_tt(s)
                        }
                    })
                    .collect();
                let f_tt6 = eval_lut_on_6vars(par_gate.table, par_gate.inputs.len(), &par_in_tts);

                // First check if the entire 3-LUT MFFC collapses into 1 LUT4!
                if let Some((red_vars, red_tt)) = extract_lut4_from_6var(f_tt6, &vars) {
                    if rewrite_lut_cell(nl, lib, par_id, par_fam, par_out, &red_vars, red_tt)
                        && nl.nets[c1_out].users.is_empty()
                    {
                        kill_lut_cell(nl, &mut dead, c1_id, c1_out);
                        round_removed += 1;
                        if nl.nets[c2_out].users.is_empty() {
                            kill_lut_cell(nl, &mut dead, c2_id, c2_out);
                            round_removed += 1;
                        }
                        let new_lvl = red_vars
                            .iter()
                            .filter_map(|s| match *s {
                                Signal::Net(n) => Some(levels[n.0 as usize]),
                                _ => None,
                            })
                            .max()
                            .unwrap_or(0)
                            .saturating_add(1);
                        levels[par_out.0 as usize] = new_lvl;
                        break;
                    }
                    continue;
                }

                let var_levels: Vec<u16> = vars
                    .iter()
                    .map(|s| match *s {
                        Signal::Net(n) => levels[n.0 as usize],
                        _ => 0,
                    })
                    .collect();
                let Some((g_in, g_red_tt, free_sigs, h_tt, g_lvl, h_lvl)) =
                    ashenhurst_decompose_2lut(f_tt6, &vars, &var_levels, par_req)
                else {
                    continue;
                };

                let h_raw_in = [
                    Signal::Net(c1_out),
                    free_sigs[0],
                    free_sigs[1],
                    free_sigs[2],
                ];
                let (h_in, h_red_tt) = reduce_lut4_inputs(&h_raw_in, h_tt);
                let max_arity = g_in.len().max(h_in.len()).max(1);
                if !lib
                    .luts
                    .iter()
                    .any(|s| s.family == par_fam && s.arity >= max_arity)
                {
                    continue;
                }

                if rewrite_lut_cell(nl, lib, c1_id, par_fam, c1_out, &g_in, g_red_tt)
                    && rewrite_lut_cell(nl, lib, par_id, par_fam, par_out, &h_in, h_red_tt)
                    && nl.nets[c2_out].users.iter().all(|u| dead.contains(&u.cell))
                {
                    levels[c1_out.0 as usize] = g_lvl;
                    levels[par_out.0 as usize] = h_lvl;
                    kill_lut_cell(nl, &mut dead, c2_id, c2_out);
                    round_removed += 1;
                    break;
                }
            }
        }

        // Refresh levels/req before 4b so any depth increase in steps 3/4 cannot
        // leave stale level bounds for cycle/slack checks.
        if round_removed > 0 {
            (levels, req_levels) = compute_lut_levels(nl, lib, &dead);
        }

        // 4b. 4..=6-LUT MFFC -> 1/2/3-LUT Ashenhurst-Curtis packing (`lutpack`).
        for ci in 0..cell_count {
            let par_id = CellId(ci as u32);
            if dead.contains(&par_id) || is_protected(nl, par_id) {
                continue;
            }
            let Ok(Some((par_spec, par_gate))) = parse_lut4(nl, &nl.cells[par_id], lib) else {
                continue;
            };
            let par_fam = lib.luts[par_spec].family;
            let par_out = par_gate.output;
            let par_lvl = levels[par_out.0 as usize];
            let par_req = req_levels[par_out.0 as usize].min(par_lvl.saturating_add(1));
            if !lib.luts.iter().any(|s| s.family == par_fam && s.arity >= 4) {
                continue;
            }

            let mut cone: Vec<(CellId, crate::cone::Gate4)> = vec![(par_id, par_gate)];
            let mut cone_set: FxHashSet<CellId> = FxHashSet::default();
            cone_set.insert(par_id);
            let mut leaves: Vec<Signal> = Vec::with_capacity(9);
            let mut has_bad_const = false;
            for &sig in &cone[0].1.inputs {
                match sig {
                    Signal::Const(ConstBit::Zero | ConstBit::One) => {}
                    Signal::Const(_) => {
                        has_bad_const = true;
                        break;
                    }
                    Signal::Net(_) => {
                        if !leaves.contains(&sig) {
                            leaves.push(sig);
                        }
                    }
                }
            }
            if has_bad_const {
                continue;
            }

            type MffcSnapshot = (Vec<(CellId, crate::cone::Gate4)>, Vec<Signal>);
            let mut snapshots: Vec<MffcSnapshot> = Vec::new();
            while cone.len() < 6 {
                let mut best: Option<(isize, usize, CellId, crate::cone::Gate4, Vec<Signal>)> =
                    None;
                for (li, &sig) in leaves.iter().enumerate() {
                    let Signal::Net(nid) = sig else { continue };
                    if top_nets.contains(&nid)
                        || has_inout_user(nl, &dead, nid)
                        || is_mux5_data_net(nl, lib, &dead, nid)
                    {
                        continue;
                    }
                    let Some(drv) = nl.nets[nid].driver.as_ref() else {
                        continue;
                    };
                    let dc = drv.cell;
                    if dead.contains(&dc) || cone_set.contains(&dc) || is_protected(nl, dc) {
                        continue;
                    }
                    if nl.nets[nid]
                        .users
                        .iter()
                        .filter(|u| !dead.contains(&u.cell))
                        .any(|u| !cone_set.contains(&u.cell))
                    {
                        continue;
                    }
                    let Ok(Some((dspec, dgate))) = parse_lut4(nl, &nl.cells[dc], lib) else {
                        continue;
                    };
                    if lib.luts[dspec].family != par_fam {
                        continue;
                    }
                    let mut new_sigs: Vec<Signal> = Vec::with_capacity(4);
                    let mut bad = false;
                    for &inp in &dgate.inputs {
                        match inp {
                            Signal::Const(ConstBit::Zero | ConstBit::One) => {}
                            Signal::Const(_) => {
                                bad = true;
                                break;
                            }
                            Signal::Net(_) => {
                                if !leaves.contains(&inp) && !new_sigs.contains(&inp) {
                                    new_sigs.push(inp);
                                }
                            }
                        }
                    }
                    if bad || leaves.len() - 1 + new_sigs.len() > 9 {
                        continue;
                    }
                    let delta = new_sigs.len() as isize - 1;
                    if best.as_ref().is_none_or(|b| (delta, dc) < (b.0, b.2)) {
                        best = Some((delta, li, dc, dgate, new_sigs));
                    }
                }
                let Some((_, li, dc, dgate, new_sigs)) = best else {
                    break;
                };
                leaves.remove(li);
                leaves.extend(new_sigs);
                cone_set.insert(dc);
                cone.push((dc, dgate));
                if cone.len() >= 4 && leaves.len() <= 9 {
                    snapshots.push((cone.clone(), leaves.clone()));
                }
            }

            if snapshots.is_empty() {
                continue;
            }

            // Try largest MFFC (6 -> 5 -> 4) first so maximum LUT reduction wins,
            // falling back to smaller sub-MFFCs if an extra child poisoned the cone.
            for (cone, leaves) in snapshots.into_iter().rev() {
                // Evaluate the MFFC cone in topological order on `Tt9`.
                let words = (1usize << leaves.len()).div_ceil(64);
                let mut sig_tt: FxHashMap<Signal, Tt9> = FxHashMap::default();
                sig_tt.insert(Signal::Const(ConstBit::Zero), [0u64; 8]);
                sig_tt.insert(Signal::Const(ConstBit::One), [u64::MAX; 8]);
                for (i, &s) in leaves.iter().enumerate() {
                    sig_tt.insert(s, var_tt9(i));
                }
                for _ in 0..cone.len() {
                    let mut progress = false;
                    for (_, g) in &cone {
                        let out_sig = Signal::Net(g.output);
                        if sig_tt.contains_key(&out_sig) {
                            continue;
                        }
                        if g.inputs.iter().all(|s| sig_tt.contains_key(s)) {
                            let mut ins = [[0u64; 8]; 4];
                            for (k, s) in g.inputs.iter().enumerate() {
                                ins[k] = sig_tt[s];
                            }
                            let tt = eval_lut_on_9vars(
                                g.table,
                                g.inputs.len(),
                                &ins[..g.inputs.len()],
                                words,
                            );
                            sig_tt.insert(out_sig, tt);
                            progress = true;
                        }
                    }
                    if !progress {
                        break;
                    }
                }
                let Some(&raw_tt) = sig_tt.get(&Signal::Net(par_out)) else {
                    continue;
                };
                let (ess_vars, ess_tt) = reduce_9var_tt(&raw_tt, &leaves);
                let n_ess = ess_vars.len();
                let ess_lvls: Vec<u16> = ess_vars
                    .iter()
                    .map(|s| match *s {
                        Signal::Net(n) => levels[n.0 as usize],
                        _ => 0,
                    })
                    .collect();

                // Case 1: entire 4..=6-LUT MFFC collapses into 1 LUT4!
                if n_ess <= 4 {
                    let tt4 = (ess_tt[0] as u16) & (crate::truth_mask(n_ess) as u16);
                    let new_lvl = ess_lvls
                        .iter()
                        .copied()
                        .max()
                        .unwrap_or(0)
                        .saturating_add(1);
                    if new_lvl <= par_req
                        && rewrite_lut_cell(nl, lib, par_id, par_fam, par_out, &ess_vars, tt4)
                    {
                        levels[par_out.0 as usize] = new_lvl;
                        for &(cid, ref g) in cone.iter().skip(1) {
                            kill_lut_cell(nl, &mut dead, cid, g.output);
                            round_removed += 1;
                        }
                        break;
                    }
                }

                // Case 2: collapses into 2 LUT4s (5..=7 essential vars).
                if (5..=7).contains(&n_ess) {
                    let decomp2 = if n_ess == 7 {
                        let tt7 = (ess_tt[0] as u128) | ((ess_tt[1] as u128) << 64);
                        ashenhurst_decompose_2lut_7var(tt7, &ess_vars, &ess_lvls, par_req)
                    } else {
                        let mut tt6 = ess_tt[0];
                        if n_ess == 5 {
                            tt6 = (tt6 & 0xFFFF_FFFF) | ((tt6 & 0xFFFF_FFFF) << 32);
                        }
                        ashenhurst_decompose_2lut(tt6, &ess_vars, &ess_lvls, par_req)
                    };
                    if let Some((g_in, g_tt, free_sigs, h_tt, g_lvl, h_lvl)) = decomp2 {
                        let (c1_id, ref c1_gate) = cone[1];
                        let c1_out = c1_gate.output;
                        let h_raw_in = [
                            Signal::Net(c1_out),
                            free_sigs[0],
                            free_sigs[1],
                            free_sigs[2],
                        ];
                        let (h_in, h_red_tt) = reduce_lut4_inputs(&h_raw_in, h_tt);
                        if rewrite_lut_cell(nl, lib, c1_id, par_fam, c1_out, &g_in, g_tt)
                            && rewrite_lut_cell(nl, lib, par_id, par_fam, par_out, &h_in, h_red_tt)
                        {
                            levels[c1_out.0 as usize] = g_lvl;
                            levels[par_out.0 as usize] = h_lvl;
                            for &(cid, ref g) in cone.iter().skip(2) {
                                kill_lut_cell(nl, &mut dead, cid, g.output);
                                round_removed += 1;
                            }
                            break;
                        }
                    }
                }

                // Case 3: collapses into 3 LUT4s (5..=9 essential vars) via
                // Ashenhurst-Curtis or Shannon (`MUX2_LUT5`-friendly) decomposition.
                if (5..=9).contains(&n_ess) {
                    let (c1_id, ref c1_gate) = cone[1];
                    let (c2_id, ref c2_gate) = cone[2];
                    let c1_out = c1_gate.output;
                    let c2_out = c2_gate.output;
                    if let Some((g_in, g_tt, g_lvl, h1_in, h1_tt, h1_lvl, h2_free, h2_tt, h2_lvl)) =
                        ashenhurst_decompose_3lut_9var(
                            &ess_tt,
                            &ess_vars,
                            &ess_lvls,
                            Signal::Net(c1_out),
                            par_req,
                        )
                    {
                        let h2_raw_in = [Signal::Net(c2_out), h2_free[0], h2_free[1], h2_free[2]];
                        let (h2_in, h2_red_tt) = reduce_lut4_inputs(&h2_raw_in, h2_tt);
                        if rewrite_lut_cell(nl, lib, c1_id, par_fam, c1_out, &g_in, g_tt)
                            && rewrite_lut_cell(nl, lib, c2_id, par_fam, c2_out, &h1_in, h1_tt)
                            && rewrite_lut_cell(
                                nl, lib, par_id, par_fam, par_out, &h2_in, h2_red_tt,
                            )
                        {
                            levels[c1_out.0 as usize] = g_lvl;
                            levels[c2_out.0 as usize] = h1_lvl;
                            levels[par_out.0 as usize] = h2_lvl;
                            for &(cid, ref g) in cone.iter().skip(3) {
                                kill_lut_cell(nl, &mut dead, cid, g.output);
                                round_removed += 1;
                            }
                            break;
                        }
                    } else if let Some((s0, t0, l0_lvl, s1, t1, l1_lvl, sel_sig, top_lvl)) =
                        shannon_decompose_3lut_9var(&ess_tt, &ess_vars, &ess_lvls, par_req)
                    {
                        let top_in = [Signal::Net(c1_out), Signal::Net(c2_out), sel_sig];
                        if rewrite_lut_cell(nl, lib, c1_id, par_fam, c1_out, &s0, t0)
                            && rewrite_lut_cell(nl, lib, c2_id, par_fam, c2_out, &s1, t1)
                            && rewrite_lut_cell(
                                nl,
                                lib,
                                par_id,
                                par_fam,
                                par_out,
                                &top_in,
                                0b1100_1010,
                            )
                        {
                            levels[c1_out.0 as usize] = l0_lvl;
                            levels[c2_out.0 as usize] = l1_lvl;
                            levels[par_out.0 as usize] = top_lvl;
                            for &(cid, ref g) in cone.iter().skip(3) {
                                kill_lut_cell(nl, &mut dead, cid, g.output);
                                round_removed += 1;
                            }
                            break;
                        }
                    }
                }
            }
        }

        // Refresh levels/req before Step 5 so any depth increase in step 4b
        // cannot invalidate ODC reconvergence / bypass level guards.
        if round_removed > 0 {
            (levels, req_levels) = compute_lut_levels(nl, lib, &dead);
        }

        // Step 5: Windowed ODC/SDC LUT resubstitution (`mfs2`-lite).
        // For each live LUT whose fanouts are all LUTs (`1..=4` users), build a
        // `<= 10`-leaf local window (with 1-level TFI expansion for SDCs), compute
        // its exact 1024-bit observability care set, and check for constant/wire
        // collapse, ODC pin removal, or 5->4 child-LUT absorption.
        let mut odc_changed = 0usize;
        for cid_idx in 0..nl.cells.len() {
            if round > 0 && !dirty_odc.get(cid_idx).copied().unwrap_or(true) {
                continue;
            }
            let u_id = CellId(cid_idx as u32);
            if dead.contains(&u_id) || is_protected(nl, u_id) {
                continue;
            }
            let Ok(Some((u_spec, u_gate))) = parse_lut4(nl, &nl.cells[u_id], lib) else {
                continue;
            };
            let u_out = u_gate.output;
            if top_nets.contains(&u_out) || has_inout_user(nl, &dead, u_out) {
                continue;
            }
            let u_fam = lib.luts[u_spec].family;
            let u_lvl = levels[u_out.0 as usize];
            let u_req = req_levels[u_out.0 as usize].min(u_lvl.saturating_add(1));

            // Collect live TFO users; require 1..=4 users and all must be LUTs.
            let mut tfo_cells: Vec<(CellId, crate::cone::Gate4)> = Vec::new();
            let mut tfo_ok = true;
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
                if let Ok(Some((_, w_gate))) = parse_lut4(nl, &nl.cells[usr.cell], lib) {
                    tfo_cells.push((usr.cell, w_gate));
                } else {
                    tfo_ok = false;
                    break;
                }
            }
            if !tfo_ok || tfo_cells.is_empty() {
                continue;
            }

            // Build window leaves `W` (<= MAX_ODC_LEAVES = 10) from u's inputs + TFO side inputs.
            let mut w_leaves: Vec<Signal> = Vec::with_capacity(MAX_ODC_LEAVES);
            let mut win_ok = true;
            for &sig in u_gate
                .inputs
                .iter()
                .chain(tfo_cells.iter().flat_map(|(_, wg)| wg.inputs.iter()))
            {
                if sig == Signal::Net(u_out)
                    || matches!(sig, Signal::Const(ConstBit::Zero | ConstBit::One))
                {
                    continue;
                }
                if matches!(sig, Signal::Const(_)) {
                    win_ok = false;
                    break;
                }
                if !w_leaves.contains(&sig) {
                    if w_leaves.len() >= MAX_ODC_LEAVES {
                        win_ok = false;
                        break;
                    }
                    w_leaves.push(sig);
                }
            }
            if !win_ok {
                continue;
            }

            // Optional 2nd-level TFO expansion when `u` has a single LUT user `w`
            // whose `1..=2` users are all LUTs and fit within `MAX_ODC_LEAVES`.
            let mut tfo2_cells: Vec<(CellId, crate::cone::Gate4)> = Vec::new();
            if tfo_cells.len() == 1 {
                let (w_id, ref w_gate) = tfo_cells[0];
                let w_out = w_gate.output;
                if !top_nets.contains(&w_out) && !has_inout_user(nl, &dead, w_out) {
                    let mut cand2: Vec<(CellId, crate::cone::Gate4)> = Vec::new();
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
                        if let Ok(Some((_, z_gate))) = parse_lut4(nl, &nl.cells[usr.cell], lib) {
                            cand2.push((usr.cell, z_gate));
                        } else {
                            ok2 = false;
                            break;
                        }
                    }
                    if ok2 && !cand2.is_empty() {
                        let mut extra_leaves: Vec<Signal> = Vec::new();
                        for &sig in cand2.iter().flat_map(|(_, zg)| zg.inputs.iter()) {
                            if sig == Signal::Net(w_out)
                                || sig == Signal::Net(u_out)
                                || matches!(sig, Signal::Const(ConstBit::Zero | ConstBit::One))
                            {
                                continue;
                            }
                            if matches!(sig, Signal::Const(_)) {
                                ok2 = false;
                                break;
                            }
                            if !w_leaves.contains(&sig) && !extra_leaves.contains(&sig) {
                                if w_leaves.len() + extra_leaves.len() >= MAX_ODC_LEAVES {
                                    ok2 = false;
                                    break;
                                }
                                extra_leaves.push(sig);
                            }
                        }
                        if ok2 {
                            // Ensure neither `u_out` nor `w_out` is in the TFI of any side input of `cand2`.
                            let w_lvl = levels[w_out.0 as usize];
                            'chk2: for &sig in cand2.iter().flat_map(|(_, zg)| zg.inputs.iter()) {
                                let Signal::Net(sn) = sig else { continue };
                                if sn == w_out || levels[sn.0 as usize] <= u_lvl {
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
                                    if levels[cur.0 as usize] <= u_lvl.min(w_lvl)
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
                        }
                        if ok2 {
                            w_leaves.extend(extra_leaves);
                            tfo2_cells = cand2;
                        }
                    }
                }
            }

            // Guard against reconvergent TFO: ensure `u_out` is NOT in the TFI of
            // any side input `s` of `tfo_cells` (walking all combinational cells).
            let reconv_tfo = tfo_cells
                .iter()
                .flat_map(|(_, wg)| wg.inputs.iter())
                .any(|&sig| match sig {
                    Signal::Net(sn) if sn != u_out => {
                        !crate::mfs2::is_cycle_free_divisor(nl, lib, &dead, u_out, sn)
                    }
                    _ => false,
                });
            if reconv_tfo {
                continue;
            }

            // Expand up to 6 TFI LUTs into the window to capture SDCs (keeping `<= 10` leaves).
            let mut tfi_luts: Vec<(CellId, crate::cone::Gate4)> = Vec::new();
            let mut expanded_nets: FxHashSet<NetId> = FxHashSet::default();
            expanded_nets.insert(u_out);
            for _ in 0..6 {
                let mut best_cand: Option<(usize, CellId, crate::cone::Gate4, isize)> = None;
                for (pos, &sig) in w_leaves.iter().enumerate() {
                    let Signal::Net(nid) = sig else { continue };
                    if expanded_nets.contains(&nid) {
                        continue;
                    }
                    let Some(drv) = nl.nets[nid].driver.as_ref() else {
                        continue;
                    };
                    if dead.contains(&drv.cell)
                        || drv.cell == u_id
                        || tfo_cells.iter().any(|(c, _)| *c == drv.cell)
                    {
                        continue;
                    }
                    let Ok(Some((_, t_gate))) = parse_lut4(nl, &nl.cells[drv.cell], lib) else {
                        continue;
                    };
                    let mut added = 0usize;
                    let mut valid = true;
                    for &ts in &t_gate.inputs {
                        if matches!(ts, Signal::Const(ConstBit::Zero | ConstBit::One)) {
                            continue;
                        }
                        if matches!(ts, Signal::Const(_)) || ts == Signal::Net(u_out) {
                            valid = false;
                            break;
                        }
                        if !w_leaves.contains(&ts) {
                            added += 1;
                        }
                    }
                    if !valid {
                        continue;
                    }
                    let new_len = w_leaves.len() - 1 + added;
                    if new_len <= MAX_ODC_LEAVES {
                        let cost = added as isize - 1;
                        if best_cand.as_ref().is_none_or(|b| cost < b.3) {
                            best_cand = Some((pos, drv.cell, t_gate, cost));
                        }
                    }
                }
                let Some((pos, t_id, t_gate, _)) = best_cand else {
                    break;
                };
                w_leaves.swap_remove(pos);
                expanded_nets.insert(t_gate.output);
                for &ts in &t_gate.inputs {
                    if !matches!(ts, Signal::Const(_)) && !w_leaves.contains(&ts) {
                        w_leaves.push(ts);
                    }
                }
                tfi_luts.push((t_id, t_gate));
            }

            // Evaluate 1024-bit truth tables bottom-up (reverse expansion order for TFI).
            let mut sig_tts: FxHashMap<Signal, Tt10> = FxHashMap::default();
            sig_tts.insert(Signal::Const(ConstBit::Zero), [0u64; 16]);
            sig_tts.insert(Signal::Const(ConstBit::One), [u64::MAX; 16]);
            for (vi, &leaf) in w_leaves.iter().enumerate() {
                sig_tts.insert(leaf, var_tt10(vi));
            }
            for (_, t_gate) in tfi_luts.iter().rev() {
                let in_tts: Vec<Tt10> = t_gate
                    .inputs
                    .iter()
                    .map(|s| sig_tts.get(s).copied().unwrap_or([0u64; 16]))
                    .collect();
                let tt = eval_lut_on_10vars(t_gate.table, t_gate.inputs.len(), &in_tts);
                sig_tts.insert(Signal::Net(t_gate.output), tt);
            }
            // Collect existing "side divisor" LUTs whose inputs are already in
            // `sig_tts` and whose depth is strictly `< u_lvl` (100% cycle-free),
            // enabling `mfs2`-style cross-cone sharing during bypass and resubstitution.
            let mut side_added = 0usize;
            let mut side_frontier: Vec<Signal> = sig_tts
                .keys()
                .copied()
                .filter(|s| matches!(s, Signal::Net(_)))
                .collect();
            let mut side_seen_cells: FxHashSet<CellId> = FxHashSet::default();
            side_seen_cells.insert(u_id);
            for &(tc, _) in &tfo_cells {
                side_seen_cells.insert(tc);
            }
            for _hop in 0..2 {
                if side_added >= 24 || side_frontier.is_empty() {
                    break;
                }
                let mut next_frontier: Vec<Signal> = Vec::new();
                for sig in side_frontier {
                    let Signal::Net(nid) = sig else { continue };
                    let users = &nl.nets[nid].users;
                    if users.len() > 32 {
                        continue;
                    }
                    for usr in users {
                        if side_added >= 24 {
                            break;
                        }
                        let d_id = usr.cell;
                        if dead.contains(&d_id) || !side_seen_cells.insert(d_id) {
                            continue;
                        }
                        let Ok(Some((_, d_gate))) = parse_lut4(nl, &nl.cells[d_id], lib) else {
                            continue;
                        };
                        let d_out = d_gate.output;
                        if d_out == u_out
                            || levels[d_out.0 as usize] >= u_lvl
                            || sig_tts.contains_key(&Signal::Net(d_out))
                        {
                            continue;
                        }
                        if d_gate.inputs.iter().all(|s| sig_tts.contains_key(s)) {
                            let mut d_in_tts = [[0u64; 16]; 4];
                            for (k, s) in d_gate.inputs.iter().enumerate() {
                                d_in_tts[k] = sig_tts[s];
                            }
                            let d_tt = eval_lut_on_10vars(
                                d_gate.table,
                                d_gate.inputs.len(),
                                &d_in_tts[..d_gate.inputs.len()],
                            );
                            let d_sig = Signal::Net(d_out);
                            sig_tts.insert(d_sig, d_tt);
                            next_frontier.push(d_sig);
                            side_added += 1;
                        }
                    }
                }
                side_frontier = next_frontier;
            }
            let u_in_tts: Vec<Tt10> = u_gate
                .inputs
                .iter()
                .map(|s| sig_tts.get(s).copied().unwrap_or([0u64; 16]))
                .collect();
            let u_tt = eval_lut_on_10vars(u_gate.table, u_gate.inputs.len(), &u_in_tts);
            let mut u_tt_inv = [0u64; 16];
            for w in 0..16 {
                u_tt_inv[w] = !u_tt[w];
            }

            // Compute exact observability care set `care_u` across 1-level or 2-level TFO users.
            let mut care_u = [0u64; 16];
            if !tfo2_cells.is_empty() {
                let (_, ref w_gate) = tfo_cells[0];
                let w_out = w_gate.output;
                let mut w_in_pos: Vec<Tt10> = Vec::with_capacity(w_gate.inputs.len());
                let mut w_in_neg: Vec<Tt10> = Vec::with_capacity(w_gate.inputs.len());
                for &s in &w_gate.inputs {
                    if s == Signal::Net(u_out) {
                        w_in_pos.push(u_tt);
                        w_in_neg.push(u_tt_inv);
                    } else {
                        let t = sig_tts.get(&s).copied().unwrap_or([0u64; 16]);
                        w_in_pos.push(t);
                        w_in_neg.push(t);
                    }
                }
                let w_pos = eval_lut_on_10vars(w_gate.table, w_gate.inputs.len(), &w_in_pos);
                let w_neg = eval_lut_on_10vars(w_gate.table, w_gate.inputs.len(), &w_in_neg);
                for (_, z_gate) in &tfo2_cells {
                    let mut z_in_pos: Vec<Tt10> = Vec::with_capacity(z_gate.inputs.len());
                    let mut z_in_neg: Vec<Tt10> = Vec::with_capacity(z_gate.inputs.len());
                    for &s in &z_gate.inputs {
                        if s == Signal::Net(w_out) {
                            z_in_pos.push(w_pos);
                            z_in_neg.push(w_neg);
                        } else if s == Signal::Net(u_out) {
                            z_in_pos.push(u_tt);
                            z_in_neg.push(u_tt_inv);
                        } else {
                            let t = sig_tts.get(&s).copied().unwrap_or([0u64; 16]);
                            z_in_pos.push(t);
                            z_in_neg.push(t);
                        }
                    }
                    let z_pos = eval_lut_on_10vars(z_gate.table, z_gate.inputs.len(), &z_in_pos);
                    let z_neg = eval_lut_on_10vars(z_gate.table, z_gate.inputs.len(), &z_in_neg);
                    for w in 0..16 {
                        care_u[w] |= z_pos[w] ^ z_neg[w];
                    }
                }
            } else {
                for (_, w_gate) in &tfo_cells {
                    let mut in_pos: Vec<Tt10> = Vec::with_capacity(w_gate.inputs.len());
                    let mut in_neg: Vec<Tt10> = Vec::with_capacity(w_gate.inputs.len());
                    for &s in &w_gate.inputs {
                        if s == Signal::Net(u_out) {
                            in_pos.push(u_tt);
                            in_neg.push(u_tt_inv);
                        } else {
                            let t = sig_tts.get(&s).copied().unwrap_or([0u64; 16]);
                            in_pos.push(t);
                            in_neg.push(t);
                        }
                    }
                    let out_pos = eval_lut_on_10vars(w_gate.table, w_gate.inputs.len(), &in_pos);
                    let out_neg = eval_lut_on_10vars(w_gate.table, w_gate.inputs.len(), &in_neg);
                    for w in 0..16 {
                        care_u[w] |= out_pos[w] ^ out_neg[w];
                    }
                }
            }

            // (a) Constant collapse under ODC.
            let zero_ok = (0..16).all(|w| (u_tt[w] & care_u[w]) == 0);
            let one_ok = (0..16).all(|w| (!u_tt[w] & care_u[w]) == 0);
            if zero_ok || one_ok {
                let const_sig = Signal::Const(if zero_ok {
                    ConstBit::Zero
                } else {
                    ConstBit::One
                });
                let users = nl.nets[u_out].users.clone();
                for u_ref in users {
                    let cell = &mut nl.cells[u_ref.cell];
                    for p in &mut cell.ports {
                        if p.dir == PortDir::Input && p.signal == Signal::Net(u_out) {
                            p.signal = const_sig;
                        }
                    }
                }
                nl.nets[u_out].users.clear();
                kill_lut_cell(nl, &mut dead, u_id, u_out);
                round_removed += 1;
                odc_changed += 1;
                continue;
            }

            // (b) Single-wire bypass to an existing window signal under ODC (non-increasing depth).
            let mut bypassed = false;
            for (&cand_sig, cand_tt) in &sig_tts {
                let Signal::Net(cand_net) = cand_sig else {
                    continue;
                };
                if cand_net == u_out
                    || levels[cand_net.0 as usize] > u_req
                    || !crate::mfs2::is_cycle_free_divisor(nl, lib, &dead, u_out, cand_net)
                {
                    continue;
                }
                if (0..16).all(|w| ((cand_tt[w] ^ u_tt[w]) & care_u[w]) == 0) {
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
                    nl.nets[u_out].users.clear();
                    kill_lut_cell(nl, &mut dead, u_id, u_out);
                    round_removed += 1;
                    odc_changed += 1;
                    bypassed = true;
                    break;
                }
            }
            if bypassed {
                continue;
            }

            // (c) ODC 5->4 absorption of a fanout-1 child LUT `c` into `u`.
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
                let Ok(Some((c_spec, c_gate))) = parse_lut4(nl, &nl.cells[c_id], lib) else {
                    continue;
                };
                if lib.luts[c_spec].family != u_fam {
                    continue;
                }
                // Check all `c_gate.inputs` are in `sig_tts`.
                let mut combined: Vec<Signal> = Vec::with_capacity(6);
                let mut ok_comb = true;
                for &s in u_gate.inputs.iter().chain(c_gate.inputs.iter()) {
                    if s == Signal::Net(c_out)
                        || matches!(s, Signal::Const(ConstBit::Zero | ConstBit::One))
                    {
                        continue;
                    }
                    if !sig_tts.contains_key(&s) {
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
                // Try fitting in <=4 inputs under `care_u`:
                // - len <= 4: direct collapse
                // - len == 5: drop 1 of 5 inputs (5 candidates)
                // - len == 6: drop 2 of 6 inputs (15 candidates)
                let mut try_sub = |sub_sigs: &[Signal]| -> bool {
                    let new_lvl = sub_sigs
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
                    let mut sub_tts = [[0u64; 16]; 4];
                    for (k, s) in sub_sigs.iter().enumerate() {
                        sub_tts[k] = sig_tts[s];
                    }
                    if let Some(new_tt) =
                        fit_lut_under_care(&u_tt, &care_u, &sub_tts[..sub_sigs.len()])
                    {
                        let (red_in, red_tt) = reduce_lut4_inputs(sub_sigs, new_tt);
                        if rewrite_lut_cell(nl, lib, u_id, u_fam, u_out, &red_in, red_tt)
                            && nl.nets[c_out]
                                .users
                                .iter()
                                .all(|ur| dead.contains(&ur.cell))
                        {
                            levels[u_out.0 as usize] = new_lvl;
                            kill_lut_cell(nl, &mut dead, c_id, c_out);
                            round_removed += 1;
                            odc_changed += 1;
                            return true;
                        }
                    }
                    false
                };
                match combined.len() {
                    0..=4 => {
                        absorbed = try_sub(&combined);
                    }
                    5 => {
                        let mut buf = [Signal::Const(ConstBit::Zero); 4];
                        for drop_idx in 0..5 {
                            let mut bi = 0;
                            for (j, &s) in combined.iter().enumerate() {
                                if j != drop_idx {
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
                continue;
            }

            // (d) ODC pin removal on `u` itself (frees a pin for next round's collapse,
            //     and kills a fanout-1 child LUT immediately if its last user disappears).
            let mut pin_dropped = false;
            if u_gate.inputs.len() >= 2 {
                for drop_idx in 0..u_gate.inputs.len() {
                    let dropped_sig = u_gate.inputs[drop_idx];
                    let sub_sigs: Vec<Signal> = u_gate
                        .inputs
                        .iter()
                        .enumerate()
                        .filter(|&(j, _)| j != drop_idx)
                        .map(|(_, &s)| s)
                        .collect();
                    let sub_tts: Vec<Tt10> = u_in_tts
                        .iter()
                        .enumerate()
                        .filter(|&(j, _)| j != drop_idx)
                        .map(|(_, &t)| t)
                        .collect();
                    if let Some(new_tt) = fit_lut_under_care(&u_tt, &care_u, &sub_tts) {
                        let (red_in, red_tt) = reduce_lut4_inputs(&sub_sigs, new_tt);
                        if red_in.len() < u_gate.inputs.len()
                            && rewrite_lut_cell(nl, lib, u_id, u_fam, u_out, &red_in, red_tt)
                        {
                            odc_changed += 1;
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
                continue;
            }

            // (e) ODC 1-divisor resubstitution: replace a fanout-1 child LUT `c` of `u`
            //     with an existing signal `d` in the ODC window (`sig_tts`) of depth `< u_lvl`.
            let mut resub_done = false;
            for (rep_idx, &sig) in u_gate.inputs.iter().enumerate() {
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
                if !lib.is_lut_kind(nl.interner.resolve(nl.cells[c_id].kind)) {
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
                let arity = u_gate.inputs.len();
                let mut sub_sigs = [Signal::Const(ConstBit::Zero); 4];
                let mut sub_tts = [[0u64; 16]; 4];
                sub_sigs[..arity].copy_from_slice(&u_gate.inputs);
                sub_tts[..arity].copy_from_slice(&u_in_tts);
                let mut cands: Vec<(Signal, Tt10)> = Vec::new();
                for (&cand_sig, &cand_tt) in &sig_tts {
                    let Signal::Net(cand_net) = cand_sig else {
                        continue;
                    };
                    if cand_net == u_out
                        || cand_net == c_out
                        || u_gate.inputs.contains(&cand_sig)
                        || levels[cand_net.0 as usize] >= u_req
                    {
                        continue;
                    }
                    cands.push((cand_sig, cand_tt));
                    sub_sigs[rep_idx] = cand_sig;
                    sub_tts[rep_idx] = cand_tt;
                    if let Some(new_tt) = fit_lut_under_care(&u_tt, &care_u, &sub_tts[..arity]) {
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
                            levels[u_out.0 as usize] = new_lvl;
                            kill_lut_cell(nl, &mut dead, c_id, c_out);
                            round_removed += 1;
                            odc_changed += 1;
                            resub_done = true;
                            break;
                        }
                    }
                }
                // (e2) ODC 2-divisor resubstitution when `u` has a free pin (`arity <= 3`):
                //      replace fanout-1 child `c` with two existing window signals `(d1, d2)`.
                if !resub_done && arity <= 3 && cands.len() >= 2 {
                    cands.sort_unstable_by_key(|&(sig, _)| match sig {
                        Signal::Net(n) => (levels[n.0 as usize], n.0),
                        _ => (0, u32::MAX),
                    });
                    let new_arity = arity + 1;
                    'resub2: for i0 in 0..cands.len().min(16) {
                        sub_sigs[rep_idx] = cands[i0].0;
                        sub_tts[rep_idx] = cands[i0].1;
                        for &(sig1, tt1) in cands[..cands.len().min(16)].iter().skip(i0 + 1) {
                            sub_sigs[arity] = sig1;
                            sub_tts[arity] = tt1;
                            if let Some(new_tt) =
                                fit_lut_under_care(&u_tt, &care_u, &sub_tts[..new_arity])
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
                                    levels[u_out.0 as usize] = new_lvl;
                                    kill_lut_cell(nl, &mut dead, c_id, c_out);
                                    round_removed += 1;
                                    odc_changed += 1;
                                    resub_done = true;
                                    break 'resub2;
                                }
                            }
                        }
                    }
                }
                if resub_done {
                    mark_neighborhood(nl, &dead, &mut next_dirty, u_id, u_out);
                    break;
                }
            }
            if resub_done {
                continue;
            }

            // (f) ODC 2-child resubstitution: when `u` has >= 2 distinct fanout-1
            //     child LUTs `(c1, c2)`, try replacing BOTH with two existing window
            //     signals `(d1, d2)` of depth `< u_req`, killing both children (-2 LUTs).
            if u_gate.inputs.len() >= 2 {
                let mut fo1_children: Vec<(usize, CellId, NetId)> = Vec::new();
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
                    {
                        continue;
                    }
                    if nl.nets[c_out]
                        .users
                        .iter()
                        .filter(|ur| !dead.contains(&ur.cell))
                        .all(|ur| ur.cell == u_id)
                    {
                        fo1_children.push((idx, c_id, c_out));
                    }
                }
                if fo1_children.len() >= 2 {
                    let mut cands: Vec<(Signal, Tt10)> = sig_tts
                        .iter()
                        .filter_map(|(&sig, &tt)| {
                            let Signal::Net(cn) = sig else { return None };
                            if cn == u_out
                                || u_gate.inputs.contains(&sig)
                                || levels[cn.0 as usize] >= u_req
                            {
                                return None;
                            }
                            Some((sig, tt))
                        })
                        .collect();
                    cands.sort_unstable_by_key(|&(sig, _)| match sig {
                        Signal::Net(n) => (levels[n.0 as usize], n.0),
                        _ => (0, u32::MAX),
                    });
                    let cap = cands.len().min(16);
                    let arity = u_gate.inputs.len();
                    let mut sub_sigs = [Signal::Const(ConstBit::Zero); 4];
                    let mut sub_tts = [[0u64; 16]; 4];
                    'pair2: for p0 in 0..fo1_children.len() {
                        let (i0, c0_id, c0_out) = fo1_children[p0];
                        for &(i1, c1_id, c1_out) in fo1_children.iter().skip(p0 + 1) {
                            if c0_id == c1_id {
                                continue;
                            }
                            sub_sigs[..arity].copy_from_slice(&u_gate.inputs);
                            sub_tts[..arity].copy_from_slice(&u_in_tts);
                            for d0 in 0..cap {
                                sub_sigs[i0] = cands[d0].0;
                                sub_tts[i0] = cands[d0].1;
                                for &(sig1, tt1) in cands[..cap].iter().skip(d0 + 1) {
                                    sub_sigs[i1] = sig1;
                                    sub_tts[i1] = tt1;
                                    if let Some(new_tt) =
                                        fit_lut_under_care(&u_tt, &care_u, &sub_tts[..arity])
                                    {
                                        let (red_in, red_tt) =
                                            reduce_lut4_inputs(&sub_sigs[..arity], new_tt);
                                        if rewrite_lut_cell(
                                            nl, lib, u_id, u_fam, u_out, &red_in, red_tt,
                                        ) && nl.nets[c0_out]
                                            .users
                                            .iter()
                                            .all(|ur| dead.contains(&ur.cell))
                                            && nl.nets[c1_out]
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
                                            levels[u_out.0 as usize] = new_lvl;
                                            kill_lut_cell(nl, &mut dead, c0_id, c0_out);
                                            kill_lut_cell(nl, &mut dead, c1_id, c1_out);
                                            round_removed += 2;
                                            odc_changed += 1;
                                            mark_neighborhood(
                                                nl,
                                                &dead,
                                                &mut next_dirty,
                                                u_id,
                                                u_out,
                                            );
                                            break 'pair2;
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }

        // If Passes 1..4 removed cells, mark all live cells dirty for next round's ODC;
        // otherwise only rescan neighborhoods modified by ODC itself.
        if round_removed > 0 {
            dirty_odc.fill(true);
        } else {
            dirty_odc = next_dirty;
        }
        total_removed += round_removed;
        if round_removed == 0 && odc_changed == 0 {
            break;
        }
    }

    if !dead.is_empty() {
        nl.remove_cells(|c| dead.contains(&c.id));
    }

    total_removed
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cone::truth_mask16;
    use siloom_ir::TopPort;

    #[test]
    fn collapses_reconvergent_5var_lut_pair_into_single_lut4() {
        let mut nl = Netlist::new("collapse");
        let a = nl.add_net("a");
        let b = nl.add_net("b");
        let c = nl.add_net("c");
        let d = nl.add_net("d");
        let e = nl.add_net("e");
        let mid = nl.add_net("mid");
        let out = nl.add_net("out");
        nl.top_ports.push(TopPort {
            name: "out".into(),
            dir: PortDir::Output,
            bits: vec![Signal::Net(out)],
            range: Default::default(),
        });

        // child = a & b & c
        let child = nl.add_cell("c", "LUT3");
        nl.cells[child]
            .params
            .insert("INIT".into(), "10000000".into());
        nl.connect(child, "I0", PortDir::Input, a).unwrap();
        nl.connect(child, "I1", PortDir::Input, b).unwrap();
        nl.connect(child, "I2", PortDir::Input, c).unwrap();
        nl.connect(child, "F", PortDir::Output, mid).unwrap();

        // parent = mid & !a | d | e  -> `a & b & c & !a` = 0, so parent simplifies to `d | e`!
        // Combined raw support has 5 vars (a, b, c, d, e), essential support is 2 vars (d, e)!
        let par = nl.add_cell("p", "LUT4");
        // I0=mid, I1=a, I2=d, I3=e -> (I0 & !I1) | I2 | I3
        let mut init = 0u16;
        for r in 0..16u16 {
            let v_mid = (r & 1) != 0;
            let v_a = ((r >> 1) & 1) != 0;
            let v_d = ((r >> 2) & 1) != 0;
            let v_e = ((r >> 3) & 1) != 0;
            if (v_mid && !v_a) || v_d || v_e {
                init |= 1 << r;
            }
        }
        nl.cells[par]
            .params
            .insert("INIT".into(), format!("{init:016b}"));
        nl.connect(par, "I0", PortDir::Input, mid).unwrap();
        nl.connect(par, "I1", PortDir::Input, a).unwrap();
        nl.connect(par, "I2", PortDir::Input, d).unwrap();
        nl.connect(par, "I3", PortDir::Input, e).unwrap();
        nl.connect(par, "F", PortDir::Output, out).unwrap();

        let lib = TechLibrary::generic();
        let removed = pack_luts(&mut nl, &lib);
        assert_eq!(removed, 1);
        assert_eq!(nl.cells.len(), 1);
        assert_eq!(nl.interner.resolve(nl.cells[CellId(0)].kind), "LUT2");
    }

    fn eval_comb_netlist(
        nl: &Netlist,
        lib: &TechLibrary,
        env: &FxHashMap<NetId, bool>,
        target: NetId,
    ) -> bool {
        let mut vals = env.clone();
        for _ in 0..=nl.cells.len() {
            if let Some(&v) = vals.get(&target) {
                return v;
            }
            for cell in &nl.cells {
                if let Ok(Some((_, gate))) = parse_lut4(nl, cell, lib) {
                    if vals.contains_key(&gate.output) {
                        continue;
                    }
                    let mut idx = 0usize;
                    let mut ready = true;
                    for (bit, &sig) in gate.inputs.iter().enumerate() {
                        let b = match sig {
                            Signal::Const(ConstBit::Zero) => false,
                            Signal::Const(ConstBit::One) => true,
                            Signal::Net(n) => {
                                if let Some(&v) = vals.get(&n) {
                                    v
                                } else {
                                    ready = false;
                                    break;
                                }
                            }
                            _ => unreachable!(),
                        };
                        if b {
                            idx |= 1 << bit;
                        }
                    }
                    if ready {
                        vals.insert(gate.output, ((gate.table >> idx) & 1) != 0);
                    }
                }
            }
        }
        *vals.get(&target).expect("target net evaluated")
    }

    #[test]
    fn resubs_fanout1_child_using_existing_divisor() {
        // f(a,b,c,d,e) = (a & b & c) ^ d ^ e, where an existing divisor LUT
        // computes `div = a & b`. Child computes `mid = a & b & c` (3-in) and
        // parent computes `out = mid ^ d ^ e` (3-in, combined 5-in).
        // Pass 3 replaces `mid` with `div` + `c` in `out` (`div & c ^ d ^ e`),
        // eliminating `child`!
        let mut nl = Netlist::new("resub");
        let a = nl.add_net("a");
        let b = nl.add_net("b");
        let c = nl.add_net("c");
        let d = nl.add_net("d");
        let e = nl.add_net("e");
        let div = nl.add_net("div");
        let mid = nl.add_net("mid");
        let out = nl.add_net("out");
        for &o in &[div, out] {
            nl.top_ports.push(TopPort {
                name: nl.nets[o].hier_name.clone(),
                dir: PortDir::Output,
                bits: vec![Signal::Net(o)],
                range: Default::default(),
            });
        }

        // div = a & b
        let c_div = nl.add_cell("div_lut", "LUT2");
        nl.cells[c_div].params.insert("INIT".into(), "1000".into());
        nl.connect(c_div, "I0", PortDir::Input, a).unwrap();
        nl.connect(c_div, "I1", PortDir::Input, b).unwrap();
        nl.connect(c_div, "F", PortDir::Output, div).unwrap();

        // mid = a & b & c
        let c_mid = nl.add_cell("mid_lut", "LUT3");
        nl.cells[c_mid]
            .params
            .insert("INIT".into(), "10000000".into());
        nl.connect(c_mid, "I0", PortDir::Input, a).unwrap();
        nl.connect(c_mid, "I1", PortDir::Input, b).unwrap();
        nl.connect(c_mid, "I2", PortDir::Input, c).unwrap();
        nl.connect(c_mid, "F", PortDir::Output, mid).unwrap();

        // out = mid ^ d ^ e (parity of 3 inputs = 0b1001_0110)
        let c_out = nl.add_cell("out_lut", "LUT3");
        nl.cells[c_out]
            .params
            .insert("INIT".into(), "10010110".into());
        nl.connect(c_out, "I0", PortDir::Input, mid).unwrap();
        nl.connect(c_out, "I1", PortDir::Input, d).unwrap();
        nl.connect(c_out, "I2", PortDir::Input, e).unwrap();
        nl.connect(c_out, "F", PortDir::Output, out).unwrap();

        let lib = TechLibrary::generic();
        let before = nl.clone();
        let removed = pack_luts(&mut nl, &lib);
        assert_eq!(removed, 1);
        assert_eq!(nl.cells.len(), 2);

        for m in 0..32u32 {
            let mut env = FxHashMap::default();
            for (bit, &n) in [a, b, c, d, e].iter().enumerate() {
                env.insert(n, ((m >> bit) & 1) != 0);
            }
            assert_eq!(
                eval_comb_netlist(&before, &lib, &env, out),
                eval_comb_netlist(&nl, &lib, &env, out),
                "mismatch at minterm {m}"
            );
        }
    }

    #[test]
    fn decomposes_3lut_6var_mffc_into_2luts() {
        // Build a 3-LUT MFFC computing `f(a,b,c,d,e,f) = (a & b & c) ^ (d & e & f)`?
        // No, `(a & b & c) ^ (d & e & f)` has column multiplicity 2 for bound={a,b,c}
        // and free={d,e,f} — it fits in 2 LUT4s (`G = a & b & c`, `H = G ^ (d & e & f)`),
        // even when initially realized as 3 LUTs:
        //   c1 = a & b, c2 = d & e, par = (c1 & c) ^ (c2 & f)!
        let mut nl = Netlist::new("mffc3");
        let a = nl.add_net("a");
        let b = nl.add_net("b");
        let c = nl.add_net("c");
        let d = nl.add_net("d");
        let e = nl.add_net("e");
        let f = nl.add_net("f");
        let n1 = nl.add_net("n1");
        let n2 = nl.add_net("n2");
        let out = nl.add_net("out");
        nl.top_ports.push(TopPort {
            name: "out".into(),
            dir: PortDir::Output,
            bits: vec![Signal::Net(out)],
            range: Default::default(),
        });

        // c1 = a & b
        let c1 = nl.add_cell("c1", "LUT2");
        nl.cells[c1].params.insert("INIT".into(), "1000".into());
        nl.connect(c1, "I0", PortDir::Input, a).unwrap();
        nl.connect(c1, "I1", PortDir::Input, b).unwrap();
        nl.connect(c1, "F", PortDir::Output, n1).unwrap();

        // c2 = d & e
        let c2 = nl.add_cell("c2", "LUT2");
        nl.cells[c2].params.insert("INIT".into(), "1000".into());
        nl.connect(c2, "I0", PortDir::Input, d).unwrap();
        nl.connect(c2, "I1", PortDir::Input, e).unwrap();
        nl.connect(c2, "F", PortDir::Output, n2).unwrap();

        // par = (n1 & c) ^ (n2 & f)
        let mut par_tt = 0u16;
        for r in 0..16u16 {
            let v1 = (r & 1) != 0;
            let vc = ((r >> 1) & 1) != 0;
            let v2 = ((r >> 2) & 1) != 0;
            let vf = ((r >> 3) & 1) != 0;
            if (v1 && vc) ^ (v2 && vf) {
                par_tt |= 1 << r;
            }
        }
        let par = nl.add_cell("par", "LUT4");
        nl.cells[par]
            .params
            .insert("INIT".into(), format!("{par_tt:016b}"));
        nl.connect(par, "I0", PortDir::Input, n1).unwrap();
        nl.connect(par, "I1", PortDir::Input, c).unwrap();
        nl.connect(par, "I2", PortDir::Input, n2).unwrap();
        nl.connect(par, "I3", PortDir::Input, f).unwrap();
        nl.connect(par, "F", PortDir::Output, out).unwrap();

        let lib = TechLibrary::generic();
        let before = nl.clone();
        let removed = pack_luts(&mut nl, &lib);
        assert_eq!(removed, 1);
        assert_eq!(nl.cells.len(), 2);

        for m in 0..64u32 {
            let mut env = FxHashMap::default();
            for (bit, &n) in [a, b, c, d, e, f].iter().enumerate() {
                env.insert(n, ((m >> bit) & 1) != 0);
            }
            assert_eq!(
                eval_comb_netlist(&before, &lib, &env, out),
                eval_comb_netlist(&nl, &lib, &env, out),
                "mismatch at minterm {m}"
            );
        }
    }

    #[test]
    fn pack_luts_fuzz_verified_by_cone_equiv_oracle() {
        use crate::{ConeEquivOracle, EquivalenceResult};

        let lib = TechLibrary::generic();
        let mut seed = 0x5EED_CAFE_1234_5678u64;
        let mut next = || {
            seed ^= seed << 13;
            seed ^= seed >> 7;
            seed ^= seed << 17;
            seed
        };

        let mut total_removed = 0usize;
        for case in 0..40 {
            let mut nl = Netlist::new(format!("fuzz_{case}"));
            let pis: Vec<NetId> = (0..6)
                .map(|i| {
                    let n = nl.add_net(format!("i{i}"));
                    nl.top_ports.push(TopPort {
                        name: format!("i{i}"),
                        dir: PortDir::Input,
                        bits: vec![Signal::Net(n)],
                        range: Default::default(),
                    });
                    n
                })
                .collect();
            let mut pool = pis.clone();
            for g in 0..18 {
                let arity = 2 + (next() as usize % 3); // 2..=4
                let kind = match arity {
                    2 => "LUT2",
                    3 => "LUT3",
                    _ => "LUT4",
                };
                let width = 1usize << arity;
                let init = (next() as u16) & truth_mask16(arity);
                let out = nl.add_net(format!("n{g}"));
                let cid = nl.add_cell(format!("g{g}"), kind);
                nl.cells[cid]
                    .params
                    .insert("INIT".into(), format!("{init:0width$b}"));
                for (k, pin) in INPUTS[..arity].iter().enumerate() {
                    let src = pool[(next() as usize) % pool.len()];
                    let _ = (k, nl.connect(cid, pin, PortDir::Input, src).unwrap());
                }
                nl.connect(cid, "F", PortDir::Output, out).unwrap();
                pool.push(out);
            }
            // Expose the last 3 nets as outputs.
            for (oi, &on) in pool[pool.len() - 3..].iter().enumerate() {
                nl.top_ports.push(TopPort {
                    name: format!("o{oi}"),
                    dir: PortDir::Output,
                    bits: vec![Signal::Net(on)],
                    range: Default::default(),
                });
            }

            let before = nl.clone();
            total_removed += pack_luts(&mut nl, &lib);
            let res = ConeEquivOracle::default()
                .with_library(lib.clone())
                .check_combinational(&before, &nl);
            assert!(
                matches!(res, EquivalenceResult::Verified),
                "case {case} failed equivalence: {res:?}"
            );
        }
        assert!(
            total_removed > 0,
            "expected fuzz suite to exercise pack_luts"
        );
    }
}
