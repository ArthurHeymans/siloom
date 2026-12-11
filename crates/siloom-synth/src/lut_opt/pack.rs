//! Post-mapping LUT packing passes (`pack_luts`) and SAT-based windowed
//! resubstitution (`optimize_mfs2`).

use rustc_hash::{FxHashMap, FxHashSet};
use siloom_ir::{CellId, ConstBit, NetId, Netlist, Signal};

use super::decomp::{ashenhurst_2lut, ashenhurst_3lut, shannon_3lut};
use super::moves::try_window_moves;
use super::session::{Lut, LutSession};
use super::tt::{Tt, reduce_lut4_inputs};
use super::window::{ExactProver, SimSatProver};
use crate::TechLibrary;
use crate::netlist_query::ProtectedCells;

const MAX_COMPOSE_VARS: usize = 6;
const MAX_COLLAPSE_FANOUT: usize = 8;
const MAX_COLLAPSE_FANOUT_LUT1: usize = 16;
const MAX_LOCAL_DIVISORS: usize = 24;
const MAX_PAIR_DIVISORS: usize = 12;
const MAX_DIVISOR_SCAN_FANOUT: usize = 256;

/// Summary of an `mfs2` optimization run.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Mfs2Outcome {
    /// Number of LUT cells eliminated.
    pub removed: usize,
    /// Whether any cell was removed or rewritten (including pin-only reductions).
    pub changed: bool,
}

/// Collapse 2-LUT pairs, perform exact local 1/2-divisor resubstitution,
/// re-decompose 3..=6-LUT MFFCs via Ashenhurst-Curtis / Shannon decomposition,
/// run exact `<= 10`-leaf windowed ODC/SDC resubstitution, and merge exact
/// duplicate LUTs. Returns total LUTs eliminated.
pub fn pack_luts(nl: &mut Netlist, lib: &TechLibrary) -> usize {
    pack_luts_with_protected(nl, lib, &ProtectedCells::default())
}

/// Same as [`pack_luts`], while leaving every cell matched by `protected`
/// (including `keep`, `LOC`, `BEL`, `NEXTPNR_BEL`, and explicit instance names)
/// untouched.
pub fn pack_luts_with_protected(
    nl: &mut Netlist,
    lib: &TechLibrary,
    protected: &ProtectedCells,
) -> usize {
    let mut sess = LutSession::new(nl, lib, protected);
    let mut total_removed = 0usize;
    let mut dirty_odc = vec![true; sess.nl.cells.len()];

    for round in 0..6 {
        let mut pre_odc_removed = 0usize;
        let mut next_dirty = vec![false; sess.nl.cells.len()];

        pre_odc_removed += pass_cse(&mut sess);
        pre_odc_removed += pass_collapse_2lut(&mut sess);

        sess.recompute_levels();
        pre_odc_removed += pass_local_resub(&mut sess);
        pre_odc_removed += pass_mffc_3lut(&mut sess);

        if pre_odc_removed > 0 {
            sess.recompute_levels();
        }
        pre_odc_removed += pass_mffc_wide(&mut sess);

        if pre_odc_removed > 0 {
            sess.recompute_levels();
        }
        let use_dirty = round > 0 && pre_odc_removed == 0;
        let (odc_removed, odc_changed) =
            pass_window_exact(&mut sess, use_dirty, &dirty_odc, &mut next_dirty);
        let round_removed = pre_odc_removed + odc_removed;

        total_removed += round_removed;
        if round_removed == 0 && odc_changed == 0 {
            break;
        }
        dirty_odc = next_dirty;
    }

    sess.finish();
    total_removed
}

/// Run SAT-based windowed `mfs2` LUT resubstitution and pin removal.
/// Returns the number of LUT cells eliminated.
pub fn optimize_mfs2(nl: &mut Netlist, lib: &TechLibrary) -> usize {
    optimize_mfs2_with_protected(nl, lib, &ProtectedCells::default()).removed
}

/// Same as [`optimize_mfs2`], while leaving every cell matched by `protected`
/// (including `keep`, `LOC`, `BEL`, `NEXTPNR_BEL`, and explicit instance names)
/// untouched.
pub fn optimize_mfs2_with_protected(
    nl: &mut Netlist,
    lib: &TechLibrary,
    protected: &ProtectedCells,
) -> Mfs2Outcome {
    if lib.luts.is_empty() || nl.cells.is_empty() {
        return Mfs2Outcome::default();
    }
    let mut sess = LutSession::new(nl, lib, protected);
    let mut total_removed = 0usize;
    let mut any_changed = false;
    let mut dirty = vec![true; sess.nl.cells.len()];

    for _round in 0..2 {
        let mut round_removed = 0usize;
        let mut round_changed = 0usize;
        let mut next_dirty = vec![false; sess.nl.cells.len()];
        sess.recompute_levels();

        for (cid_idx, &is_dirty) in dirty.iter().enumerate().take(sess.nl.cells.len()) {
            if !is_dirty {
                continue;
            }
            let u_id = CellId(cid_idx as u32);
            let Some(u) = sess.editable_lut(u_id) else {
                continue;
            };
            let u_req = sess.req_budget(u.output);
            let Some(mut prover) = SimSatProver::build(&sess, u.clone(), u_req) else {
                continue;
            };
            let hood = sess.neighborhood(u.cell, u.output);
            let outcome = try_window_moves(&mut sess, &u, &mut prover, u_req);
            if outcome.is_changed() {
                sess.mark_cells_dirty(&mut next_dirty, &hood);
                if !sess.is_dead(u.cell) {
                    let after_hood = sess.neighborhood(u.cell, u.output);
                    sess.mark_cells_dirty(&mut next_dirty, &after_hood);
                }
                round_removed += outcome.removed();
                round_changed += 1;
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

    sess.finish();
    Mfs2Outcome {
        removed: total_removed,
        changed: any_changed,
    }
}

/// Canonical CSE key `(family, sorted_essential_inputs, permuted_table)` for a LUT4.
fn canonical_lut_key(
    family: &'static str,
    inputs: &[Signal],
    table: u16,
) -> Option<(&'static str, [Option<Signal>; 4], u16)> {
    if inputs.len() > 4 {
        return None;
    }
    let (red_in, red_tt) = reduce_lut4_inputs(inputs, table);
    let n = red_in.len();
    let mut perm: Vec<usize> = (0..n).collect();
    perm.sort_by_key(|&i| match red_in[i] {
        Signal::Net(nid) => (0u8, nid.0),
        Signal::Const(c) => (1u8, c as u32),
    });
    let mut canon_tt = 0u16;
    for row in 0..(1usize << n) {
        let mut old_row = 0usize;
        for (new_bit, &old_bit) in perm.iter().enumerate() {
            if ((row >> new_bit) & 1) != 0 {
                old_row |= 1 << old_bit;
            }
        }
        if ((red_tt >> old_row) & 1) != 0 {
            canon_tt |= 1 << row;
        }
    }
    let mut key_in = [None; 4];
    for (slot, &old_bit) in key_in.iter_mut().zip(perm.iter()) {
        *slot = Some(red_in[old_bit]);
    }
    Some((family, key_in, canon_tt))
}

/// Step 1: Exact LUT CSE (merge structurally identical LUTs in the same family).
fn pass_cse(sess: &mut LutSession<'_>) -> usize {
    let mut seen: FxHashMap<(&'static str, [Option<Signal>; 4], u16), NetId> = FxHashMap::default();
    let mut removed = 0usize;
    let cell_count = sess.nl.cells.len();
    for ci in 0..cell_count {
        let cid = CellId(ci as u32);
        let Some(lut) = sess.editable_lut(cid) else {
            continue;
        };
        if sess.is_external_net(lut.output) || sess.is_hard_mux_data_net(lut.output) {
            continue;
        }
        let Some(key) = canonical_lut_key(lut.family, &lut.inputs, lut.table) else {
            continue;
        };
        if let Some(&rep_net) = seen.get(&key) {
            if rep_net == lut.output || !sess.is_cycle_free_divisor(lut.output, rep_net) {
                continue;
            }
            sess.redirect_and_kill(cid, lut.output, Signal::Net(rep_net));
            removed += 1;
        } else {
            seen.insert(key, lut.output);
        }
    }
    removed
}

/// Collect distinct non-constant signals from `sigs` into `vars` (capped at `cap`).
fn collect_vars(
    sigs: impl Iterator<Item = Signal>,
    skip: Option<NetId>,
    cap: usize,
) -> Option<Vec<Signal>> {
    let mut vars = Vec::with_capacity(cap);
    for sig in sigs {
        if Some(sig) == skip.map(Signal::Net)
            || matches!(sig, Signal::Const(ConstBit::Zero | ConstBit::One))
        {
            continue;
        }
        if matches!(sig, Signal::Const(_)) {
            return None;
        }
        if !vars.contains(&sig) {
            if vars.len() >= cap {
                return None;
            }
            vars.push(sig);
        }
    }
    Some(vars)
}

fn eval_lut_over_vars(lut: &Lut, vars: &[Signal], override_sig: Option<(Signal, Tt)>) -> Tt {
    let n = vars.len();
    let mut ins = [Tt::zero(n); 4];
    for (dst, &s) in ins.iter_mut().zip(lut.inputs.iter()) {
        *dst = if let Some((os, ott)) = override_sig
            && s == os
        {
            ott
        } else {
            match s {
                Signal::Const(ConstBit::Zero) => Tt::zero(n),
                Signal::Const(ConstBit::One) => Tt::one(n),
                _ => {
                    let idx = vars.iter().position(|&v| v == s).unwrap();
                    Tt::var(n, idx)
                }
            }
        };
    }
    Tt::eval_lut(n, lut.table, &ins[..lut.inputs.len()])
}

/// Step 2: Exact 2-LUT collapsing (fanout `1..=8` / `1..=16` for LUT1,
/// combined support `<= 6`, essential composed support `<= 4`).
fn pass_collapse_2lut(sess: &mut LutSession<'_>) -> usize {
    let mut removed = 0usize;
    let cell_count = sess.nl.cells.len();
    for ci in 0..cell_count {
        let child_id = CellId(ci as u32);
        let Some(child) = sess.editable_lut(child_id) else {
            continue;
        };
        if sess.is_top_net(child.output) {
            continue;
        }
        let max_fo = if child.inputs.len() <= 1 {
            MAX_COLLAPSE_FANOUT_LUT1
        } else {
            MAX_COLLAPSE_FANOUT
        };
        let live_raw = sess.nl.nets[child.output]
            .users
            .iter()
            .filter(|u| !sess.is_dead(u.cell))
            .count();
        if live_raw == 0 || live_raw > max_fo {
            continue;
        }
        let parents = sess.live_users(child.output);
        if parents.contains(&child_id) {
            continue;
        }

        let mut plans: Vec<(Lut, Vec<Signal>, u16)> = Vec::with_capacity(parents.len());
        let mut all_fit = true;
        for &par_id in &parents {
            let Some(par) = sess.editable_lut(par_id) else {
                all_fit = false;
                break;
            };
            if par.family != child.family {
                all_fit = false;
                break;
            }
            let Some(vars) = collect_vars(
                par.inputs
                    .iter()
                    .copied()
                    .chain(child.inputs.iter().copied()),
                Some(child.output),
                MAX_COMPOSE_VARS,
            ) else {
                all_fit = false;
                break;
            };
            let child_tt = eval_lut_over_vars(&child, &vars, None);
            let comp_tt =
                eval_lut_over_vars(&par, &vars, Some((Signal::Net(child.output), child_tt)));
            let Some((red_vars, red_tt)) = comp_tt.extract_lut4(&vars) else {
                all_fit = false;
                break;
            };
            if !sess.supports_arity(par.family, red_vars.len()) {
                all_fit = false;
                break;
            }
            plans.push((par, red_vars, red_tt));
        }
        if !all_fit {
            continue;
        }
        let mut ok = true;
        for (par, red_vars, red_tt) in plans {
            if !sess.rewrite_lut(par.cell, par.family, par.output, &red_vars, red_tt) {
                ok = false;
                break;
            }
        }
        if ok && sess.live_users(child.output).is_empty() {
            sess.kill_lut(child.cell, child.output);
            removed += 1;
        }
    }
    removed
}

/// Step 3: Exact local 1/2-divisor Boolean resubstitution eliminating a
/// fanout-1 child LUT using strictly shallower existing divisor LUTs over
/// the same `<= 6` support variables.
fn pass_local_resub(sess: &mut LutSession<'_>) -> usize {
    let mut removed = 0usize;
    let cell_count = sess.nl.cells.len();
    for ci in 0..cell_count {
        let child_id = CellId(ci as u32);
        let Some(child) = sess.editable_lut(child_id) else {
            continue;
        };
        if sess.is_top_net(child.output) {
            continue;
        }
        let parents = sess.live_users(child.output);
        if parents.len() != 1 || parents[0] == child_id {
            continue;
        }
        let Some(par) = sess.editable_lut(parents[0]) else {
            continue;
        };
        if par.family != child.family {
            continue;
        }
        let par_lvl = sess.levels[par.output.0 as usize];
        let par_req = sess.req_budget(par.output);
        if par_lvl <= 1 {
            continue;
        }
        let Some(vars) = collect_vars(
            par.inputs
                .iter()
                .copied()
                .chain(child.inputs.iter().copied()),
            Some(child.output),
            MAX_COMPOSE_VARS,
        ) else {
            continue;
        };
        if vars.len() < 5 {
            continue;
        }
        let nv = vars.len();
        let child_tt = eval_lut_over_vars(&child, &vars, None);
        let comp_tt = eval_lut_over_vars(&par, &vars, Some((Signal::Net(child.output), child_tt)));

        let mut seen_divs: FxHashSet<CellId> = FxHashSet::default();
        let mut divisors: Vec<(Signal, Tt)> = Vec::new();
        'collect: for &vsig in &vars {
            let Signal::Net(vn) = vsig else { continue };
            if sess.nl.nets[vn].users.len() > MAX_DIVISOR_SCAN_FANOUT {
                continue;
            }
            for u in &sess.nl.nets[vn].users {
                let did = u.cell;
                if did == par.cell || did == child.cell || !seen_divs.insert(did) {
                    continue;
                }
                let Some(dgate) = sess.live_lut(did) else {
                    continue;
                };
                if dgate.output == par.output
                    || dgate.output == child.output
                    || sess.levels[dgate.output.0 as usize] >= par_req
                {
                    continue;
                }
                let mut d_in_tts = [Tt::zero(nv); 4];
                let mut all_in = true;
                for (dst, &dsig) in d_in_tts.iter_mut().zip(dgate.inputs.iter()) {
                    *dst = match dsig {
                        Signal::Const(ConstBit::Zero) => Tt::zero(nv),
                        Signal::Const(ConstBit::One) => Tt::one(nv),
                        _ => {
                            if let Some(idx) = vars.iter().position(|&v| v == dsig) {
                                Tt::var(nv, idx)
                            } else {
                                all_in = false;
                                break;
                            }
                        }
                    };
                }
                if !all_in {
                    continue;
                }
                let d_tt = Tt::eval_lut(nv, dgate.table, &d_in_tts[..dgate.inputs.len()]);
                if d_tt.is_zero() || d_tt.is_one() {
                    continue;
                }
                divisors.push((Signal::Net(dgate.output), d_tt));
                if divisors.len() >= MAX_LOCAL_DIVISORS {
                    break 'collect;
                }
            }
        }
        if divisors.is_empty() {
            continue;
        }

        let var_tts: Vec<Tt> = (0..nv).map(|v| Tt::var(nv, v)).collect();
        let mut found: Option<(Vec<Signal>, u16)> = None;

        // 3a. 1-divisor + up to 3 variables.
        'resub1: for &(dsig, dtt) in &divisors {
            for i in 0..nv {
                for j in (i + 1)..nv {
                    for k in (j + 1)..nv {
                        if let Some(tt) =
                            Tt::fit_exact(&comp_tt, &[dtt, var_tts[i], var_tts[j], var_tts[k]])
                        {
                            found =
                                Some(reduce_lut4_inputs(&[dsig, vars[i], vars[j], vars[k]], tt));
                            break 'resub1;
                        }
                    }
                }
            }
        }

        // 3b. 2-divisors + up to 2 variables.
        if found.is_none() && divisors.len() >= 2 {
            let lim = divisors.len().min(MAX_PAIR_DIVISORS);
            'resub2: for a in 0..lim {
                for b in (a + 1)..lim {
                    for i in 0..nv {
                        for j in (i + 1)..nv {
                            if let Some(tt) = Tt::fit_exact(
                                &comp_tt,
                                &[divisors[a].1, divisors[b].1, var_tts[i], var_tts[j]],
                            ) {
                                found = Some(reduce_lut4_inputs(
                                    &[divisors[a].0, divisors[b].0, vars[i], vars[j]],
                                    tt,
                                ));
                                break 'resub2;
                            }
                        }
                    }
                }
            }
        }

        if let Some((new_in, new_tt)) = found
            && !new_in.contains(&Signal::Net(child.output))
            && sess.rewrite_lut(par.cell, par.family, par.output, &new_in, new_tt)
            && sess.live_users(child.output).is_empty()
        {
            sess.kill_lut(child.cell, child.output);
            removed += 1;
        }
    }
    removed
}

/// Step 4a: Exact 3-LUT -> 2-LUT (or 1-LUT) Ashenhurst-Curtis MFFC decomposition.
fn pass_mffc_3lut(sess: &mut LutSession<'_>) -> usize {
    let mut removed = 0usize;
    let cell_count = sess.nl.cells.len();
    for ci in 0..cell_count {
        let par_id = CellId(ci as u32);
        let Some(par) = sess.editable_lut(par_id) else {
            continue;
        };
        if !sess.supports_arity(par.family, 4) {
            continue;
        }
        let par_req = sess.req_budget(par.output);

        // Find either a 2-sibling MFFC `(par, c1, c2)` or a chain MFFC `(par, c1, gc)`.
        let mut children: Vec<Lut> = Vec::new();
        for &sig in &par.inputs {
            if let Some(c) = sess.sole_user_child(par.cell, sig, Some(par.family))
                && !children.iter().any(|prev| prev.cell == c.cell)
            {
                children.push(c);
            }
        }

        // Case A: 2 sibling children `c1`, `c2` (up to 7 leaves).
        let mut done = false;
        if children.len() >= 2 {
            'pair: for a in 0..children.len() {
                for b in (a + 1)..children.len() {
                    let c1 = &children[a];
                    let c2 = &children[b];
                    let Some(vars) = collect_vars(
                        par.inputs
                            .iter()
                            .copied()
                            .filter(|&s| s != Signal::Net(c1.output) && s != Signal::Net(c2.output))
                            .chain(c1.inputs.iter().copied())
                            .chain(c2.inputs.iter().copied()),
                        None,
                        7,
                    ) else {
                        continue;
                    };
                    let c1_tt = eval_lut_over_vars(c1, &vars, None);
                    let c2_tt = eval_lut_over_vars(c2, &vars, None);
                    let n = vars.len();
                    let mut p_ins = [Tt::zero(n); 4];
                    for (dst, &s) in p_ins.iter_mut().zip(par.inputs.iter()) {
                        *dst = if s == Signal::Net(c1.output) {
                            c1_tt
                        } else if s == Signal::Net(c2.output) {
                            c2_tt
                        } else {
                            match s {
                                Signal::Const(ConstBit::Zero) => Tt::zero(n),
                                Signal::Const(ConstBit::One) => Tt::one(n),
                                _ => Tt::var(n, vars.iter().position(|&v| v == s).unwrap()),
                            }
                        };
                    }
                    let comp = Tt::eval_lut(n, par.table, &p_ins[..par.inputs.len()]);
                    let n_removed = try_apply_3to2(sess, &par, c1, c2, &comp, &vars, par_req);
                    if n_removed > 0 {
                        removed += n_removed;
                        done = true;
                        break 'pair;
                    }
                }
            }
        }
        if done {
            continue;
        }

        // Case B: Chain MFFC `(par -> c1 -> gc)` where `gc`'s only users are in `{par, c1}`.
        'chain: for c1 in &children {
            let mut seen_gc: Vec<CellId> = Vec::new();
            for &sig in &c1.inputs {
                let Signal::Net(gn) = sig else { continue };
                if sess.is_external_net(gn) {
                    continue;
                }
                let Some(drv) = sess.nl.nets[gn].driver.as_ref() else {
                    continue;
                };
                if drv.cell == par.cell || drv.cell == c1.cell || seen_gc.contains(&drv.cell) {
                    continue;
                }
                if !sess.users_subset_of(gn, &[par.cell, c1.cell]) {
                    continue;
                }
                let Some(gc) = sess.editable_lut(drv.cell) else {
                    continue;
                };
                if gc.family != par.family {
                    continue;
                }
                seen_gc.push(gc.cell);
                let Some(vars) = collect_vars(
                    par.inputs
                        .iter()
                        .copied()
                        .filter(|&s| s != Signal::Net(c1.output) && s != Signal::Net(gc.output))
                        .chain(
                            c1.inputs
                                .iter()
                                .copied()
                                .filter(|&s| s != Signal::Net(gc.output)),
                        )
                        .chain(gc.inputs.iter().copied()),
                    None,
                    7,
                ) else {
                    continue;
                };
                let gc_tt = eval_lut_over_vars(&gc, &vars, None);
                let c1_tt = eval_lut_over_vars(c1, &vars, Some((Signal::Net(gc.output), gc_tt)));
                let n = vars.len();
                let mut p_ins = [Tt::zero(n); 4];
                for (dst, &s) in p_ins.iter_mut().zip(par.inputs.iter()) {
                    *dst = if s == Signal::Net(c1.output) {
                        c1_tt
                    } else if s == Signal::Net(gc.output) {
                        gc_tt
                    } else {
                        match s {
                            Signal::Const(ConstBit::Zero) => Tt::zero(n),
                            Signal::Const(ConstBit::One) => Tt::one(n),
                            _ => Tt::var(n, vars.iter().position(|&v| v == s).unwrap()),
                        }
                    };
                }
                let comp = Tt::eval_lut(n, par.table, &p_ins[..par.inputs.len()]);
                let n_removed = try_apply_3to2(sess, &par, c1, &gc, &comp, &vars, par_req);
                if n_removed > 0 {
                    removed += n_removed;
                    break 'chain;
                }
            }
        }
    }
    removed
}

fn try_apply_3to2(
    sess: &mut LutSession<'_>,
    par: &Lut,
    keep_child: &Lut,
    kill_child: &Lut,
    comp: &Tt,
    vars: &[Signal],
    par_req: u16,
) -> usize {
    let (ess_vars, ess_tt) = comp.reduce(vars);
    let n_ess = ess_vars.len();
    if n_ess <= 4 {
        let Some((red_vars, red_tt)) = comp.extract_lut4(vars) else {
            return 0;
        };
        if sess.lut_level(&red_vars) <= par_req
            && sess.rewrite_lut(par.cell, par.family, par.output, &red_vars, red_tt)
        {
            sess.kill_lut(keep_child.cell, keep_child.output);
            sess.kill_lut(kill_child.cell, kill_child.output);
            return 2;
        }
        return 0;
    }
    let ess_lvls: Vec<u16> = ess_vars.iter().map(|&s| sess.sig_level(s)).collect();
    let Some(plan) = ashenhurst_2lut(&ess_tt, &ess_vars, &ess_lvls, par_req) else {
        return 0;
    };
    let h_raw = [
        Signal::Net(keep_child.output),
        plan.h_free[0],
        plan.h_free[1],
        plan.h_free[2],
    ];
    let (h_in, h_tt) = reduce_lut4_inputs(&h_raw, plan.h_table);
    if sess.rewrite_lut(
        keep_child.cell,
        par.family,
        keep_child.output,
        &plan.g.inputs,
        plan.g.table,
    ) && sess.rewrite_lut(par.cell, par.family, par.output, &h_in, h_tt)
    {
        sess.kill_lut(kill_child.cell, kill_child.output);
        return 1;
    }
    0
}

/// Step 4b: 4..=6-LUT MFFC cone packing into 1, 2, or 3 LUT4s.
fn pass_mffc_wide(sess: &mut LutSession<'_>) -> usize {
    let mut removed = 0usize;
    let cell_count = sess.nl.cells.len();
    for ci in 0..cell_count {
        let par_id = CellId(ci as u32);
        let Some(par) = sess.editable_lut(par_id) else {
            continue;
        };
        if !sess.supports_arity(par.family, 4) {
            continue;
        }
        let par_req = sess.req_budget(par.output);
        let Some(mut leaves) = collect_vars(par.inputs.iter().copied(), None, 9) else {
            continue;
        };

        let mut cone: Vec<Lut> = vec![par.clone()];
        let mut cone_set: FxHashSet<CellId> = FxHashSet::default();
        cone_set.insert(par.cell);
        let mut snapshots: Vec<(Vec<Lut>, Vec<Signal>)> = Vec::new();

        while cone.len() < 6 {
            let mut best: Option<(isize, usize, Lut, Vec<Signal>)> = None;
            for (li, &sig) in leaves.iter().enumerate() {
                let Signal::Net(nid) = sig else { continue };
                if sess.is_external_net(nid) || sess.is_hard_mux_data_net(nid) {
                    continue;
                }
                let Some(drv) = sess.nl.nets[nid].driver.as_ref() else {
                    continue;
                };
                if cone_set.contains(&drv.cell) {
                    continue;
                }
                let Some(dg) = sess.editable_lut(drv.cell) else {
                    continue;
                };
                if dg.family != par.family {
                    continue;
                }
                if sess.nl.nets[nid]
                    .users
                    .iter()
                    .any(|u| !sess.is_dead(u.cell) && !cone_set.contains(&u.cell))
                {
                    continue;
                }
                let mut new_sigs = Vec::with_capacity(4);
                let mut bad = false;
                for &inp in &dg.inputs {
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
                if best
                    .as_ref()
                    .is_none_or(|b| (delta, dg.cell) < (b.0, b.2.cell))
                {
                    best = Some((delta, li, dg, new_sigs));
                }
            }
            let Some((_, li, dg, new_sigs)) = best else {
                break;
            };
            leaves.remove(li);
            leaves.extend(new_sigs);
            cone_set.insert(dg.cell);
            cone.push(dg);
            if cone.len() >= 4 && leaves.len() <= 9 {
                snapshots.push((cone.clone(), leaves.clone()));
            }
        }

        for (cone, leaves) in snapshots.into_iter().rev() {
            let n = leaves.len();
            let mut sig_tt: FxHashMap<Signal, Tt> = FxHashMap::default();
            sig_tt.insert(Signal::Const(ConstBit::Zero), Tt::zero(n));
            sig_tt.insert(Signal::Const(ConstBit::One), Tt::one(n));
            for (i, &s) in leaves.iter().enumerate() {
                sig_tt.insert(s, Tt::var(n, i));
            }
            for _ in 0..cone.len() {
                let mut progress = false;
                for g in &cone {
                    let out_sig = Signal::Net(g.output);
                    if sig_tt.contains_key(&out_sig) {
                        continue;
                    }
                    if g.inputs.iter().all(|s| sig_tt.contains_key(s)) {
                        let mut ins = [Tt::zero(n); 4];
                        for (dst, s) in ins.iter_mut().zip(g.inputs.iter()) {
                            *dst = sig_tt[s];
                        }
                        sig_tt.insert(out_sig, Tt::eval_lut(n, g.table, &ins[..g.inputs.len()]));
                        progress = true;
                    }
                }
                if !progress {
                    break;
                }
            }
            let Some(&raw_tt) = sig_tt.get(&Signal::Net(par.output)) else {
                continue;
            };
            let (ess_vars, ess_tt) = raw_tt.reduce(&leaves);
            let n_ess = ess_vars.len();
            let ess_lvls: Vec<u16> = ess_vars.iter().map(|&s| sess.sig_level(s)).collect();

            // Case 1: collapses to 1 LUT4.
            if n_ess <= 4 {
                let tt4 = (ess_tt.word(0) as u16) & (crate::truth_mask(n_ess) as u16);
                let new_lvl = sess.lut_level(&ess_vars);
                if new_lvl <= par_req
                    && sess.rewrite_lut(par.cell, par.family, par.output, &ess_vars, tt4)
                {
                    for g in cone.iter().skip(1) {
                        sess.kill_lut(g.cell, g.output);
                        removed += 1;
                    }
                    break;
                }
            }

            // Case 2: collapses to 2 LUT4s (`5..=7` vars).
            if (5..=7).contains(&n_ess)
                && let Some(plan) = ashenhurst_2lut(&ess_tt, &ess_vars, &ess_lvls, par_req)
            {
                let c1 = &cone[1];
                let h_raw = [
                    Signal::Net(c1.output),
                    plan.h_free[0],
                    plan.h_free[1],
                    plan.h_free[2],
                ];
                let (h_in, h_tt) = reduce_lut4_inputs(&h_raw, plan.h_table);
                if sess.rewrite_lut(c1.cell, par.family, c1.output, &plan.g.inputs, plan.g.table)
                    && sess.rewrite_lut(par.cell, par.family, par.output, &h_in, h_tt)
                {
                    for g in cone.iter().skip(2) {
                        sess.kill_lut(g.cell, g.output);
                        removed += 1;
                    }
                    break;
                }
            }

            // Case 3: collapses to 3 LUT4s (`5..=9` vars).
            if (5..=9).contains(&n_ess) {
                let c1 = &cone[1];
                let c2 = &cone[2];
                if let Some(plan) = ashenhurst_3lut(
                    &ess_tt,
                    &ess_vars,
                    &ess_lvls,
                    Signal::Net(c1.output),
                    par_req,
                ) {
                    let h2_raw = [
                        Signal::Net(c2.output),
                        plan.h2_free[0],
                        plan.h2_free[1],
                        plan.h2_free[2],
                    ];
                    let (h2_in, h2_tt) = reduce_lut4_inputs(&h2_raw, plan.h2_table);
                    if sess.rewrite_lut(
                        c1.cell,
                        par.family,
                        c1.output,
                        &plan.g.inputs,
                        plan.g.table,
                    ) && sess.rewrite_lut(
                        c2.cell,
                        par.family,
                        c2.output,
                        &plan.h1.inputs,
                        plan.h1.table,
                    ) && sess.rewrite_lut(par.cell, par.family, par.output, &h2_in, h2_tt)
                    {
                        for g in cone.iter().skip(3) {
                            sess.kill_lut(g.cell, g.output);
                            removed += 1;
                        }
                        break;
                    }
                } else if let Some(plan) = shannon_3lut(&ess_tt, &ess_vars, &ess_lvls, par_req) {
                    let top_in = [Signal::Net(c1.output), Signal::Net(c2.output), plan.sel];
                    if sess.rewrite_lut(
                        c1.cell,
                        par.family,
                        c1.output,
                        &plan.lo.inputs,
                        plan.lo.table,
                    ) && sess.rewrite_lut(
                        c2.cell,
                        par.family,
                        c2.output,
                        &plan.hi.inputs,
                        plan.hi.table,
                    ) && sess.rewrite_lut(par.cell, par.family, par.output, &top_in, 0b1100_1010)
                    {
                        for g in cone.iter().skip(3) {
                            sess.kill_lut(g.cell, g.output);
                            removed += 1;
                        }
                        break;
                    }
                }
            }
        }
    }
    removed
}

/// Step 5: Exact `<= 10`-leaf windowed ODC/SDC LUT resubstitution.
fn pass_window_exact(
    sess: &mut LutSession<'_>,
    use_dirty: bool,
    dirty_odc: &[bool],
    next_dirty: &mut [bool],
) -> (usize, usize) {
    let mut removed = 0usize;
    let mut changed = 0usize;
    let cell_count = sess.nl.cells.len();
    for ci in 0..cell_count {
        if use_dirty && !dirty_odc.get(ci).copied().unwrap_or(true) {
            continue;
        }
        let u_id = CellId(ci as u32);
        let Some(u) = sess.editable_lut(u_id) else {
            continue;
        };
        if sess.is_external_net(u.output) {
            continue;
        }
        let u_req = sess.req_budget(u.output);
        let Some(mut prover) = ExactProver::build(sess, &u, u_req) else {
            continue;
        };
        let hood = sess.neighborhood(u.cell, u.output);
        let outcome = try_window_moves(sess, &u, &mut prover, u_req);
        if outcome.is_changed() {
            sess.mark_cells_dirty(next_dirty, &hood);
            if !sess.is_dead(u.cell) {
                let after_hood = sess.neighborhood(u.cell, u.output);
                sess.mark_cells_dirty(next_dirty, &after_hood);
            }
            removed += outcome.removed();
            changed += 1;
        }
    }
    (removed, changed)
}
