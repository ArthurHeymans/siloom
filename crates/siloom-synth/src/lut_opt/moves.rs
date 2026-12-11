//! Unified windowed ODC/SDC move ladder (a..f) generic over [`WindowProver`]:
//! - (a) Constant collapse
//! - (b) Single-wire bypass
//! - (c) Fanout-1 child LUT absorption (`<= 6` combined -> `<= 4` inputs)
//! - (d) ODC/SDC pin removal (with buffer bypass and orphan child cleanup)
//! - (e) 1-divisor and 2-divisor resubstitution eliminating a fanout-1 child LUT
//! - (f) 2-child replacement (`-2` LUTs)

use siloom_ir::{ConstBit, Signal};

use super::session::{Lut, LutSession};
use super::tt::reduce_lut4_inputs;
use super::window::WindowProver;

/// Outcome of attempting windowed moves on one pivot LUT `u`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum MoveOutcome {
    Unchanged,
    /// Pivot was rewritten with fewer pins, without eliminating a LUT.
    Rewritten,
    /// `n >= 1` LUT cells were eliminated.
    Removed(usize),
}

impl MoveOutcome {
    pub(crate) const fn is_changed(self) -> bool {
        !matches!(self, Self::Unchanged)
    }

    pub(crate) const fn removed(self) -> usize {
        match self {
            Self::Removed(n) => n,
            Self::Unchanged | Self::Rewritten => 0,
        }
    }
}

/// Run the windowed ODC/SDC move ladder on `u` using `prover`.
pub(crate) fn try_window_moves<P: WindowProver>(
    sess: &mut LutSession<'_>,
    u: &Lut,
    prover: &mut P,
    u_req: u16,
) -> MoveOutcome {
    // (a) Constant collapse.
    if sess.can_eliminate_net(u.output)
        && let Some(cb) = prover.prove_const()
    {
        sess.redirect_and_kill(u.cell, u.output, Signal::Const(cb));
        return MoveOutcome::Removed(1);
    }

    if !prover.allow_multi_moves() {
        return MoveOutcome::Unchanged;
    }

    // (b) Single-wire bypass.
    if sess.can_eliminate_net(u.output) {
        let bypass_cands = prover.bypass_candidates().to_vec();
        for cand in bypass_cands {
            if prover.prove_wire(cand) {
                sess.redirect_and_kill(u.cell, u.output, cand);
                return MoveOutcome::Removed(1);
            }
        }
    }

    // (c) Fanout-1 child LUT absorption (`<= 6` combined -> `<= 4` inputs).
    if let Some(outcome) = try_absorb_child(sess, u, prover, u_req) {
        return outcome;
    }

    // (d) ODC/SDC pin removal (with buffer bypass and orphan child cleanup).
    if let Some(outcome) = try_drop_pin(sess, u, prover) {
        return outcome;
    }

    // (e) 1-divisor and 2-divisor resubstitution replacing a fanout-1 child LUT.
    if let Some(outcome) = try_resub_one_child(sess, u, prover, u_req) {
        return outcome;
    }

    // (f) 2-child replacement (`-2` LUTs).
    if let Some(outcome) = try_resub_two_children(sess, u, prover) {
        return outcome;
    }

    MoveOutcome::Unchanged
}

fn try_absorb_child<P: WindowProver>(
    sess: &mut LutSession<'_>,
    u: &Lut,
    prover: &mut P,
    u_req: u16,
) -> Option<MoveOutcome> {
    for &sig in &u.inputs {
        let Some(c) = sess.sole_user_child(u.cell, sig, Some(u.family)) else {
            continue;
        };
        let mut combined: Vec<Signal> = Vec::with_capacity(6);
        let mut ok_comb = true;
        for &s in u.inputs.iter().chain(c.inputs.iter()) {
            if s == Signal::Net(c.output)
                || matches!(s, Signal::Const(ConstBit::Zero | ConstBit::One))
            {
                continue;
            }
            if !prover.knows_signal(s) {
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
        let mut try_sub = |sub: &[Signal]| -> Option<MoveOutcome> {
            let new_lvl = sess.lut_level(sub);
            if new_lvl > u_req {
                return None;
            }
            let new_tt = prover.fit(sub)?;
            let (red_in, red_tt) = reduce_lut4_inputs(sub, new_tt);
            if red_in.contains(&Signal::Net(c.output)) {
                return None;
            }
            if sess.rewrite_lut(u.cell, u.family, u.output, &red_in, red_tt) {
                debug_assert!(sess.live_users(c.output).is_empty());
                sess.kill_lut(c.cell, c.output);
                return Some(MoveOutcome::Removed(1));
            }
            None
        };

        match combined.len() {
            0..=4 => {
                if let Some(out) = try_sub(&combined) {
                    return Some(out);
                }
            }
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
                    if let Some(out) = try_sub(&buf) {
                        return Some(out);
                    }
                }
            }
            6 => {
                let mut buf = [Signal::Const(ConstBit::Zero); 4];
                for d0 in 0..6 {
                    for d1 in (d0 + 1)..6 {
                        let mut bi = 0;
                        for (j, &s) in combined.iter().enumerate() {
                            if j != d0 && j != d1 {
                                buf[bi] = s;
                                bi += 1;
                            }
                        }
                        if let Some(out) = try_sub(&buf) {
                            return Some(out);
                        }
                    }
                }
            }
            _ => {}
        }
    }
    None
}

fn try_drop_pin<P: WindowProver>(
    sess: &mut LutSession<'_>,
    u: &Lut,
    prover: &mut P,
) -> Option<MoveOutcome> {
    if u.inputs.len() <= 1 {
        return None;
    }
    for drop_idx in 0..u.inputs.len() {
        let dropped_sig = u.inputs[drop_idx];
        let sub_sigs: Vec<Signal> = u
            .inputs
            .iter()
            .enumerate()
            .filter_map(|(i, &s)| (i != drop_idx).then_some(s))
            .collect();
        let Some(new_tt) = prover.fit(&sub_sigs) else {
            continue;
        };
        let (red_in, red_tt) = reduce_lut4_inputs(&sub_sigs, new_tt);

        // If dropping a pin turns `u` into an identity buffer (`F = I0`) and `u`
        // may be eliminated, bypass it directly instead of leaving a LUT1.
        if red_in.len() == 1
            && red_tt == 0b10
            && sess.can_eliminate_net(u.output)
            && matches!(red_in[0], Signal::Net(n) if sess.is_cycle_free_divisor(u.output, n))
        {
            sess.redirect_and_kill(u.cell, u.output, red_in[0]);
            let mut removed = 1usize;
            if let Signal::Net(dn) = dropped_sig
                && !sess.is_external_net(dn)
                && sess.live_users(dn).is_empty()
                && let Some(drv_cell) = sess.nl.nets[dn].driver.as_ref().map(|d| d.cell)
                && sess.editable_lut(drv_cell).is_some()
            {
                sess.kill_lut(drv_cell, dn);
                removed += 1;
            }
            return Some(MoveOutcome::Removed(removed));
        }

        if !sess.rewrite_lut(u.cell, u.family, u.output, &red_in, red_tt) {
            continue;
        }
        if let Signal::Net(dn) = dropped_sig
            && !sess.is_external_net(dn)
            && sess.live_users(dn).is_empty()
            && let Some(drv_cell) = sess.nl.nets[dn].driver.as_ref().map(|d| d.cell)
            && sess.editable_lut(drv_cell).is_some()
        {
            sess.kill_lut(drv_cell, dn);
            return Some(MoveOutcome::Removed(1));
        }
        return Some(MoveOutcome::Rewritten);
    }
    None
}

fn try_resub_one_child<P: WindowProver>(
    sess: &mut LutSession<'_>,
    u: &Lut,
    prover: &mut P,
    u_req: u16,
) -> Option<MoveOutcome> {
    let arity = u.inputs.len();
    let cands: Vec<Signal> = prover.candidates().to_vec();
    if cands.is_empty() {
        return None;
    }

    for (rep_idx, &sig) in u.inputs.iter().enumerate() {
        let Some(c) = sess.sole_user_child(u.cell, sig, None) else {
            continue;
        };
        let mut sub_sigs = [Signal::Const(ConstBit::Zero); 4];
        sub_sigs[..arity].copy_from_slice(&u.inputs);

        // 1-divisor replacement.
        for &cand in &cands {
            if cand == Signal::Net(c.output) {
                continue;
            }
            sub_sigs[rep_idx] = cand;
            if sub_sigs[..arity].contains(&Signal::Net(c.output)) {
                continue;
            }
            let new_lvl = sess.lut_level(&sub_sigs[..arity]);
            if new_lvl > u_req {
                continue;
            }
            let Some(new_tt) = prover.fit(&sub_sigs[..arity]) else {
                continue;
            };
            let (red_in, red_tt) = reduce_lut4_inputs(&sub_sigs[..arity], new_tt);
            if sess.rewrite_lut(u.cell, u.family, u.output, &red_in, red_tt) {
                debug_assert!(sess.live_users(c.output).is_empty());
                sess.kill_lut(c.cell, c.output);
                return Some(MoveOutcome::Removed(1));
            }
        }

        // 2-divisor replacement when `u` has a free pin (`arity <= 3`).
        if arity <= 3
            && prover.has_enough_care_for_multi()
            && cands.len() >= 2
            && !prover.budget_exhausted()
        {
            let cap = cands.len().min(prover.pair_cap());
            let new_arity = arity + 1;
            for i0 in 0..cap {
                if prover.budget_exhausted() {
                    break;
                }
                if cands[i0] == Signal::Net(c.output) {
                    continue;
                }
                sub_sigs[rep_idx] = cands[i0];
                if sub_sigs[..arity].contains(&Signal::Net(c.output)) {
                    continue;
                }
                for &sig1 in cands[..cap].iter().skip(i0 + 1) {
                    if prover.budget_exhausted() {
                        break;
                    }
                    if sig1 == Signal::Net(c.output) {
                        continue;
                    }
                    sub_sigs[arity] = sig1;
                    let new_lvl = sess.lut_level(&sub_sigs[..new_arity]);
                    if new_lvl > u_req {
                        continue;
                    }
                    let Some(new_tt) = prover.fit(&sub_sigs[..new_arity]) else {
                        continue;
                    };
                    let (red_in, red_tt) = reduce_lut4_inputs(&sub_sigs[..new_arity], new_tt);
                    if sess.rewrite_lut(u.cell, u.family, u.output, &red_in, red_tt) {
                        debug_assert!(sess.live_users(c.output).is_empty());
                        sess.kill_lut(c.cell, c.output);
                        return Some(MoveOutcome::Removed(1));
                    }
                }
            }
        }
    }
    None
}

fn try_resub_two_children<P: WindowProver>(
    sess: &mut LutSession<'_>,
    u: &Lut,
    prover: &mut P,
) -> Option<MoveOutcome> {
    let arity = u.inputs.len();
    if arity < 2 || !prover.has_enough_care_for_multi() || prover.budget_exhausted() {
        return None;
    }
    let cands: Vec<Signal> = prover.candidates().to_vec();
    if cands.len() < 2 {
        return None;
    }

    let mut fo1_children: Vec<(usize, Lut)> = Vec::with_capacity(4);
    for (idx, &sig) in u.inputs.iter().enumerate() {
        if let Some(c) = sess.sole_user_child(u.cell, sig, None)
            && !fo1_children.iter().any(|(_, prev)| prev.cell == c.cell)
        {
            fo1_children.push((idx, c));
        }
    }
    if fo1_children.len() < 2 {
        return None;
    }

    let cap = cands.len().min(prover.pair_cap());
    for a in 0..fo1_children.len() {
        for b in (a + 1)..fo1_children.len() {
            if prover.budget_exhausted() {
                return None;
            }
            let (i1, ref c1) = fo1_children[a];
            let (i2, ref c2) = fo1_children[b];
            let mut sub_sigs = [Signal::Const(ConstBit::Zero); 4];
            sub_sigs[..arity].copy_from_slice(&u.inputs);
            for c0_idx in 0..cap {
                if prover.budget_exhausted() {
                    return None;
                }
                let sig0 = cands[c0_idx];
                if sig0 == Signal::Net(c1.output) || sig0 == Signal::Net(c2.output) {
                    continue;
                }
                sub_sigs[i1] = sig0;
                for &sig1 in cands[..cap].iter().skip(c0_idx + 1) {
                    if prover.budget_exhausted() {
                        return None;
                    }
                    if sig1 == Signal::Net(c1.output) || sig1 == Signal::Net(c2.output) {
                        continue;
                    }
                    sub_sigs[i2] = sig1;
                    if sub_sigs[..arity].contains(&Signal::Net(c1.output))
                        || sub_sigs[..arity].contains(&Signal::Net(c2.output))
                    {
                        continue;
                    }
                    let Some(new_tt) = prover.fit(&sub_sigs[..arity]) else {
                        continue;
                    };
                    let (red_in, red_tt) = reduce_lut4_inputs(&sub_sigs[..arity], new_tt);
                    if sess.rewrite_lut(u.cell, u.family, u.output, &red_in, red_tt) {
                        debug_assert!(sess.live_users(c1.output).is_empty());
                        debug_assert!(sess.live_users(c2.output).is_empty());
                        sess.kill_lut(c1.cell, c1.output);
                        sess.kill_lut(c2.cell, c2.output);
                        return Some(MoveOutcome::Removed(2));
                    }
                }
            }
        }
    }
    None
}
