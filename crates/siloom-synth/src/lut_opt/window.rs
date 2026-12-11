//! Shared structural TFI/TFO/side-divisor window and the two windowed
//! ODC/SDC provers:
//! - [`ExactProver`]: exact `<= 10`-leaf [`Tt`] truth-table evaluation (used by `pack_luts`).
//! - [`SimSatProver`]: 1024-bit random simulation filter + lazy [`IncrementalSolver`]
//!   window miter (used by `optimize_mfs2`).

use std::collections::VecDeque;

use rustc_hash::{FxHashMap, FxHashSet};
use siloom_ir::{CellId, ConstBit, NetId, Signal};

use super::session::{Lut, LutSession};
use super::tt::{MAX_TT_VARS, Tt};
use crate::{sat, splitmix64};

const MAX_TFO_USERS: usize = 4;
const MAX_TFI_LUTS: usize = 24;
const MAX_TFI_DEPTH: usize = 3;
const MAX_EXACT_SIDE_DIVISORS: usize = 24;
const MAX_SAT_SIDE_DIVISORS: usize = 20;
const SAT_BUDGET_PER_CALL: u64 = 2_000;
const MAX_SAT_CALLS_PER_NODE: usize = 48;
const SIM_WORDS: usize = 16;

type SimVec = [u64; SIM_WORDS];

/// Observability fanout structure of the pivot LUT `u`.
pub(crate) enum Tfo {
    /// Pivot drives a top port, inout, or non-LUT cell (always observable).
    AlwaysObservable,
    /// All `1..=4` live users of `u` are LUTs.
    One(Vec<Lut>),
    /// Single LUT user `w` whose own `1..=4` live users are all LUTs `zs`.
    Two { w: Lut, zs: Vec<Lut> },
}

impl Tfo {
    fn collect(sess: &LutSession<'_>, u: &Lut, require_all_luts: bool) -> Option<Self> {
        if sess.is_external_net(u.output) {
            return if require_all_luts {
                None
            } else {
                Some(Self::AlwaysObservable)
            };
        }
        let mut tfo1: Vec<Lut> = Vec::new();
        let mut all_luts = true;
        for usr in &sess.nl.nets[u.output].users {
            if sess.is_dead(usr.cell) {
                continue;
            }
            if usr.cell == u.cell || tfo1.len() >= MAX_TFO_USERS {
                all_luts = false;
                break;
            }
            if tfo1.iter().any(|l| l.cell == usr.cell) {
                continue;
            }
            if let Some(w) = sess.live_lut(usr.cell) {
                tfo1.push(w);
            } else {
                all_luts = false;
                break;
            }
        }
        if !all_luts || tfo1.is_empty() {
            return if require_all_luts {
                None
            } else {
                Some(Self::AlwaysObservable)
            };
        }
        // Check 2-level TFO when `u` has a single LUT user `w`.
        if tfo1.len() == 1 && !sess.is_external_net(tfo1[0].output) {
            let w_cell = tfo1[0].cell;
            let w_out = tfo1[0].output;
            let mut zs: Vec<Lut> = Vec::new();
            let mut z_ok = true;
            for usr in &sess.nl.nets[w_out].users {
                if sess.is_dead(usr.cell) {
                    continue;
                }
                if usr.cell == u.cell || usr.cell == w_cell || zs.len() >= MAX_TFO_USERS {
                    z_ok = false;
                    break;
                }
                if zs.iter().any(|l| l.cell == usr.cell) {
                    continue;
                }
                if let Some(z) = sess.live_lut(usr.cell) {
                    zs.push(z);
                } else {
                    z_ok = false;
                    break;
                }
            }
            if z_ok && !zs.is_empty() {
                let w = tfo1.pop().unwrap();
                return Some(Self::Two { w, zs });
            }
        }
        Some(Self::One(tfo1))
    }

    fn all_inputs(&self) -> impl Iterator<Item = Signal> + '_ {
        let (a, b): (&[Lut], &[Lut]) = match self {
            Self::AlwaysObservable => (&[], &[]),
            Self::One(ws) => (ws, &[]),
            Self::Two { w, zs } => (std::slice::from_ref(w), zs),
        };
        a.iter()
            .chain(b.iter())
            .flat_map(|l| l.inputs.iter().copied())
    }

    fn contains_cell(&self, cid: CellId) -> bool {
        match self {
            Self::AlwaysObservable => false,
            Self::One(ws) => ws.iter().any(|l| l.cell == cid),
            Self::Two { w, zs } => w.cell == cid || zs.iter().any(|l| l.cell == cid),
        }
    }
}

/// Prover interface consumed by [`super::moves::try_window_moves`].
pub(crate) trait WindowProver {
    /// Deterministic candidate divisor signals (excluding `u_out` and `u.inputs`),
    /// sorted by `(level, net_id)` and already cycle-free.
    fn candidates(&self) -> &[Signal];
    /// Deterministic single-wire bypass candidates sorted by `(level, net_id)`.
    fn bypass_candidates(&self) -> &[Signal];
    /// Whether `sig` is modeled inside this window (required for child absorption).
    fn knows_signal(&self, sig: Signal) -> bool;
    /// Whether multi-input moves (bypass, absorb, pin-drop, resub) should run.
    fn allow_multi_moves(&self) -> bool;
    /// Whether enough care patterns exist for 2-divisor / 2-child searches.
    fn has_enough_care_for_multi(&self) -> bool;
    /// Candidate cap for quadratic pair searches (`16` exact, `6` SAT).
    fn pair_cap(&self) -> usize;
    /// Whether the SAT call budget is exhausted.
    fn budget_exhausted(&self) -> bool;
    /// Prove whether `u` is constant `0` or `1` under the observability care set.
    fn prove_const(&mut self) -> Option<ConstBit>;
    /// Prove whether `u == cand` under the observability care set.
    fn prove_wire(&mut self, cand: Signal) -> bool;
    /// Prove whether `u` is a Boolean function of `support` (`len <= 4`) under the
    /// observability care set, returning its exact `u16` truth table.
    fn fit(&mut self, support: &[Signal]) -> Option<u16>;
}

/// Exact `<= 10`-leaf truth-table prover for `pack_luts`.
pub(crate) struct ExactProver {
    sig_tts: FxHashMap<Signal, Tt>,
    u_tt: Tt,
    care: Tt,
    candidates: Vec<Signal>,
    bypass_cands: Vec<Signal>,
}

impl ExactProver {
    pub(crate) fn build(sess: &LutSession<'_>, u: &Lut, u_req: u16) -> Option<Self> {
        let mut tfo = Tfo::collect(sess, u, true)?;

        let mut w_leaves: Vec<Signal> = Vec::with_capacity(MAX_TT_VARS);
        let u_out_sig = Signal::Net(u.output);
        let add_sig = |sig: Signal, leaves: &mut Vec<Signal>, skip_w: Option<Signal>| -> bool {
            if sig == u_out_sig
                || Some(sig) == skip_w
                || matches!(sig, Signal::Const(ConstBit::Zero | ConstBit::One))
            {
                return true;
            }
            if matches!(sig, Signal::Const(_)) {
                return false;
            }
            if !leaves.contains(&sig) {
                if leaves.len() >= MAX_TT_VARS {
                    return false;
                }
                leaves.push(sig);
            }
            true
        };

        // If 2-level TFO overflows 10 leaves, fall back to 1-level TFO.
        if let Tfo::Two { w, .. } = &tfo {
            let mut probe = Vec::with_capacity(MAX_TT_VARS);
            let w_sig = Signal::Net(w.output);
            let ok = u
                .inputs
                .iter()
                .copied()
                .chain(tfo.all_inputs())
                .all(|s| add_sig(s, &mut probe, Some(w_sig)));
            if !ok {
                if let Tfo::Two { w, .. } = tfo {
                    tfo = Tfo::One(vec![w]);
                }
            } else {
                w_leaves = probe;
            }
        }
        if w_leaves.is_empty() {
            for sig in u.inputs.iter().copied().chain(tfo.all_inputs()) {
                if !add_sig(sig, &mut w_leaves, None) {
                    return None;
                }
            }
        }

        // Expand 1 level of TFI LUTs into `w_leaves` while staying `<= 10` leaves.
        let mut tfi_luts: Vec<Lut> = Vec::new();
        let mut tfi_set: FxHashSet<CellId> = FxHashSet::default();
        tfi_set.insert(u.cell);
        for _ in 0..8 {
            let mut best: Option<(isize, usize, Lut, Vec<Signal>)> = None;
            for (li, &sig) in w_leaves.iter().enumerate() {
                let Signal::Net(nid) = sig else { continue };
                let Some(drv) = sess.nl.nets[nid].driver.as_ref() else {
                    continue;
                };
                if tfi_set.contains(&drv.cell) || tfo.contains_cell(drv.cell) {
                    continue;
                }
                let Some(dg) = sess.live_lut(drv.cell) else {
                    continue;
                };
                if !sess.is_cycle_free_divisor(u.output, nid) {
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
                        Signal::Net(in_n) => {
                            if in_n == u.output {
                                bad = true;
                                break;
                            }
                            if !w_leaves.contains(&inp) && !new_sigs.contains(&inp) {
                                new_sigs.push(inp);
                            }
                        }
                    }
                }
                if bad || w_leaves.len() - 1 + new_sigs.len() > MAX_TT_VARS {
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
            w_leaves.remove(li);
            w_leaves.extend(new_sigs);
            tfi_set.insert(dg.cell);
            tfi_luts.push(dg);
        }

        let n_vars = w_leaves.len();
        let mut sig_tts: FxHashMap<Signal, Tt> = FxHashMap::default();
        sig_tts.insert(Signal::Const(ConstBit::Zero), Tt::zero(n_vars));
        sig_tts.insert(Signal::Const(ConstBit::One), Tt::one(n_vars));
        for (vi, &leaf) in w_leaves.iter().enumerate() {
            sig_tts.insert(leaf, Tt::var(n_vars, vi));
        }

        let eval_gate = |g: &Lut, map: &FxHashMap<Signal, Tt>| -> Option<Tt> {
            let mut ins = [Tt::zero(n_vars); 4];
            for (k, s) in g.inputs.iter().enumerate() {
                ins[k] = *map.get(s)?;
            }
            Some(Tt::eval_lut(n_vars, g.table, &ins[..g.inputs.len()]))
        };

        for g in tfi_luts.iter().rev() {
            let tt = eval_gate(g, &sig_tts)?;
            sig_tts.insert(Signal::Net(g.output), tt);
        }

        // Collect up to 2 hops of side-divisor LUTs whose inputs are already in `sig_tts`.
        let mut side_seen: FxHashSet<CellId> = FxHashSet::default();
        side_seen.insert(u.cell);
        for g in &tfi_luts {
            side_seen.insert(g.cell);
        }
        let mut side_added = 0usize;
        for _hop in 0..2 {
            let mut known_nets: Vec<NetId> = sig_tts
                .keys()
                .filter_map(|s| match *s {
                    Signal::Net(n) => Some(n),
                    Signal::Const(_) => None,
                })
                .collect();
            known_nets.sort_unstable();
            let before = side_added;
            for kn in known_nets {
                if side_added >= MAX_EXACT_SIDE_DIVISORS {
                    break;
                }
                if sess.nl.nets[kn].users.len() > 64 {
                    continue;
                }
                for usr in &sess.nl.nets[kn].users {
                    if side_added >= MAX_EXACT_SIDE_DIVISORS {
                        break;
                    }
                    let dc = usr.cell;
                    if tfo.contains_cell(dc) || !side_seen.insert(dc) {
                        continue;
                    }
                    let Some(dg) = sess.live_lut(dc) else {
                        continue;
                    };
                    if sig_tts.contains_key(&Signal::Net(dg.output))
                        || sess.levels[dg.output.0 as usize] > u_req
                        || !dg.inputs.iter().all(|s| sig_tts.contains_key(s))
                        || !sess.is_cycle_free_divisor(u.output, dg.output)
                    {
                        continue;
                    }
                    if let Some(d_tt) = eval_gate(&dg, &sig_tts) {
                        sig_tts.insert(Signal::Net(dg.output), d_tt);
                        side_added += 1;
                    }
                }
            }
            if side_added == before || side_added >= MAX_EXACT_SIDE_DIVISORS {
                break;
            }
        }

        let u_tt = eval_gate(u, &sig_tts)?;

        // Compute exact observability care set through `tfo`.
        let care = Self::compute_care(n_vars, u.output, &u_tt, &tfo, &sig_tts)?;
        let nw = care.words_len();
        let all_known: Vec<Signal> = sig_tts.keys().copied().collect();
        let mut candidates: Vec<Signal> = Vec::new();
        let mut bypass_cands: Vec<Signal> = Vec::new();
        for sig in all_known {
            let Signal::Net(cn) = sig else { continue };
            if cn == u.output || !sess.is_cycle_free_divisor(u.output, cn) {
                continue;
            }
            let lvl = sess.levels[cn.0 as usize];
            if lvl <= u_req {
                let ctt = sig_tts[&sig];
                if (0..nw).all(|w| ((ctt.word(w) ^ u_tt.word(w)) & care.word(w)) == 0) {
                    bypass_cands.push(sig);
                }
            }
            if lvl < u_req && !u.inputs.contains(&sig) {
                candidates.push(sig);
            }
        }
        // Sort deterministically by `(level, net_id)`.
        candidates.sort_unstable_by_key(|&s| (sess.sig_level(s), net_id_key(s)));
        bypass_cands.sort_unstable_by_key(|&s| (sess.sig_level(s), net_id_key(s)));

        Some(Self {
            sig_tts,
            u_tt,
            care,
            candidates,
            bypass_cands,
        })
    }

    fn compute_care(
        n_vars: usize,
        u_out: NetId,
        u_tt: &Tt,
        tfo: &Tfo,
        sig_tts: &FxHashMap<Signal, Tt>,
    ) -> Option<Tt> {
        let nw = Tt::words_for(n_vars);
        let u_sig = Signal::Net(u_out);
        let u_neg = {
            let mask = Tt::valid_mask(n_vars);
            let mut w = [0u64; 16];
            for (i, slot) in w.iter_mut().enumerate().take(nw) {
                *slot = (!u_tt.word(i)) & mask;
            }
            Tt::from_words(n_vars, w)
        };
        let eval_pair = |g: &Lut, extra: Option<(Signal, Tt, Tt)>| -> Option<(Tt, Tt)> {
            let mut in_p = [Tt::zero(n_vars); 4];
            let mut in_n = [Tt::zero(n_vars); 4];
            for (k, &s) in g.inputs.iter().enumerate() {
                if s == u_sig {
                    in_p[k] = *u_tt;
                    in_n[k] = u_neg;
                } else if let Some((es, ep, en)) = extra
                    && s == es
                {
                    in_p[k] = ep;
                    in_n[k] = en;
                } else {
                    let t = *sig_tts.get(&s)?;
                    in_p[k] = t;
                    in_n[k] = t;
                }
            }
            let k = g.inputs.len();
            Some((
                Tt::eval_lut(n_vars, g.table, &in_p[..k]),
                Tt::eval_lut(n_vars, g.table, &in_n[..k]),
            ))
        };

        let mut care = Tt::zero(n_vars);
        match tfo {
            Tfo::AlwaysObservable => return Some(Tt::one(n_vars)),
            Tfo::One(ws) => {
                for w in ws {
                    let (p, n) = eval_pair(w, None)?;
                    for i in 0..nw {
                        care.set_word_or(i, p.word(i) ^ n.word(i));
                    }
                }
            }
            Tfo::Two { w, zs } => {
                let (wp, wn) = eval_pair(w, None)?;
                let w_sig = Signal::Net(w.output);
                for z in zs {
                    let (zp, zn) = eval_pair(z, Some((w_sig, wp, wn)))?;
                    for i in 0..nw {
                        care.set_word_or(i, zp.word(i) ^ zn.word(i));
                    }
                }
            }
        }
        Some(care)
    }
}

impl WindowProver for ExactProver {
    fn candidates(&self) -> &[Signal] {
        &self.candidates
    }

    fn bypass_candidates(&self) -> &[Signal] {
        &self.bypass_cands
    }

    fn knows_signal(&self, sig: Signal) -> bool {
        self.sig_tts.contains_key(&sig)
    }

    fn allow_multi_moves(&self) -> bool {
        true
    }

    fn has_enough_care_for_multi(&self) -> bool {
        true
    }

    fn pair_cap(&self) -> usize {
        16
    }

    fn budget_exhausted(&self) -> bool {
        false
    }

    fn prove_const(&mut self) -> Option<ConstBit> {
        let nw = self.care.words_len();
        if (0..nw).all(|w| (self.u_tt.word(w) & self.care.word(w)) == 0) {
            Some(ConstBit::Zero)
        } else if (0..nw).all(|w| (!self.u_tt.word(w) & self.care.word(w)) == 0) {
            Some(ConstBit::One)
        } else {
            None
        }
    }

    fn prove_wire(&mut self, cand: Signal) -> bool {
        let Some(&ctt) = self.sig_tts.get(&cand) else {
            return false;
        };
        let nw = self.care.words_len();
        (0..nw).all(|w| ((ctt.word(w) ^ self.u_tt.word(w)) & self.care.word(w)) == 0)
    }

    fn fit(&mut self, support: &[Signal]) -> Option<u16> {
        let mut sub_tts = [Tt::zero(self.u_tt.n_vars()); 4];
        for (dst, s) in sub_tts.iter_mut().zip(support.iter()) {
            *dst = *self.sig_tts.get(s)?;
        }
        Tt::fit_under_care(&self.u_tt, &self.care, &sub_tts[..support.len()])
    }
}

/// SAT-backed windowed ODC/SDC prover for `optimize_mfs2`.
pub(crate) struct SimSatProver {
    u: Lut,
    tfi: Vec<Lut>,
    side: Vec<Lut>,
    tfo: Tfo,
    sim: FxHashMap<Signal, SimVec>,
    u_sim: SimVec,
    care_sim: SimVec,
    care_pop: u32,
    candidates: Vec<Signal>,
    bypass_cands: Vec<Signal>,
    cnf: Option<WindowCnf>,
    calls_left: usize,
}

impl SimSatProver {
    pub(crate) fn build(sess: &LutSession<'_>, u: Lut, u_req: u16) -> Option<Self> {
        let tfo = Tfo::collect(sess, &u, false)?;

        // 1. Collect TFI LUTs via BFS up to MAX_TFI_DEPTH / MAX_TFI_LUTS.
        let mut tfi: Vec<Lut> = Vec::new();
        let mut tfi_set: FxHashSet<CellId> = FxHashSet::default();
        tfi_set.insert(u.cell);
        let mut q: VecDeque<(Signal, usize)> = VecDeque::new();
        for &sig in &u.inputs {
            q.push_back((sig, 1));
        }
        for sig in tfo.all_inputs() {
            if sig != Signal::Net(u.output) {
                q.push_back((sig, 1));
            }
        }
        while let Some((sig, depth)) = q.pop_front() {
            if tfi.len() >= MAX_TFI_LUTS || depth > MAX_TFI_DEPTH {
                continue;
            }
            let Signal::Net(nid) = sig else { continue };
            let Some(drv) = sess.nl.nets[nid].driver.as_ref() else {
                continue;
            };
            if tfi_set.contains(&drv.cell) || tfo.contains_cell(drv.cell) {
                continue;
            }
            let Some(dg) = sess.live_lut(drv.cell) else {
                continue;
            };
            if dg.inputs.contains(&Signal::Net(u.output))
                || !sess.is_cycle_free_divisor(u.output, nid)
            {
                continue;
            }
            tfi_set.insert(dg.cell);
            if depth < MAX_TFI_DEPTH {
                for &inp in &dg.inputs {
                    if inp != Signal::Net(u.output) {
                        q.push_back((inp, depth + 1));
                    }
                }
            }
            tfi.push(dg);
        }

        // 2. Collect window leaves and run 1024-bit deterministic random simulation.
        let mut sim: FxHashMap<Signal, SimVec> = FxHashMap::default();
        sim.insert(Signal::Const(ConstBit::Zero), [0u64; SIM_WORDS]);
        sim.insert(Signal::Const(ConstBit::One), [u64::MAX; SIM_WORDS]);

        let tfi_outs: FxHashSet<NetId> = tfi.iter().map(|g| g.output).collect();
        let w_out_net = match &tfo {
            Tfo::Two { w, .. } => Some(w.output),
            _ => None,
        };
        let mut seed_counter = 1u64;
        let mut ensure_leaf = |sig: Signal| -> bool {
            if sig == Signal::Net(u.output)
                || matches!(sig, Signal::Const(ConstBit::Zero | ConstBit::One))
            {
                return true;
            }
            if matches!(sig, Signal::Const(_)) {
                return false;
            }
            if let Signal::Net(n) = sig
                && (tfi_outs.contains(&n) || Some(n) == w_out_net)
            {
                return true;
            }
            sim.entry(sig).or_insert_with(|| {
                seed_counter += 1;
                random_sim(seed_counter)
            });
            true
        };

        for &sig in &u.inputs {
            if !ensure_leaf(sig) {
                return None;
            }
        }
        for sig in tfo.all_inputs() {
            if !ensure_leaf(sig) {
                return None;
            }
        }
        for g in &tfi {
            for &sig in &g.inputs {
                if !ensure_leaf(sig) {
                    return None;
                }
            }
        }

        // Evaluate TFI LUTs in topological order (iterate to fixed point over `tfi`).
        let mut tfi_order: Vec<Lut> = Vec::with_capacity(tfi.len());
        let mut tfi_done = vec![false; tfi.len()];
        for _ in 0..=tfi.len() {
            let mut progress = false;
            for (idx, g) in tfi.iter().enumerate() {
                if tfi_done[idx] {
                    continue;
                }
                if g.inputs.iter().all(|s| sim.contains_key(s)) {
                    let sv = eval_lut_sim_map(g, &sim);
                    sim.insert(Signal::Net(g.output), sv);
                    tfi_done[idx] = true;
                    tfi_order.push(g.clone());
                    progress = true;
                }
            }
            if !progress {
                break;
            }
        }
        // Any remaining cyclic/unready TFI nodes become free leaves.
        for (idx, g) in tfi.iter().enumerate() {
            if !tfi_done[idx] {
                seed_counter += 1;
                sim.entry(Signal::Net(g.output))
                    .or_insert_with(|| random_sim(seed_counter));
            }
        }

        // 3. Collect up to 2 hops of side-divisor LUTs whose inputs are all in `sim`.
        let mut side: Vec<Lut> = Vec::new();
        let mut side_seen = tfi_set;
        for _hop in 0..2 {
            let mut known_nets: Vec<NetId> = sim
                .keys()
                .filter_map(|s| match *s {
                    Signal::Net(n) => Some(n),
                    Signal::Const(_) => None,
                })
                .collect();
            known_nets.sort_unstable();
            let before = side.len();
            for kn in known_nets {
                if side.len() >= MAX_SAT_SIDE_DIVISORS {
                    break;
                }
                if sess.nl.nets[kn].users.len() > 64 {
                    continue;
                }
                for usr in &sess.nl.nets[kn].users {
                    if side.len() >= MAX_SAT_SIDE_DIVISORS {
                        break;
                    }
                    let dc = usr.cell;
                    if tfo.contains_cell(dc) || !side_seen.insert(dc) {
                        continue;
                    }
                    let Some(dg) = sess.live_lut(dc) else {
                        continue;
                    };
                    if sim.contains_key(&Signal::Net(dg.output))
                        || sess.levels[dg.output.0 as usize] > u_req
                        || !dg.inputs.iter().all(|s| sim.contains_key(s))
                        || !sess.is_cycle_free_divisor(u.output, dg.output)
                    {
                        continue;
                    }
                    let sv = eval_lut_sim_map(&dg, &sim);
                    sim.insert(Signal::Net(dg.output), sv);
                    side.push(dg);
                }
            }
            if side.len() == before || side.len() >= MAX_SAT_SIDE_DIVISORS {
                break;
            }
        }

        if !u.inputs.iter().all(|s| sim.contains_key(s)) {
            return None;
        }
        let u_sim = eval_lut_sim_map(&u, &sim);
        let care_sim = compute_sim_care(u.output, u_sim, &tfo, &sim)?;
        let care_pop: u32 = care_sim.iter().map(|w| w.count_ones()).sum();

        // Pre-sort deterministic candidate lists.
        let mut candidates: Vec<Signal> = Vec::new();
        let mut bypass_cands: Vec<Signal> = Vec::new();
        for (&sig, &sv) in &sim {
            let Signal::Net(cn) = sig else { continue };
            if cn == u.output || !sess.is_cycle_free_divisor(u.output, cn) {
                continue;
            }
            let lvl = sess.levels[cn.0 as usize];
            if lvl <= u_req && (0..SIM_WORDS).all(|w| ((sv[w] ^ u_sim[w]) & care_sim[w]) == 0) {
                bypass_cands.push(sig);
            }
            if lvl < u_req && !u.inputs.contains(&sig) {
                candidates.push(sig);
            }
        }
        candidates.sort_unstable_by_key(|&s| (sess.sig_level(s), net_id_key(s)));
        candidates.truncate(12);
        bypass_cands.sort_unstable_by_key(|&s| (sess.sig_level(s), net_id_key(s)));
        bypass_cands.truncate(8);

        Some(Self {
            u,
            tfi: tfi_order,
            side,
            tfo,
            sim,
            u_sim,
            care_sim,
            care_pop,
            candidates,
            bypass_cands,
            cnf: None,
            calls_left: MAX_SAT_CALLS_PER_NODE,
        })
    }

    fn cnf(&mut self) -> &mut WindowCnf {
        self.cnf
            .get_or_insert_with(|| WindowCnf::build(&self.u, &self.tfi, &self.side, &self.tfo))
    }
}

impl WindowProver for SimSatProver {
    fn candidates(&self) -> &[Signal] {
        &self.candidates
    }

    fn bypass_candidates(&self) -> &[Signal] {
        &self.bypass_cands
    }

    fn knows_signal(&self, sig: Signal) -> bool {
        self.sim.contains_key(&sig)
    }

    fn allow_multi_moves(&self) -> bool {
        self.care_pop >= 16
    }

    fn has_enough_care_for_multi(&self) -> bool {
        self.care_pop >= 64
    }

    fn pair_cap(&self) -> usize {
        6
    }

    fn budget_exhausted(&self) -> bool {
        self.calls_left == 0
    }

    fn prove_const(&mut self) -> Option<ConstBit> {
        let zero_sim = (0..SIM_WORDS).all(|w| (self.u_sim[w] & self.care_sim[w]) == 0);
        let one_sim = (0..SIM_WORDS).all(|w| (!self.u_sim[w] & self.care_sim[w]) == 0);
        if !zero_sim && !one_sim {
            return None;
        }
        let mut calls = self.calls_left;
        let cnf = self.cnf();
        let u_var = cnf.u_var;
        let res = if zero_sim && cnf.is_sat_with(&[u_var], &mut calls) == Ok(false) {
            Some(ConstBit::Zero)
        } else if one_sim && cnf.is_sat_with(&[-u_var], &mut calls) == Ok(false) {
            Some(ConstBit::One)
        } else {
            None
        };
        self.calls_left = calls;
        res
    }

    fn prove_wire(&mut self, cand: Signal) -> bool {
        let Some(&sv) = self.sim.get(&cand) else {
            return false;
        };
        if !(0..SIM_WORDS).all(|w| ((sv[w] ^ self.u_sim[w]) & self.care_sim[w]) == 0) {
            return false;
        }
        let mut calls = self.calls_left;
        let cnf = self.cnf();
        let Some(&cv) = cnf.sig_var.get(&cand) else {
            return false;
        };
        let u_var = cnf.u_var;
        let ok = cnf.is_sat_with(&[cv, -u_var], &mut calls) == Ok(false)
            && cnf.is_sat_with(&[-cv, u_var], &mut calls) == Ok(false);
        self.calls_left = calls;
        ok
    }

    fn fit(&mut self, support: &[Signal]) -> Option<u16> {
        let mut s_sims = [[0u64; SIM_WORDS]; 4];
        for (dst, s) in s_sims.iter_mut().zip(support.iter()) {
            *dst = *self.sim.get(s)?;
        }
        let (sz, so) = sim_check_feasible(self.u_sim, self.care_sim, &s_sims[..support.len()])?;
        let mut calls = self.calls_left;
        let cnf = self.cnf();
        let res = cnf.extract_lut(support, sz, so, &mut calls);
        self.calls_left = calls;
        res
    }
}

#[inline]
fn net_id_key(sig: Signal) -> u32 {
    match sig {
        Signal::Net(n) => n.0,
        Signal::Const(_) => u32::MAX,
    }
}

#[inline]
fn random_sim(seed: u64) -> SimVec {
    let mut out = [0u64; SIM_WORDS];
    let mut s = seed.wrapping_mul(0xD6E8_FEB8_6659_FD93);
    for w in &mut out {
        s = splitmix64(s);
        *w = s;
    }
    out
}

fn eval_lut_sim(table: u16, arity: usize, in_sims: &[SimVec]) -> SimVec {
    let mut out = [0u64; SIM_WORDS];
    for row in 0..(1usize << arity) {
        if ((table >> row) & 1) == 0 {
            continue;
        }
        for (w, slot) in out.iter_mut().enumerate() {
            let mut term = u64::MAX;
            for (bit, ins) in in_sims.iter().enumerate().take(arity) {
                if ((row >> bit) & 1) != 0 {
                    term &= ins[w];
                } else {
                    term &= !ins[w];
                }
            }
            *slot |= term;
        }
    }
    out
}

fn eval_lut_sim_map(g: &Lut, sim: &FxHashMap<Signal, SimVec>) -> SimVec {
    let mut ins = [[0u64; SIM_WORDS]; 4];
    for (dst, s) in ins.iter_mut().zip(g.inputs.iter()) {
        *dst = sim[s];
    }
    eval_lut_sim(g.table, g.inputs.len(), &ins[..g.inputs.len()])
}

fn compute_sim_care(
    u_out: NetId,
    u_sim: SimVec,
    tfo: &Tfo,
    sim: &FxHashMap<Signal, SimVec>,
) -> Option<SimVec> {
    let u_sig = Signal::Net(u_out);
    let mut u_neg = [0u64; SIM_WORDS];
    for w in 0..SIM_WORDS {
        u_neg[w] = !u_sim[w];
    }
    let eval_pair =
        |g: &Lut, extra: Option<(Signal, SimVec, SimVec)>| -> Option<(SimVec, SimVec)> {
            let mut in_p = [[0u64; SIM_WORDS]; 4];
            let mut in_n = [[0u64; SIM_WORDS]; 4];
            for (k, &s) in g.inputs.iter().enumerate() {
                if s == u_sig {
                    in_p[k] = u_sim;
                    in_n[k] = u_neg;
                } else if let Some((es, ep, en)) = extra
                    && s == es
                {
                    in_p[k] = ep;
                    in_n[k] = en;
                } else {
                    let sv = *sim.get(&s)?;
                    in_p[k] = sv;
                    in_n[k] = sv;
                }
            }
            let k = g.inputs.len();
            Some((
                eval_lut_sim(g.table, k, &in_p[..k]),
                eval_lut_sim(g.table, k, &in_n[..k]),
            ))
        };

    let mut care = [0u64; SIM_WORDS];
    match tfo {
        Tfo::AlwaysObservable => return Some([u64::MAX; SIM_WORDS]),
        Tfo::One(ws) => {
            for w in ws {
                let (p, n) = eval_pair(w, None)?;
                for i in 0..SIM_WORDS {
                    care[i] |= p[i] ^ n[i];
                }
            }
        }
        Tfo::Two { w, zs } => {
            let (wp, wn) = eval_pair(w, None)?;
            let w_sig = Signal::Net(w.output);
            for z in zs {
                let (zp, zn) = eval_pair(z, Some((w_sig, wp, wn)))?;
                for i in 0..SIM_WORDS {
                    care[i] |= zp[i] ^ zn[i];
                }
            }
        }
    }
    Some(care)
}

fn sim_check_feasible(u_sim: SimVec, care: SimVec, cand_sims: &[SimVec]) -> Option<(u16, u16)> {
    let k = cand_sims.len();
    let mut seen_zero = 0u16;
    let mut seen_one = 0u16;
    for row in 0..(1usize << k) {
        let mut has0 = false;
        let mut has1 = false;
        for w in 0..SIM_WORDS {
            let mut m = care[w];
            for (bit, cs) in cand_sims.iter().enumerate() {
                if ((row >> bit) & 1) != 0 {
                    m &= cs[w];
                } else {
                    m &= !cs[w];
                }
            }
            if m == 0 {
                continue;
            }
            if (m & u_sim[w]) != 0 {
                has1 = true;
            }
            if (m & !u_sim[w]) != 0 {
                has0 = true;
            }
            if has0 && has1 {
                return None;
            }
        }
        if has0 {
            seen_zero |= 1u16 << row;
        }
        if has1 {
            seen_one |= 1u16 << row;
        }
    }
    Some((seen_zero, seen_one))
}

fn encode_lut_cnf(clauses: &mut Vec<Vec<i32>>, out_var: i32, in_vars: &[i32], table: u16) {
    let k = in_vars.len();
    for m in 0..(1usize << k) {
        let mut cl = Vec::with_capacity(k + 1);
        let mut satisfied = false;
        for (bit, &v) in in_vars.iter().enumerate() {
            if v == 0 {
                if ((m >> bit) & 1) != 0 {
                    satisfied = true;
                    break;
                }
                continue;
            }
            if v == i32::MAX {
                if ((m >> bit) & 1) == 0 {
                    satisfied = true;
                    break;
                }
                continue;
            }
            cl.push(if ((m >> bit) & 1) != 0 { -v } else { v });
        }
        if satisfied {
            continue;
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
    fn build(u: &Lut, tfi: &[Lut], side: &[Lut], tfo: &Tfo) -> Self {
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
        for g in tfi.iter().chain(side.iter()) {
            let in_vars: Vec<i32> = g
                .inputs
                .iter()
                .map(|&s| get_var(s, &mut sig_var, &mut next_var))
                .collect();
            let out_v = get_var(Signal::Net(g.output), &mut sig_var, &mut next_var);
            encode_lut_cnf(&mut base_clauses, out_v, &in_vars, g.table);
        }
        let u_in_vars: Vec<i32> = u
            .inputs
            .iter()
            .map(|&s| get_var(s, &mut sig_var, &mut next_var))
            .collect();
        let u_var = get_var(Signal::Net(u.output), &mut sig_var, &mut next_var);
        encode_lut_cnf(&mut base_clauses, u_var, &u_in_vars, u.table);

        let u_sig = Signal::Net(u.output);
        let encode_miter = |g: &Lut,
                            extra: Option<(Signal, i32, i32)>,
                            next_var: &mut i32,
                            sig_var: &mut FxHashMap<Signal, i32>,
                            clauses: &mut Vec<Vec<i32>>|
         -> (i32, i32) {
            let pos = alloc_var(next_var);
            let neg = alloc_var(next_var);
            let in_p: Vec<i32> = g
                .inputs
                .iter()
                .map(|&s| {
                    if s == u_sig {
                        u_var
                    } else if let Some((es, ep, _)) = extra
                        && s == es
                    {
                        ep
                    } else {
                        get_var(s, sig_var, next_var)
                    }
                })
                .collect();
            let in_n: Vec<i32> = g
                .inputs
                .iter()
                .map(|&s| {
                    if s == u_sig {
                        -u_var
                    } else if let Some((es, _, en)) = extra
                        && s == es
                    {
                        en
                    } else {
                        get_var(s, sig_var, next_var)
                    }
                })
                .collect();
            encode_lut_cnf(clauses, pos, &in_p, g.table);
            encode_lut_cnf(clauses, neg, &in_n, g.table);
            (pos, neg)
        };

        match tfo {
            Tfo::AlwaysObservable => {}
            Tfo::One(ws) => {
                let mut care_lits = Vec::with_capacity(ws.len());
                for w in ws {
                    let (wp, wn) =
                        encode_miter(w, None, &mut next_var, &mut sig_var, &mut base_clauses);
                    let diff = alloc_var(&mut next_var);
                    encode_xor_cnf(&mut base_clauses, diff, wp, wn);
                    care_lits.push(diff);
                }
                base_clauses.push(care_lits);
            }
            Tfo::Two { w, zs } => {
                let (wp, wn) =
                    encode_miter(w, None, &mut next_var, &mut sig_var, &mut base_clauses);
                let w_sig = Signal::Net(w.output);
                let mut care_lits = Vec::with_capacity(zs.len());
                for z in zs {
                    let (zp, zn) = encode_miter(
                        z,
                        Some((w_sig, wp, wn)),
                        &mut next_var,
                        &mut sig_var,
                        &mut base_clauses,
                    );
                    let diff = alloc_var(&mut next_var);
                    encode_xor_cnf(&mut base_clauses, diff, zp, zn);
                    care_lits.push(diff);
                }
                base_clauses.push(care_lits);
            }
        }

        let num_vars = (next_var - 1) as usize;
        let solver = sat::IncrementalSolver::new(num_vars, &base_clauses);
        Self {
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
            let can_be_1 = if ((seen_one >> m) & 1) != 0 {
                true
            } else {
                units.push(self.u_var);
                let r = self.is_sat_with(&units, calls_left).ok()?;
                units.pop();
                r
            };
            let can_be_0 = if ((seen_zero >> m) & 1) != 0 {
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
