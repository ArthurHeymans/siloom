//! Word-level expression bit-blaster and mux-tree CE flattener.

mod arithmetic;
mod boolean;
mod emit;
mod multiply;
mod reduce;
mod shift;
use crate::{DspBudget, FrontendError};
use rustc_hash::{FxHashMap, FxHashSet};
use siloom_ir::{ConstBit, NetId, Netlist, Signal};
use siloom_synth::TechLibrary;
use svlang::BitState;
use svlang::netlist::{NetOp, Netlist as SvNetlist, ValueId, ValueKind};

#[derive(Clone, Copy)]
pub(crate) struct FlattenedBitDff {
    pub(crate) d: Signal,
    pub(crate) ce: Option<Signal>,
    pub(crate) sync_rst: Option<Signal>,
}
type AluMemoKey = (Vec<Signal>, Vec<Signal>, Signal, arithmetic::CarryOp);
type AluMemoVal = (Vec<Signal>, Signal);

/// Flatten a single-use next-state `NetOp::Mux` tree (including independent
/// `NetOp::Concat` / `NetOp::Slice` lanes) into mutually exclusive
/// `(path_cond, leaf)` arms. Per bit `i`, leaves equal to `q_bits[i]` become
/// hold regions folded into native `CE`, and selects whose entire sibling
/// subtree holds the lane are pruned from `D` path conditions (never `CE`).
#[allow(clippy::too_many_arguments)]
pub(crate) fn flatten_next_state_mux_tree(
    b: &mut Blaster<'_>,
    sv: &SvNetlist,
    next_vid: ValueId,
    q_bits: &[Signal],
    val_bits: &[Vec<Signal>],
    val_uses: &[u32],
    allow_sync_rst: bool,
) -> Result<Option<Vec<FlattenedBitDff>>, FrontendError> {
    let w = q_bits.len();
    if w == 0 || val_bits[next_vid.0 as usize].len() != w {
        return Ok(None);
    }

    // Discover natural `Concat` lane boundaries in the single-use mux tree so
    // partial-slice writes (e.g. `reg[31:0] <= ...` combined with `reg <= ...`)
    // flatten per lane without Cartesian cross-product blowup across lanes.
    const MAX_CONCAT_LANES: usize = 32;
    let mut cuts = std::collections::BTreeSet::new();
    cuts.insert(0usize);
    cuts.insert(w);
    {
        let mut cut_seen: FxHashSet<(ValueId, usize)> = FxHashSet::default();
        let mut cstack: Vec<(ValueId, usize, usize, bool)> = vec![(next_vid, 0, w, true)];
        let mut steps = 0usize;
        while let Some((vid, off, len, is_root)) = cstack.pop() {
            steps += 1;
            if steps > 8192 || cuts.len() > MAX_CONCAT_LANES + 1 {
                cuts.clear();
                cuts.insert(0);
                cuts.insert(w);
                break;
            }
            if !is_root && val_uses[vid.0 as usize] != 1 && !cut_seen.insert((vid, off)) {
                continue;
            }
            match &sv.values[vid.0 as usize].kind {
                ValueKind::Op {
                    op: NetOp::Mux,
                    args,
                } if args.len() == 3 && !val_bits[args[0].0 as usize].is_empty() => {
                    cstack.push((args[1], off, len, false));
                    cstack.push((args[2], off, len, false));
                }
                ValueKind::Op {
                    op: NetOp::Concat,
                    args,
                } => {
                    // `NetOp::Concat` args are MSB-first; walk LSB-first.
                    let mut cur_off = off;
                    for &a in args.iter().rev() {
                        let aw = sv.values[a.0 as usize].width as usize;
                        if cur_off + aw > off + len {
                            break;
                        }
                        cuts.insert(cur_off);
                        cuts.insert(cur_off + aw);
                        cstack.push((a, cur_off, aw, false));
                        cur_off += aw;
                    }
                }
                _ => {}
            }
        }
    }

    let cut_vec: Vec<usize> = cuts.into_iter().collect();
    if cut_vec.len() <= 2 {
        return flatten_slice_mux_tree(
            b,
            sv,
            next_vid,
            0,
            w,
            q_bits,
            val_bits,
            val_uses,
            allow_sync_rst,
        );
    }

    let mut out = Vec::with_capacity(w);
    let mut any_flat = false;
    for win in cut_vec.windows(2) {
        let (lo, hi) = (win[0], win[1]);
        if let Some(lane_res) = flatten_slice_mux_tree(
            b,
            sv,
            next_vid,
            lo,
            hi,
            &q_bits[lo..hi],
            val_bits,
            val_uses,
            allow_sync_rst,
        )? {
            out.extend(lane_res);
            any_flat = true;
        } else {
            for &sig in &val_bits[next_vid.0 as usize][lo..hi] {
                out.push(FlattenedBitDff {
                    d: sig,
                    ce: None,
                    sync_rst: None,
                });
            }
        }
    }
    if any_flat { Ok(Some(out)) } else { Ok(None) }
}

#[allow(clippy::too_many_arguments)]
fn flatten_slice_mux_tree(
    b: &mut Blaster<'_>,
    sv: &SvNetlist,
    next_vid: ValueId,
    lane_lo: usize,
    lane_hi: usize,
    q_bits: &[Signal],
    val_bits: &[Vec<Signal>],
    val_uses: &[u32],
    allow_sync_rst: bool,
) -> Result<Option<Vec<FlattenedBitDff>>, FrontendError> {
    const MAX_FLAT_LEAVES: usize = 4096;
    const MAX_FLAT_DEPTH: usize = 64;
    const MAX_FLAT_PATH_LITERALS: usize = 16_384;
    const MAX_ALL_HOLD_STEPS: usize = 256;

    let w = lane_hi - lane_lo;
    let shared_root = val_uses[next_vid.0 as usize] > 1;
    let concat_cover =
        |args: &[ValueId], lo: usize, hi: usize| -> Option<(ValueId, usize, usize)> {
            let mut cur_off = 0usize;
            for &a in args.iter().rev() {
                let aw = sv.values[a.0 as usize].width as usize;
                if cur_off <= lo && hi <= cur_off + aw {
                    return Some((a, lo - cur_off, hi - cur_off));
                }
                cur_off += aw;
            }
            None
        };

    let all_hold = |root: ValueId, rlo: usize, rhi: usize| -> bool {
        let mut stack = vec![(root, rlo, rhi)];
        let mut steps = 0usize;
        while let Some((vid, lo, hi)) = stack.pop() {
            steps += 1;
            if steps > MAX_ALL_HOLD_STEPS {
                return false;
            }
            let v = &sv.values[vid.0 as usize];
            if val_uses[vid.0 as usize] == 1 {
                match &v.kind {
                    ValueKind::Op {
                        op: NetOp::Mux,
                        args,
                    } if args.len() == 3 && !val_bits[args[0].0 as usize].is_empty() => {
                        stack.push((args[1], lo, hi));
                        stack.push((args[2], lo, hi));
                        continue;
                    }
                    ValueKind::Op {
                        op: NetOp::Concat,
                        args,
                    } => {
                        if let Some((a, alo, ahi)) = concat_cover(args, lo, hi) {
                            stack.push((a, alo, ahi));
                            continue;
                        }
                    }
                    ValueKind::Op {
                        op: NetOp::Slice { lo: slo, .. },
                        args,
                    } if args.len() == 1 => {
                        let slo = *slo as usize;
                        stack.push((args[0], slo + lo, slo + hi));
                        continue;
                    }
                    _ => {}
                }
            }
            let bits = &val_bits[vid.0 as usize];
            if hi > bits.len() || &bits[lo..hi] != q_bits {
                return false;
            }
        }
        true
    };

    // Collect leaf paths before emitting any LUTs so we can bail cleanly on
    // hold-free mux trees (avoiding shared-root duplication) or depth/work caps.
    type PathLits = Vec<(Signal, bool)>;
    type RawLeaf = (ValueId, usize, usize, PathLits, PathLits);

    let collect = |root: ValueId, rlo: usize, rhi: usize| -> Option<Vec<RawLeaf>> {
        let mut raw_leaves: Vec<RawLeaf> = Vec::new();
        let mut stack: Vec<(ValueId, usize, usize, PathLits, PathLits, bool)> =
            vec![(root, rlo, rhi, Vec::new(), Vec::new(), true)];
        let mut total_literals = 0usize;
        while let Some((vid, lo, hi, path, dpath, is_root)) = stack.pop() {
            if raw_leaves.len() + stack.len() > MAX_FLAT_LEAVES {
                return None;
            }
            let v = &sv.values[vid.0 as usize];
            let can_expand = is_root || val_uses[vid.0 as usize] == 1;
            if can_expand
                && let ValueKind::Op {
                    op: NetOp::Mux,
                    args,
                } = &v.kind
                && args.len() == 3
                && !val_bits[args[0].0 as usize].is_empty()
            {
                let sb = val_bits[args[0].0 as usize][0];
                match sb {
                    Signal::Const(ConstBit::One) => {
                        stack.push((args[1], lo, hi, path, dpath, false))
                    }
                    Signal::Const(_) => stack.push((args[2], lo, hi, path, dpath, false)),
                    _ => {
                        if path.len() >= MAX_FLAT_DEPTH {
                            return None;
                        }
                        let t_hold = all_hold(args[1], lo, hi);
                        let f_hold = all_hold(args[2], lo, hi);
                        let mut pf = path.clone();
                        pf.push((sb, false));
                        let mut pt = path;
                        pt.push((sb, true));
                        let mut df = dpath.clone();
                        if !t_hold {
                            df.push((sb, false));
                        }
                        let mut dt = dpath;
                        if !f_hold {
                            dt.push((sb, true));
                        }
                        stack.push((args[2], lo, hi, pf, df, false));
                        stack.push((args[1], lo, hi, pt, dt, false));
                    }
                }
            } else if can_expand
                && let ValueKind::Op {
                    op: NetOp::Concat,
                    args,
                } = &v.kind
                && let Some((a, alo, ahi)) = concat_cover(args, lo, hi)
            {
                stack.push((a, alo, ahi, path, dpath, false));
            } else if can_expand
                && let ValueKind::Op {
                    op: NetOp::Slice { lo: slo, .. },
                    args,
                } = &v.kind
                && args.len() == 1
            {
                let slo = *slo as usize;
                stack.push((args[0], slo + lo, slo + hi, path, dpath, false));
            } else {
                if hi > val_bits[vid.0 as usize].len() {
                    return None;
                }
                total_literals += path.len() + dpath.len();
                if total_literals > MAX_FLAT_PATH_LITERALS {
                    return None;
                }
                raw_leaves.push((vid, lo, hi, path, dpath));
            }
        }
        Some(raw_leaves)
    };

    let Some(raw_leaves) = collect(next_vid, lane_lo, lane_hi) else {
        return Ok(None);
    };

    // For lanes >= 8 bits, also flatten sequential statement-order mux DAGs
    // (where pass-through arms make an earlier statement's result multi-use)
    // by merging incoming path conditions per shared node in linear rounds.
    const MIN_DAG_LANE_WIDTH: usize = 8;
    const MAX_DAG_ROUNDS: usize = 16;
    let dag = w >= MIN_DAG_LANE_WIDTH;
    if raw_leaves.len() < 2 && !dag {
        return Ok(None);
    }

    let is_hold_leaf = |lv: ValueId, lo: usize, hi: usize| -> bool {
        let bits = &val_bits[lv.0 as usize];
        hi <= bits.len() && &bits[lo..hi] == q_bits
    };
    let is_muxlike = |lv: ValueId| -> bool {
        matches!(
            &sv.values[lv.0 as usize].kind,
            ValueKind::Op {
                op: NetOp::Mux | NetOp::Concat | NetOp::Slice { .. },
                ..
            }
        )
    };
    let mut deep_memo: FxHashMap<(ValueId, usize, usize), bool> = FxHashMap::default();
    let mut deep_budget = 4096usize;
    #[allow(clippy::too_many_arguments)]
    fn deep_hold(
        lv: ValueId,
        lo: usize,
        hi: usize,
        depth: usize,
        collect: &dyn Fn(ValueId, usize, usize) -> Option<Vec<RawLeaf>>,
        is_hold_leaf: &dyn Fn(ValueId, usize, usize) -> bool,
        is_muxlike: &dyn Fn(ValueId) -> bool,
        memo: &mut FxHashMap<(ValueId, usize, usize), bool>,
        budget: &mut usize,
    ) -> bool {
        if let Some(&r) = memo.get(&(lv, lo, hi)) {
            return r;
        }
        if depth > 12 || *budget == 0 || !is_muxlike(lv) {
            return false;
        }
        *budget -= 1;
        let mut res = false;
        if let Some(sub) = collect(lv, lo, hi)
            && (sub.len() >= 2 || (sub.len() == 1 && sub[0].0 != lv))
        {
            for (sv_, slo, shi, _, _) in &sub {
                if is_hold_leaf(*sv_, *slo, *shi)
                    || deep_hold(
                        *sv_,
                        *slo,
                        *shi,
                        depth + 1,
                        collect,
                        is_hold_leaf,
                        is_muxlike,
                        memo,
                        budget,
                    )
                {
                    res = true;
                    break;
                }
            }
        }
        memo.insert((lv, lo, hi), res);
        res
    }

    let resolve_path =
        |b: &mut Blaster<'_>, lits: &[(Signal, bool)]| -> Result<Signal, FrontendError> {
            let mut sigs = Vec::with_capacity(lits.len());
            for &(s, pos) in lits {
                sigs.push(if pos { s } else { b.not1(s)? });
            }
            b.red_and(&sigs)
        };

    let mut work: Vec<(ValueId, usize, usize, Signal, Signal)> =
        Vec::with_capacity(raw_leaves.len());
    for (vid, lo, hi, path, dpath) in &raw_leaves {
        let cond = resolve_path(b, path)?;
        if cond != Signal::Const(ConstBit::Zero) {
            let dc = resolve_path(b, dpath)?;
            work.push((*vid, *lo, *hi, cond, dc));
        }
    }
    let mut expanded_any = false;
    if dag {
        type MergedLeaf = (ValueId, usize, usize, Vec<Signal>, Vec<Signal>);
        for _round in 0..MAX_DAG_ROUNDS {
            let mut idx: FxHashMap<(ValueId, usize, usize), usize> = FxHashMap::default();
            let mut merged: Vec<MergedLeaf> = Vec::new();
            for (vid, lo, hi, c, dc) in work.drain(..) {
                if let Some(&k) = idx.get(&(vid, lo, hi)) {
                    merged[k].3.push(c);
                    merged[k].4.push(dc);
                } else {
                    idx.insert((vid, lo, hi), merged.len());
                    merged.push((vid, lo, hi, vec![c], vec![dc]));
                }
            }
            let mut changed = false;
            let mut next: Vec<(ValueId, usize, usize, Signal, Signal)> = Vec::new();
            for (vid, lo, hi, cs, dcs) in merged {
                let c = b.red_or(&cs)?;
                let dc = b.red_or(&dcs)?;
                let expand = !is_hold_leaf(vid, lo, hi)
                    && deep_hold(
                        vid,
                        lo,
                        hi,
                        0,
                        &collect,
                        &is_hold_leaf,
                        &is_muxlike,
                        &mut deep_memo,
                        &mut deep_budget,
                    );
                if expand && let Some(sub) = collect(vid, lo, hi) {
                    for (svid, slo, shi, spath, sdpath) in &sub {
                        let sc = resolve_path(b, spath)?;
                        if sc == Signal::Const(ConstBit::Zero) {
                            continue;
                        }
                        let c2 = b.and2(c, sc)?;
                        let sdc = resolve_path(b, sdpath)?;
                        let dc2 = b.and2(dc, sdc)?;
                        next.push((*svid, *slo, *shi, c2, dc2));
                    }
                    changed = true;
                    expanded_any = true;
                } else {
                    next.push((vid, lo, hi, c, dc));
                }
            }
            work = next;
            if work.len() > MAX_FLAT_LEAVES {
                return Ok(None);
            }
            if !changed {
                break;
            }
        }
    }
    if work.len() < 2 {
        return Ok(None);
    }
    let has_any_hold = work.iter().any(|&(lv, lo, hi, _, _)| {
        val_bits[lv.0 as usize][lo..hi]
            .iter()
            .zip(q_bits)
            .any(|(&s, &q)| s == q)
    });
    if (shared_root || expanded_any) && !has_any_hold {
        return Ok(None);
    }
    if expanded_any {
        let mut active_sources: FxHashSet<(ValueId, usize)> = FxHashSet::default();
        for &(lv, lo, hi, _, _) in &work {
            if !is_hold_leaf(lv, lo, hi) {
                active_sources.insert((lv, lo));
            }
        }
        // Only commit DAG flattening when the active arm count amortizes across
        // the lane width; high-arm-count narrow lanes (e.g. 8-bit muxes with
        // 15+ assignment sites) blow up SOP terms and critical-path depth.
        if active_sources.len() > w {
            return Ok(None);
        }
    }

    let mut leaves: Vec<(ValueId, usize, Signal)> = Vec::with_capacity(work.len());
    let mut dconds: Vec<Signal> = Vec::with_capacity(work.len());
    for &(vid, lo, _hi, c, dc) in &work {
        leaves.push((vid, lo, c));
        dconds.push(dc);
    }

    const MIN_RST_LANE_BITS: usize = 4;
    let mut zero_counts: FxHashMap<Vec<usize>, usize> = FxHashMap::default();
    if allow_sync_rst && w >= MIN_RST_LANE_BITS {
        for (i, &q) in q_bits.iter().enumerate() {
            let mut zeros: Vec<usize> = Vec::new();
            let mut first_nz: Option<Signal> = None;
            let mut multi_nz = false;
            for (li, &(lv, lo, _)) in leaves.iter().enumerate() {
                let sig = val_bits[lv.0 as usize][lo + i];
                if sig == q {
                    continue;
                }
                if sig == Signal::Const(ConstBit::Zero) {
                    zeros.push(li);
                } else if let Some(prev) = first_nz {
                    if prev != sig {
                        multi_nz = true;
                    }
                } else {
                    first_nz = Some(sig);
                }
            }
            if !zeros.is_empty()
                && let Some(nz_sig) = first_nz
                && (multi_nz || b.is_ff_d_pairable_signal(nz_sig))
            {
                *zero_counts.entry(zeros).or_insert(0) += 1;
            }
        }
    }

    let mut ce_or_memo: FxHashMap<Vec<usize>, Signal> = FxHashMap::default();
    let mut d_or_memo: FxHashMap<Vec<usize>, Signal> = FxHashMap::default();
    let mut res = Vec::with_capacity(w);
    for (i, &q) in q_bits.iter().enumerate() {
        let mut hold: Vec<usize> = Vec::new();
        let mut taken: Vec<usize> = Vec::new();
        let mut zeros: Vec<usize> = Vec::new();
        let mut other_taken: Vec<usize> = Vec::new();
        let mut groups: Vec<(Signal, Vec<usize>)> = Vec::new();
        let mut group_idx: FxHashMap<Signal, usize> = FxHashMap::default();
        for (li, &(lv, lo, _)) in leaves.iter().enumerate() {
            let sig = val_bits[lv.0 as usize][lo + i];
            if sig == q {
                hold.push(li);
                continue;
            }
            taken.push(li);
            if sig == Signal::Const(ConstBit::Zero) {
                zeros.push(li);
            } else {
                other_taken.push(li);
            }
            if let Some(&gi) = group_idx.get(&sig) {
                groups[gi].1.push(li);
            } else {
                group_idx.insert(sig, groups.len());
                groups.push((sig, vec![li]));
            }
        }
        let nz_group_count = groups
            .iter()
            .filter(|(sig, _)| *sig != Signal::Const(ConstBit::Zero))
            .count();
        let single_nz_pairable = nz_group_count == 1
            && groups
                .iter()
                .find(|(sig, _)| *sig != Signal::Const(ConstBit::Zero))
                .is_some_and(|(sig, _)| b.is_ff_d_pairable_signal(*sig));
        let factor_rst = allow_sync_rst
            && !zeros.is_empty()
            && (nz_group_count >= 2 || single_nz_pairable)
            && zero_counts.get(&zeros).copied().unwrap_or(0) >= MIN_RST_LANE_BITS;
        if hold.is_empty()
            && !factor_rst
            && shared_root
            && lane_hi <= val_bits[next_vid.0 as usize].len()
        {
            res.push(FlattenedBitDff {
                d: val_bits[next_vid.0 as usize][lane_lo + i],
                ce: None,
                sync_rst: None,
            });
            continue;
        }
        let mut or_ce = |b: &mut Blaster<'_>, idxs: &Vec<usize>| -> Result<Signal, FrontendError> {
            if let Some(&s) = ce_or_memo.get(idxs) {
                return Ok(s);
            }
            let conds: Vec<Signal> = idxs.iter().map(|&k| leaves[k].2).collect();
            let s = b.red_or(&conds)?;
            ce_or_memo.insert(idxs.clone(), s);
            Ok(s)
        };
        let (sync_rst, ce, active_groups) = if factor_rst {
            let rst_sig = or_ce(b, &zeros)?;
            let ce_sig = if hold.is_empty() {
                None
            } else if hold.len() < other_taken.len() {
                let h = or_ce(b, &hold)?;
                Some(b.not1(h)?)
            } else {
                Some(or_ce(b, &other_taken)?)
            };
            let non_zero_groups: Vec<(Signal, Vec<usize>)> = groups
                .into_iter()
                .filter(|(sig, _)| *sig != Signal::Const(ConstBit::Zero))
                .collect();
            (Some(rst_sig), ce_sig, non_zero_groups)
        } else {
            let ce_sig = if hold.is_empty() {
                None
            } else if taken.is_empty() {
                Some(Signal::Const(ConstBit::Zero))
            } else if hold.len() < taken.len() {
                let h = or_ce(b, &hold)?;
                Some(b.not1(h)?)
            } else {
                Some(or_ce(b, &taken)?)
            };
            (None, ce_sig, groups)
        };
        let d = if active_groups.is_empty() {
            q
        } else if active_groups.len() == 1 {
            active_groups[0].0
        } else {
            let mut terms = Vec::with_capacity(active_groups.len());
            for (sig, idxs) in &active_groups {
                if *sig == Signal::Const(ConstBit::Zero) {
                    continue;
                }
                let c = if let Some(&s) = d_or_memo.get(idxs) {
                    s
                } else {
                    let dc: Vec<Signal> = idxs.iter().map(|&k| dconds[k]).collect();
                    let s = b.red_or(&dc)?;
                    d_or_memo.insert(idxs.clone(), s);
                    s
                };
                terms.push(b.and2(c, *sig)?);
            }
            b.red_or(&terms)?
        };
        res.push(FlattenedBitDff { d, ce, sync_rst });
    }
    Ok(Some(res))
}

pub(crate) struct Blaster<'a> {
    pub(crate) nl: Netlist,
    lib: &'a TechLibrary,
    next_id: u32,
    /// Minimum `+`/`-` operand width for `ALU` chains; `None` disables them.
    alu_min_width: Option<usize>,
    /// Unused hard multipliers.
    dsp: DspBudget,
    /// With [`DspBudget::Shared`], whether one 9x9 half of an already used
    /// slot is still free.
    dsp_half_free: bool,
    onehot_cache: FxHashMap<ValueId, Vec<Signal>>,
    lut_memo: FxHashMap<(Vec<Signal>, u16), NetId>,
    alu_memo: FxHashMap<AluMemoKey, AluMemoVal>,
    inverted_from: FxHashMap<NetId, NetId>,
}

impl<'a> Blaster<'a> {
    pub(crate) fn new(
        top: &str,
        lib: &'a TechLibrary,
        alu_min_width: Option<usize>,
        dsp: DspBudget,
    ) -> Result<Self, FrontendError> {
        if lib.luts.is_empty() || lib.flops.is_empty() {
            return Err(FrontendError::Unsupported(
                "TechLibrary must define at least one LUT and one flip-flop".into(),
            ));
        }
        Ok(Self {
            nl: Netlist::new(top),
            lib,
            next_id: 0,
            alu_min_width,
            dsp,
            dsp_half_free: false,
            onehot_cache: FxHashMap::default(),
            lut_memo: FxHashMap::default(),
            alu_memo: FxHashMap::default(),
            inverted_from: FxHashMap::default(),
        })
    }

    /// Claim a 9x9 multiplier. A shared budget uses the free half of a used
    /// slot first, else a new slot.
    fn take_mult9x9(&mut self) -> bool {
        match &mut self.dsp {
            DspBudget::Separate { mult9x9, .. } => mult9x9.take(),
            DspBudget::Shared { .. } if self.dsp_half_free => {
                self.dsp_half_free = false;
                true
            }
            DspBudget::Shared { mult18x18_slots } => {
                self.dsp_half_free = mult18x18_slots.take();
                self.dsp_half_free
            }
        }
    }

    /// Claim an 18x18 multiplier.
    fn take_mult18x18(&mut self) -> bool {
        match &mut self.dsp {
            DspBudget::Separate { mult18x18, .. } => mult18x18.take(),
            DspBudget::Shared { mult18x18_slots } => mult18x18_slots.take(),
        }
    }

    pub(crate) fn mux2_vec(
        &mut self,
        sel: Signal,
        t: &[Signal],
        f: &[Signal],
    ) -> Result<Vec<Signal>, FrontendError> {
        t.iter()
            .zip(f)
            .map(|(&tb, &fb)| self.mux2(sel, tb, fb))
            .collect()
    }

    /// Lower a linear chain of single-use `NetOp::Mux` nodes as either:
    /// - a decoded binary mux tree (when every condition compares the same index
    ///   against a small integer constant), or
    /// - an associative balanced `O(log N)` priority-mux tree.
    pub(crate) fn lower_mux_chain(
        &mut self,
        sv: &SvNetlist,
        root: ValueId,
        absorbed_mux: &[bool],
        vals: &[Vec<Signal>],
    ) -> Result<Vec<Signal>, FrontendError> {
        let mut arms: Vec<(ValueId, ValueId)> = Vec::new();
        let mut cur = root;
        while cur == root || absorbed_mux[cur.0 as usize] {
            match &sv.values[cur.0 as usize].kind {
                ValueKind::Op {
                    op: NetOp::Mux,
                    args,
                } if args.len() == 3 => {
                    arms.push((args[0], args[1]));
                    cur = args[2];
                }
                _ => break,
            }
        }
        let default = cur;

        // Try Case A: every arm condition is `idx == const_k` (k < 256) on the same `idx`.
        let parse_const_u8 = |vid: ValueId| -> Option<usize> {
            let v = &sv.values[vid.0 as usize];
            let ValueKind::Const(cv) = &v.kind else {
                return None;
            };
            let mut val = 0usize;
            for i in 0..v.width {
                match cv.bit_state(i) {
                    BitState::Zero => {}
                    BitState::One => {
                        if i >= 8 {
                            return None;
                        }
                        val |= 1usize << i;
                    }
                    BitState::X | BitState::Z => return None,
                }
            }
            Some(val)
        };
        let match_eq_const = |cond: ValueId| -> Option<(ValueId, usize)> {
            let ValueKind::Op {
                op: NetOp::Eq | NetOp::CaseEq,
                args,
            } = &sv.values[cond.0 as usize].kind
            else {
                return None;
            };
            if args.len() != 2 {
                return None;
            }
            if let Some(k) = parse_const_u8(args[1]) {
                Some((args[0], k))
            } else {
                parse_const_u8(args[0]).map(|k| (args[1], k))
            }
        };

        if arms.len() >= 3 {
            let mut decoded_idx: Option<ValueId> = None;
            let mut decoded_arms: Vec<(usize, ValueId)> = Vec::with_capacity(arms.len());
            let mut all_decoded = true;
            for &(cond, data) in &arms {
                if let Some((idx, k)) = match_eq_const(cond) {
                    if let Some(prev) = decoded_idx {
                        if prev != idx {
                            all_decoded = false;
                            break;
                        }
                    } else {
                        decoded_idx = Some(idx);
                    }
                    decoded_arms.push((k, data));
                } else {
                    all_decoded = false;
                    break;
                }
            }
            if all_decoded && let Some(idx_val) = decoded_idx {
                let idx_bits = vals[idx_val.0 as usize].clone();
                if !idx_bits.is_empty() {
                    let idx_cap = if idx_bits.len() >= 9 {
                        256usize
                    } else {
                        1usize << idx_bits.len()
                    };
                    let max_k = decoded_arms
                        .iter()
                        .filter_map(|&(k, _)| (k < idx_cap).then_some(k))
                        .max()
                        .unwrap_or(0);
                    let sel_bits = ((max_k + 1).next_power_of_two().trailing_zeros() as usize)
                        .clamp(1, idx_bits.len().min(8));
                    let table_len = 1usize << sel_bits;
                    if table_len <= decoded_arms.len() * 2 {
                        let mut table: Vec<Option<ValueId>> = vec![None; table_len];
                        for (k, data) in decoded_arms {
                            if k < table_len && table[k].is_none() {
                                table[k] = Some(data);
                            }
                        }
                        let mut layer: Vec<Vec<Signal>> = table
                            .into_iter()
                            .map(|opt| vals[opt.unwrap_or(default).0 as usize].clone())
                            .collect();
                        for &s in &idx_bits[..sel_bits] {
                            let mut next = Vec::with_capacity(layer.len() / 2);
                            let mut it = layer.into_iter();
                            while let (Some(d0), Some(d1)) = (it.next(), it.next()) {
                                next.push(self.mux2_vec(s, &d1, &d0)?);
                            }
                            layer = next;
                        }
                        let mut out = layer.pop().unwrap();
                        if idx_bits.len() > sel_bits && !Self::all_zero(&idx_bits[sel_bits..]) {
                            let out_of_range = self.red_or(&idx_bits[sel_bits..])?;
                            out = self.mux2_vec(out_of_range, &vals[default.0 as usize], &out)?;
                        }
                        return Ok(out);
                    }
                }
            }
        }

        // Fallback: balanced priority-mux tree for deep chains (>= 4 arms),
        // keeping linear fold for tiny chains. Carries `(taken, value_when_taken)`
        // and applies `default` once at the root so no extra muxes are emitted.
        let def_bits = &vals[default.0 as usize];
        if arms.len() < 4 {
            let mut acc = def_bits.clone();
            for (c, d) in arms.into_iter().rev() {
                let sel = vals[c.0 as usize][0];
                acc = self.mux2_vec(sel, &vals[d.0 as usize], &acc)?;
            }
            return Ok(acc);
        }
        let (any_taken, taken_val) = self.lower_priority_mux_tree(&arms, vals)?;
        self.mux2_vec(any_taken, &taken_val, def_bits)
    }

    pub(crate) fn lower_priority_mux_tree(
        &mut self,
        arms: &[(ValueId, ValueId)],
        vals: &[Vec<Signal>],
    ) -> Result<(Signal, Vec<Signal>), FrontendError> {
        if arms.len() == 1 {
            let (c, d) = arms[0];
            return Ok((vals[c.0 as usize][0], vals[d.0 as usize].clone()));
        }
        let mid = arms.len() / 2;
        let (left_taken, left_val) = self.lower_priority_mux_tree(&arms[..mid], vals)?;
        let (right_taken, right_val) = self.lower_priority_mux_tree(&arms[mid..], vals)?;
        let any_taken = self.or2(left_taken, right_taken)?;
        let out = self.mux2_vec(left_taken, &left_val, &right_val)?;
        Ok((any_taken, out))
    }

    pub(crate) fn lower_op(
        &mut self,
        op: &NetOp,
        args: &[ValueId],
        width: usize,
        vals: &[Vec<Signal>],
    ) -> Result<Vec<Signal>, FrontendError> {
        let arg = |i: usize| &vals[args[i].0 as usize];
        match op {
            NetOp::And => arg(0)
                .iter()
                .zip(arg(1))
                .map(|(&a, &b)| self.and2(a, b))
                .collect(),
            NetOp::Or => arg(0)
                .iter()
                .zip(arg(1))
                .map(|(&a, &b)| self.or2(a, b))
                .collect(),
            NetOp::Xor => arg(0)
                .iter()
                .zip(arg(1))
                .map(|(&a, &b)| self.xor2(a, b))
                .collect(),
            NetOp::Xnor => arg(0)
                .iter()
                .zip(arg(1))
                .map(|(&a, &b)| self.xnor2(a, b))
                .collect(),
            NetOp::Not => arg(0).iter().map(|&a| self.not1(a)).collect(),
            NetOp::Neg => {
                let zero = vec![Signal::Const(ConstBit::Zero); width];
                Ok(self.ripple_sub(&zero, arg(0))?.0)
            }
            NetOp::Add => Ok(self
                .ripple_add(arg(0), arg(1), Signal::Const(ConstBit::Zero))?
                .0),
            NetOp::Sub => Ok(self.ripple_sub(arg(0), arg(1))?.0),
            NetOp::Mul => self.multiply(arg(0), arg(1), width),
            NetOp::RedAnd => Ok(vec![self.red_and(arg(0))?]),
            NetOp::RedOr => Ok(vec![self.red_or(arg(0))?]),
            NetOp::RedXor => Ok(vec![self.red_xor(arg(0))?]),
            NetOp::LogNot => {
                let any = self.red_or(arg(0))?;
                Ok(vec![self.not1(any)?])
            }
            NetOp::LogAnd => {
                let a = self.red_or(arg(0))?;
                let b = self.red_or(arg(1))?;
                Ok(vec![self.and2(a, b)?])
            }
            NetOp::LogOr => {
                let a = self.red_or(arg(0))?;
                let b = self.red_or(arg(1))?;
                Ok(vec![self.or2(a, b)?])
            }
            NetOp::Eq | NetOp::CaseEq => {
                let bits: Vec<Signal> = arg(0)
                    .iter()
                    .zip(arg(1))
                    .map(|(&a, &b)| self.xnor2(a, b))
                    .collect::<Result<_, _>>()?;
                Ok(vec![self.red_and(&bits)?])
            }
            NetOp::Neq | NetOp::CaseNeq => {
                let bits: Vec<Signal> = arg(0)
                    .iter()
                    .zip(arg(1))
                    .map(|(&a, &b)| self.xor2(a, b))
                    .collect::<Result<_, _>>()?;
                Ok(vec![self.red_or(&bits)?])
            }
            NetOp::WildEq { rhs } | NetOp::WildNeq { rhs } => {
                let mut bits = Vec::new();
                for (i, &a) in arg(0).iter().enumerate() {
                    let bit_eq = match rhs.bit_state(i as u32) {
                        BitState::Zero => self.not1(a)?,
                        BitState::One => a,
                        BitState::X | BitState::Z => continue,
                    };
                    bits.push(bit_eq);
                }
                let eq = self.red_and(&bits)?;
                let res = if matches!(op, NetOp::WildNeq { .. }) {
                    self.not1(eq)?
                } else {
                    eq
                };
                Ok(vec![res])
            }
            NetOp::ULt | NetOp::SLt | NetOp::ULe | NetOp::SLe
                if Self::same_word(arg(0), arg(1)) =>
            {
                Ok(vec![if matches!(op, NetOp::ULe | NetOp::SLe) {
                    boolean::ONE
                } else {
                    boolean::ZERO
                }])
            }
            NetOp::ULt => {
                let (a, b) = (arg(0).clone(), arg(1).clone());
                Ok(vec![self.cmp_unsigned_lt(&a, &b)?])
            }
            NetOp::ULe => {
                // Unsigned a <= b iff !(b < a).
                let (a, b) = (arg(0).clone(), arg(1).clone());
                if Self::is_two_state_const(&a)
                    || Self::is_two_state_const(&b)
                    || !self.use_alu_for_cmp(&b, &a)
                {
                    let gt = self.cmp_tree_lt(&b, &a)?;
                    Ok(vec![self.not1(gt)?])
                } else {
                    let (_, cout) = self.ripple_sub(&b, &a)?;
                    Ok(vec![cout])
                }
            }
            NetOp::SLt => {
                let (a, b) = (arg(0).clone(), arg(1).clone());
                Ok(vec![self.cmp_signed_lt(&a, &b)?])
            }
            NetOp::SLe => {
                // Signed a <= b iff !(b < a).
                let (a, b) = (arg(0).clone(), arg(1).clone());
                let gt = self.cmp_signed_lt(&b, &a)?;
                Ok(vec![self.not1(gt)?])
            }
            NetOp::Mux => {
                let sel = arg(0)[0];
                let t = arg(1);
                let f = arg(2);
                t.iter()
                    .zip(f)
                    .map(|(&tb, &fb)| self.mux2(sel, tb, fb))
                    .collect()
            }
            NetOp::Concat => {
                // `args[0]` is MSB, last arg is LSB; our bit vectors are LSB-first.
                let mut out = Vec::with_capacity(width);
                for id in args.iter().rev() {
                    out.extend_from_slice(&vals[id.0 as usize]);
                }
                Ok(out)
            }
            NetOp::Slice { hi, lo } => Ok(arg(0)[(*lo as usize)..=(*hi as usize)].to_vec()),
            NetOp::ZeroExt { width: target_w } => {
                let mut out = arg(0).clone();
                out.resize(*target_w as usize, Signal::Const(ConstBit::Zero));
                Ok(out)
            }
            NetOp::SignExt { width: target_w } => {
                let mut out = arg(0).clone();
                let sign = out.last().copied().unwrap_or(Signal::Const(ConstBit::Zero));
                out.resize(*target_w as usize, sign);
                Ok(out)
            }
            NetOp::CastFourState { .. } => Ok(arg(0).clone()),
            NetOp::Shl | NetOp::LShr | NetOp::AShr => {
                let mut cur = arg(0).clone();
                let sh = arg(1).clone();
                let fill = match op {
                    NetOp::AShr => cur.last().copied().unwrap_or(Signal::Const(ConstBit::Zero)),
                    _ => Signal::Const(ConstBit::Zero),
                };
                // Fast path: constant shift amount produces zero LUTs.
                let const_shift =
                    sh.iter()
                        .enumerate()
                        .try_fold(0usize, |acc, (bit, &s)| match s {
                            Signal::Const(ConstBit::Zero) => Some(acc),
                            Signal::Const(ConstBit::One) => Some(
                                1usize
                                    .checked_shl(bit as u32)
                                    .map_or(usize::MAX, |v| acc.saturating_add(v)),
                            ),
                            _ => None,
                        });
                if let Some(s) = const_shift {
                    let mut out = Vec::with_capacity(width);
                    for i in 0..width {
                        let bit = match op {
                            NetOp::Shl if i >= s => cur[i - s],
                            NetOp::LShr | NetOp::AShr if i.saturating_add(s) < width => cur[i + s],
                            _ => fill,
                        };
                        out.push(bit);
                    }
                    return Ok(out);
                }
                let mut overflow_bits: Vec<Signal> = Vec::new();
                for (stage, &sbit) in sh.iter().enumerate() {
                    if matches!(sbit, Signal::Const(ConstBit::Zero)) {
                        continue;
                    }
                    let shift = 1usize.checked_shl(stage as u32);
                    if shift.is_none_or(|s| s >= width) {
                        overflow_bits.push(sbit);
                        continue;
                    }
                    let s = shift.unwrap();
                    let mut next = Vec::with_capacity(width);
                    for i in 0..width {
                        let shifted = match op {
                            NetOp::Shl if i >= s => cur[i - s],
                            NetOp::LShr | NetOp::AShr if i + s < width => cur[i + s],
                            _ => fill,
                        };
                        next.push(self.mux2(sbit, shifted, cur[i])?);
                    }
                    cur = next;
                }
                if !overflow_bits.is_empty() {
                    let ov = self.red_or(&overflow_bits)?;
                    let mut next = Vec::with_capacity(width);
                    for bit in cur {
                        next.push(self.mux2(ov, fill, bit)?);
                    }
                    cur = next;
                }
                Ok(cur)
            }
            NetOp::CountOnes => {
                let mut acc = vec![Signal::Const(ConstBit::Zero); width];
                for &bit in arg(0) {
                    let mut one = vec![Signal::Const(ConstBit::Zero); width];
                    one[0] = bit;
                    acc = self
                        .ripple_add(&acc, &one, Signal::Const(ConstBit::Zero))?
                        .0;
                }
                Ok(acc)
            }
            NetOp::OneHot | NetOp::OneHot0 => {
                let mut seen1 = Signal::Const(ConstBit::Zero);
                let mut seen2 = Signal::Const(ConstBit::Zero);
                for &bit in arg(0) {
                    let both = self.and2(seen1, bit)?;
                    seen2 = self.or2(seen2, both)?;
                    seen1 = self.or2(seen1, bit)?;
                }
                let not2 = self.not1(seen2)?;
                let res = if matches!(op, NetOp::OneHot) {
                    self.and2(seen1, not2)?
                } else {
                    not2
                };
                Ok(vec![res])
            }
            NetOp::UDiv
            | NetOp::SDiv
            | NetOp::UMod
            | NetOp::SMod
            | NetOp::Pow
            | NetOp::IsUnknown => Err(FrontendError::Unsupported(format!(
                "operator `{op:?}` is not supported for direct bit-blasting"
            ))),
        }
    }
}
