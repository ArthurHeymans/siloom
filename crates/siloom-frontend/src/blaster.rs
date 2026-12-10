//! Word-level expression bit-blaster and mux-tree CE flattener.

use crate::FrontendError;
use rustc_hash::{FxHashMap, FxHashSet};
use siloom_ir::{ConstBit, NetId, Netlist, PortDir, Signal};
use siloom_synth::TechLibrary;
use svlang::BitState;
use svlang::netlist::{NetOp, Netlist as SvNetlist, ValueId, ValueKind};

#[derive(Clone, Copy)]
pub(crate) struct FlattenedBitDff {
    pub(crate) d: Signal,
    pub(crate) ce: Option<Signal>,
    pub(crate) sync_rst: Option<Signal>,
}
type AluMemoKey = (Vec<Signal>, Vec<Signal>, Signal, String);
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
    alu_carry_chains: bool,
    alu_min_width: usize,
    rem_mult9x9: usize,
    rem_mult18x18: usize,
    shared_dsp_macros: bool,
    onehot_cache: FxHashMap<ValueId, Vec<Signal>>,
    lut_memo: FxHashMap<(Vec<Signal>, u16), NetId>,
    alu_memo: FxHashMap<AluMemoKey, AluMemoVal>,
}

impl<'a> Blaster<'a> {
    pub(crate) fn new(
        top: &str,
        lib: &'a TechLibrary,
        alu_carry_chains: bool,
        alu_min_width: usize,
        max_dsp_mult9x9: usize,
        max_dsp_mult18x18: usize,
    ) -> Result<Self, FrontendError> {
        if lib.luts.is_empty() || lib.flops.is_empty() {
            return Err(FrontendError::Unsupported(
                "TechLibrary must define at least one LUT and one flip-flop".into(),
            ));
        }
        // On GW1N/GW2A, each DSP macro holds either 1 MULT18X18 or 2 MULT9X9s.
        let shared_dsp_macros = max_dsp_mult18x18 > 0
            && max_dsp_mult18x18 < usize::MAX
            && max_dsp_mult9x9 == max_dsp_mult18x18.saturating_mul(2);
        Ok(Self {
            nl: Netlist::new(top),
            lib,
            next_id: 0,
            alu_carry_chains,
            alu_min_width: if alu_min_width == 0 { 5 } else { alu_min_width },
            rem_mult9x9: max_dsp_mult9x9,
            rem_mult18x18: max_dsp_mult18x18,
            shared_dsp_macros,
            onehot_cache: FxHashMap::default(),
            lut_memo: FxHashMap::default(),
            alu_memo: FxHashMap::default(),
        })
    }

    pub(crate) fn fresh_name(&mut self, prefix: &str) -> String {
        let id = self.next_id;
        self.next_id += 1;
        format!("${prefix}${id}")
    }

    pub(crate) fn connect(
        &mut self,
        cell: siloom_ir::CellId,
        port: &str,
        dir: PortDir,
        sig: Signal,
    ) -> Result<(), FrontendError> {
        self.nl
            .connect_signal(cell, port, dir, sig)
            .map_err(|e| FrontendError::Netlist(e.to_string()))
    }

    pub(crate) fn is_ff_d_pairable_signal(&self, sig: Signal) -> bool {
        let Signal::Net(n) = sig else {
            return false;
        };
        let Some(drv) = self.nl.nets[n].driver.as_ref() else {
            return false;
        };
        let kind = self.nl.interner.resolve(self.nl.cells[drv.cell].kind);
        let port = self.nl.interner.resolve(drv.port);
        self.lib.is_lut_kind(kind) || self.lib.is_ff_d_pairable_driver(kind, port)
    }

    pub(crate) fn ensure_net(&mut self, sig: Signal) -> Result<NetId, FrontendError> {
        match sig {
            Signal::Net(n) => Ok(n),
            Signal::Const(cb) => {
                let tt = match cb {
                    ConstBit::One => 0b11u16,
                    _ => 0b00u16,
                };
                self.emit_lut(&[], tt)
            }
        }
    }

    /// Read-only inspection: if `d_sig` is driven by a 2:1 mux LUT (`sel ? t : f`,
    /// truth table `0xCA`) or an AND-OR hold form `(q & !c) | (c & w)` feeding back
    /// `q_sig`, return `Some((data, sel, active_high))` without mutating the netlist.
    pub(crate) fn try_peel_lut_ce_raw(
        &self,
        d_sig: Signal,
        q_sig: Signal,
    ) -> Option<(Signal, Signal, bool)> {
        let Signal::Net(d_net) = d_sig else {
            return None;
        };
        let drv = self.nl.nets[d_net].driver.as_ref()?;
        let cell = &self.nl.cells[drv.cell];
        let kind = self.nl.interner.resolve(cell.kind);
        let init = cell.params.get("INIT").map(String::as_str);
        let port_of = |c: &siloom_ir::Cell, name: &str| -> Option<Signal> {
            c.ports
                .iter()
                .find(|p| p.dir == PortDir::Input && self.nl.interner.resolve(p.port) == name)
                .map(|p| p.signal)
        };
        let is_mux2 = matches!(
            (kind, init),
            ("LUT3", Some("11001010")) | ("LUT4", Some("1100101011001010"))
        );
        if is_mux2 {
            let (i0, i1, i2) = (
                port_of(cell, "I0")?,
                port_of(cell, "I1")?,
                port_of(cell, "I2")?,
            );
            return if i0 == q_sig && i1 != q_sig {
                Some((i1, i2, true))
            } else if i1 == q_sig && i0 != q_sig {
                Some((i0, i2, false))
            } else {
                None
            };
        }
        if kind == "LUT2" && init == Some("1110") {
            let lut2_and = |sig: Signal| -> Option<(Signal, Signal)> {
                let Signal::Net(n) = sig else {
                    return None;
                };
                let dr = self.nl.nets[n].driver.as_ref()?;
                let c = &self.nl.cells[dr.cell];
                if self.nl.interner.resolve(c.kind) != "LUT2"
                    || c.params.get("INIT").map(String::as_str) != Some("1000")
                {
                    return None;
                }
                Some((port_of(c, "I0")?, port_of(c, "I1")?))
            };
            let (a, bq) = (port_of(cell, "I0")?, port_of(cell, "I1")?);
            for (h, o) in [(a, bq), (bq, a)] {
                let Some((h0, h1)) = lut2_and(h) else {
                    continue;
                };
                for (hq, hn) in [(h0, h1), (h1, h0)] {
                    if hq != q_sig {
                        continue;
                    }
                    if let Some((c, true)) = self.unwrap_not_signal(hn) {
                        if o == c {
                            return Some((Signal::Const(ConstBit::One), c, true));
                        }
                        if let Some((o0, o1)) = lut2_and(o) {
                            if o0 == c {
                                return Some((o1, c, true));
                            }
                            if o1 == c {
                                return Some((o0, c, true));
                            }
                        }
                    } else if let Some((o0, o1)) = lut2_and(o) {
                        if self.unwrap_not_signal(o0) == Some((hn, true)) {
                            return Some((o1, hn, false));
                        }
                        if self.unwrap_not_signal(o1) == Some((hn, true)) {
                            return Some((o0, hn, false));
                        }
                    }
                }
            }
        }
        None
    }

    pub(crate) fn emit_dff(
        &mut self,
        name: &str,
        clk: Signal,
        d: Signal,
        q: Signal,
    ) -> Result<(), FrontendError> {
        let ff = &self.lib.flops[0];
        let kind = format!(
            "{}{}",
            ff.kind_prefix,
            ff.suffixes.first().copied().unwrap_or("")
        );
        let cid = self.nl.add_cell(name, &kind);
        let d_net = self.ensure_net(d)?;
        self.connect(cid, ff.clk_port, PortDir::Input, clk)?;
        self.connect(cid, "D", PortDir::Input, Signal::Net(d_net))?;
        self.connect(cid, "Q", PortDir::Output, q)?;
        Ok(())
    }

    /// Emit a LUT cell from `self.lib` implementing truth table `tt` (LSB-first in `inputs`).
    pub(crate) fn emit_lut(&mut self, inputs: &[Signal], tt: u16) -> Result<NetId, FrontendError> {
        let memo_key = (inputs.to_vec(), tt);
        if let Some(&cached) = self.lut_memo.get(&memo_key) {
            return Ok(cached);
        }
        let k = inputs.len();
        let primary_family = self.lib.luts[0].family;
        let spec = self
            .lib
            .luts
            .iter()
            .filter(|s| s.family == primary_family && s.arity >= k)
            .min_by_key(|s| s.arity)
            .or_else(|| {
                self.lib
                    .luts
                    .iter()
                    .filter(|s| s.arity >= k)
                    .min_by_key(|s| s.arity)
            })
            .ok_or_else(|| {
                FrontendError::Unsupported(format!("TechLibrary has no LUT with >= {k} inputs"))
            })?;
        let arity = spec.arity;
        let rows = 1usize << arity;
        let src_mask = (1usize << k) - 1;
        let mut init = String::with_capacity(rows);
        // MSB-first string where bit `r` is row `r` (r & src_mask).
        for r in (0..rows).rev() {
            let bit = (tt >> (r & src_mask)) & 1;
            init.push(if bit != 0 { '1' } else { '0' });
        }
        let cname = self.fresh_name("lut");
        let nname = self.fresh_name("n");
        let out_net = self.nl.add_net(nname);
        let cid = self.nl.add_cell(cname, spec.kind);
        self.nl.cells[cid]
            .params
            .insert(spec.init_param.to_owned(), init);
        const LUT_PORTS: [&str; 4] = ["I0", "I1", "I2", "I3"];
        for (i, &port) in LUT_PORTS.iter().enumerate().take(arity) {
            let sig = if i < k {
                inputs[i]
            } else {
                Signal::Const(ConstBit::Zero)
            };
            self.connect(cid, port, PortDir::Input, sig)?;
        }
        self.connect(cid, spec.output_port, PortDir::Output, Signal::Net(out_net))?;
        self.lut_memo.insert(memo_key, out_net);
        Ok(out_net)
    }

    pub(crate) fn not1(&mut self, a: Signal) -> Result<Signal, FrontendError> {
        match a {
            Signal::Const(ConstBit::Zero) => Ok(Signal::Const(ConstBit::One)),
            Signal::Const(ConstBit::One) => Ok(Signal::Const(ConstBit::Zero)),
            _ => Ok(Signal::Net(self.emit_lut(&[a], 0b01)?)),
        }
    }

    pub(crate) fn and2(&mut self, a: Signal, b: Signal) -> Result<Signal, FrontendError> {
        match (a, b) {
            (Signal::Const(ConstBit::Zero), _) | (_, Signal::Const(ConstBit::Zero)) => {
                Ok(Signal::Const(ConstBit::Zero))
            }
            (Signal::Const(ConstBit::One), x) | (x, Signal::Const(ConstBit::One)) => Ok(x),
            _ => Ok(Signal::Net(self.emit_lut(&[a, b], 0b1000)?)),
        }
    }

    pub(crate) fn or2(&mut self, a: Signal, b: Signal) -> Result<Signal, FrontendError> {
        match (a, b) {
            (Signal::Const(ConstBit::One), _) | (_, Signal::Const(ConstBit::One)) => {
                Ok(Signal::Const(ConstBit::One))
            }
            (Signal::Const(ConstBit::Zero), x) | (x, Signal::Const(ConstBit::Zero)) => Ok(x),
            _ => Ok(Signal::Net(self.emit_lut(&[a, b], 0b1110)?)),
        }
    }

    pub(crate) fn xor2(&mut self, a: Signal, b: Signal) -> Result<Signal, FrontendError> {
        match (a, b) {
            (Signal::Const(ConstBit::Zero), x) | (x, Signal::Const(ConstBit::Zero)) => Ok(x),
            (Signal::Const(ConstBit::One), x) | (x, Signal::Const(ConstBit::One)) => self.not1(x),
            _ => Ok(Signal::Net(self.emit_lut(&[a, b], 0b0110)?)),
        }
    }

    pub(crate) fn xnor2(&mut self, a: Signal, b: Signal) -> Result<Signal, FrontendError> {
        match (a, b) {
            (Signal::Const(ConstBit::One), x) | (x, Signal::Const(ConstBit::One)) => Ok(x),
            (Signal::Const(ConstBit::Zero), x) | (x, Signal::Const(ConstBit::Zero)) => self.not1(x),
            _ => Ok(Signal::Net(self.emit_lut(&[a, b], 0b1001)?)),
        }
    }

    /// 2:1 mux: `sel ? t : f` (inputs: [f, t, sel], truth table 0xCA = 0b1100_1010).
    pub(crate) fn mux2(
        &mut self,
        sel: Signal,
        t: Signal,
        f: Signal,
    ) -> Result<Signal, FrontendError> {
        if t == f {
            return Ok(t);
        }
        match sel {
            Signal::Const(ConstBit::One) => Ok(t),
            Signal::Const(ConstBit::Zero) => Ok(f),
            _ => Ok(Signal::Net(self.emit_lut(&[f, t, sel], 0b1100_1010)?)),
        }
    }

    /// Full adder: returns `(sum, cout)` for `a + b + cin`.
    pub(crate) fn full_add(
        &mut self,
        a: Signal,
        b: Signal,
        cin: Signal,
    ) -> Result<(Signal, Signal), FrontendError> {
        // Constant-fold trivial cases.
        if let (Signal::Const(ca), Signal::Const(cb), Signal::Const(cc)) = (a, b, cin) {
            let s = u8::from(ca == ConstBit::One)
                + u8::from(cb == ConstBit::One)
                + u8::from(cc == ConstBit::One);
            let sum = if (s & 1) != 0 {
                Signal::Const(ConstBit::One)
            } else {
                Signal::Const(ConstBit::Zero)
            };
            let cout = if (s >> 1) != 0 {
                Signal::Const(ConstBit::One)
            } else {
                Signal::Const(ConstBit::Zero)
            };
            return Ok((sum, cout));
        }
        let sum = Signal::Net(self.emit_lut(&[a, b, cin], 0b1001_0110)?);
        let cout = Signal::Net(self.emit_lut(&[a, b, cin], 0b1110_1000)?);
        Ok((sum, cout))
    }

    /// Emit a Gowin `ALU` carry chain (`alu_mode = "0"` for ADD, `"1"` for SUB).
    pub(crate) fn alu_carry_chain(
        &mut self,
        a: &[Signal],
        b: &[Signal],
        mut carry: Signal,
        alu_mode: &str,
    ) -> Result<(Vec<Signal>, Signal), FrontendError> {
        let memo_key = (a.to_vec(), b.to_vec(), carry, alu_mode.to_owned());
        if let Some(hit) = self.alu_memo.get(&memo_key) {
            return Ok(hit.clone());
        }
        let mut out = Vec::with_capacity(a.len());
        for (&ab, &bb) in a.iter().zip(b.iter()) {
            let cname = self.fresh_name("alu");
            let sum_name = self.fresh_name("sum");
            let cout_name = self.fresh_name("cout");
            let sum_net = self.nl.add_net(sum_name);
            let cout_net = self.nl.add_net(cout_name);
            let cid = self.nl.add_cell(cname, "ALU");
            self.nl.cells[cid]
                .params
                .insert("ALU_MODE".into(), alu_mode.to_owned());
            self.connect(cid, "I0", PortDir::Input, ab)?;
            self.connect(cid, "I1", PortDir::Input, bb)?;
            self.connect(cid, "I3", PortDir::Input, Signal::Const(ConstBit::Zero))?;
            self.connect(cid, "CIN", PortDir::Input, carry)?;
            self.connect(cid, "SUM", PortDir::Output, Signal::Net(sum_net))?;
            self.connect(cid, "COUT", PortDir::Output, Signal::Net(cout_net))?;
            out.push(Signal::Net(sum_net));
            carry = Signal::Net(cout_net);
        }
        self.alu_memo.insert(memo_key, (out.clone(), carry));
        Ok((out, carry))
    }

    /// Emit a Gowin `ALU` carry chain of arbitrary width by splitting chains
    /// wider than 48 bits into 32-bit segments (which fit comfortably in any
    /// device column and maximize `alu_memo` reuse on low-32 prefixes).
    pub(crate) fn alu_carry_chain_segmented(
        &mut self,
        a: &[Signal],
        b: &[Signal],
        mut carry: Signal,
        alu_mode: &str,
    ) -> Result<(Vec<Signal>, Signal), FrontendError> {
        if a.len() <= 48 {
            return self.alu_carry_chain(a, b, carry, alu_mode);
        }
        let mut out = Vec::with_capacity(a.len());
        let mut offset = 0usize;
        while offset < a.len() {
            let rem = a.len() - offset;
            let chunk = if rem > 48 { 32 } else { rem };
            let (seg_out, seg_cout) = self.alu_carry_chain(
                &a[offset..offset + chunk],
                &b[offset..offset + chunk],
                carry,
                alu_mode,
            )?;
            out.extend(seg_out);
            carry = seg_cout;
            offset += chunk;
        }
        Ok((out, carry))
    }

    pub(crate) fn supports_addsub(&self, width: usize) -> bool {
        self.alu_carry_chains
            && (self.alu_min_width..=48).contains(&width)
            && self.lib.luts.iter().any(|l| l.kind == "LUT4")
    }

    /// Emit a Gowin dynamic `ADDSUB` carry chain (`ALU_MODE = "2"`):
    /// `is_add = 1` computes `a + b` (`CIN = 0`), `is_add = 0` computes `a - b` (`CIN = 1`).
    pub(crate) fn alu_addsub_chain(
        &mut self,
        a: &[Signal],
        b: &[Signal],
        is_add: Signal,
    ) -> Result<Vec<Signal>, FrontendError> {
        let mut carry = self.not1(is_add)?;
        let mut out = Vec::with_capacity(a.len());
        for (&ab, &bb) in a.iter().zip(b.iter()) {
            let cname = self.fresh_name("alu");
            let sum_name = self.fresh_name("sum");
            let cout_name = self.fresh_name("cout");
            let sum_net = self.nl.add_net(sum_name);
            let cout_net = self.nl.add_net(cout_name);
            let cid = self.nl.add_cell(cname, "ALU");
            self.nl.cells[cid]
                .params
                .insert("ALU_MODE".into(), "2".into());
            self.connect(cid, "I0", PortDir::Input, ab)?;
            self.connect(cid, "I1", PortDir::Input, bb)?;
            self.connect(cid, "I3", PortDir::Input, is_add)?;
            self.connect(cid, "CIN", PortDir::Input, carry)?;
            self.connect(cid, "SUM", PortDir::Output, Signal::Net(sum_net))?;
            self.connect(cid, "COUT", PortDir::Output, Signal::Net(cout_net))?;
            out.push(Signal::Net(sum_net));
            carry = Signal::Net(cout_net);
        }
        Ok(out)
    }

    pub(crate) fn is_two_state_const(bits: &[Signal]) -> bool {
        bits.iter()
            .all(|s| matches!(s, Signal::Const(ConstBit::Zero | ConstBit::One)))
    }

    /// Balanced unsigned `a < b` via associative `(eq, lt)` predicate pairs.
    /// Constant operand bits fold away naturally, avoiding long carry chains.
    pub(crate) fn cmp_tree_lt(
        &mut self,
        a: &[Signal],
        b: &[Signal],
    ) -> Result<Signal, FrontendError> {
        if a.is_empty() {
            return Ok(Signal::Const(ConstBit::Zero));
        }
        let mut layer: Vec<(Signal, Signal)> = Vec::with_capacity(a.len());
        for (&ab, &bb) in a.iter().zip(b.iter()) {
            let eq = self.xnor2(ab, bb)?;
            let na = self.not1(ab)?;
            let lt = self.and2(na, bb)?;
            layer.push((eq, lt));
        }
        while layer.len() > 1 {
            let mut next = Vec::with_capacity(layer.len().div_ceil(2));
            let mut it = layer.into_iter();
            while let Some(lo) = it.next() {
                if let Some(hi) = it.next() {
                    let eq = self.and2(hi.0, lo.0)?;
                    let t = self.and2(hi.0, lo.1)?;
                    let lt = self.or2(hi.1, t)?;
                    next.push((eq, lt));
                } else {
                    next.push(lo);
                }
            }
            layer = next;
        }
        Ok(layer[0].1)
    }

    pub(crate) fn all_zero(bits: &[Signal]) -> bool {
        bits.iter()
            .all(|s| matches!(s, Signal::Const(ConstBit::Zero)))
    }

    pub(crate) fn active_hi(a: &[Signal], b: &[Signal]) -> usize {
        let mut hi = a.len();
        while hi > 0
            && matches!(a[hi - 1], Signal::Const(ConstBit::Zero))
            && matches!(b[hi - 1], Signal::Const(ConstBit::Zero))
        {
            hi -= 1;
        }
        hi
    }

    pub(crate) fn use_alu_for(&self, a: &[Signal], b: &[Signal]) -> bool {
        if !self.alu_carry_chains {
            return false;
        }
        // Two-variable adders/subtractors (`a + b`, `a - b`) take ~2 LUT4s/bit
        // in fabric so carry chains win at `alu_min_width` (7 on Gowin).
        // Constant-operand adders (`a + const`, counters) take ~1 LUT4/bit and
        // avoid `HEAD_ALULC` + `DUMMY_ALULC` (+2 BELs) and rigid carry clusters,
        // so LUT4s win up to width 13.
        let one_const = Self::is_two_state_const(a) || Self::is_two_state_const(b);
        let min_w = if one_const {
            self.alu_min_width.max(14)
        } else {
            self.alu_min_width
        };
        if a.len() < min_w {
            return false;
        }
        let non_const = a
            .iter()
            .zip(b.iter())
            .filter(|(ab, bb)| !matches!(ab, Signal::Const(_)) || !matches!(bb, Signal::Const(_)))
            .count();
        non_const >= min_w
    }

    /// Carry-chain threshold for COUT-only magnitude comparators (`<`, `<=`).
    /// Because a comparator ALU chain requires head + tail + parity cells (~n + 3
    /// sites) plus `.I1->.COUT` entry overhead, narrower widths map faster and
    /// smaller as balanced LUT trees.
    pub(crate) fn use_alu_for_cmp(&self, a: &[Signal], b: &[Signal]) -> bool {
        let min_w = self.alu_min_width.max(12);
        let hi = Self::active_hi(a, b);
        if !self.alu_carry_chains || !(min_w..=48).contains(&hi) {
            return false;
        }
        let non_const = a[..hi]
            .iter()
            .zip(&b[..hi])
            .filter(|(ab, bb)| !matches!(ab, Signal::Const(_)) || !matches!(bb, Signal::Const(_)))
            .count();
        non_const >= min_w
    }

    pub(crate) fn cmp_unsigned_lt(
        &mut self,
        a: &[Signal],
        b: &[Signal],
    ) -> Result<Signal, FrontendError> {
        if Self::is_two_state_const(a) || Self::is_two_state_const(b) || !self.use_alu_for_cmp(a, b)
        {
            self.cmp_tree_lt(a, b)
        } else {
            let (_, cout) = self.ripple_sub(a, b)?;
            // Unsigned a < b iff borrow occurred (cout == 0).
            self.not1(cout)
        }
    }

    pub(crate) fn cmp_signed_lt(
        &mut self,
        a: &[Signal],
        b: &[Signal],
    ) -> Result<Signal, FrontendError> {
        if a.is_empty() {
            return Ok(Signal::Const(ConstBit::Zero));
        }
        let last = a.len() - 1;
        let a_msb = a[last];
        let b_msb = b[last];
        if !Self::is_two_state_const(a)
            && !Self::is_two_state_const(b)
            && self.use_alu_for_cmp(a, b)
        {
            // Full-width `ripple_sub` shares the carry chain via `alu_memo`
            // with `Sub` and `ULt`. For two's-complement `a - b` with borrow
            // `!cout`: `a_s < b_s` iff `!cout ^ a_msb ^ b_msb`.
            let (_, cout) = self.ripple_sub(a, b)?;
            let ncout = self.not1(cout)?;
            let sign_diff = self.xor2(a_msb, b_msb)?;
            return self.xor2(ncout, sign_diff);
        }
        let lt_low = self.cmp_unsigned_lt(&a[..last], &b[..last])?;
        // Signed a < b iff (a_msb & !b_msb) | (a_msb == b_msb & lt_low).
        let nb = self.not1(b_msb)?;
        let neg_lt_pos = self.and2(a_msb, nb)?;
        let same_sign = self.xnor2(a_msb, b_msb)?;
        let low_term = self.and2(same_sign, lt_low)?;
        self.or2(neg_lt_pos, low_term)
    }

    /// If `sig` is driven by a 1-input inverter LUT (`not1`), return its uninverted input.
    /// For two-state constants, returns the complemented constant.
    fn unwrap_not_signal(&self, sig: Signal) -> Option<(Signal, bool)> {
        match sig {
            Signal::Const(ConstBit::Zero) => Some((Signal::Const(ConstBit::One), false)),
            Signal::Const(ConstBit::One) => Some((Signal::Const(ConstBit::Zero), false)),
            Signal::Const(_) => None,
            Signal::Net(n) => {
                let drv = self.nl.nets[n].driver.as_ref()?;
                let cell = &self.nl.cells[drv.cell];
                let kind = self.nl.interner.resolve(cell.kind);
                let init = cell.params.get("INIT").map(String::as_str)?;
                let is_inv = matches!((kind, init), ("LUT1", "01") | ("LUT4", "0101010101010101"));
                if !is_inv {
                    return None;
                }
                let i0 = cell
                    .ports
                    .iter()
                    .find(|p| p.dir == PortDir::Input && self.nl.interner.resolve(p.port) == "I0")
                    .map(|p| p.signal)?;
                Some((i0, true))
            }
        }
    }

    /// If an operand vector is bitwise-inverted (`~x`) with at least `alu_min_width`
    /// inverted net bits (and remaining bits two-state constants), return `Some(x)`.
    fn try_peel_bitwise_not(&self, bits: &[Signal]) -> Option<Vec<Signal>> {
        if !self.alu_carry_chains || bits.len() < self.alu_min_width {
            return None;
        }
        let mut orig = Vec::with_capacity(bits.len());
        let mut inv_nets = 0usize;
        for &s in bits {
            let (u, was_net) = self.unwrap_not_signal(s)?;
            if was_net {
                inv_nets += 1;
            }
            orig.push(u);
        }
        if inv_nets >= self.alu_min_width {
            Some(orig)
        } else {
            None
        }
    }

    /// If `bits` is a two-state constant >= 1, return `bits - 1`.
    fn try_const_sub_one(bits: &[Signal]) -> Option<Vec<Signal>> {
        if !Self::is_two_state_const(bits) || Self::all_zero(bits) {
            return None;
        }
        let mut out = bits.to_vec();
        for b in &mut out {
            if matches!(*b, Signal::Const(ConstBit::One)) {
                *b = Signal::Const(ConstBit::Zero);
                break;
            }
            *b = Signal::Const(ConstBit::One);
        }
        Some(out)
    }

    pub(crate) fn ripple_add(
        &mut self,
        a: &[Signal],
        b: &[Signal],
        mut carry: Signal,
    ) -> Result<(Vec<Signal>, Signal), FrontendError> {
        let n = a.len();
        // Constant-fold immediately when all operand bits and carry-in are constant
        // so downstream ops (especially shifts and muxes) never emit hardware on constants.
        if let Some(mut c) = match carry {
            Signal::Const(ConstBit::Zero) => Some(0u8),
            Signal::Const(ConstBit::One) => Some(1u8),
            _ => None,
        } && a
            .iter()
            .all(|s| matches!(s, Signal::Const(ConstBit::Zero | ConstBit::One)))
            && b.iter()
                .all(|s| matches!(s, Signal::Const(ConstBit::Zero | ConstBit::One)))
        {
            let mut out = Vec::with_capacity(n);
            for (&ab, &bb) in a.iter().zip(b.iter()) {
                let av = u8::from(matches!(ab, Signal::Const(ConstBit::One)));
                let bv = u8::from(matches!(bb, Signal::Const(ConstBit::One)));
                let sum = av + bv + c;
                out.push(Signal::Const(if (sum & 1) != 0 {
                    ConstBit::One
                } else {
                    ConstBit::Zero
                }));
                c = sum >> 1;
            }
            return Ok((
                out,
                Signal::Const(if c != 0 {
                    ConstBit::One
                } else {
                    ConstBit::Zero
                }),
            ));
        }
        // Absorb bitwise-inverted operand `~x` directly into a SUB-mode ALU chain
        // (`b + ~x + carry`), eliminating N inverter LUTs in front of the carry chain
        // (especially two's-complement `~x + 1` -> `0 - x`).
        for (inv_cand, other) in [(a, b), (b, a)] {
            if let Some(orig) = self.try_peel_bitwise_not(inv_cand) {
                if matches!(carry, Signal::Const(ConstBit::One)) {
                    return self.ripple_sub(other, &orig);
                }
                if matches!(carry, Signal::Const(ConstBit::Zero))
                    && let Some(other_m1) = Self::try_const_sub_one(other)
                {
                    return self.ripple_sub(&other_m1, &orig);
                }
                if self.use_alu_for(other, &orig) {
                    return self.alu_carry_chain_segmented(other, &orig, carry, "1");
                }
            }
        }
        let mut out = vec![Signal::Const(ConstBit::Zero); n];
        // Trim trailing positions where carry==0 and at least one operand bit is 0.
        let mut lo = 0usize;
        if matches!(carry, Signal::Const(ConstBit::Zero)) {
            while lo < n {
                if matches!(a[lo], Signal::Const(ConstBit::Zero)) {
                    out[lo] = b[lo];
                    lo += 1;
                } else if matches!(b[lo], Signal::Const(ConstBit::Zero)) {
                    out[lo] = a[lo];
                    lo += 1;
                } else {
                    break;
                }
            }
        }
        let hi = Self::active_hi(a, b);
        if lo >= hi {
            if lo < n {
                out[lo] = carry;
                return Ok((out, Signal::Const(ConstBit::Zero)));
            }
            return Ok((out, carry));
        }
        let aslice = &a[lo..hi];
        let bslice = &b[lo..hi];
        let (mid, mid_cout) =
            if matches!(carry, Signal::Const(ConstBit::Zero)) && Self::all_zero(aslice) {
                (bslice.to_vec(), Signal::Const(ConstBit::Zero))
            } else if matches!(carry, Signal::Const(ConstBit::Zero)) && Self::all_zero(bslice) {
                (aslice.to_vec(), Signal::Const(ConstBit::Zero))
            } else if self.use_alu_for(aslice, bslice) {
                self.alu_carry_chain_segmented(aslice, bslice, carry, "0")?
            } else {
                let mut mid = Vec::with_capacity(aslice.len());
                for (&ab, &bb) in aslice.iter().zip(bslice.iter()) {
                    let (s, c) = self.full_add(ab, bb, carry)?;
                    mid.push(s);
                    carry = c;
                }
                (mid, carry)
            };
        out[lo..hi].copy_from_slice(&mid);
        if hi < n {
            out[hi] = mid_cout;
            Ok((out, Signal::Const(ConstBit::Zero)))
        } else {
            Ok((out, mid_cout))
        }
    }

    pub(crate) fn ripple_sub(
        &mut self,
        a: &[Signal],
        b: &[Signal],
    ) -> Result<(Vec<Signal>, Signal), FrontendError> {
        let n = a.len();
        if a.iter()
            .all(|s| matches!(s, Signal::Const(ConstBit::Zero | ConstBit::One)))
            && b.iter()
                .all(|s| matches!(s, Signal::Const(ConstBit::Zero | ConstBit::One)))
        {
            let mut out = Vec::with_capacity(n);
            let mut c = 1u8;
            for (&ab, &bb) in a.iter().zip(b.iter()) {
                let av = u8::from(matches!(ab, Signal::Const(ConstBit::One)));
                let bv = u8::from(!matches!(bb, Signal::Const(ConstBit::One)));
                let sum = av + bv + c;
                out.push(Signal::Const(if (sum & 1) != 0 {
                    ConstBit::One
                } else {
                    ConstBit::Zero
                }));
                c = sum >> 1;
            }
            return Ok((
                out,
                Signal::Const(if c != 0 {
                    ConstBit::One
                } else {
                    ConstBit::Zero
                }),
            ));
        }
        let mut out = vec![Signal::Const(ConstBit::Zero); n];
        // Trailing positions where b[lo] == 0 have diff = a[lo] and no borrow (cout = 1).
        let mut lo = 0usize;
        while lo < n && matches!(b[lo], Signal::Const(ConstBit::Zero)) {
            out[lo] = a[lo];
            lo += 1;
        }
        let hi = Self::active_hi(a, b);
        if lo >= hi {
            out[lo..n].copy_from_slice(&a[lo..n]);
            return Ok((out, Signal::Const(ConstBit::One)));
        }
        let aslice = &a[lo..hi];
        let bslice = &b[lo..hi];
        let (mid, mid_cout) = if self.use_alu_for(aslice, bslice) {
            self.alu_carry_chain_segmented(aslice, bslice, Signal::Const(ConstBit::One), "1")?
        } else {
            let nb: Vec<Signal> = bslice
                .iter()
                .map(|&bit| self.not1(bit))
                .collect::<Result<_, _>>()?;
            let mut carry = Signal::Const(ConstBit::One);
            let mut mid = Vec::with_capacity(aslice.len());
            for (&ab, &bb) in aslice.iter().zip(nb.iter()) {
                let (s, c) = self.full_add(ab, bb, carry)?;
                mid.push(s);
                carry = c;
            }
            (mid, carry)
        };
        out[lo..hi].copy_from_slice(&mid);
        if hi < n {
            let borrow = self.not1(mid_cout)?;
            out[hi..n].fill(borrow);
        }
        Ok((out, mid_cout))
    }

    /// Balanced binary-tree reduction for associative 2-input operators (`O(log W)` depth).
    pub(crate) fn reduce_tree(
        &mut self,
        mut layer: Vec<Signal>,
        identity: ConstBit,
        mut combine: impl FnMut(&mut Self, Signal, Signal) -> Result<Signal, FrontendError>,
    ) -> Result<Signal, FrontendError> {
        if layer.is_empty() {
            return Ok(Signal::Const(identity));
        }
        while layer.len() > 1 {
            let mut next = Vec::with_capacity(layer.len().div_ceil(2));
            let mut it = layer.into_iter();
            while let Some(a) = it.next() {
                if let Some(b) = it.next() {
                    next.push(combine(self, a, b)?);
                } else {
                    next.push(a);
                }
            }
            layer = next;
        }
        Ok(layer[0])
    }

    pub(crate) fn red_or(&mut self, bits: &[Signal]) -> Result<Signal, FrontendError> {
        self.reduce_tree(bits.to_vec(), ConstBit::Zero, Self::or2)
    }

    pub(crate) fn red_and(&mut self, bits: &[Signal]) -> Result<Signal, FrontendError> {
        self.reduce_tree(bits.to_vec(), ConstBit::One, Self::and2)
    }

    pub(crate) fn red_xor(&mut self, bits: &[Signal]) -> Result<Signal, FrontendError> {
        self.reduce_tree(bits.to_vec(), ConstBit::Zero, Self::xor2)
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
            NetOp::Mul => {
                let raw_a = arg(0);
                let raw_b = arg(1);
                let active_w = |v: &[Signal]| -> usize {
                    v.iter()
                        .take(width)
                        .rposition(|s| !matches!(s, Signal::Const(ConstBit::Zero)))
                        .map_or(0, |i| i + 1)
                };
                let is_const = |v: &[Signal]| -> bool {
                    v.iter().take(width).all(|s| matches!(s, Signal::Const(_)))
                };
                let aw = active_w(raw_a);
                let bw = active_w(raw_b);
                let dsp_choice = if width >= 5
                    && (5..=18).contains(&aw)
                    && (5..=18).contains(&bw)
                    && !is_const(raw_a)
                    && !is_const(raw_b)
                {
                    if aw <= 9 && bw <= 9 && self.rem_mult9x9 > 0 {
                        if self.rem_mult9x9 != usize::MAX {
                            self.rem_mult9x9 -= 1;
                            if self.shared_dsp_macros && self.rem_mult9x9 % 2 == 1 {
                                self.rem_mult18x18 = self.rem_mult18x18.saturating_sub(1);
                            }
                        }
                        Some((9usize, 18usize))
                    } else if self.rem_mult18x18 > 0 {
                        if self.rem_mult18x18 != usize::MAX {
                            self.rem_mult18x18 -= 1;
                            if self.shared_dsp_macros {
                                self.rem_mult9x9 = self.rem_mult9x9.saturating_sub(2);
                            }
                        }
                        Some((18usize, 36usize))
                    } else {
                        None
                    }
                } else {
                    None
                };
                if let Some((in_w, out_w)) = dsp_choice {
                    let cname = self.fresh_name("dsp_mul");
                    let cid = self.nl.add_cell(cname, siloom_synth::generic::GENERIC_MUL);
                    {
                        let params = &mut self.nl.cells[cid].params;
                        params.insert("A_WIDTH".into(), in_w.to_string());
                        params.insert("B_WIDTH".into(), in_w.to_string());
                        params.insert("OUT_WIDTH".into(), out_w.to_string());
                    }
                    let zero = Signal::Const(ConstBit::Zero);
                    for i in 0..in_w {
                        let sa = if i < width {
                            raw_a.get(i).copied().unwrap_or(zero)
                        } else {
                            zero
                        };
                        let sb = if i < width {
                            raw_b.get(i).copied().unwrap_or(zero)
                        } else {
                            zero
                        };
                        self.connect(cid, &format!("A[{i}]"), PortDir::Input, sa)?;
                        self.connect(cid, &format!("B[{i}]"), PortDir::Input, sb)?;
                    }
                    let mut out = Vec::with_capacity(width);
                    let active_out = width.min(out_w);
                    for i in 0..active_out {
                        let net_name = self.fresh_name("dsp_dout");
                        let nid = self.nl.add_net(net_name);
                        self.connect(
                            cid,
                            &format!("DOUT[{i}]"),
                            PortDir::Output,
                            Signal::Net(nid),
                        )?;
                        out.push(Signal::Net(nid));
                    }
                    out.resize(width, zero);
                    return Ok(out);
                }

                let mut a = raw_a.clone();
                let mut b = raw_b.clone();
                let nz = |v: &[Signal]| {
                    v.iter()
                        .filter(|s| !matches!(s, Signal::Const(ConstBit::Zero)))
                        .count()
                };
                if nz(&a) < nz(&b) {
                    std::mem::swap(&mut a, &mut b);
                }
                let mut acc = vec![Signal::Const(ConstBit::Zero); width];
                for (i, &bb) in b.iter().enumerate().take(width) {
                    if matches!(bb, Signal::Const(ConstBit::Zero)) {
                        continue;
                    }
                    let mut pp = vec![Signal::Const(ConstBit::Zero); width];
                    for j in 0..(width - i) {
                        pp[i + j] = self.and2(a[j], bb)?;
                    }
                    acc = self.ripple_add(&acc, &pp, Signal::Const(ConstBit::Zero))?.0;
                }
                Ok(acc)
            }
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

    /// Cached one-hot decoder `eq[v] = (idx == v)` for narrow unsigned indices (`width <= 5`).
    pub(crate) fn decode_onehot(
        &mut self,
        idx_vid: ValueId,
        idx_bits: &[Signal],
    ) -> Result<Vec<Signal>, FrontendError> {
        if let Some(cached) = self.onehot_cache.get(&idx_vid) {
            return Ok(cached.clone());
        }
        let k = idx_bits.len();
        let n = 1usize << k;
        let mut out = Vec::with_capacity(n);
        for v in 0..n {
            let mut terms = Vec::with_capacity(k);
            for (bit, &sig) in idx_bits.iter().enumerate() {
                let want_one = ((v >> bit) & 1) != 0;
                terms.push(if want_one { sig } else { self.not1(sig)? });
            }
            out.push(self.red_and(&terms)?);
        }
        self.onehot_cache.insert(idx_vid, out.clone());
        Ok(out)
    }

    /// Lower a right barrel shifter with an arbitrary dynamic `fill` bit
    /// (used to share `LShr` and `AShr` behind a mux with `fill = arith & data[MSB]`).
    pub(crate) fn lower_right_shift_with_fill(
        &mut self,
        data: &[Signal],
        sh: &[Signal],
        fill: Signal,
    ) -> Result<Vec<Signal>, FrontendError> {
        let width = data.len();
        let mut cur = data.to_vec();
        let const_shift = sh
            .iter()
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
                let bit = if i.saturating_add(s) < width {
                    cur[i + s]
                } else {
                    fill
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
                let shifted = if i + s < width { cur[i + s] } else { fill };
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

    /// Lower `Shl`/`LShr`/`AShr` whose shift amount is `unsigned(idx) * stride + offset`
    /// with a narrow index (`width <= 5`, at most 32 values), avoiding full barrel shifters.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn lower_affine_shift(
        &mut self,
        op: &NetOp,
        val: &[Signal],
        idx_vid: ValueId,
        idx_bits: &[Signal],
        stride: i64,
        offset: i64,
        width: usize,
    ) -> Result<Vec<Signal>, FrontendError> {
        let n = 1usize << idx_bits.len();
        let fill = match op {
            NetOp::AShr => val.last().copied().unwrap_or(Signal::Const(ConstBit::Zero)),
            _ => Signal::Const(ConstBit::Zero),
        };
        let mut onehot: Option<Vec<Signal>> = None;
        let mut out = Vec::with_capacity(width);
        for i in 0..width {
            let mut srcs = Vec::with_capacity(n);
            let mut nz = 0usize;
            for v in 0..n {
                let s = (v as i64) * stride + offset;
                let src = if s < 0 {
                    fill
                } else {
                    let su = s as usize;
                    match op {
                        NetOp::Shl if i >= su => val[i - su],
                        NetOp::LShr | NetOp::AShr if i.saturating_add(su) < width => val[i + su],
                        _ => fill,
                    }
                };
                if !matches!(src, Signal::Const(ConstBit::Zero)) {
                    nz += 1;
                }
                srcs.push(src);
            }
            if nz == 0 {
                out.push(Signal::Const(ConstBit::Zero));
                continue;
            }
            // For wide dense selects (16:1 or 32:1 with >= 8 active entries), a
            // balanced binary mux tree is much smaller than one-hot AND-OR.
            if idx_bits.len() >= 4 && nz >= 8 {
                let mut layer = srcs;
                for &sbit in idx_bits {
                    let mut next = Vec::with_capacity(layer.len() / 2);
                    for &[d0, d1] in layer.as_chunks::<2>().0 {
                        next.push(self.mux2(sbit, d1, d0)?);
                    }
                    layer = next;
                }
                out.push(layer[0]);
            } else {
                let oh = match &onehot {
                    Some(v) => v,
                    None => {
                        onehot = Some(self.decode_onehot(idx_vid, idx_bits)?);
                        onehot.as_ref().unwrap()
                    }
                };
                let mut terms: Vec<Signal> = Vec::with_capacity(nz);
                for (v, &src) in srcs.iter().enumerate() {
                    if matches!(src, Signal::Const(ConstBit::Zero)) {
                        continue;
                    }
                    terms.push(self.and2(oh[v], src)?);
                }
                out.push(self.red_or(&terms)?);
            }
        }
        Ok(out)
    }
}
