//! Affine shift matching and constant bounds-check folding for word-level SV ops.

use svlang::BitState;
use svlang::netlist::{NetOp, Netlist as SvNetlist, ValueId, ValueKind};

pub(crate) fn parse_const_i64(sv: &SvNetlist, vid: ValueId) -> Option<i64> {
    let v = &sv.values[vid.0 as usize];
    let ValueKind::Const(cv) = &v.kind else {
        return None;
    };
    if v.width == 0 || v.width > 63 {
        return None;
    }
    let mut acc = 0u64;
    for i in 0..v.width {
        match cv.bit_state(i) {
            BitState::Zero => {}
            BitState::One => acc |= 1u64 << i,
            BitState::X | BitState::Z => return None,
        }
    }
    if cv.s && (acc & (1u64 << (v.width - 1))) != 0 {
        let mask = !((1u64 << v.width) - 1);
        Some((acc | mask) as i64)
    } else {
        Some(acc as i64)
    }
}

/// Match an unsigned affine expression `unsigned(idx) * stride + offset` where
/// `idx` is a narrow (`1..=5` bit) signal, guaranteed not to overflow its intermediate widths.
pub(crate) fn match_affine_shift(sv: &SvNetlist, vid: ValueId) -> Option<(ValueId, i64, i64)> {
    fn rec(sv: &SvNetlist, vid: ValueId, depth: usize) -> Option<(ValueId, i64, i64, u32)> {
        if depth > 8 {
            return None;
        }
        let v = &sv.values[vid.0 as usize];
        match &v.kind {
            ValueKind::Const(_) => None,
            ValueKind::Op {
                op: NetOp::ZeroExt { .. } | NetOp::CastFourState { .. },
                args,
            } if args.len() == 1 => rec(sv, args[0], depth + 1),
            ValueKind::Op {
                op: NetOp::SignExt { .. },
                args,
            } if args.len() == 1 => {
                // Peel SignExt whenever the inner unsigned affine expression is
                // strictly below 2^(child_width - 1), guaranteeing sign bit == 0.
                let child_w = sv.values[args[0].0 as usize].width;
                let (idx, stride, off, max_w) = rec(sv, args[0], depth + 1)?;
                let max_val = ((1i64 << max_w) - 1)
                    .checked_mul(stride)?
                    .checked_add(off)?;
                if child_w >= 2 && off >= 0 && max_val < (1i64 << (child_w - 1).min(62)) {
                    Some((idx, stride, off, max_w))
                } else {
                    None
                }
            }
            ValueKind::Op {
                op: NetOp::Add,
                args,
            } if args.len() == 2 => {
                let (inner, c) = if let Some(c) = parse_const_i64(sv, args[1]) {
                    (args[0], c)
                } else {
                    let c = parse_const_i64(sv, args[0])?;
                    (args[1], c)
                };
                let (idx, stride, off, max_w) = rec(sv, inner, depth + 1)?;
                let new_off = off.checked_add(c)?;
                let max_val = ((1i64 << max_w) - 1)
                    .checked_mul(stride)?
                    .checked_add(new_off)?;
                if new_off < 0 || max_val >= (1i64 << v.width.min(62)) {
                    return None;
                }
                Some((idx, stride, new_off, max_w))
            }
            ValueKind::Op {
                op: NetOp::Sub,
                args,
            } if args.len() == 2 => {
                let c = parse_const_i64(sv, args[1])?;
                let (idx, stride, off, max_w) = rec(sv, args[0], depth + 1)?;
                let new_off = off.checked_sub(c)?;
                let max_val = ((1i64 << max_w) - 1)
                    .checked_mul(stride)?
                    .checked_add(new_off)?;
                if new_off < 0 || max_val >= (1i64 << v.width.min(62)) {
                    return None;
                }
                Some((idx, stride, new_off, max_w))
            }
            ValueKind::Op {
                op: NetOp::Mul,
                args,
            } if args.len() == 2 => {
                let (inner, c) = if let Some(c) = parse_const_i64(sv, args[1]) {
                    (args[0], c)
                } else {
                    let c = parse_const_i64(sv, args[0])?;
                    (args[1], c)
                };
                if !(0..=256).contains(&c) {
                    return None;
                }
                let (idx, stride, off, max_w) = rec(sv, inner, depth + 1)?;
                let new_stride = stride.checked_mul(c)?;
                let new_off = off.checked_mul(c)?;
                let max_val = ((1i64 << max_w) - 1)
                    .checked_mul(new_stride)?
                    .checked_add(new_off)?;
                if max_val >= (1i64 << v.width.min(62)) {
                    return None;
                }
                Some((idx, new_stride, new_off, max_w))
            }
            ValueKind::Op {
                op: NetOp::Shl,
                args,
            } if args.len() == 2 => {
                let c = parse_const_i64(sv, args[1])?;
                if !(0..=8).contains(&c) {
                    return None;
                }
                let factor = 1i64 << c;
                let (idx, stride, off, max_w) = rec(sv, args[0], depth + 1)?;
                let new_stride = stride.checked_mul(factor)?;
                let new_off = off.checked_mul(factor)?;
                let max_val = ((1i64 << max_w) - 1)
                    .checked_mul(new_stride)?
                    .checked_add(new_off)?;
                if max_val >= (1i64 << v.width.min(62)) {
                    return None;
                }
                Some((idx, new_stride, new_off, max_w))
            }
            _ => {
                if (1..=5).contains(&v.width) {
                    Some((vid, 1, 0, v.width))
                } else {
                    None
                }
            }
        }
    }
    let (idx, stride, offset, _) = rec(sv, vid, 0)?;
    (stride >= 0 && offset >= 0).then_some((idx, stride, offset))
}

/// Shared decision for whether a shift op should use one-hot affine lowering
/// (used identically by `compute_liveness`, `val_uses`, and lowering).
/// Plain identity shifts (`stride == 1 && offset == 0`) on dense operands stay on
/// the `O(W log W)` barrel shifter unless the shifted value is sparse (`<= 2` active bits).
pub(crate) fn effective_shift_affine(
    sv: &SvNetlist,
    op: &NetOp,
    args: &[ValueId],
) -> Option<(ValueId, i64, i64)> {
    if !matches!(op, NetOp::Shl | NetOp::LShr | NetOp::AShr) || args.len() != 2 {
        return None;
    }
    let (idx, stride, offset) = match_affine_shift(sv, args[1])?;
    if stride > 1 || offset > 0 {
        return Some((idx, stride, offset));
    }
    let val = &sv.values[args[0].0 as usize];
    let is_sparse = match &val.kind {
        ValueKind::Const(cv) => {
            (0..val.width)
                .filter(|&i| cv.bit_state(i) == BitState::One)
                .count()
                <= 2
        }
        ValueKind::Op {
            op: NetOp::ZeroExt { .. },
            args: zargs,
        } if zargs.len() == 1 => sv.values[zargs[0].0 as usize].width <= 2,
        _ => val.width <= 2,
    };
    is_sparse.then_some((idx, stride, offset))
}

/// If a comparison (`ULt`/`ULe`/`SLt`/`SLe`) compares a narrow non-negative affine
/// expression (`unsigned(idx) * stride + offset`, `idx.width <= 5`) against a constant
/// and the entire range `[min_val, max_val]` falls strictly on one side, fold it to a
/// constant `bool` (eliminating wide out-of-bounds guard ALUs on indexed part-selects).
pub(crate) fn try_fold_affine_cmp(
    sv: &SvNetlist,
    op: &NetOp,
    a: ValueId,
    b: ValueId,
) -> Option<bool> {
    if !matches!(op, NetOp::ULt | NetOp::ULe | NetOp::SLt | NetOp::SLe) {
        return None;
    }
    let is_signed = matches!(op, NetOp::SLt | NetOp::SLe);
    let is_le = matches!(op, NetOp::ULe | NetOp::SLe);
    let parse_cmp_const = |vid: ValueId| -> Option<i64> {
        let v = &sv.values[vid.0 as usize];
        let ValueKind::Const(cv) = &v.kind else {
            return None;
        };
        if v.width == 0 || v.width > 62 {
            return None;
        }
        let mut acc = 0u64;
        for i in 0..v.width {
            match cv.bit_state(i) {
                BitState::Zero => {}
                BitState::One => acc |= 1u64 << i,
                BitState::X | BitState::Z => return None,
            }
        }
        if is_signed && (acc & (1u64 << (v.width - 1))) != 0 {
            let mask = !((1u64 << v.width) - 1);
            Some((acc | mask) as i64)
        } else {
            Some(acc as i64)
        }
    };
    let affine_bounds = |vid: ValueId| -> Option<(i64, i64)> {
        let (idx, stride, off) = match_affine_shift(sv, vid)?;
        let w = sv.values[idx.0 as usize].width;
        let max_v = ((1i64 << w) - 1).checked_mul(stride)?.checked_add(off)?;
        let container_w = sv.values[vid.0 as usize].width;
        if is_signed && (container_w < 2 || max_v >= (1i64 << (container_w - 1).min(62))) {
            return None;
        }
        Some((off, max_v))
    };
    if let (Some((lo, hi)), Some(c)) = (affine_bounds(a), parse_cmp_const(b)) {
        if is_le {
            if hi <= c {
                return Some(true);
            }
            if lo > c {
                return Some(false);
            }
        } else {
            if hi < c {
                return Some(true);
            }
            if lo >= c {
                return Some(false);
            }
        }
    } else if let (Some(c), Some((lo, hi))) = (parse_cmp_const(a), affine_bounds(b)) {
        if is_le {
            if c <= lo {
                return Some(true);
            }
            if c > hi {
                return Some(false);
            }
        } else {
            if c < lo {
                return Some(true);
            }
            if c >= hi {
                return Some(false);
            }
        }
    }
    None
}
