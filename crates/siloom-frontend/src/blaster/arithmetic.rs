use super::{Blaster, FrontendError};
use siloom_ir::{ConstBit, PortDir, Signal};

use super::boolean::{ONE, ZERO};

#[derive(Clone, Copy, PartialEq, Eq, Hash)]
pub(super) enum CarryOp {
    Add,
    Sub,
    AddSub(Signal),
}

impl Blaster<'_> {
    pub(super) fn same_word(a: &[Signal], b: &[Signal]) -> bool {
        a == b && a.iter().all(|&s| matches!(s, Signal::Net(_) | ZERO | ONE))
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

    fn alu_carry_chain(
        &mut self,
        a: &[Signal],
        b: &[Signal],
        mut carry: Signal,
        op: CarryOp,
    ) -> Result<(Vec<Signal>, Signal), FrontendError> {
        let (alu_mode, control) = match op {
            CarryOp::Add => ("0", ZERO),
            CarryOp::Sub => ("1", ZERO),
            CarryOp::AddSub(sel) => ("2", sel),
        };
        // Canonicalize the key, not the physical pin assignment.
        let mut memo_key = (a.to_vec(), b.to_vec(), carry, op);
        if op == CarryOp::Add && a > b {
            std::mem::swap(&mut memo_key.0, &mut memo_key.1);
        }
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
            self.connect(cid, "I3", PortDir::Input, control)?;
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
    fn alu_carry_chain_segmented(
        &mut self,
        a: &[Signal],
        b: &[Signal],
        mut carry: Signal,
        alu_mode: CarryOp,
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
        self.alu_min_width
            .is_some_and(|min| (min..=48).contains(&width))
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
        let carry = self.not1(is_add)?;
        Ok(self
            .alu_carry_chain(a, b, carry, CarryOp::AddSub(is_add))?
            .0)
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
        let Some(min) = self.alu_min_width else {
            return false;
        };
        if a.len() < min {
            return false;
        }
        let non_const = a
            .iter()
            .zip(b.iter())
            .filter(|(ab, bb)| !matches!(ab, Signal::Const(_)) || !matches!(bb, Signal::Const(_)))
            .count();
        non_const >= min
    }

    /// Carry-chain threshold for COUT-only magnitude comparators (`<`, `<=`).
    pub(crate) fn use_alu_for_cmp(&self, a: &[Signal], b: &[Signal]) -> bool {
        let Some(min) = self.alu_min_width else {
            return false;
        };
        let min_w = min.max(7);
        let hi = Self::active_hi(a, b);
        if !(min_w..=48).contains(&hi) {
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

    /// If an operand vector is bitwise-inverted (`~x`) with at least `alu_min_width`
    /// inverted net bits (and remaining bits two-state constants), return `Some(x)`.
    fn try_peel_bitwise_not(&self, bits: &[Signal]) -> Option<Vec<Signal>> {
        let min = self.alu_min_width?;
        if bits.len() < min {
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
        if inv_nets >= min { Some(orig) } else { None }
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
        // a + a + cin is a shift, with cin in bit zero.
        if let Some((&msb, low)) = a.split_last()
            && Self::same_word(a, b)
        {
            let mut out = Vec::with_capacity(n);
            out.push(carry);
            out.extend_from_slice(low);
            return Ok((out, msb));
        }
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
                    return self.alu_carry_chain_segmented(other, &orig, carry, CarryOp::Sub);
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
                self.alu_carry_chain_segmented(aslice, bslice, carry, CarryOp::Add)?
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
        if Self::same_word(a, b) {
            return Ok((vec![ZERO; n], ONE));
        }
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
            self.alu_carry_chain_segmented(aslice, bslice, ONE, CarryOp::Sub)?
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
}
