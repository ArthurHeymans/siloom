use super::{Blaster, FrontendError};
use siloom_ir::{ConstBit, Signal};
use svlang::netlist::{NetOp, ValueId};
impl Blaster<'_> {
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
    #[expect(
        clippy::too_many_arguments,
        reason = "existing signature; bundle into a struct if touched further"
    )]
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
