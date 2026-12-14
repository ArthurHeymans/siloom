use super::boolean::{ONE, ZERO};
use super::{Blaster, FrontendError};
use siloom_ir::{ConstBit, PortDir, Signal};

impl Blaster<'_> {
    pub(super) fn multiply(
        &mut self,
        raw_a: &[Signal],
        raw_b: &[Signal],
        width: usize,
    ) -> Result<Vec<Signal>, FrontendError> {
        let active_w = |v: &[Signal]| -> usize {
            v.iter()
                .take(width)
                .rposition(|s| !matches!(s, Signal::Const(ConstBit::Zero)))
                .map_or(0, |i| i + 1)
        };
        let is_const =
            |v: &[Signal]| -> bool { v.iter().take(width).all(|s| matches!(s, Signal::Const(_))) };
        let aw = active_w(raw_a);
        let bw = active_w(raw_b);
        let dsp_choice = if width >= 5
            && (5..=18).contains(&aw)
            && (5..=18).contains(&bw)
            && !is_const(raw_a)
            && !is_const(raw_b)
        {
            if aw <= 9 && bw <= 9 && self.take_mult9x9() {
                Some((9usize, 18usize))
            } else if self.take_mult18x18() {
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

        for (constant, data) in [(raw_a, raw_b), (raw_b, raw_a)] {
            if Self::is_two_state_const(constant) {
                return self.constant_product(data, constant, width);
            }
        }
        let (mut a, mut b) = (raw_a, raw_b);
        let nz = |v: &[Signal]| {
            v.iter()
                .filter(|s| !matches!(s, Signal::Const(ConstBit::Zero)))
                .count()
        };
        if nz(a) < nz(b) {
            std::mem::swap(&mut a, &mut b);
        }
        let mut rows = Vec::new();
        for (i, &bb) in b.iter().enumerate().take(width) {
            if matches!(bb, Signal::Const(ConstBit::Zero)) {
                continue;
            }
            let mut pp = vec![Signal::Const(ConstBit::Zero); width];
            for j in 0..(width - i) {
                pp[i + j] = self.and2(a[j], bb)?;
            }
            rows.push(pp);
        }
        // With dedicated carry cells, a tree of native additions avoids
        // routing every compressor sum and carry through a pair of LUTs.
        if self.use_alu_for(a, b) {
            self.sum_rows(rows, width)
        } else {
            self.compress(rows, width)
        }
    }

    // Fixed-width products are modulo 2^width. Recode a run [lo,hi) of
    // ones as 2^hi - 2^lo, omitting 2^width. Don't turn two adds into
    // a subtraction unless it saves a term.
    fn constant_product(
        &mut self,
        data: &[Signal],
        constant: &[Signal],
        width: usize,
    ) -> Result<Vec<Signal>, FrontendError> {
        let shift = |i: usize| {
            let mut row = vec![ZERO; width];
            row[i..].copy_from_slice(&data[..width - i]);
            row
        };
        let mut positive = Vec::new();
        let mut negative = Vec::new();
        let mut i = 0;
        while i < width {
            if constant[i] != ONE {
                i += 1;
                continue;
            }
            let lo = i;
            while i < width && constant[i] == ONE {
                i += 1;
            }
            if i - lo >= 3 {
                negative.push(shift(lo));
                if i < width {
                    positive.push(shift(i));
                }
            } else {
                positive.extend((lo..i).map(shift));
            }
        }
        let sum = self.sum_rows(positive, width)?;
        if negative.is_empty() {
            return Ok(sum);
        }
        let sub = self.sum_rows(negative, width)?;
        Ok(self.ripple_sub(&sum, &sub)?.0)
    }

    fn sum_rows(
        &mut self,
        rows: Vec<Vec<Signal>>,
        width: usize,
    ) -> Result<Vec<Signal>, FrontendError> {
        self.reduce_tree(rows, vec![ZERO; width], |s, a, b| {
            Ok(s.ripple_add(&a, &b, ZERO)?.0)
        })
    }

    // Each 3:2 compressor has no horizontal carry dependency. Propagate
    // carries just once when only two rows remain.
    fn compress(
        &mut self,
        mut rows: Vec<Vec<Signal>>,
        width: usize,
    ) -> Result<Vec<Signal>, FrontendError> {
        while rows.len() > 2 {
            let mut next = Vec::with_capacity(rows.len() - rows.len() / 3);
            let (groups, remainder) = rows.as_chunks::<3>();
            for group in groups {
                let mut sum = vec![ZERO; width];
                let mut carry = vec![ZERO; width];
                for i in 0..width {
                    let (a, b, c) = (group[0][i], group[1][i], group[2][i]);
                    let (bit, co) = match (a, b, c) {
                        (ZERO, ZERO, v) | (ZERO, v, ZERO) | (v, ZERO, ZERO) => (v, ZERO),
                        (ZERO, x, y) | (x, ZERO, y) | (x, y, ZERO) => {
                            (self.xor2(x, y)?, self.and2(x, y)?)
                        }
                        _ => self.full_add(a, b, c)?,
                    };
                    sum[i] = bit;
                    if i + 1 < width {
                        carry[i + 1] = co;
                    }
                }
                next.push(sum);
                next.push(carry);
            }
            next.extend_from_slice(remainder);
            rows = next;
        }
        self.sum_rows(rows, width)
    }
}
