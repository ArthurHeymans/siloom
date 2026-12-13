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

        let mut a = raw_a.to_vec();
        let mut b = raw_b.to_vec();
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
}
