use super::{Blaster, FrontendError};
use siloom_ir::{ConstBit, NetId, PortDir, Signal};

impl Blaster<'_> {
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

    pub(crate) fn mark_clock(&mut self, sig: Signal) {
        if let Signal::Net(net) = sig {
            self.nl.nets[net].is_clock = true;
        }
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
        // Swapping two inputs swaps truth-table rows 1 and 2. Canonicalize
        // only symmetric functions, without changing the first user's pins.
        let mut memo_key = (inputs.to_vec(), tt);
        if let [a, b] = inputs
            && a > b
            && ((tt >> 1) ^ (tt >> 2)) & 1 == 0
        {
            memo_key.0.swap(0, 1);
        }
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
        for (i, &port) in siloom_synth::LUT_INPUTS.iter().enumerate().take(arity) {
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
}
