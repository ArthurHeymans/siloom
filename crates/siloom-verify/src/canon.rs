//! Canonical netlist representation and primitive lowering helpers.
//!
//! Both pre-PnR reference netlists and decoded post-emit artifacts are lowered
//! into this uniform canonical form before invoking
//! [`siloom_synth::ConeEquivOracle`]:
//!
//! - Combinational logic uses only `LUT1..4` (output `F`, parameter `INIT`,
//!   all inputs explicitly connected).
//! - Sequential state elements use a single canonical flip-flop kind
//!   (`CANON_DFF`) with no parameters or attributes and fixed pins:
//!   - `Q` (Output): current state (primary input to combinational cones)
//!   - `D` (Input): effective synchronous next-state function (with clock
//!     enable and synchronous set/reset folded in according to target priority)
//!   - `CLK` (Input): effective positive-edge clock (negative-edge flops
//!     insert an explicit `LUT1` inverter)
//!   - `ARST` (Input): effective active-high asynchronous set/reset trigger
//!     (`0` when synchronous-only or no reset)
//!   - `ARVAL` (Input): asynchronous reset/set target value (`0` when unused)
//!   - `INITVAL` (Input): power-on initial state contract (`0` or `1`)
//!
//! Because `ConeEquivOracle` checks every flop input pin as an observable sink,
//! clock-edge inversions, reset-value flips, sync-vs-async changes, and
//! enable/reset priority bugs all surface as concrete counterexamples.

use siloom_ir::{ConstBit, NetId, Netlist, PortDir, Signal, TopPort, param};
use siloom_synth::{FlopSchema, LutSpec, TechLibrary};
use thiserror::Error;

/// Canonical flip-flop cell kind understood by [`canonical_library`].
pub const CANON_DFF_KIND: &str = "CANON_DFF";

/// Canonical opaque hard block (e.g. block RAM). Reference and candidate boxes
/// must have the same name and parameters; every input pin is checked as a
/// combinational cone and every output is a free variable.
pub const CANON_BOX_KIND: &str = "CANON_BOX";

/// Errors produced while decoding, lowering, or aligning netlists.
#[derive(Debug, Error)]
pub enum VerifyError {
    #[error("IR construction error: {0}")]
    Ir(#[from] siloom_ir::IrError),
    #[error("{0}")]
    Decode(String),
    #[error("unsupported primitive or feature: {0}")]
    Unsupported(String),
    #[error("boundary alignment error: {0}")]
    Alignment(String),
}

/// Technology library for canonical netlists passed to `ConeEquivOracle`.
pub fn canonical_library() -> TechLibrary {
    TechLibrary {
        luts: vec![
            LutSpec {
                kind: "LUT1",
                arity: 1,
                output_port: "F",
                init_param: "INIT",
                family: "canon",
            },
            LutSpec {
                kind: "LUT2",
                arity: 2,
                output_port: "F",
                init_param: "INIT",
                family: "canon",
            },
            LutSpec {
                kind: "LUT3",
                arity: 3,
                output_port: "F",
                init_param: "INIT",
                family: "canon",
            },
            LutSpec {
                kind: "LUT4",
                arity: 4,
                output_port: "F",
                init_param: "INIT",
                family: "canon",
            },
            LutSpec {
                kind: "LUT5",
                arity: 5,
                output_port: "F",
                init_param: "INIT",
                family: "canon",
            },
            LutSpec {
                kind: "LUT6",
                arity: 6,
                output_port: "F",
                init_param: "INIT",
                family: "canon",
            },
        ],
        flops: vec![FlopSchema {
            kind_prefix: CANON_DFF_KIND,
            suffixes: &[""],
            allow_neg_prefix: false,
            clk_port: "CLK",
        }],
        comb_cells: Vec::new(),
        boxes: vec![CANON_BOX_KIND],
        ..TechLibrary::generic()
    }
}

/// Priority between clock enable (`CE`) and synchronous set/reset (`SR`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SyncPriority {
    /// iCE40 hardware semantics: `CE` gates synchronous set/reset
    /// (`CE ? (SR ? sr_val : D) : Q`).
    CeGatesSr,
    /// Gowin hardware semantics: synchronous set/reset overrides `CE`
    /// (`SR ? sr_val : (CE ? D : Q)`).
    SrOverridesCe,
}

/// Set/reset of a flip-flop: `sig` high forces `Q` to `val`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Reset {
    None,
    /// Takes effect on the active clock edge, ordered against `CE` by `priority`.
    Sync {
        sig: Signal,
        val: bool,
        priority: SyncPriority,
    },
    /// Takes effect immediately, independent of the clock and `CE`.
    Async {
        sig: Signal,
        val: bool,
    },
}

impl Reset {
    /// Reset driven by `sig` (if connected) of a primitive whose set/reset is
    /// asynchronous iff `is_async`.
    pub fn new(sig: Option<Signal>, val: bool, is_async: bool, priority: SyncPriority) -> Self {
        match sig {
            None => Self::None,
            Some(sig) if is_async => Self::Async { sig, val },
            Some(sig) => Self::Sync { sig, val, priority },
        }
    }
}

/// Semantics of a single flip-flop to be lowered to [`CANON_DFF_KIND`].
#[derive(Debug, Clone)]
pub struct CanonDffSpec {
    pub hier_name: String,
    pub q_net: NetId,
    pub d: Signal,
    pub clk: Signal,
    pub neg_clk: bool,
    pub ce: Option<Signal>,
    pub reset: Reset,
    pub init_val: bool,
}

/// Helper for constructing canonical [`Netlist`] values.
#[derive(Debug)]
pub struct CanonicalBuilder {
    nl: Netlist,
    synth_counter: u64,
}

impl CanonicalBuilder {
    pub fn new(top_module: impl Into<String>) -> Self {
        Self {
            nl: Netlist::new(top_module),
            synth_counter: 0,
        }
    }

    pub fn into_netlist(self) -> Netlist {
        self.nl
    }

    pub fn netlist(&self) -> &Netlist {
        &self.nl
    }

    pub fn add_net(&mut self, name: impl Into<String>) -> NetId {
        self.nl.add_net(name)
    }

    pub fn add_top_port(&mut self, name: impl Into<String>, dir: PortDir, bits: Vec<Signal>) {
        self.nl.top_ports.push(TopPort {
            name: name.into(),
            dir,
            bits,
            range: Default::default(),
        });
    }

    fn fresh_name(&mut self, prefix: &str) -> String {
        let id = self.synth_counter;
        self.synth_counter += 1;
        format!("$verify_{prefix}_{id}")
    }

    /// Add a canonical `LUT1..6` driving `out_net`.
    pub fn add_lut_to(
        &mut self,
        name: impl Into<String>,
        inputs: &[Signal],
        table: u64,
        out_net: NetId,
    ) -> Result<(), VerifyError> {
        let arity = inputs.len();
        let kind = match arity {
            1 => "LUT1",
            2 => "LUT2",
            3 => "LUT3",
            4 => "LUT4",
            5 => "LUT5",
            6 => "LUT6",
            _ => {
                return Err(VerifyError::Decode(format!(
                    "canonical LUT arity {arity} out of range 1..=6"
                )));
            }
        };
        let init_bits = param::format_lut_init(table & param::lut_mask(arity), arity);
        let cid = self.nl.add_cell(name, kind);
        self.nl.cells[cid]
            .params
            .insert("INIT".to_owned(), init_bits);
        const PINS: [&str; 6] = ["I0", "I1", "I2", "I3", "I4", "I5"];
        for (i, &sig) in inputs.iter().enumerate() {
            self.nl.connect_signal(cid, PINS[i], PortDir::Input, sig)?;
        }
        self.nl.connect(cid, "F", PortDir::Output, out_net)?;
        Ok(())
    }

    /// Add a canonical `LUT1..6` with a freshly allocated output net.
    pub fn add_lut(
        &mut self,
        prefix: &str,
        inputs: &[Signal],
        table: u64,
    ) -> Result<NetId, VerifyError> {
        let cname = self.fresh_name(prefix);
        let nname = format!("{cname}_out");
        let out = self.nl.add_net(nname);
        self.add_lut_to(cname, inputs, table, out)?;
        Ok(out)
    }

    /// Add a canonical buffer (`LUT1` with `INIT = "10"`).
    pub fn add_buf_to(
        &mut self,
        name: impl Into<String>,
        input: Signal,
        out_net: NetId,
    ) -> Result<(), VerifyError> {
        self.add_lut_to(name, &[input], 0b10, out_net)
    }

    /// Add a canonical inverter (`LUT1` with `INIT = "01"`).
    pub fn add_inv(&mut self, prefix: &str, input: Signal) -> Result<Signal, VerifyError> {
        match input {
            Signal::Const(ConstBit::Zero) => Ok(Signal::Const(ConstBit::One)),
            Signal::Const(ConstBit::One) => Ok(Signal::Const(ConstBit::Zero)),
            Signal::Net(_) => Ok(Signal::Net(self.add_lut(prefix, &[input], 0b01)?)),
            Signal::Const(c) => Err(VerifyError::Unsupported(format!(
                "cannot invert {c:?} constant"
            ))),
        }
    }

    /// Add a canonical 2:1 mux `sel ? d1 : d0` (`LUT3` with `I0=sel, I1=d0, I2=d1`, `table=0xE4`).
    pub fn add_mux2(
        &mut self,
        prefix: &str,
        sel: Signal,
        d0: Signal,
        d1: Signal,
    ) -> Result<Signal, VerifyError> {
        match sel {
            Signal::Const(ConstBit::Zero) => Ok(d0),
            Signal::Const(ConstBit::One) => Ok(d1),
            Signal::Net(_) => {
                if d0 == d1 {
                    return Ok(d0);
                }
                Ok(Signal::Net(self.add_lut(prefix, &[sel, d0, d1], 0x00E4)?))
            }
            Signal::Const(c) => Err(VerifyError::Unsupported(format!(
                "unsupported mux select constant {c:?}"
            ))),
        }
    }

    /// Add a 3-input majority gate `maj(a, b, c)` driving `out_net`.
    pub fn add_maj3_to(
        &mut self,
        name: impl Into<String>,
        a: Signal,
        b: Signal,
        c: Signal,
        out_net: NetId,
    ) -> Result<(), VerifyError> {
        self.add_lut_to(name, &[a, b, c], 0x00E8, out_net)
    }

    /// Add a 3-input XOR gate `a ^ b ^ c` driving `out_net`.
    pub fn add_xor3_to(
        &mut self,
        name: impl Into<String>,
        a: Signal,
        b: Signal,
        c: Signal,
        out_net: NetId,
    ) -> Result<(), VerifyError> {
        self.add_lut_to(name, &[a, b, c], 0x0096, out_net)
    }

    /// Add an opaque [`CANON_BOX_KIND`] cell with canonical `params`, logical
    /// input pins, and logical output pins.
    pub fn add_box(
        &mut self,
        name: impl Into<String>,
        params: std::collections::BTreeMap<String, String>,
        inputs: &[(String, Signal)],
        outputs: &[(String, NetId)],
    ) -> Result<(), VerifyError> {
        let cid = self.nl.add_cell(name, CANON_BOX_KIND);
        self.nl.cells[cid].params = params;
        for (pin, sig) in inputs {
            self.nl.connect_signal(cid, pin, PortDir::Input, *sig)?;
        }
        for (pin, net) in outputs {
            self.nl.connect(cid, pin, PortDir::Output, *net)?;
        }
        Ok(())
    }

    /// Lower a flip-flop specification into a canonical [`CANON_DFF_KIND`] cell.
    pub fn add_canon_dff(&mut self, spec: CanonDffSpec) -> Result<(), VerifyError> {
        let q_sig = Signal::Net(spec.q_net);

        // Asynchronous set/reset does not enter the synchronous D cone; only CE does.
        let eff_d = match (spec.ce, spec.reset) {
            (None, Reset::None | Reset::Async { .. }) => spec.d,
            (Some(ce), Reset::None | Reset::Async { .. }) => {
                self.add_mux2("ce", ce, q_sig, spec.d)?
            }
            (None, Reset::Sync { sig, val, .. }) => {
                self.add_mux2("sr", sig, spec.d, const_sig(val))?
            }
            (
                Some(ce),
                Reset::Sync {
                    sig,
                    val,
                    priority: SyncPriority::CeGatesSr,
                },
            ) => {
                let sr_mux = self.add_mux2("sr", sig, spec.d, const_sig(val))?;
                self.add_mux2("ce", ce, q_sig, sr_mux)?
            }
            (
                Some(ce),
                Reset::Sync {
                    sig,
                    val,
                    priority: SyncPriority::SrOverridesCe,
                },
            ) => {
                let ce_mux = self.add_mux2("ce", ce, q_sig, spec.d)?;
                self.add_mux2("sr", sig, ce_mux, const_sig(val))?
            }
        };

        let eff_clk = if spec.neg_clk {
            self.add_inv("nclk", spec.clk)?
        } else {
            spec.clk
        };

        let (arst, arval) = match spec.reset {
            Reset::Async { sig, val } => (sig, const_sig(val)),
            Reset::None | Reset::Sync { .. } => {
                (Signal::Const(ConstBit::Zero), Signal::Const(ConstBit::Zero))
            }
        };

        let cid = self.nl.add_cell(spec.hier_name, CANON_DFF_KIND);
        self.nl.connect(cid, "Q", PortDir::Output, spec.q_net)?;
        self.nl.connect_signal(cid, "D", PortDir::Input, eff_d)?;
        self.nl
            .connect_signal(cid, "CLK", PortDir::Input, eff_clk)?;
        self.nl.connect_signal(cid, "ARST", PortDir::Input, arst)?;
        self.nl
            .connect_signal(cid, "ARVAL", PortDir::Input, arval)?;
        self.nl
            .connect_signal(cid, "INITVAL", PortDir::Input, const_sig(spec.init_val))?;
        Ok(())
    }
}

/// Convert a boolean into a canonical constant signal.
pub const fn const_sig(val: bool) -> Signal {
    if val {
        Signal::Const(ConstBit::One)
    } else {
        Signal::Const(ConstBit::Zero)
    }
}

/// Return `true` iff the `arity`-input truth table `table` functionally
/// depends on input `input_idx` (`0..arity`).
pub fn lut_depends_on(table: u64, arity: usize, input_idx: usize) -> bool {
    let width = 1usize << arity;
    let step = 1usize << input_idx;
    for row in 0..width {
        if (row & step) == 0 {
            let b0 = (table >> row) & 1;
            let b1 = (table >> (row | step)) & 1;
            if b0 != b1 {
                return true;
            }
        }
    }
    false
}

#[cfg(test)]
mod tests {
    use super::*;
    use siloom_synth::{ConeEquivOracle, EquivalenceResult};

    /// A canonical netlist `y = table(x0..x{n-1})`.
    fn single_lut(n: usize, table: u64) -> Result<Netlist, VerifyError> {
        let mut b = CanonicalBuilder::new("top");
        let inputs: Vec<Signal> = (0..n)
            .map(|i| Signal::Net(b.add_net(format!("x{i}"))))
            .collect();
        b.add_top_port("x", PortDir::Input, inputs.clone());
        let y = b.add_lut("wide", &inputs, table)?;
        b.add_top_port("y", PortDir::Output, vec![Signal::Net(y)]);
        Ok(b.into_netlist())
    }

    #[test]
    fn canonical_luts_of_up_to_six_inputs_are_checked_by_the_oracle() {
        let oracle = ConeEquivOracle::default().with_library(canonical_library());
        for n in 1..=6 {
            let table = 0x6996_9669_9669_6996 & siloom_ir::param::lut_mask(n);
            let nl = single_lut(n, table).unwrap();
            assert_eq!(
                oracle.check_combinational(&nl, &nl),
                EquivalenceResult::Verified,
                "{n} inputs"
            );
            // The highest row is compared too.
            let flipped = single_lut(n, table ^ (1 << ((1 << n) - 1))).unwrap();
            assert!(
                matches!(
                    oracle.check_combinational(&nl, &flipped),
                    EquivalenceResult::Counterexample(_)
                ),
                "{n} inputs"
            );
        }
        assert!(single_lut(7, 0).is_err());
        assert!(lut_depends_on(0xffff_ffff_0000_0000, 6, 5));
        assert!(!lut_depends_on(0xffff_ffff_0000_0000, 6, 4));
    }
}
