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

use siloom_ir::{ConstBit, NetId, Netlist, PortDir, Signal, TopPort};
use siloom_synth::{FlopSchema, LutSpec, TechLibrary};
use thiserror::Error;

/// Canonical flip-flop cell kind understood by [`canonical_library`].
pub const CANON_DFF_KIND: &str = "CANON_DFF";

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
        ],
        flops: vec![FlopSchema {
            kind_prefix: CANON_DFF_KIND,
            suffixes: &[""],
            allow_neg_prefix: false,
            clk_port: "CLK",
        }],
        comb_cells: Vec::new(),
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

/// Semantics of a single flip-flop to be lowered to [`CANON_DFF_KIND`].
#[derive(Debug, Clone)]
pub struct CanonDffSpec {
    pub hier_name: String,
    pub q_net: NetId,
    pub d: Signal,
    pub clk: Signal,
    pub neg_clk: bool,
    pub ce: Option<Signal>,
    pub sr: Option<Signal>,
    pub sr_val: bool,
    pub async_sr: bool,
    pub sync_priority: SyncPriority,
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
        });
    }

    fn fresh_name(&mut self, prefix: &str) -> String {
        let id = self.synth_counter;
        self.synth_counter += 1;
        format!("$verify_{prefix}_{id}")
    }

    /// Add a canonical `LUT1..4` driving `out_net`.
    pub fn add_lut_to(
        &mut self,
        name: impl Into<String>,
        inputs: &[Signal],
        table: u16,
        out_net: NetId,
    ) -> Result<(), VerifyError> {
        let arity = inputs.len();
        let kind = match arity {
            1 => "LUT1",
            2 => "LUT2",
            3 => "LUT3",
            4 => "LUT4",
            _ => {
                return Err(VerifyError::Decode(format!(
                    "canonical LUT arity {arity} out of range 1..=4"
                )));
            }
        };
        let width = 1usize << arity;
        let mask = if width == 16 {
            u16::MAX
        } else {
            (1u16 << width) - 1
        };
        let init_bits = format_bin_init(table & mask, arity);
        let cid = self.nl.add_cell(name, kind);
        self.nl.cells[cid.0 as usize]
            .params
            .insert("INIT".to_owned(), init_bits);
        const PINS: [&str; 4] = ["I0", "I1", "I2", "I3"];
        for (i, &sig) in inputs.iter().enumerate() {
            self.nl.connect_signal(cid, PINS[i], PortDir::Input, sig)?;
        }
        self.nl.connect(cid, "F", PortDir::Output, out_net)?;
        Ok(())
    }

    /// Add a canonical `LUT1..4` with a freshly allocated output net.
    pub fn add_lut(
        &mut self,
        prefix: &str,
        inputs: &[Signal],
        table: u16,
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

    /// Lower a flip-flop specification into a canonical [`CANON_DFF_KIND`] cell.
    pub fn add_canon_dff(&mut self, spec: CanonDffSpec) -> Result<(), VerifyError> {
        let q_sig = Signal::Net(spec.q_net);
        let sr_const = const_sig(spec.sr_val);

        let eff_d = if spec.async_sr {
            // Asynchronous set/reset does not enter the synchronous D cone; only CE does.
            match spec.ce {
                Some(ce) => self.add_mux2("ce", ce, q_sig, spec.d)?,
                None => spec.d,
            }
        } else {
            match (spec.ce, spec.sr, spec.sync_priority) {
                (None, None, _) => spec.d,
                (Some(ce), None, _) => self.add_mux2("ce", ce, q_sig, spec.d)?,
                (None, Some(sr), _) => self.add_mux2("sr", sr, spec.d, sr_const)?,
                (Some(ce), Some(sr), SyncPriority::CeGatesSr) => {
                    let sr_mux = self.add_mux2("sr", sr, spec.d, sr_const)?;
                    self.add_mux2("ce", ce, q_sig, sr_mux)?
                }
                (Some(ce), Some(sr), SyncPriority::SrOverridesCe) => {
                    let ce_mux = self.add_mux2("ce", ce, q_sig, spec.d)?;
                    self.add_mux2("sr", sr, ce_mux, sr_const)?
                }
            }
        };

        let eff_clk = if spec.neg_clk {
            self.add_inv("nclk", spec.clk)?
        } else {
            spec.clk
        };

        let (arst, arval) = match (spec.async_sr, spec.sr) {
            (true, Some(sr)) => (sr, sr_const),
            _ => (Signal::Const(ConstBit::Zero), Signal::Const(ConstBit::Zero)),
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

/// Format an LSB-first truth table `table` for an `arity`-input LUT as an
/// exact-width MSB-first binary string (rightmost character is `INIT[0]`).
pub fn format_bin_init(table: u16, arity: usize) -> String {
    let width = 1usize << arity;
    let mut s = String::with_capacity(width);
    for bit in (0..width).rev() {
        s.push(if ((table >> bit) & 1) != 0 { '1' } else { '0' });
    }
    s
}

/// Parse an exact-width binary `INIT` / `LUT_INIT` string (rightmost character
/// is bit 0).
pub fn parse_exact_bin_init(raw: &str, arity: usize) -> Option<u16> {
    let width = 1usize << arity;
    let s = raw.trim();
    if s.len() != width || !s.bytes().all(|b| matches!(b, b'0' | b'1')) {
        return None;
    }
    u16::from_str_radix(s, 2).ok()
}

/// Parse a flexible `INIT` / `LUT_INIT` string as emitted by Yosys/reference
/// netlists: exact-width binary, `0x...`, or Verilog `W'h...` / `W'b...`.
pub fn parse_flex_init(raw: &str, arity: usize) -> Option<u16> {
    let width = 1usize << arity;
    let s = raw.trim();
    let (digits, radix) = if let Some(hex) = s.strip_prefix("0x").or_else(|| s.strip_prefix("0X")) {
        (hex, 16)
    } else if let Some((w, rest)) = s.split_once('\'') {
        if w.parse::<usize>().ok()? != width {
            return None;
        }
        let (r, d) = rest.split_at_checked(1)?;
        match r {
            "h" | "H" => (d, 16),
            "b" | "B" => (d, 2),
            _ => return None,
        }
    } else if s.bytes().all(|b| matches!(b, b'0' | b'1')) {
        if s.len() != width {
            return None;
        }
        (s, 2)
    } else {
        (s, 16)
    };
    if digits.is_empty() || !digits.chars().all(|c| c.is_digit(radix)) {
        return None;
    }
    let val = u16::from_str_radix(digits, radix).ok()?;
    let mask = if width == 16 {
        u16::MAX
    } else {
        (1u16 << width) - 1
    };
    (val & !mask == 0).then_some(val)
}

/// Return `true` iff the `arity`-input truth table `table` functionally
/// depends on input `input_idx` (`0..arity`).
pub fn lut_depends_on(table: u16, arity: usize, input_idx: usize) -> bool {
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
