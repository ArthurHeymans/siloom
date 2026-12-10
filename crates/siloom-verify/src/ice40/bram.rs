//! iCE40 block RAM (`SB_RAM40_4K`, `SB_RAM40_4KNR`, `SB_RAM40_4KNW`,
//! `SB_RAM40_4KNRNW`) as an opaque [`CANON_BOX_KIND`](crate::canon::CANON_BOX_KIND).
//!
//! The memory array is not modeled. The reference cell and the decoded RAM
//! tile pair become the same canonical box: equal parameters (`READ_MODE`,
//! `WRITE_MODE`, non-zero `INIT_0..F` rows) and one logical pin set, so the
//! oracle proves every input cone equivalent and treats each `RDATA` bit as a
//! free variable.
//!
//! - Clock polarity is folded into the `WCLK` / `RCLK` cones (an inverter for
//!   the `N*` variants or a set `NegClk` bit), as `CANON_DFF` does for flops.
//! - Inputs a reference cell leaves unconnected, and RAM tile inputs with no
//!   routed driver, take the hardware default: `WCLKE` / `RCLKE` read 1, all
//!   other inputs 0 (IceStorm `icebox_vlog`).
//! - Every pin is compared in every mode, including data, mask, and address
//!   bits the selected width ignores. A flow that leaves those unrouted while
//!   the reference drives them fails closed.

use crate::canon::{CanonicalBuilder, VerifyError};
use siloom_ir::{NetId, Signal};
use std::collections::BTreeMap;

/// `PRIM` parameter of every iCE40 block RAM box.
const PRIM: &str = "SB_RAM40_4K";

/// Number of 256-bit `INIT_*` rows of one 4 Kbit block.
pub(crate) const INIT_ROWS: usize = 16;

/// Hex digits of one `INIT_*` row.
pub(crate) const INIT_HEX_DIGITS: usize = 64;

/// Width of `RDATA`.
pub(crate) const RDATA_BITS: u8 = 16;

/// Logical input buses of `SB_RAM40_4K`: `(name, width, unconnected value)`.
const INPUTS: [(&str, u8, bool); 10] = [
    ("WADDR", 11, false),
    ("RADDR", 11, false),
    ("MASK", 16, false),
    ("WDATA", 16, false),
    ("WE", 1, false),
    ("WCLKE", 1, true),
    ("WCLK", 1, false),
    ("RE", 1, false),
    ("RCLKE", 1, true),
    ("RCLK", 1, false),
];

/// One logical input pin of the canonical RAM box.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub(crate) struct RamInput {
    bus: &'static str,
    bit: Option<u8>,
    default: bool,
}

impl RamInput {
    /// Every logical input pin.
    pub(crate) fn all() -> impl Iterator<Item = Self> {
        INPUTS.iter().flat_map(|&(bus, width, default)| {
            (0..width).map(move |i| Self {
                bus,
                bit: (width > 1).then_some(i),
                default,
            })
        })
    }

    /// Box pin name: `WADDR[3]`, `WE`.
    pub(crate) fn pin(self) -> String {
        match self.bit {
            Some(i) => format!("{}[{i}]", self.bus),
            None => self.bus.to_owned(),
        }
    }

    /// IceStorm RAM tile wire: `ram/WADDR_3`, `ram/WE`.
    pub(crate) fn wire(self) -> String {
        match self.bit {
            Some(i) => format!("ram/{}_{i}", self.bus),
            None => format!("ram/{}", self.bus),
        }
    }

    /// Value of the pin when nothing drives it.
    pub(crate) fn default(self) -> bool {
        self.default
    }
}

/// Box pin name of read-data bit `bit`.
pub(crate) fn rdata_pin(bit: u8) -> String {
    format!("RDATA[{bit}]")
}

/// IceStorm RAM tile wire of read-data bit `bit`.
pub(crate) fn rdata_wire(bit: u8) -> String {
    format!("ram/RDATA_{bit}")
}

/// Clock polarity of an `SB_RAM40_4K*` variant.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct RamClocks {
    pub(crate) neg_read: bool,
    pub(crate) neg_write: bool,
}

/// Clock polarity of reference primitive `kind`, if it is an iCE40 block RAM.
pub(crate) fn classify_sb_ram40(kind: &str) -> Option<RamClocks> {
    let (neg_read, neg_write) = match kind {
        "SB_RAM40_4K" => (false, false),
        "SB_RAM40_4KNR" => (true, false),
        "SB_RAM40_4KNW" => (false, true),
        "SB_RAM40_4KNRNW" => (true, true),
        _ => return None,
    };
    Some(RamClocks {
        neg_read,
        neg_write,
    })
}

/// A reference cell port mapped to the canonical box.
pub(crate) enum RefPin {
    Input(RamInput),
    Output(u8),
}

/// Map port `port` of a reference cell with clocks `clocks` to its box pin.
/// The clock ports are `RCLKN` / `WCLKN` on the negative-edge variants.
pub(crate) fn reference_pin(port: &str, clocks: RamClocks) -> Option<RefPin> {
    let (bus, bit) = match port.strip_suffix(']').and_then(|p| p.split_once('[')) {
        Some((bus, idx)) => {
            let canonical = !idx.is_empty()
                && idx.bytes().all(|b| b.is_ascii_digit())
                && (idx == "0" || !idx.starts_with('0'));
            (bus, Some(idx.parse::<u8>().ok().filter(|_| canonical)?))
        }
        None => (port, None),
    };
    let bus = match bus {
        "RCLKN" if clocks.neg_read => "RCLK",
        "WCLKN" if clocks.neg_write => "WCLK",
        "RCLK" if clocks.neg_read => return None,
        "WCLK" if clocks.neg_write => return None,
        other => other,
    };
    if bus == "RDATA" {
        return bit.filter(|&b| b < RDATA_BITS).map(RefPin::Output);
    }
    RamInput::all()
        .find(|p| p.bus == bus && p.bit == bit)
        .map(RefPin::Input)
}

/// Configuration of one block RAM, compared as box parameters.
#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) struct RamConfig {
    pub(crate) read_mode: u8,
    pub(crate) write_mode: u8,
    /// `INIT_0..F` as 64 lower-case hex digits (bit 255 first).
    pub(crate) init: [String; INIT_ROWS],
}

impl RamConfig {
    /// Read the parameters of reference cell `name` (Yosys / siloom
    /// frontend form: integers and MSB-first binary rows of at most 256 bits).
    /// An `x` init bit (Yosys writes all-`x` rows for a RAM without initial
    /// contents) is 0, as nextpnr packs it.
    pub(crate) fn from_reference(
        name: &str,
        kind: &str,
        params: &BTreeMap<String, String>,
    ) -> Result<Self, VerifyError> {
        let bad = |msg: String| VerifyError::Unsupported(format!("{kind} `{name}`: {msg}"));
        let mode = |key: &str| -> Result<u8, VerifyError> {
            match params.get(key) {
                None => Ok(0),
                Some(raw) => siloom_ir::param::parse_int(raw)
                    .and_then(|v| u8::try_from(v).ok())
                    .filter(|&v| v <= 3)
                    .ok_or_else(|| bad(format!("unsupported `{key}={raw}`"))),
            }
        };
        let mut config = Self {
            read_mode: mode("READ_MODE")?,
            write_mode: mode("WRITE_MODE")?,
            init: std::array::from_fn(|_| "0".repeat(INIT_HEX_DIGITS)),
        };
        for (key, raw) in params {
            if matches!(key.as_str(), "READ_MODE" | "WRITE_MODE") {
                continue;
            }
            let row = key
                .strip_prefix("INIT_")
                .filter(|r| r.len() == 1)
                .and_then(|r| "0123456789ABCDEF".find(r))
                .ok_or_else(|| bad(format!("unsupported parameter `{key}`")))?;
            config.init[row] = binary_row_to_hex(raw.trim().trim_matches('"'))
                .ok_or_else(|| bad(format!("`{key}` is not a 0/1/x row of at most 256 bits")))?;
        }
        Ok(config)
    }

    /// Canonical box parameters; all-zero rows are the power-up default and
    /// are left out.
    pub(crate) fn box_params(&self) -> BTreeMap<String, String> {
        let mut out = BTreeMap::new();
        out.insert("PRIM".to_owned(), PRIM.to_owned());
        out.insert("READ_MODE".to_owned(), self.read_mode.to_string());
        out.insert("WRITE_MODE".to_owned(), self.write_mode.to_string());
        for (row, hex) in self.init.iter().enumerate() {
            if hex.bytes().any(|b| b != b'0') {
                out.insert(format!("INIT_{row:X}"), hex.clone());
            }
        }
        out
    }
}

/// MSB-first `0`/`1`/`x` string of at most 256 bits as 64 lower-case hex
/// digits, with `x` read as 0.
fn binary_row_to_hex(bits: &str) -> Option<String> {
    if bits.is_empty() || bits.len() > 4 * INIT_HEX_DIGITS {
        return None;
    }
    let padded = format!("{bits:0>256}");
    padded
        .as_bytes()
        .chunks(4)
        .map(|nibble| {
            nibble.iter().try_fold(0u32, |acc, &b| match b {
                b'0' | b'x' | b'X' => Some(acc << 1),
                b'1' => Some((acc << 1) | 1),
                _ => None,
            })
        })
        .map(|v| v.and_then(|v| char::from_digit(v, 16)))
        .collect()
}

/// Normalize one `.ram_data` row: exactly 64 hex digits of either case, as
/// IceStorm `icepack` reads them, to lower case.
pub(crate) fn ram_data_row(line: &str) -> Option<String> {
    (line.len() == INIT_HEX_DIGITS && line.bytes().all(|b| b.is_ascii_hexdigit()))
        .then(|| line.to_ascii_lowercase())
}

/// Add the canonical box `name` for one block RAM. `inputs` holds the driven
/// logical inputs (by [`RamInput::pin`]); missing ones take their hardware
/// default. `rdata[i]` is the net of `RDATA[i]`.
pub(crate) fn add_ram_box(
    builder: &mut CanonicalBuilder,
    name: &str,
    config: &RamConfig,
    clocks: RamClocks,
    mut inputs: BTreeMap<String, Signal>,
    rdata: &[NetId; RDATA_BITS as usize],
) -> Result<(), VerifyError> {
    let mut pins = Vec::new();
    for input in RamInput::all() {
        let pin = input.pin();
        let mut sig = inputs
            .remove(&pin)
            .unwrap_or(crate::canon::const_sig(input.default()));
        let negated = match input.bus {
            "RCLK" => clocks.neg_read,
            "WCLK" => clocks.neg_write,
            _ => false,
        };
        if negated {
            sig = builder.add_inv("ram_nclk", sig)?;
        }
        pins.push((pin, sig));
    }
    if let Some(pin) = inputs.keys().next() {
        return Err(VerifyError::Decode(format!(
            "block RAM `{name}` has unknown input `{pin}`"
        )));
    }
    let outputs: Vec<(String, NetId)> = (0..RDATA_BITS)
        .map(|bit| (rdata_pin(bit), rdata[bit as usize]))
        .collect();
    builder.add_box(name, config.box_params(), &pins, &outputs)
}
