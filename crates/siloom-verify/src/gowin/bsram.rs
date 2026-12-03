//! Gowin semi-dual-port block RAM (`SDPB` / `SDPX9B`, emitted as PNR type
//! `SDP`) as an opaque [`CANON_BOX_KIND`](crate::canon::CANON_BOX_KIND).
//!
//! The memory array itself is not modeled. Instead the reference and the
//! placed-and-routed block must have the same configuration, and every pin is
//! brought to one logical naming so the oracle can prove each input cone
//! (address, data, clocks, enables, resets) equivalent and use each read-data
//! output as a free variable.
//!
//! Physical facts used here (Gowin BSRAM pinout as programmed by `gowin_pack`):
//! - Data pins `DI0..35` / `DO0..35`. Write data (port A) starts at `DI0`;
//!   read data (port B) starts at `DO18`, wrapping at 36.
//! - In 16/32-bit modes every ninth data pin (relative 8, 17, 26) is a parity
//!   pin and skipped.
//! - `WREA = 1`, `WREB = 0` select write-on-A / read-on-B; `OCEB` mirrors `OCE`.
//! - Unconnected inputs read as 0, so inputs tied to 0 are dropped on both sides.

use crate::canon::VerifyError;
use siloom_ir::{ConstBit, NetId, Signal, param};
use std::collections::BTreeMap;

/// Whether `kind` is a semi-dual-port block RAM handled here.
pub(crate) fn is_sdp_kind(kind: &str) -> bool {
    matches!(kind, "SDP" | "SDPB" | "SDPX9B")
}

/// One pin of an SDP block after mapping to logical names.
pub(crate) enum SdpPin {
    /// Logical pin name (`CLKA`, `ADA[3]`, `DI[0]`, `DO[7]`, ...).
    Logical(String),
    /// Must carry the same signal as the named logical pin.
    Mirrors(&'static str),
    /// Mode pin that must be tied to this constant.
    Tied(bool),
}

/// Canonical box parameters: primitive flavour plus the configuration that
/// affects behaviour, with Gowin defaults filled in and integers normalized.
pub(crate) fn sdp_box_params(
    name: &str,
    kind: &str,
    x9: bool,
    params: &BTreeMap<String, String>,
) -> Result<BTreeMap<String, String>, VerifyError> {
    let bad = |msg: String| VerifyError::Unsupported(format!("{kind} `{name}`: {msg}"));
    let default_width = if x9 { 36 } else { 32 };
    let int = |key: &str, default: u64| -> Result<u64, VerifyError> {
        params.get(key).map_or(Ok(default), |v| {
            param::parse_int(v).ok_or_else(|| bad(format!("malformed `{key}={v}`")))
        })
    };
    let mut out = BTreeMap::new();
    out.insert(
        "PRIM".to_owned(),
        if x9 { "SDPX9" } else { "SDP" }.to_owned(),
    );
    for (key, default) in [
        ("BIT_WIDTH_0", default_width),
        ("BIT_WIDTH_1", default_width),
        ("BLK_SEL_0", 0),
        ("BLK_SEL_1", 0),
        ("READ_MODE", 0),
    ] {
        out.insert(key.to_owned(), int(key, default)?.to_string());
    }
    out.insert(
        "RESET_MODE".to_owned(),
        params
            .get("RESET_MODE")
            .map_or("SYNC", |v| v.trim().trim_matches('"'))
            .to_ascii_uppercase(),
    );
    for (key, value) in params {
        match key.as_str() {
            "BIT_WIDTH_0" | "BIT_WIDTH_1" | "BLK_SEL_0" | "BLK_SEL_1" | "READ_MODE"
            | "RESET_MODE" => {}
            _ if key.starts_with("INIT_RAM_") => {
                let row = u8::from_str_radix(&key["INIT_RAM_".len()..], 16)
                    .map_err(|_| bad(format!("malformed parameter name `{key}`")))?;
                let bits = value.trim().trim_matches('"');
                if bits.len() > 256 || !bits.bytes().all(|b| matches!(b, b'0' | b'1')) {
                    return Err(bad(format!(
                        "`{key}` is not a binary row of at most 256 bits"
                    )));
                }
                // All-zero rows are the power-up default.
                if bits.contains('1') {
                    out.insert(format!("INIT_RAM_{row:02X}"), format!("{bits:0>256}"));
                }
            }
            _ => return Err(bad(format!("unsupported parameter `{key}`"))),
        }
    }
    if out["BIT_WIDTH_0"] != out["BIT_WIDTH_1"] {
        return Err(bad("asymmetric BIT_WIDTH_0/BIT_WIDTH_1".into()));
    }
    Ok(out)
}

/// Physical data pin index of logical bit `bit` for a port starting at `base`.
fn data_pin(bit: u32, width: u32, base: u32) -> u32 {
    let parity_skips = if matches!(width, 16 | 32) { bit / 8 } else { 0 };
    (base + bit + parity_skips) % 36
}

/// Split `ADA[3]` / `ADA3` into (`ADA`, 3).
fn split_index(pin: &str) -> Option<(&str, u32)> {
    let (base, idx) = match pin.strip_suffix(']') {
        Some(inner) => inner.split_once('[')?,
        None => pin.split_at(pin.find(|c: char| c.is_ascii_digit())?),
    };
    Some((base, idx.parse().ok()?))
}

/// Logical meaning of pin `pin` on an SDP block with data width `width`.
///
/// Reference netlists use logical, bracketed names (`DO[0]`); placed blocks use
/// physical names (`DO18`).
pub(crate) fn sdp_pin(pin: &str, width: u32, physical: bool) -> Result<SdpPin, VerifyError> {
    let logical = |base: &str, idx: u32| SdpPin::Logical(format!("{base}[{idx}]"));
    let unsupported = || VerifyError::Unsupported(format!("unexpected SDP pin `{pin}`"));
    match pin {
        "CLKA" | "CEA" | "RESETA" | "CLKB" | "CEB" | "RESETB" | "OCE" => {
            return Ok(SdpPin::Logical(pin.to_owned()));
        }
        "OCEB" => return Ok(SdpPin::Mirrors("OCE")),
        "WREA" => return Ok(SdpPin::Tied(true)),
        "WREB" => return Ok(SdpPin::Tied(false)),
        _ => {}
    }
    let (base, idx) = split_index(pin).ok_or_else(unsupported)?;
    match base {
        "ADA" | "ADB" if idx < 14 => Ok(logical(base, idx)),
        "BLKSELA" | "BLKSELB" if idx < 3 => Ok(logical(base, idx)),
        "DI" | "DO" if !physical => Ok(logical(base, idx)),
        "DI" | "DO" => {
            let start = if base == "DI" { 0 } else { 18 };
            (0..width)
                .find(|&bit| data_pin(bit, width, start) == idx)
                .map(|bit| logical(base, bit))
                .ok_or_else(unsupported)
        }
        _ => Err(unsupported()),
    }
}

/// A connected pin of an SDP block: input signal or output net.
pub(crate) enum PinConn {
    In(Signal),
    Out(NetId),
}

/// Logical box pins of one SDP block: `(inputs, outputs)`.
pub(crate) type BoxPins = (Vec<(String, Signal)>, Vec<(String, NetId)>);

/// Map the connected pins of one SDP block to its canonical box pins, checking
/// mirrored and mode pins along the way.
pub(crate) fn sdp_box_pins(
    name: &str,
    width: u32,
    physical: bool,
    pins: impl IntoIterator<Item = (String, PinConn)>,
) -> Result<BoxPins, VerifyError> {
    let mut inputs: BTreeMap<String, Signal> = BTreeMap::new();
    let mut outputs: Vec<(String, NetId)> = Vec::new();
    let mut mirrors: Vec<(&'static str, Signal, String)> = Vec::new();
    for (pin, conn) in pins {
        match (sdp_pin(&pin, width, physical)?, conn) {
            (SdpPin::Logical(l), PinConn::Out(net)) => outputs.push((l, net)),
            (SdpPin::Logical(l), PinConn::In(sig)) => {
                if inputs.insert(l.clone(), sig).is_some() {
                    return Err(VerifyError::Decode(format!(
                        "SDP `{name}` drives logical pin `{l}` twice"
                    )));
                }
            }
            (SdpPin::Mirrors(of), PinConn::In(sig)) => mirrors.push((of, sig, pin)),
            (SdpPin::Tied(value), PinConn::In(sig)) => {
                let want = if value { ConstBit::One } else { ConstBit::Zero };
                if sig != Signal::Const(want) {
                    return Err(VerifyError::Unsupported(format!(
                        "SDP `{name}` pin `{pin}` must be tied to {}",
                        u8::from(value)
                    )));
                }
            }
            (_, PinConn::Out(_)) => {
                return Err(VerifyError::Decode(format!(
                    "SDP `{name}` input pin `{pin}` is used as an output"
                )));
            }
        }
    }
    for (of, sig, pin) in mirrors {
        let main = inputs
            .get(of)
            .copied()
            .unwrap_or(Signal::Const(ConstBit::Zero));
        if main != sig {
            return Err(VerifyError::Decode(format!(
                "SDP `{name}` pin `{pin}` differs from `{of}`"
            )));
        }
    }
    let inputs = inputs
        .into_iter()
        .filter(|(_, sig)| *sig != Signal::Const(ConstBit::Zero))
        .collect();
    Ok((inputs, outputs))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn logical(pin: &str, width: u32) -> String {
        match sdp_pin(pin, width, true).unwrap() {
            SdpPin::Logical(l) => l,
            _ => panic!("{pin} is not a logical pin"),
        }
    }

    #[test]
    fn physical_data_pins_map_to_logical_bits() {
        assert_eq!(logical("DI0", 8), "DI[0]");
        assert_eq!(logical("DO18", 8), "DO[0]");
        assert_eq!(logical("DO25", 8), "DO[7]");
        // 16-bit mode skips the parity pin at relative position 8.
        assert_eq!(logical("DI9", 16), "DI[8]");
        assert!(sdp_pin("DI8", 16, true).is_err());
        assert_eq!(logical("DO27", 16), "DO[8]");
        // 36-bit read data wraps around to DO0.
        assert_eq!(logical("DO0", 36), "DO[18]");
        assert_eq!(logical("ADA13", 8), "ADA[13]");
        assert_eq!(logical("BLKSELB2", 8), "BLKSELB[2]");
        assert!(matches!(
            sdp_pin("OCEB", 8, true).unwrap(),
            SdpPin::Mirrors("OCE")
        ));
    }

    #[test]
    fn params_fill_defaults_and_drop_zero_init_rows() {
        let mut p = BTreeMap::new();
        p.insert("BIT_WIDTH_0".into(), "8".into());
        p.insert(
            "BIT_WIDTH_1".into(),
            "00000000000000000000000000001000".into(),
        );
        p.insert("INIT_RAM_00".into(), "101".into());
        p.insert("INIT_RAM_01".into(), "0".repeat(256));
        let canon = sdp_box_params("m", "SDPB", false, &p).unwrap();
        assert_eq!(canon["BIT_WIDTH_1"], "8");
        assert_eq!(canon["BLK_SEL_0"], "0");
        assert_eq!(canon["RESET_MODE"], "SYNC");
        assert_eq!(canon["INIT_RAM_00"], format!("{:0>256}", "101"));
        assert!(!canon.contains_key("INIT_RAM_01"));
        p.insert("UNKNOWN".into(), "1".into());
        assert!(sdp_box_params("m", "SDPB", false, &p).is_err());
    }
}
