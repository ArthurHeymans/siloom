//! Gowin semi-dual-port block RAM (`SDPB` / `SDPX9B`, emitted as PNR type
//! `SDP`) as an opaque [`CANON_BOX_KIND`](crate::canon::CANON_BOX_KIND).
//!
//! The memory array itself is not modeled. Instead the reference and the
//! placed-and-routed block must have the same configuration, and every pin is
//! brought to one logical naming so the oracle can prove each input cone
//! (address, data, clocks, enables, resets) equivalent and use each read-data
//! output as a free variable.
//!
//! Physical facts used here (Gowin BSRAM pinout as programmed by `gowin_pack`,
//! matching `nextpnr-himbaechel`'s Gowin BSRAM packing):
//! - Data pins `DI0..35` / `DO0..35`. Write data (port A) starts at `DI0`.
//!   Read data (port B) starts at `DO18` (wrapping at 36), except in 32/36-bit
//!   modes where it starts at `DO0`.
//! - In 16/32-bit modes every ninth data pin (relative 8, 17, 26) is a parity
//!   pin and skipped.
//! - `WREA = 1`; `WREB = 0`, or `1` in 32/36-bit modes. `OCEB` mirrors `OCE`.
//!   All three must be present on the placed block.
//! - The placed block must connect every logical input explicitly (to a net
//!   or a constant). Inputs a reference block leaves unconnected are taken as 0.
//! - `gowin_pack` only applies `INIT_RAM_*` when `INIT_RAM_00` is present, so a
//!   placed block with any non-zero row must carry `INIT_RAM_00`.
//! - `gowin_pack` reads placed-block parameters literally: integers as raw
//!   binary strings (`BLK_SEL_*` by its last three characters), `RESET_MODE`
//!   compared to exactly `ASYNC`, rows by upper-case `INIT_RAM_XX` keys with
//!   full-width raw values. Placed blocks must use exactly those forms, and
//!   must carry every configuration parameter and `BSRAM_SUBTYPE`; reference
//!   blocks are read with the usual Yosys/Verilog parameter rules.

use crate::canon::VerifyError;
use siloom_ir::{ConstBit, NetId, Signal, param};
use std::collections::{BTreeMap, BTreeSet};

/// Whether reference cell `kind` is a semi-dual-port block RAM handled here.
pub(crate) fn is_sdp_kind(kind: &str) -> bool {
    matches!(kind, "SDPB" | "SDPX9B")
}

/// Number of `INIT_RAM_*` rows in an 18 Kbit block.
const INIT_ROWS: u32 = 64;

/// Attributes allowed on placed memories (location and provenance only).
const PLACED_ATTRS: &[&str] = &[
    "NEXTPNR_BEL",
    "BEL_STRENGTH",
    "NEXTPNR_LOC",
    "LOC",
    "src",
    "keep",
    "hdlname",
    "module_not_derived",
];

/// RAM16SDP4 has four independent 16-bit initializers. Missing rows default
/// to zero in the logical netlist, but the emitter must provide all four.
pub(crate) fn ram16_params(
    name: &str,
    params: &BTreeMap<String, String>,
    placed: Option<&BTreeMap<String, String>>,
) -> Result<BTreeMap<String, String>, VerifyError> {
    let bad = |msg: &str| VerifyError::Unsupported(format!("RAM16SDP4 `{name}`: {msg}"));
    if let Some(attrs) = placed
        && let Some(key) = attrs.keys().find(|k| !PLACED_ATTRS.contains(&k.as_str()))
    {
        return Err(bad(&format!("unexpected attribute `{key}`")));
    }
    let mut config = params.clone();
    for i in 0..4 {
        let key = format!("INIT_{i}");
        if placed.is_none() {
            config.entry(key.clone()).or_insert_with(|| "0".repeat(16));
        }
        if !config
            .get(&key)
            .is_some_and(|s| s.len() == 16 && s.bytes().all(|b| matches!(b, b'0' | b'1')))
        {
            return Err(bad(&format!("missing or malformed `{key}`")));
        }
    }
    if config.len() != 4 {
        return Err(bad("unexpected parameter"));
    }
    config.insert("PRIM".into(), "RAM16SDP4".into());
    Ok(config)
}

/// The physical read address is broadcast to four LUTs. Check every copy
/// against its siblings before collapsing them to the logical RAD input.
pub(crate) fn ram16_pins(
    name: &str,
    physical: bool,
    pins: Vec<(String, PinConn)>,
) -> Result<BoxPins, VerifyError> {
    let bad = |pin: &str| {
        VerifyError::Decode(format!(
            "RAM16SDP4 `{name}`: missing, inconsistent or unexpected pin `{pin}`"
        ))
    };
    let mut unique = BTreeMap::new();
    for (pin, conn) in pins {
        if unique.insert(pin.clone(), conn).is_some() {
            return Err(bad(&pin));
        }
    }
    let mut inputs = vec![];
    let mut outputs = vec![];
    let mut input = |pin: &str| match unique.remove(pin) {
        Some(PinConn::In(sig)) => Ok(sig),
        _ => Err(bad(pin)),
    };
    let indexed = |port: &str, i| {
        if physical {
            format!("{port}{i}")
        } else {
            format!("{port}[{i}]")
        }
    };
    for pin in ["CLK", "WRE"] {
        inputs.push((pin.into(), input(pin)?));
    }
    for i in 0..4 {
        for port in ["DI", "WAD"] {
            inputs.push((format!("{port}{i}"), input(&indexed(port, i))?));
        }
        let addr = if physical {
            let first = input(&format!("RAD{i}_0"))?;
            for lane in 1..4 {
                let pin = format!("RAD{i}_{lane}");
                if input(&pin)? != first {
                    return Err(bad(&pin));
                }
            }
            first
        } else {
            input(&indexed("RAD", i))?
        };
        inputs.push((format!("RAD{i}"), addr));
    }
    for i in 0..4 {
        let pin = indexed("DO", i);
        match unique.remove(&pin) {
            Some(PinConn::Out(net)) => outputs.push((format!("DO{i}"), net)),
            None => {}
            _ => return Err(bad(&pin)),
        }
    }
    if let Some(pin) = unique.keys().next() {
        return Err(bad(pin));
    }
    Ok((inputs, outputs))
}

/// Validate a placed `SDP` cell's attributes; returns whether it is the x9
/// (`SDPX9B`) flavour.
pub(crate) fn placed_sdp_x9(
    name: &str,
    attrs: &BTreeMap<String, String>,
) -> Result<bool, VerifyError> {
    let mut x9 = None;
    for (key, value) in attrs {
        match key.as_str() {
            "BSRAM_SUBTYPE" => match value.as_str() {
                "" => x9 = Some(false),
                "X9" => x9 = Some(true),
                other => {
                    return Err(VerifyError::Unsupported(format!(
                        "SDP `{name}` has unknown BSRAM_SUBTYPE `{other}`"
                    )));
                }
            },
            "AUX" => {
                return Err(VerifyError::Unsupported(format!(
                    "SDP `{name}` is half of a split block RAM"
                )));
            }
            k if PLACED_ATTRS.contains(&k) => {}
            _ => {
                return Err(VerifyError::Unsupported(format!(
                    "SDP `{name}` has unsupported attribute `{key}={value}`"
                )));
            }
        }
    }
    x9.ok_or_else(|| VerifyError::Unsupported(format!("SDP `{name}` has no BSRAM_SUBTYPE")))
}

/// Canonical box parameters: primitive flavour plus the configuration that
/// affects behaviour, with Gowin defaults filled in and values normalized.
/// `physical` selects placed-block rules (see the module docs).
pub(crate) fn sdp_box_params(
    name: &str,
    kind: &str,
    x9: bool,
    physical: bool,
    params: &BTreeMap<String, String>,
) -> Result<BTreeMap<String, String>, VerifyError> {
    let bad = |msg: String| VerifyError::Unsupported(format!("{kind} `{name}`: {msg}"));
    let default_width = if x9 { 36 } else { 32 };
    let int = |key: &str, default: u64, allowed: &[u64]| -> Result<u64, VerifyError> {
        let value = match params.get(key) {
            // Exactly what gowin_pack reads: raw binary (BLK_SEL_* needs at
            // least the three characters it indexes).
            Some(v) if physical => {
                let min_len = if key.starts_with("BLK_SEL") { 3 } else { 1 };
                let raw = v.len() >= min_len && v.bytes().all(|b| matches!(b, b'0' | b'1'));
                raw.then(|| param::parse_bin(v, 64))
                    .flatten()
                    .ok_or_else(|| bad(format!("`{key}={v}` is not a raw binary value")))?
            }
            Some(v) => param::parse_int(v).ok_or_else(|| bad(format!("malformed `{key}={v}`")))?,
            None if physical => return Err(bad(format!("missing parameter `{key}`"))),
            None => default,
        };
        if allowed.contains(&value) {
            Ok(value)
        } else {
            Err(bad(format!("unsupported `{key}={value}`")))
        }
    };
    let widths: &[u64] = if x9 {
        &[9, 18, 36]
    } else {
        &[1, 2, 4, 8, 16, 32]
    };
    let mut out = BTreeMap::new();
    out.insert(
        "PRIM".to_owned(),
        if x9 { "SDPX9" } else { "SDP" }.to_owned(),
    );
    for (key, default, allowed) in [
        ("BIT_WIDTH_0", default_width, widths),
        ("BIT_WIDTH_1", default_width, widths),
        ("BLK_SEL_0", 0, &[0, 1, 2, 3, 4, 5, 6, 7][..]),
        ("BLK_SEL_1", 0, &[0, 1, 2, 3, 4, 5, 6, 7][..]),
        ("READ_MODE", 0, &[0, 1][..]),
    ] {
        out.insert(key.to_owned(), int(key, default, allowed)?.to_string());
    }
    let reset_mode = match params.get("RESET_MODE") {
        Some(v) if physical => v.clone(),
        Some(v) => v.trim().trim_matches('"').to_ascii_uppercase(),
        None if physical => return Err(bad("missing parameter `RESET_MODE`".into())),
        None => "SYNC".to_owned(),
    };
    if !matches!(reset_mode.as_str(), "SYNC" | "ASYNC") {
        return Err(bad(format!("unsupported `RESET_MODE={reset_mode}`")));
    }
    out.insert("RESET_MODE".to_owned(), reset_mode);
    let row_bits = if x9 { 288 } else { 256 };
    let mut rows = BTreeSet::new();
    for (key, value) in params {
        match key.as_str() {
            "BIT_WIDTH_0" | "BIT_WIDTH_1" | "BLK_SEL_0" | "BLK_SEL_1" | "READ_MODE"
            | "RESET_MODE" => {}
            _ if key.starts_with("INIT_RAM_") => {
                let suffix = &key["INIT_RAM_".len()..];
                let hex_digit = |b: u8| {
                    b.is_ascii_digit()
                        || matches!(b, b'A'..=b'F')
                        || (!physical && b.is_ascii_hexdigit())
                };
                let row = (suffix.len() == 2 && suffix.bytes().all(hex_digit))
                    .then(|| u32::from_str_radix(suffix, 16).ok())
                    .flatten()
                    .filter(|&row| row < INIT_ROWS)
                    .ok_or_else(|| bad(format!("unsupported parameter `{key}`")))?;
                if !rows.insert(row) {
                    return Err(bad(format!("duplicate `INIT_RAM_{row:02X}`")));
                }
                let bits = if physical {
                    value.as_str()
                } else {
                    value.trim().trim_matches('"')
                };
                let len_ok = if physical {
                    bits.len() == row_bits
                } else {
                    bits.len() <= row_bits
                };
                if !len_ok || !bits.bytes().all(|b| matches!(b, b'0' | b'1')) {
                    return Err(bad(format!(
                        "`{key}` is not a raw binary row of {}{row_bits} bits",
                        if physical { "exactly " } else { "at most " }
                    )));
                }
                // All-zero rows are the power-up default.
                if bits.contains('1') {
                    out.insert(format!("INIT_RAM_{row:02X}"), format!("{bits:0>row_bits$}"));
                }
            }
            _ => return Err(bad(format!("unsupported parameter `{key}`"))),
        }
    }
    let has_init = out.keys().any(|k| k.starts_with("INIT_RAM_"));
    if physical && has_init && !rows.contains(&0) {
        return Err(bad(
            "has INIT_RAM_* rows but no INIT_RAM_00, so gowin_pack ignores them".into(),
        ));
    }
    if out["BIT_WIDTH_0"] != out["BIT_WIDTH_1"] {
        return Err(bad("asymmetric BIT_WIDTH_0/BIT_WIDTH_1".into()));
    }
    Ok(out)
}

/// Whether `width` uses both 18-bit halves of the block (32/36-bit modes).
fn is_wide(width: u32) -> bool {
    matches!(width, 32 | 36)
}

/// Physical data pin index of logical bit `bit` for a port starting at `base`.
fn data_pin(bit: u32, width: u32, base: u32) -> u32 {
    let parity_skips = if matches!(width, 16 | 32) { bit / 8 } else { 0 };
    (base + bit + parity_skips) % 36
}

/// Split an indexed pin: `ADA[3]` for reference blocks, `ADA3` for placed ones.
fn split_index(pin: &str, physical: bool) -> Option<(&str, u32)> {
    let (base, idx) = if physical {
        pin.split_at(pin.find(|c: char| c.is_ascii_digit())?)
    } else {
        pin.strip_suffix(']')?.split_once('[')?
    };
    if idx.is_empty()
        || (idx.len() > 1 && idx.starts_with('0'))
        || !idx.bytes().all(|b| b.is_ascii_digit())
    {
        return None;
    }
    Some((base, idx.parse().ok()?))
}

/// One pin of an SDP block after mapping to logical names.
pub(crate) enum SdpPin {
    /// Logical input pin (`CLKA`, `ADA[3]`, `DI[0]`, ...).
    Input(String),
    /// Logical output pin (`DO[7]`).
    Output(String),
    /// Must carry the same signal as the named logical input.
    Mirrors(&'static str),
    /// Mode pin that must be tied to this constant.
    Tied(bool),
}

/// Logical meaning of pin `pin` on an SDP block with data width `width`.
pub(crate) fn sdp_pin(pin: &str, width: u32, physical: bool) -> Result<SdpPin, VerifyError> {
    let indexed = |base: &str, idx: u32| format!("{base}[{idx}]");
    let unsupported = || VerifyError::Unsupported(format!("unexpected SDP pin `{pin}`"));
    match pin {
        "CLKA" | "CEA" | "RESETA" | "CLKB" | "CEB" | "RESETB" | "OCE" => {
            return Ok(SdpPin::Input(pin.to_owned()));
        }
        // Mode pins exist only on the placed block (SDPB has none).
        "OCEB" if physical => return Ok(SdpPin::Mirrors("OCE")),
        "WREA" if physical => return Ok(SdpPin::Tied(true)),
        "WREB" if physical => return Ok(SdpPin::Tied(is_wide(width))),
        _ => {}
    }
    let (base, idx) = split_index(pin, physical).ok_or_else(unsupported)?;
    match base {
        "ADA" | "ADB" if idx < 14 => Ok(SdpPin::Input(indexed(base, idx))),
        "BLKSELA" | "BLKSELB" if idx < 3 => Ok(SdpPin::Input(indexed(base, idx))),
        "DI" | "DO" => {
            let bit = if physical {
                let start = if base == "DI" || is_wide(width) {
                    0
                } else {
                    18
                };
                (0..width).find(|&bit| data_pin(bit, width, start) == idx)
            } else {
                (idx < width).then_some(idx)
            }
            .ok_or_else(unsupported)?;
            let name = indexed(base, bit);
            Ok(if base == "DI" {
                SdpPin::Input(name)
            } else {
                SdpPin::Output(name)
            })
        }
        _ => Err(unsupported()),
    }
}

/// Logical inputs of an SDP block of data width `width`.
fn logical_inputs(width: u32) -> impl Iterator<Item = String> {
    let fixed = ["CLKA", "CEA", "RESETA", "CLKB", "CEB", "RESETB", "OCE"].map(str::to_owned);
    let indexed = |base: &'static str, n: u32| (0..n).map(move |i| format!("{base}[{i}]"));
    fixed
        .into_iter()
        .chain(indexed("ADA", 14))
        .chain(indexed("ADB", 14))
        .chain(indexed("BLKSELA", 3))
        .chain(indexed("BLKSELB", 3))
        .chain(indexed("DI", width))
}

/// A connected pin of an SDP block: input signal or output net.
pub(crate) enum PinConn {
    In(Signal),
    Out(NetId),
}

/// Logical box pins of one SDP block: `(inputs, outputs)`.
pub(crate) type BoxPins = (Vec<(String, Signal)>, Vec<(String, NetId)>);

/// Map the connected pins of one SDP block to its canonical box pins, checking
/// directions, mirrored and mode pins along the way.
pub(crate) fn sdp_box_pins(
    name: &str,
    width: u32,
    physical: bool,
    pins: impl IntoIterator<Item = (String, PinConn)>,
) -> Result<BoxPins, VerifyError> {
    let err = |msg: String| VerifyError::Decode(format!("SDP `{name}`: {msg}"));
    let mut inputs: BTreeMap<String, Signal> = BTreeMap::new();
    let mut outputs: BTreeMap<String, NetId> = BTreeMap::new();
    let mut mirrors: Vec<(&'static str, Signal, String)> = Vec::new();
    let mut mode_pins = BTreeSet::new();
    for (pin, conn) in pins {
        match (sdp_pin(&pin, width, physical)?, conn) {
            (SdpPin::Input(l), PinConn::In(sig)) => {
                if inputs.insert(l.clone(), sig).is_some() {
                    return Err(err(format!("drives logical pin `{l}` twice")));
                }
            }
            (SdpPin::Output(l), PinConn::Out(net)) => {
                if outputs.insert(l.clone(), net).is_some() {
                    return Err(err(format!("drives logical output `{l}` twice")));
                }
            }
            (SdpPin::Mirrors(of), PinConn::In(sig)) => {
                if !mode_pins.insert(pin.clone()) {
                    return Err(err(format!("pin `{pin}` appears twice")));
                }
                mirrors.push((of, sig, pin));
            }
            (SdpPin::Tied(value), PinConn::In(sig)) => {
                let want = if value { ConstBit::One } else { ConstBit::Zero };
                if sig != Signal::Const(want) {
                    return Err(VerifyError::Unsupported(format!(
                        "SDP `{name}` pin `{pin}` must be tied to {}",
                        u8::from(value)
                    )));
                }
                if !mode_pins.insert(pin.clone()) {
                    return Err(err(format!("pin `{pin}` appears twice")));
                }
            }
            (_, _) => return Err(err(format!("pin `{pin}` has the wrong direction"))),
        }
    }
    if physical {
        for required in ["WREA", "WREB", "OCEB"] {
            if !mode_pins.contains(required) {
                return Err(err(format!("missing required pin `{required}`")));
            }
        }
    } else {
        // Unconnected reference inputs read as 0.
        for pin in logical_inputs(width) {
            inputs.entry(pin).or_insert(Signal::Const(ConstBit::Zero));
        }
    }
    for (of, sig, pin) in mirrors {
        if inputs.get(of) != Some(&sig) {
            return Err(err(format!("pin `{pin}` differs from `{of}`")));
        }
    }
    Ok((inputs.into_iter().collect(), outputs.into_iter().collect()))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn logical(pin: &str, width: u32) -> String {
        match sdp_pin(pin, width, true).unwrap() {
            SdpPin::Input(l) | SdpPin::Output(l) => l,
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
        // 32/36-bit read data starts at DO0.
        assert_eq!(logical("DO0", 36), "DO[0]");
        assert_eq!(logical("DO18", 36), "DO[18]");
        assert_eq!(logical("DO9", 32), "DO[8]");
        assert!(matches!(
            sdp_pin("WREB", 32, true).unwrap(),
            SdpPin::Tied(true)
        ));
        assert!(matches!(
            sdp_pin("WREB", 8, true).unwrap(),
            SdpPin::Tied(false)
        ));
        assert_eq!(logical("ADA13", 8), "ADA[13]");
        assert_eq!(logical("BLKSELB2", 8), "BLKSELB[2]");
        assert!(matches!(
            sdp_pin("OCEB", 8, true).unwrap(),
            SdpPin::Mirrors("OCE")
        ));
        // Each side uses its own naming; indices are plain decimal.
        assert!(sdp_pin("DI[0]", 8, true).is_err());
        assert!(sdp_pin("DI0", 8, false).is_err());
        assert!(sdp_pin("DI[+3]", 8, false).is_err());
        assert!(sdp_pin("DO[8]", 8, false).is_err());
        assert!(sdp_pin("DI00", 8, true).is_err());
        assert!(sdp_pin("WREA", 8, false).is_err());
    }

    #[test]
    fn reference_params_fill_defaults_and_validate_domains() {
        let mut p = BTreeMap::new();
        p.insert("BIT_WIDTH_0".into(), "8".into());
        p.insert(
            "BIT_WIDTH_1".into(),
            "00000000000000000000000000001000".into(),
        );
        p.insert("INIT_RAM_00".into(), "101".into());
        p.insert("INIT_RAM_01".into(), "0".repeat(256));
        let canon = sdp_box_params("m", "SDPB", false, false, &p).unwrap();
        assert_eq!(canon["BIT_WIDTH_1"], "8");
        assert_eq!(canon["BLK_SEL_0"], "0");
        assert_eq!(canon["RESET_MODE"], "SYNC");
        assert_eq!(canon["INIT_RAM_00"], format!("{:0>256}", "101"));
        assert!(!canon.contains_key("INIT_RAM_01"));

        let with = |key: &str, value: &str| {
            let mut q = p.clone();
            q.insert(key.into(), value.into());
            sdp_box_params("m", "SDPB", false, false, &q)
        };
        assert!(with("UNKNOWN", "1").is_err());
        assert!(with("READ_MODE", "2").is_err());
        assert!(with("RESET_MODE", "MAYBE").is_err());
        assert!(with("BIT_WIDTH_0", "64").is_err());
        assert!(with("INIT_RAM_40", "1").is_err());
        assert!(with("INIT_RAM_0", "1").is_err());

        // x9 rows are 288 bits.
        let mut x9 = BTreeMap::new();
        x9.insert("BIT_WIDTH_0".into(), "9".into());
        x9.insert("BIT_WIDTH_1".into(), "9".into());
        x9.insert("INIT_RAM_00".into(), "1".repeat(288));
        assert!(sdp_box_params("m", "SDPX9B", true, false, &x9).is_ok());
        assert!(sdp_box_params("m", "SDPB", false, false, &x9).is_err());
    }

    #[test]
    fn placed_params_must_be_exactly_what_gowin_pack_reads() {
        let w8 = format!("{:032b}", 8);
        let mut p = BTreeMap::new();
        for (k, v) in [
            ("BIT_WIDTH_0", w8.as_str()),
            ("BIT_WIDTH_1", w8.as_str()),
            ("BLK_SEL_0", "000"),
            ("BLK_SEL_1", "000"),
            ("READ_MODE", "0"),
            ("RESET_MODE", "ASYNC"),
        ] {
            p.insert(k.to_owned(), v.to_owned());
        }
        let ok = |q: &BTreeMap<String, String>| sdp_box_params("m", "SDP", false, true, q);
        assert_eq!(ok(&p).unwrap()["RESET_MODE"], "ASYNC");
        let with = |key: &str, value: &str| {
            let mut q = p.clone();
            q.insert(key.into(), value.into());
            ok(&q)
        };
        assert!(with("RESET_MODE", "async").is_err());
        assert!(with("RESET_MODE", " ASYNC").is_err());
        assert!(with("BLK_SEL_0", "0x0").is_err());
        assert!(with("BLK_SEL_0", "0").is_err());
        assert!(with("BLK_SEL_0", "\"000\"").is_err());
        assert!(with("READ_MODE", "").is_err());
        assert!(with("BIT_WIDTH_0", "8").is_err());
        let row = "1".repeat(256);
        assert!(with("INIT_RAM_00", &row).is_ok());
        assert!(with("INIT_RAM_00", "1").is_err(), "short row");
        assert!(
            with("INIT_RAM_00", &format!(" {row}")).is_err(),
            "padded row"
        );
        let mut lower = p.clone();
        lower.insert("INIT_RAM_00".into(), row.clone());
        lower.insert("INIT_RAM_0a".into(), row.clone());
        assert!(ok(&lower).is_err(), "lower-case row key");
        // Init data without INIT_RAM_00 is ignored by gowin_pack.
        assert!(with("INIT_RAM_01", &row).is_err());
        let mut missing = p.clone();
        missing.remove("READ_MODE");
        assert!(ok(&missing).is_err());
        assert!(placed_sdp_x9("m", &BTreeMap::new()).is_err());
    }

    #[test]
    fn placed_blocks_need_mode_pins_and_every_input() {
        let net = NetId(0);
        let zero = Signal::Const(ConstBit::Zero);
        let one = Signal::Const(ConstBit::One);
        let mut pins: Vec<(String, PinConn)> = logical_inputs(8)
            .map(|l| {
                let phys = l.replace(['[', ']'], "");
                let sig = if l == "OCE" { one } else { zero };
                (phys, PinConn::In(sig))
            })
            .collect();
        pins.push(("DO18".into(), PinConn::Out(net)));
        let placed = |extra: &[(&str, Signal)], drop: &str| {
            let mut all: Vec<(String, PinConn)> = pins
                .iter()
                .filter(|(p, _)| p != drop)
                .map(|(p, c)| {
                    let c = match c {
                        PinConn::In(s) => PinConn::In(*s),
                        PinConn::Out(n) => PinConn::Out(*n),
                    };
                    (p.clone(), c)
                })
                .collect();
            all.extend(extra.iter().map(|&(p, s)| (p.to_owned(), PinConn::In(s))));
            sdp_box_pins("m", 8, true, all)
        };
        let mode = [("WREA", one), ("WREB", zero), ("OCEB", one)];
        let (inputs, outputs) = placed(&mode, "").unwrap();
        assert_eq!(inputs.len(), logical_inputs(8).count());
        assert_eq!(outputs, vec![("DO[0]".to_owned(), net)]);
        assert!(placed(&mode[1..], "").is_err(), "missing WREA");
        assert!(placed(&mode[..2], "").is_err(), "missing OCEB");
        assert!(
            placed(&[mode[0], mode[1], ("OCEB", zero)], "").is_err(),
            "OCEB != OCE"
        );
        // A missing input is not dropped: the box then lacks that pin.
        let (inputs, _) = placed(&mode, "CEA").unwrap();
        assert!(!inputs.iter().any(|(p, _)| p == "CEA"));
        // Wrong direction.
        assert!(sdp_box_pins("m", 8, true, [("DO18".to_owned(), PinConn::In(zero))]).is_err());
    }
}
