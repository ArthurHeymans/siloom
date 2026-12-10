//! Strict Lattice iCE40 PCF (`set_io`) port-to-pin map.
//!
//! Tokenizing (quotes, comments, flags) is shared with PnR through
//! `siloom-board`, so both sides read the same PCF; the port-bit parsing and
//! the bijection checks stay here.

use crate::canon::VerifyError;
use siloom_board::constraints::{PcfDirectiveKind, parse_ice40_pcf_directives};
use std::collections::BTreeMap;

/// Logical top-level port bit identifier (`port_name`, `bit_index`).
#[derive(Debug, Clone, PartialEq, Eq, PartialOrd, Ord)]
pub struct PortBitKey {
    pub port: String,
    pub bit: usize,
}

impl PortBitKey {
    pub fn parse(raw: &str) -> Result<Self, VerifyError> {
        let s = raw.trim();
        if s.is_empty() {
            return Err(VerifyError::Decode("empty port name in PCF".into()));
        }
        if let Some((base, rest)) = s.split_once('[') {
            let idx_str = rest.strip_suffix(']').ok_or_else(|| {
                VerifyError::Decode(format!("malformed indexed port `{s}` in PCF"))
            })?;
            let bit = idx_str.parse::<usize>().map_err(|_| {
                VerifyError::Decode(format!("invalid bit index `{idx_str}` in PCF port `{s}`"))
            })?;
            if base.is_empty() {
                return Err(VerifyError::Decode(format!(
                    "empty base port name in PCF `{s}`"
                )));
            }
            Ok(Self {
                port: base.to_owned(),
                bit,
            })
        } else {
            Ok(Self {
                port: s.to_owned(),
                bit: 0,
            })
        }
    }
}

/// Parsed PCF mapping top-level port bits to package pin names.
#[derive(Debug, Default, Clone, PartialEq, Eq)]
pub struct Ice40Pcf {
    /// Port bit -> package pin name.
    pub port_to_pin: BTreeMap<PortBitKey, String>,
    /// Package pin name -> port bit (enforces 1-to-1 bijection).
    pub pin_to_port: BTreeMap<String, PortBitKey>,
}

impl Ice40Pcf {
    /// Parse a strict `set_io [--warn-no-port] <port> <pin>` PCF document.
    pub fn parse(text: &str) -> Result<Self, VerifyError> {
        let mut pcf = Self::default();
        for dir in parse_ice40_pcf_directives(text) {
            let line_no = dir.line;
            let (port, pin) = match dir.kind {
                PcfDirectiveKind::SetIo { port, pin, attrs } => {
                    if let Some(attr) = attrs.keys().find(|k| *k != "WARN_NO_PORT") {
                        return Err(VerifyError::Unsupported(format!(
                            "PCF line {line_no}: unsupported set_io flag `{attr}`"
                        )));
                    }
                    (port, pin)
                }
                PcfDirectiveKind::SetFrequency { .. } => {
                    return Err(VerifyError::Unsupported(format!(
                        "PCF line {line_no}: unsupported directive `set_frequency`"
                    )));
                }
                PcfDirectiveKind::Unknown { cmd, .. } => {
                    return Err(VerifyError::Unsupported(format!(
                        "PCF line {line_no}: unsupported directive `{cmd}`"
                    )));
                }
                PcfDirectiveKind::SyntaxError { message } => {
                    return Err(VerifyError::Decode(format!(
                        "PCF line {line_no}: {message}"
                    )));
                }
            };
            let key = PortBitKey::parse(&port)?;
            if pcf.port_to_pin.insert(key.clone(), pin.clone()).is_some() {
                return Err(VerifyError::Decode(format!(
                    "PCF line {line_no}: duplicate assignment for port `{}[{}]`",
                    key.port, key.bit
                )));
            }
            if pcf.pin_to_port.insert(pin.clone(), key).is_some() {
                return Err(VerifyError::Decode(format!(
                    "PCF line {line_no}: duplicate assignment for package pin `{pin}`"
                )));
            }
        }
        Ok(pcf)
    }
}
