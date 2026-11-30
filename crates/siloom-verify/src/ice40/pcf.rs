//! Strict Lattice iCE40 PCF (`set_io`) parser.

use crate::canon::VerifyError;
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
    /// Parse a strict `set_io <port> <pin>` PCF document.
    pub fn parse(text: &str) -> Result<Self, VerifyError> {
        let mut pcf = Self::default();
        for (line_idx, raw_line) in text.lines().enumerate() {
            let line_no = line_idx + 1;
            let no_comment = raw_line.split('#').next().unwrap_or("").trim();
            if no_comment.is_empty() {
                continue;
            }
            let tokens: Vec<&str> = no_comment.split_whitespace().collect();
            if tokens[0] != "set_io" {
                return Err(VerifyError::Unsupported(format!(
                    "PCF line {line_no}: unsupported directive `{}`",
                    tokens[0]
                )));
            }
            // Allow optional `--warn-no-port` flag only if followed by port and pin; reject unknown flags.
            let mut arg_idx = 1;
            while arg_idx < tokens.len() && tokens[arg_idx].starts_with('-') {
                match tokens[arg_idx] {
                    "--warn-no-port" | "-nowarn" => arg_idx += 1,
                    flag => {
                        return Err(VerifyError::Unsupported(format!(
                            "PCF line {line_no}: unsupported set_io flag `{flag}`"
                        )));
                    }
                }
            }
            if tokens.len() != arg_idx + 2 {
                return Err(VerifyError::Decode(format!(
                    "PCF line {line_no}: expected `set_io <port> <pin>`, got `{no_comment}`"
                )));
            }
            let key = PortBitKey::parse(tokens[arg_idx])?;
            let pin = tokens[arg_idx + 1].to_owned();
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
