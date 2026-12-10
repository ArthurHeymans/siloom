//! Strict Lattice iCE40 PCF (`set_io`) port-to-pin map.
//!
//! PCF semantics are user input, not hardware truth, so the verifier binds
//! `set_io` lines to the reference's top-level ports with the same
//! `siloom-board` binder PnR uses. Its independence lies in decoding the
//! bitstream, which stays here.

use crate::canon::VerifyError;
use siloom_board::constraints::{
    Ice40SetIo, PcfDirectiveKind, bind_ice40_set_io, parse_ice40_pcf_directives,
};
use siloom_ir::TopPort;
use std::collections::BTreeMap;

/// Logical top-level port bit identifier (`port_name`, `bit_index`).
#[derive(Debug, Clone, PartialEq, Eq, PartialOrd, Ord)]
pub struct PortBitKey {
    pub port: String,
    pub bit: usize,
}

/// Parsed PCF mapping top-level port bits to package pin names.
#[derive(Debug, Default, Clone, PartialEq, Eq)]
pub struct Ice40Pcf {
    /// Port bit -> package pin name.
    pub port_to_pin: BTreeMap<PortBitKey, String>,
}

impl Ice40Pcf {
    /// Parse a strict `set_io [--warn-no-port] <port> <pin>` PCF document and
    /// bind it to `top_ports`, the reference design's top-level ports.
    pub fn parse(text: &str, top_ports: &[TopPort]) -> Result<Self, VerifyError> {
        let mut set_io = Vec::new();
        for dir in parse_ice40_pcf_directives(text) {
            let line = dir.line;
            match dir.kind {
                PcfDirectiveKind::SetIo { port, pin, attrs } => {
                    if let Some(attr) = attrs.keys().find(|k| *k != "WARN_NO_PORT") {
                        return Err(VerifyError::Unsupported(format!(
                            "PCF line {line}: unsupported set_io flag `{attr}`"
                        )));
                    }
                    set_io.push(Ice40SetIo {
                        line,
                        warn_no_port: attrs.contains_key("WARN_NO_PORT"),
                        port,
                        pin,
                    });
                }
                PcfDirectiveKind::SetFrequency { .. } => {
                    return Err(VerifyError::Unsupported(format!(
                        "PCF line {line}: unsupported directive `set_frequency`"
                    )));
                }
                PcfDirectiveKind::Unknown { cmd, .. } => {
                    return Err(VerifyError::Unsupported(format!(
                        "PCF line {line}: unsupported directive `{cmd}`"
                    )));
                }
                PcfDirectiveKind::SyntaxError { message } => {
                    return Err(VerifyError::Decode(format!("PCF line {line}: {message}")));
                }
            }
        }
        let bound = bind_ice40_set_io(
            &set_io,
            top_ports.iter().map(|tp| (tp.name.as_str(), tp.bits.len())),
        )
        .map_err(|e| VerifyError::Decode(e.to_string()))?;
        let port_to_pin = bound
            .into_values()
            .map(|b| {
                let key = PortBitKey {
                    port: b.port,
                    bit: b.bit,
                };
                (key, b.pin)
            })
            .collect();
        Ok(Self { port_to_pin })
    }
}
