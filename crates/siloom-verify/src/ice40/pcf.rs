//! Strict Lattice iCE40 PCF (`set_io`) port-to-pin map.
//!
//! PCF semantics are user input, not hardware truth, so the verifier parses
//! `set_io` lines and binds them to the reference's top-level ports with the
//! same `siloom-board` functions PnR uses. Its independence lies in decoding
//! the bitstream, which stays here.

use crate::canon::VerifyError;
use siloom_board::constraints::{bind_ice40_set_io, parse_ice40_set_io};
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
        let decode =
            |e: siloom_board::constraints::Ice40PcfError| VerifyError::Decode(e.to_string());
        let set_io = parse_ice40_set_io(text).map_err(decode)?;
        let bound = bind_ice40_set_io(
            &set_io,
            top_ports.iter().map(|tp| (tp.name.as_str(), tp.bits.len())),
        )
        .map_err(decode)?;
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
