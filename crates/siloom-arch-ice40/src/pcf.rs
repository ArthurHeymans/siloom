//! Strict `.pcf` pin constraint parser (`set_io [--warn-no-port] <signal> <pin>`).

use crate::device::Ice40Error;
use siloom_board::constraints::{Ice40SetIo, parse_ice40_set_io};

/// Strict `.pcf` pin constraint parser (`set_io [--warn-no-port] <signal> <pin>`).
///
/// The packer binds these lines to top-level port bits with
/// [`siloom_board::constraints::bind_ice40_set_io`], the same binder the
/// verifier uses.
#[derive(Debug, Default, Clone)]
pub struct Ice40Pcf {
    pub set_io: Vec<Ice40SetIo>,
}

impl Ice40Pcf {
    pub fn parse(src: &str) -> Result<Self, Ice40Error> {
        let set_io = parse_ice40_set_io(src).map_err(|e| Ice40Error::PcfParse {
            line: e.line,
            msg: e.message,
        })?;
        Ok(Self { set_io })
    }
}
