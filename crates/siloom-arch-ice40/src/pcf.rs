//! Strict `.pcf` pin constraint parser (`set_io [--warn-no-port] <signal> <pin>`).

use crate::device::Ice40Error;
use siloom_board::constraints::{Ice40SetIo, PcfDirectiveKind, parse_ice40_pcf_directives};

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
        let mut out = Self::default();
        for dir in parse_ice40_pcf_directives(src) {
            let line = dir.line;
            match dir.kind {
                PcfDirectiveKind::SetIo { port, pin, attrs } => {
                    if let Some(key) = attrs.keys().find(|k| *k != "WARN_NO_PORT") {
                        return Err(Ice40Error::PcfParse {
                            line,
                            msg: format!("unsupported PCF flag `{key}`"),
                        });
                    }
                    out.set_io.push(Ice40SetIo {
                        line,
                        warn_no_port: attrs.contains_key("WARN_NO_PORT"),
                        port,
                        pin,
                    });
                }
                PcfDirectiveKind::SetFrequency { .. } => {
                    return Err(Ice40Error::PcfParse {
                        line,
                        msg: "unsupported PCF command `set_frequency`".into(),
                    });
                }
                PcfDirectiveKind::Unknown { cmd, .. } => {
                    return Err(Ice40Error::PcfParse {
                        line,
                        msg: format!("unsupported PCF command `{cmd}`"),
                    });
                }
                PcfDirectiveKind::SyntaxError { message } => {
                    return Err(Ice40Error::PcfParse { line, msg: message });
                }
            }
        }
        Ok(out)
    }
}
