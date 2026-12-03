//! Strict `.pcf` pin constraint parser (`set_io [--warn-no-port] <signal> <pin>`).

use crate::device::Ice40Error;
use rustc_hash::{FxHashMap, FxHashSet};
use siloom_board::constraints::{PcfDirectiveKind, parse_ice40_pcf_directives};
use std::collections::BTreeMap;

/// Strict `.pcf` pin constraint parser (`set_io [--warn-no-port] <signal> <pin>`).
#[derive(Debug, Default, Clone)]
pub struct Ice40Pcf {
    pub port_to_pin: BTreeMap<String, String>,
    pub warn_no_port: FxHashSet<String>,
}

impl Ice40Pcf {
    pub fn parse(src: &str) -> Result<Self, Ice40Error> {
        let mut out = Self::default();
        let mut used_pins: FxHashMap<String, String> = FxHashMap::default();

        for dir in parse_ice40_pcf_directives(src) {
            let line = dir.line;
            match dir.kind {
                PcfDirectiveKind::SetIo {
                    port: sig,
                    pin,
                    attrs,
                } => {
                    for key in attrs.keys() {
                        if key != "WARN_NO_PORT" {
                            return Err(Ice40Error::PcfParse {
                                line,
                                msg: format!("unsupported PCF flag `{key}`"),
                            });
                        }
                    }
                    if out.port_to_pin.contains_key(&sig) {
                        return Err(Ice40Error::PcfParse {
                            line,
                            msg: format!("duplicate PCF binding for signal `{sig}`"),
                        });
                    }
                    if let Some(prev_sig) = used_pins.get(&pin) {
                        return Err(Ice40Error::PcfParse {
                            line,
                            msg: format!(
                                "duplicate PCF binding for pin `{pin}` (already bound to `{prev_sig}`)"
                            ),
                        });
                    }
                    used_pins.insert(pin.clone(), sig.clone());
                    if attrs.contains_key("WARN_NO_PORT") {
                        out.warn_no_port.insert(sig.clone());
                    }
                    out.port_to_pin.insert(sig, pin);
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
