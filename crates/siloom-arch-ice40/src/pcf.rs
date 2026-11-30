//! Strict `.pcf` pin constraint parser (`set_io [--warn-no-port] <signal> <pin>`).

use crate::device::Ice40Error;
use rustc_hash::{FxHashMap, FxHashSet};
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
        for (idx, raw) in src.lines().enumerate() {
            let line_no = idx + 1;
            let line = raw.split('#').next().unwrap_or("").trim();
            if line.is_empty() {
                continue;
            }
            let toks: Vec<&str> = line.split_whitespace().collect();
            if toks[0] != "set_io" {
                return Err(Ice40Error::PcfParse {
                    line: line_no,
                    msg: format!("unsupported PCF command `{}`", toks[0]),
                });
            }
            let mut warn_flag = false;
            let mut positional = Vec::new();
            for &t in &toks[1..] {
                if t.starts_with('-') {
                    if t == "--warn-no-port" {
                        warn_flag = true;
                        continue;
                    }
                    return Err(Ice40Error::PcfParse {
                        line: line_no,
                        msg: format!("unsupported PCF flag `{t}`"),
                    });
                }
                positional.push(t);
            }
            if positional.len() != 2 {
                return Err(Ice40Error::PcfParse {
                    line: line_no,
                    msg: "expected `set_io [--warn-no-port] <signal> <pin>`".into(),
                });
            }
            let sig = positional[0].to_owned();
            let pin = positional[1].to_owned();
            if out.port_to_pin.contains_key(&sig) {
                return Err(Ice40Error::PcfParse {
                    line: line_no,
                    msg: format!("duplicate PCF binding for signal `{sig}`"),
                });
            }
            if let Some(prev_sig) = used_pins.get(&pin) {
                return Err(Ice40Error::PcfParse {
                    line: line_no,
                    msg: format!(
                        "duplicate PCF binding for pin `{pin}` (already bound to `{prev_sig}`)"
                    ),
                });
            }
            used_pins.insert(pin.clone(), sig.clone());
            if warn_flag {
                out.warn_no_port.insert(sig.clone());
            }
            out.port_to_pin.insert(sig, pin);
        }
        Ok(out)
    }
}
