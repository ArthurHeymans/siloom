//! Strict Gowin `.cst` constraint parser (`IO_LOC` and `IO_PORT`).

use crate::GowinError;
use std::collections::{BTreeMap, HashMap};

/// Strict Gowin `.cst` constraint parser (`IO_LOC` and `IO_PORT`).
#[derive(Debug, Default, Clone)]
pub struct GowinCst {
    pub port_to_pin: BTreeMap<String, String>,
    /// Per-port `IO_PORT` electrical attributes (uppercased `KEY -> VALUE`, e.g. `IO_TYPE -> LVCMOS33`).
    pub port_attrs: BTreeMap<String, BTreeMap<String, String>>,
}

impl GowinCst {
    pub fn parse(src: &str) -> Result<Self, GowinError> {
        let mut out = Self::default();
        let mut used_pins: HashMap<String, String> = HashMap::new();
        for (idx, raw) in src.lines().enumerate() {
            let line_no = idx + 1;
            let line = raw
                .split("//")
                .next()
                .unwrap_or("")
                .trim()
                .trim_end_matches(';')
                .trim();
            if line.is_empty() {
                continue;
            }
            let toks: Vec<&str> = line.split_whitespace().collect();
            match toks[0] {
                "IO_LOC" => {
                    if toks.len() != 3 {
                        return Err(GowinError::CstParse {
                            line: line_no,
                            msg: format!("expected `IO_LOC \"<port>\" <pin>;`, got `{line}`"),
                        });
                    }
                    let port = toks[1].trim_matches('"').to_owned();
                    let pin = toks[2].trim_matches('"').to_owned();
                    if port.is_empty() || pin.is_empty() {
                        return Err(GowinError::CstParse {
                            line: line_no,
                            msg: format!("empty port or pin in `{line}`"),
                        });
                    }
                    if out.port_to_pin.contains_key(&port) {
                        return Err(GowinError::CstParse {
                            line: line_no,
                            msg: format!("duplicate IO_LOC for port `{port}`"),
                        });
                    }
                    if let Some(prev) = used_pins.get(&pin) {
                        return Err(GowinError::CstParse {
                            line: line_no,
                            msg: format!("duplicate IO_LOC for pin `{pin}` (already `{prev}`)"),
                        });
                    }
                    used_pins.insert(pin.clone(), port.clone());
                    out.port_to_pin.insert(port, pin);
                }
                "IO_PORT" => {
                    if toks.len() < 3 {
                        return Err(GowinError::CstParse {
                            line: line_no,
                            msg: format!(
                                "expected `IO_PORT \"<port>\" KEY=VALUE ...;`, got `{line}`"
                            ),
                        });
                    }
                    let port = toks[1].trim_matches('"').to_owned();
                    if port.is_empty() {
                        return Err(GowinError::CstParse {
                            line: line_no,
                            msg: format!("empty port name in `{line}`"),
                        });
                    }
                    let entry = out.port_attrs.entry(port.clone()).or_default();
                    for &kv in &toks[2..] {
                        let Some((raw_k, raw_v)) = kv.split_once('=') else {
                            return Err(GowinError::CstParse {
                                line: line_no,
                                msg: format!(
                                    "expected `KEY=VALUE` in IO_PORT for `{port}`, got `{kv}`"
                                ),
                            });
                        };
                        let key = raw_k.trim_matches('"').to_ascii_uppercase();
                        let val = raw_v.trim_matches('"').to_ascii_uppercase();
                        if key.is_empty() || val.is_empty() {
                            return Err(GowinError::CstParse {
                                line: line_no,
                                msg: format!(
                                    "empty key or value in IO_PORT `{kv}` for `{port}`"
                                ),
                            });
                        }
                        if entry.insert(key.clone(), val).is_some() {
                            return Err(GowinError::CstParse {
                                line: line_no,
                                msg: format!("duplicate IO_PORT key `{key}` for port `{port}`"),
                            });
                        }
                    }
                }
                _ => {
                    return Err(GowinError::CstParse {
                        line: line_no,
                        msg: format!(
                            "expected `IO_LOC` or `IO_PORT` constraint, got `{line}`"
                        ),
                    });
                }
            }
        }
        Ok(out)
    }
}
