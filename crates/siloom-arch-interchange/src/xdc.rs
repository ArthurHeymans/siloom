//! Strict XDC constraint parser (`set_property PACKAGE_PIN ... [get_ports ...]`).

use rustc_hash::FxHashMap;
use std::collections::BTreeMap;
use thiserror::Error;

#[derive(Debug, Error, PartialEq, Eq)]
pub enum XdcError {
    #[error("XDC parse error on line {line}: {msg}")]
    Parse { line: usize, msg: String },
}

/// Parsed XDC pin and I/O standard constraints.
#[derive(Debug, Default, Clone, PartialEq, Eq)]
pub struct InterchangeXdc {
    /// Logical top-level port name -> physical package pin name (e.g. `"clk" -> "A1"`).
    pub port_to_pin: BTreeMap<String, String>,
    /// Optional per-port electrical properties (e.g. `IOSTANDARD -> LVCMOS18`).
    pub port_properties: BTreeMap<String, BTreeMap<String, String>>,
}

impl InterchangeXdc {
    /// Strictly parse XDC `set_property` lines.
    ///
    /// Supported forms:
    /// - `set_property PACKAGE_PIN <pin> [get_ports <port>]`
    /// - `set_property IOSTANDARD <std> [get_ports <port>]`
    /// - `set_property -dict { PACKAGE_PIN <pin> IOSTANDARD <std> } [get_ports <port>]`
    ///
    /// Port names may be bare (`clk`), braced (`{led[0]}`), or quoted (`"led[0]"`).
    pub fn parse(src: &str) -> Result<Self, XdcError> {
        let mut out = Self::default();
        let mut pin_owner: FxHashMap<String, String> = FxHashMap::default();

        for (idx, raw) in src.lines().enumerate() {
            let line_no = idx + 1;
            let line = strip_comment(raw).trim();
            if line.is_empty() {
                continue;
            }
            if !line.starts_with("set_property") {
                return Err(XdcError::Parse {
                    line: line_no,
                    msg: format!("unsupported XDC command: `{line}`"),
                });
            }

            let rest = line["set_property".len()..].trim();
            let (prop_part, port_part) = split_get_ports(rest, line_no)?;
            let port = parse_get_ports(port_part, line_no)?;
            let kvs = parse_properties(prop_part, line_no)?;

            for (key, val) in kvs {
                let key_upper = key.to_ascii_uppercase();
                if key_upper == "PACKAGE_PIN" {
                    if let Some(prev_pin) = out.port_to_pin.get(&port) {
                        return Err(XdcError::Parse {
                            line: line_no,
                            msg: format!(
                                "duplicate PACKAGE_PIN for port `{port}` (already `{prev_pin}`)"
                            ),
                        });
                    }
                    if let Some(prev_port) = pin_owner.get(&val) {
                        return Err(XdcError::Parse {
                            line: line_no,
                            msg: format!(
                                "duplicate PACKAGE_PIN `{val}` (already assigned to `{prev_port}`)"
                            ),
                        });
                    }
                    pin_owner.insert(val.clone(), port.clone());
                    out.port_to_pin.insert(port.clone(), val);
                } else {
                    let entry = out.port_properties.entry(port.clone()).or_default();
                    if entry.insert(key_upper.clone(), val).is_some() {
                        return Err(XdcError::Parse {
                            line: line_no,
                            msg: format!("duplicate property `{key_upper}` for port `{port}`"),
                        });
                    }
                }
            }
        }

        Ok(out)
    }
}

fn strip_comment(line: &str) -> &str {
    // Strip `#` comments (not inside braces/quotes).
    let mut in_quotes = false;
    let mut brace_depth = 0usize;
    for (i, ch) in line.char_indices() {
        match ch {
            '"' => in_quotes = !in_quotes,
            '{' if !in_quotes => brace_depth += 1,
            '}' if !in_quotes => brace_depth = brace_depth.saturating_sub(1),
            '#' if !in_quotes && brace_depth == 0 => return &line[..i],
            _ => {}
        }
    }
    line
}

fn split_get_ports(rest: &str, line: usize) -> Result<(&str, &str), XdcError> {
    let idx = rest.find('[').ok_or_else(|| XdcError::Parse {
        line,
        msg: "expected `[get_ports ...]` target".into(),
    })?;
    let props = rest[..idx].trim();
    let target = rest[idx..].trim();
    if props.is_empty() {
        return Err(XdcError::Parse {
            line,
            msg: "missing property specification before `[get_ports ...]`".into(),
        });
    }
    Ok((props, target))
}

fn parse_get_ports(target: &str, line: usize) -> Result<String, XdcError> {
    let inner = target
        .strip_prefix('[')
        .and_then(|s| s.strip_suffix(']'))
        .map(str::trim)
        .ok_or_else(|| XdcError::Parse {
            line,
            msg: format!("malformed bracketed target `{target}`"),
        })?;

    let arg = inner
        .strip_prefix("get_ports")
        .map(str::trim)
        .ok_or_else(|| XdcError::Parse {
            line,
            msg: format!("expected `get_ports` in `{target}`"),
        })?;

    let cleaned = arg
        .strip_prefix('{')
        .and_then(|s| s.strip_suffix('}'))
        .or_else(|| arg.strip_prefix('"').and_then(|s| s.strip_suffix('"')))
        .unwrap_or(arg)
        .trim();

    if cleaned.is_empty() || cleaned.contains(char::is_whitespace) {
        return Err(XdcError::Parse {
            line,
            msg: format!("invalid port name in `{target}`"),
        });
    }

    Ok(cleaned.to_owned())
}

fn parse_properties(prop_part: &str, line: usize) -> Result<Vec<(String, String)>, XdcError> {
    if let Some(after_dict) = prop_part.strip_prefix("-dict") {
        let body = after_dict.trim();
        let inner = body
            .strip_prefix('{')
            .and_then(|s| s.strip_suffix('}'))
            .map(str::trim)
            .ok_or_else(|| XdcError::Parse {
                line,
                msg: format!("expected `{{ KEY VAL ... }}` after `-dict`, got `{body}`"),
            })?;
        let toks: Vec<&str> = inner.split_whitespace().collect();
        if toks.is_empty() || !toks.len().is_multiple_of(2) {
            return Err(XdcError::Parse {
                line,
                msg: format!("`-dict` must contain non-empty KEY VALUE pairs, got `{inner}`"),
            });
        }
        Ok(toks
            .as_chunks::<2>()
            .0
            .iter()
            .map(|[k, v]| (unquote(k).to_owned(), unquote(v).to_owned()))
            .collect())
    } else {
        let toks: Vec<&str> = prop_part.split_whitespace().collect();
        if toks.len() != 2 {
            return Err(XdcError::Parse {
                line,
                msg: format!(
                    "expected `<PROPERTY> <VALUE>` before `[get_ports ...]`, got `{prop_part}`"
                ),
            });
        }
        let k = unquote(toks[0]);
        let v = unquote(toks[1]);
        if k.is_empty() || v.is_empty() {
            return Err(XdcError::Parse {
                line,
                msg: "empty property name or value".into(),
            });
        }
        Ok(vec![(k.to_owned(), v.to_owned())])
    }
}

fn unquote(s: &str) -> &str {
    s.strip_prefix('"')
        .and_then(|x| x.strip_suffix('"'))
        .or_else(|| s.strip_prefix('{').and_then(|x| x.strip_suffix('}')))
        .unwrap_or(s)
}
