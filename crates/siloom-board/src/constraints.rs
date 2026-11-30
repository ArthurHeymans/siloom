//! Lightweight, lossless constraint readers for Gowin `.cst` and iCE40 `.pcf`.
//!
//! Unlike fail-fast PnR parsers, these readers preserve duplicate bindings and recover
//! from malformed statements so that [`crate::preflight`] can report every issue in one pass.

use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

/// Optional logical direction of a top-level port, when known by the caller.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PinDirection {
    Input,
    Output,
    Inout,
}

/// A single pin-binding request fed into the preflight checker.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct PinRequest {
    /// Logical top-level port name (case-preserved).
    pub port: String,
    /// Physical package pin(s): 1 pin for single-ended, 2 pins (`[P, N]`) for differential pairs.
    pub pins: Vec<String>,
    /// Requested I/O standard (e.g. `LVCMOS33`, `LVCMOS18`, `LVDS25E`), if specified.
    pub io_standard: Option<String>,
    /// Logical port direction if supplied by the caller/netlist.
    pub direction: Option<PinDirection>,
    /// 1-based source line number if parsed from a constraint file.
    pub line: Option<usize>,
    /// Additional uppercased key/value attributes (e.g. `PULL_MODE`, `DRIVE`).
    pub attrs: BTreeMap<String, String>,
}

impl PinRequest {
    /// Create a single-pin request with optional I/O standard and direction.
    pub fn single(
        port: impl Into<String>,
        pin: impl Into<String>,
        io_standard: Option<String>,
        direction: Option<PinDirection>,
    ) -> Self {
        Self {
            port: port.into(),
            pins: vec![pin.into()],
            io_standard,
            direction,
            line: None,
            attrs: BTreeMap::new(),
        }
    }
}

/// Severity/classification of a non-fatal diagnostic emitted by a constraint reader.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ReaderDiagnosticKind {
    /// Malformed or unrecognized constraint syntax.
    SyntaxError,
    /// Non-fatal constraint anomaly (e.g. `IO_PORT` for unplaced port, conflicting duplicate key).
    Warning,
    /// Recognized constraint directive outside board-electrical preflight scope
    /// (e.g. `CLOCK_LOC`, `INS_LOC`, `set_frequency`).
    IgnoredDirective,
}

/// A diagnostic emitted while reading a `.cst` or `.pcf` file.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct ReaderDiagnostic {
    pub kind: ReaderDiagnosticKind,
    pub line: usize,
    pub port: Option<String>,
    pub message: String,
}

/// Result of parsing a constraint file into [`PinRequest`]s plus reader diagnostics.
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct ParsedConstraints {
    pub requests: Vec<PinRequest>,
    pub diagnostics: Vec<ReaderDiagnostic>,
}

/// Strip a `//` or `#` line comment outside double quotes.
fn strip_comment_outside_quotes<'a>(line: &'a str, marker: &str) -> &'a str {
    let bytes = line.as_bytes();
    let mbytes = marker.as_bytes();
    let mut in_quotes = false;
    let mut i = 0;
    while i < bytes.len() {
        if bytes[i] == b'"' {
            in_quotes = !in_quotes;
            i += 1;
            continue;
        }
        if !in_quotes && i + mbytes.len() <= bytes.len() && &bytes[i..i + mbytes.len()] == mbytes {
            return &line[..i];
        }
        i += 1;
    }
    line
}

/// Tokenize a statement respecting `"..."` quotes (keeping quotes stripped from returned tokens).
fn tokenize_quoted(stmt: &str) -> Result<Vec<String>, &'static str> {
    let mut tokens = Vec::new();
    let mut chars = stmt.chars().peekable();
    while let Some(&ch) = chars.peek() {
        if ch.is_whitespace() {
            chars.next();
            continue;
        }
        if ch == '"' {
            chars.next();
            let mut tok = String::new();
            let mut closed = false;
            for c in chars.by_ref() {
                if c == '"' {
                    closed = true;
                    break;
                }
                tok.push(c);
            }
            if !closed {
                return Err("unterminated double-quoted string");
            }
            tokens.push(tok);
        } else {
            let mut tok = String::new();
            while let Some(&c) = chars.peek() {
                if c.is_whitespace() {
                    break;
                }
                tok.push(c);
                chars.next();
            }
            tokens.push(tok);
        }
    }
    Ok(tokens)
}

/// Merge `KEY = VALUE` tokens (where `=` may be separated by spaces) into `KEY=VALUE` pairs.
fn merge_kv_tokens(tokens: &[String]) -> Vec<String> {
    let mut out = Vec::new();
    let mut i = 0;
    while i < tokens.len() {
        if i + 2 < tokens.len() && tokens[i + 1] == "=" {
            out.push(format!("{}={}", tokens[i], tokens[i + 2]));
            i += 3;
        } else if i + 1 < tokens.len()
            && (tokens[i].ends_with('=') || tokens[i + 1].starts_with('='))
        {
            out.push(format!("{}{}", tokens[i], tokens[i + 1]));
            i += 2;
        } else {
            out.push(tokens[i].clone());
            i += 1;
        }
    }
    out
}

/// Split a Gowin `.cst` file into `(start_line, statement_text)` entries on `;` outside quotes,
/// stripping `//` comments outside quotes.
fn split_cst_statements(src: &str) -> Vec<(usize, String)> {
    let src = src.strip_prefix('\u{feff}').unwrap_or(src);
    let mut statements = Vec::new();
    let mut current = String::new();
    let mut start_line: Option<usize> = None;
    let mut in_quotes = false;

    for (idx, raw_line) in src.lines().enumerate() {
        let line_no = idx + 1;
        let clean = strip_comment_outside_quotes(raw_line.trim_end_matches('\r'), "//");
        for ch in clean.chars() {
            if ch == '"' {
                in_quotes = !in_quotes;
                if start_line.is_none() {
                    start_line = Some(line_no);
                }
                current.push(ch);
            } else if ch == ';' && !in_quotes {
                let trimmed = current.trim();
                if !trimmed.is_empty() {
                    statements.push((start_line.unwrap_or(line_no), trimmed.to_owned()));
                }
                current.clear();
                start_line = None;
            } else {
                if !ch.is_whitespace() && start_line.is_none() {
                    start_line = Some(line_no);
                }
                current.push(ch);
            }
        }
        // Preserve whitespace separation across line breaks inside a statement.
        if !current.is_empty() && !current.ends_with(' ') {
            current.push(' ');
        }
    }

    let trailing = current.trim();
    if !trailing.is_empty() {
        statements.push((start_line.unwrap_or(1), trailing.to_owned()));
    }
    statements
}

/// Parse a Gowin `.cst` constraint file into [`ParsedConstraints`].
///
/// Supports `IO_LOC`, `IO_PORT` (joining `IO_TYPE` and other attributes onto matching
/// `IO_LOC` requests regardless of order), and recognizes `CLOCK_LOC` / `INS_LOC` as
/// unchecked directives.
pub fn parse_gowin_cst(src: &str) -> ParsedConstraints {
    let mut out = ParsedConstraints::default();
    let mut port_attrs: BTreeMap<String, (usize, BTreeMap<String, String>)> = BTreeMap::new();

    for (line_no, stmt) in split_cst_statements(src) {
        let toks = match tokenize_quoted(&stmt) {
            Ok(t) => t,
            Err(err) => {
                out.diagnostics.push(ReaderDiagnostic {
                    kind: ReaderDiagnosticKind::SyntaxError,
                    line: line_no,
                    port: None,
                    message: format!("CST syntax error ({err}): `{stmt}`"),
                });
                continue;
            }
        };
        if toks.is_empty() {
            continue;
        }
        match toks[0].as_str() {
            "IO_LOC" => {
                if toks.len() != 3 || toks[1].trim().is_empty() || toks[2].trim().is_empty() {
                    out.diagnostics.push(ReaderDiagnostic {
                        kind: ReaderDiagnosticKind::SyntaxError,
                        line: line_no,
                        port: None,
                        message: format!("expected `IO_LOC \"<port>\" <pin>;`, got `{stmt}`"),
                    });
                    continue;
                }
                let port = toks[1].trim().to_owned();
                let raw_legs: Vec<&str> = toks[2].split(',').map(str::trim).collect();
                if raw_legs.is_empty()
                    || raw_legs.len() > 2
                    || raw_legs.iter().any(|leg| leg.is_empty())
                {
                    out.diagnostics.push(ReaderDiagnostic {
                        kind: ReaderDiagnosticKind::SyntaxError,
                        line: line_no,
                        port: Some(port),
                        message: format!(
                            "expected 1 or 2 non-empty comma-separated pins in `IO_LOC`, got `{}`",
                            toks[2]
                        ),
                    });
                    continue;
                }
                let pins: Vec<String> = raw_legs.into_iter().map(str::to_owned).collect();
                out.requests.push(PinRequest {
                    port,
                    pins,
                    io_standard: None,
                    direction: None,
                    line: Some(line_no),
                    attrs: BTreeMap::new(),
                });
            }
            "IO_PORT" => {
                if toks.len() < 3 || toks[1].trim().is_empty() {
                    out.diagnostics.push(ReaderDiagnostic {
                        kind: ReaderDiagnosticKind::SyntaxError,
                        line: line_no,
                        port: None,
                        message: format!(
                            "expected `IO_PORT \"<port>\" KEY=VALUE ...;`, got `{stmt}`"
                        ),
                    });
                    continue;
                }
                let port = toks[1].trim().to_owned();
                let kv_pairs = merge_kv_tokens(&toks[2..]);
                let entry = port_attrs
                    .entry(port.clone())
                    .or_insert_with(|| (line_no, BTreeMap::new()));
                for kv in kv_pairs {
                    let Some((raw_k, raw_v)) = kv.split_once('=') else {
                        out.diagnostics.push(ReaderDiagnostic {
                            kind: ReaderDiagnosticKind::SyntaxError,
                            line: line_no,
                            port: Some(port.clone()),
                            message: format!(
                                "expected `KEY=VALUE` in `IO_PORT` for `{port}`, got `{kv}`"
                            ),
                        });
                        continue;
                    };
                    let key = raw_k.trim().trim_matches('"').to_ascii_uppercase();
                    let val = raw_v.trim().trim_matches('"').to_ascii_uppercase();
                    if key.is_empty() || val.is_empty() {
                        out.diagnostics.push(ReaderDiagnostic {
                            kind: ReaderDiagnosticKind::SyntaxError,
                            line: line_no,
                            port: Some(port.clone()),
                            message: format!("empty key or value in `IO_PORT` `{kv}` for `{port}`"),
                        });
                        continue;
                    }
                    if let Some(prev) = entry.1.insert(key.clone(), val.clone()) {
                        if prev == val {
                            out.diagnostics.push(ReaderDiagnostic {
                                kind: ReaderDiagnosticKind::Warning,
                                line: line_no,
                                port: Some(port.clone()),
                                message: format!(
                                    "duplicate `IO_PORT` attribute `{key}={val}` for port `{port}`"
                                ),
                            });
                        } else {
                            out.diagnostics.push(ReaderDiagnostic {
                                kind: ReaderDiagnosticKind::SyntaxError,
                                line: line_no,
                                port: Some(port.clone()),
                                message: format!(
                                    "conflicting `IO_PORT` attribute `{key}` for port `{port}`: `{prev}` vs `{val}`"
                                ),
                            });
                        }
                    }
                }
            }
            "CLOCK_LOC" | "INS_LOC" => {
                out.diagnostics.push(ReaderDiagnostic {
                    kind: ReaderDiagnosticKind::IgnoredDirective,
                    line: line_no,
                    port: toks.get(1).cloned(),
                    message: format!(
                        "directive `{}` is not validated by board electrical preflight",
                        toks[0]
                    ),
                });
            }
            other => {
                out.diagnostics.push(ReaderDiagnostic {
                    kind: ReaderDiagnosticKind::SyntaxError,
                    line: line_no,
                    port: None,
                    message: format!("unrecognized CST directive `{other}` in `{stmt}`"),
                });
            }
        }
    }

    // Join IO_PORT attributes onto matching IO_LOC requests, and flag unplaced IO_PORTs.
    let mut matched_ports = std::collections::BTreeSet::new();
    for req in &mut out.requests {
        if let Some((_, attrs)) = port_attrs.get(&req.port) {
            matched_ports.insert(req.port.clone());
            req.attrs = attrs.clone();
            if let Some(io_type) = attrs.get("IO_TYPE") {
                req.io_standard = Some(io_type.clone());
            }
        }
    }
    for (port, (line_no, _)) in &port_attrs {
        if !matched_ports.contains(port) {
            out.diagnostics.push(ReaderDiagnostic {
                kind: ReaderDiagnosticKind::Warning,
                line: *line_no,
                port: Some(port.clone()),
                message: format!(
                    "`IO_PORT` attributes specified for `{port}`, but no `IO_LOC` pin assignment exists"
                ),
            });
        }
    }

    out
}

/// Parse an iCE40 `.pcf` constraint file into [`ParsedConstraints`].
///
/// Supports `set_io` with `--warn-no-port`, `-nowarn`, `-pullup <yes|no>`, and
/// `-pullup_resistor <val>`, and recognizes `set_frequency` as an unchecked directive.
pub fn parse_ice40_pcf(src: &str) -> ParsedConstraints {
    let src = src.strip_prefix('\u{feff}').unwrap_or(src);
    let mut out = ParsedConstraints::default();

    for (idx, raw_line) in src.lines().enumerate() {
        let line_no = idx + 1;
        let clean = strip_comment_outside_quotes(raw_line.trim_end_matches('\r'), "#").trim();
        if clean.is_empty() {
            continue;
        }
        let toks = match tokenize_quoted(clean) {
            Ok(t) => t,
            Err(err) => {
                out.diagnostics.push(ReaderDiagnostic {
                    kind: ReaderDiagnosticKind::SyntaxError,
                    line: line_no,
                    port: None,
                    message: format!("PCF syntax error ({err}): `{clean}`"),
                });
                continue;
            }
        };
        if toks.is_empty() {
            continue;
        }
        match toks[0].as_str() {
            "set_io" => {
                let mut positional = Vec::new();
                let mut attrs = BTreeMap::new();
                let mut i = 1;
                let mut flag_err = false;
                while i < toks.len() {
                    let t = &toks[i];
                    if t.starts_with('-') {
                        match t.as_str() {
                            "--warn-no-port" | "-nowarn" => {
                                attrs.insert("WARN_NO_PORT".into(), "TRUE".into());
                                i += 1;
                            }
                            "-pullup" | "-pullup_resistor" => {
                                let Some(val) = toks.get(i + 1) else {
                                    out.diagnostics.push(ReaderDiagnostic {
                                        kind: ReaderDiagnosticKind::SyntaxError,
                                        line: line_no,
                                        port: None,
                                        message: format!("missing value for PCF flag `{t}`"),
                                    });
                                    flag_err = true;
                                    break;
                                };
                                let val_trimmed = val.trim();
                                if val_trimmed.starts_with('-') || val_trimmed.is_empty() {
                                    out.diagnostics.push(ReaderDiagnostic {
                                        kind: ReaderDiagnosticKind::SyntaxError,
                                        line: line_no,
                                        port: None,
                                        message: format!(
                                            "missing or invalid value `{val}` for PCF flag `{t}`"
                                        ),
                                    });
                                    flag_err = true;
                                    break;
                                }
                                let val_upper = val_trimmed.to_ascii_uppercase();
                                if t == "-pullup" && !matches!(val_upper.as_str(), "YES" | "NO") {
                                    out.diagnostics.push(ReaderDiagnostic {
                                        kind: ReaderDiagnosticKind::SyntaxError,
                                        line: line_no,
                                        port: None,
                                        message: format!(
                                            "invalid value `{val}` for PCF flag `-pullup` (expected `yes` or `no`)"
                                        ),
                                    });
                                    flag_err = true;
                                    break;
                                }
                                if t == "-pullup_resistor"
                                    && !matches!(
                                        val_upper.as_str(),
                                        "3P3K" | "6P8K" | "10K" | "100K"
                                    )
                                {
                                    out.diagnostics.push(ReaderDiagnostic {
                                        kind: ReaderDiagnosticKind::SyntaxError,
                                        line: line_no,
                                        port: None,
                                        message: format!(
                                            "invalid value `{val}` for PCF flag `-pullup_resistor` (expected `3P3K`, `6P8K`, `10K`, or `100K`)"
                                        ),
                                    });
                                    flag_err = true;
                                    break;
                                }
                                let key = t.trim_start_matches('-').to_ascii_uppercase();
                                attrs.insert(key, val_upper);
                                i += 2;
                            }
                            other => {
                                out.diagnostics.push(ReaderDiagnostic {
                                    kind: ReaderDiagnosticKind::SyntaxError,
                                    line: line_no,
                                    port: None,
                                    message: format!("unsupported PCF flag `{other}` in `{clean}`"),
                                });
                                flag_err = true;
                                break;
                            }
                        }
                    } else {
                        positional.push(t.clone());
                        i += 1;
                    }
                }
                if flag_err {
                    continue;
                }
                if positional.len() != 2 {
                    out.diagnostics.push(ReaderDiagnostic {
                        kind: ReaderDiagnosticKind::SyntaxError,
                        line: line_no,
                        port: None,
                        message: format!("expected `set_io [flags] <signal> <pin>`, got `{clean}`"),
                    });
                    continue;
                }
                out.requests.push(PinRequest {
                    port: positional[0].clone(),
                    pins: vec![positional[1].clone()],
                    io_standard: None,
                    direction: None,
                    line: Some(line_no),
                    attrs,
                });
            }
            "set_frequency" => {
                out.diagnostics.push(ReaderDiagnostic {
                    kind: ReaderDiagnosticKind::IgnoredDirective,
                    line: line_no,
                    port: toks.get(1).cloned(),
                    message:
                        "directive `set_frequency` is not validated by board electrical preflight"
                            .into(),
                });
            }
            other => {
                out.diagnostics.push(ReaderDiagnostic {
                    kind: ReaderDiagnosticKind::SyntaxError,
                    line: line_no,
                    port: None,
                    message: format!("unsupported PCF command `{other}` in `{clean}`"),
                });
            }
        }
    }

    out
}
