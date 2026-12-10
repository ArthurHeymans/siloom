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

/// One parsed Gowin `.cst` directive (or syntax error / unrecognized statement).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CstDirective {
    pub line: usize,
    pub kind: CstDirectiveKind,
}

/// Payload of a [`CstDirective`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum CstDirectiveKind {
    IoLoc {
        port: String,
        pins: Vec<String>,
    },
    IoPort {
        port: String,
        /// Each `KEY=VALUE` item is either `Ok((UPPER_KEY, UPPER_VAL))` or an error message.
        attrs: Vec<Result<(String, String), String>>,
    },
    ClockLoc {
        net: String,
        target: String,
    },
    InsLoc {
        instance: String,
        site: String,
    },
    Unknown {
        cmd: String,
        raw: String,
    },
    SyntaxError {
        port: Option<String>,
        message: String,
    },
}

/// One parsed iCE40 `.pcf` directive (or syntax error / unrecognized statement).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PcfDirective {
    pub line: usize,
    pub kind: PcfDirectiveKind,
}

/// Payload of a [`PcfDirective`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum PcfDirectiveKind {
    SetIo {
        port: String,
        pin: String,
        attrs: BTreeMap<String, String>,
    },
    SetFrequency {
        net: Option<String>,
    },
    Unknown {
        cmd: String,
        raw: String,
    },
    SyntaxError {
        message: String,
    },
}

fn starts_with_cst_keyword(trimmed: &str) -> bool {
    let first = trimmed.split_whitespace().next().unwrap_or("");
    matches!(first, "IO_LOC" | "IO_PORT" | "CLOCK_LOC" | "INS_LOC")
}

/// Split a Gowin `.cst` file into `(start_line, statement_text)` entries on `;` outside quotes,
/// stripping `//` comments outside quotes. Also flushes an unterminated previous statement if a
/// new line begins with a top-level CST keyword outside quotes.
fn split_cst_statements(src: &str) -> Vec<(usize, String)> {
    let src = src.strip_prefix('\u{feff}').unwrap_or(src);
    let mut statements = Vec::new();
    let mut current = String::new();
    let mut start_line: Option<usize> = None;
    let mut in_quotes = false;

    for (idx, raw_line) in src.lines().enumerate() {
        let line_no = idx + 1;
        let clean = strip_comment_outside_quotes(raw_line.trim_end_matches('\r'), "//");
        if !in_quotes && !current.trim().is_empty() && starts_with_cst_keyword(clean.trim_start()) {
            let trimmed = current.trim();
            statements.push((start_line.unwrap_or(line_no), trimmed.to_owned()));
            current.clear();
            start_line = None;
        }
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

/// Parse a Gowin `.cst` source into structured [`CstDirective`]s.
///
/// Shared by both the lossless board-preflight reader ([`parse_gowin_cst`]) and
/// the strict PnR constraint parser (`siloom_arch_gowin::GowinCst::parse`).
pub fn parse_gowin_cst_directives(src: &str) -> Vec<CstDirective> {
    let mut out = Vec::new();

    for (line_no, stmt) in split_cst_statements(src) {
        let toks = match tokenize_quoted(&stmt) {
            Ok(t) => t,
            Err(err) => {
                out.push(CstDirective {
                    line: line_no,
                    kind: CstDirectiveKind::SyntaxError {
                        port: None,
                        message: format!("CST syntax error ({err}): `{stmt}`"),
                    },
                });
                continue;
            }
        };
        if toks.is_empty() {
            continue;
        }
        let kind = match toks[0].as_str() {
            "IO_LOC" => {
                if toks.len() != 3 || toks[1].trim().is_empty() || toks[2].trim().is_empty() {
                    CstDirectiveKind::SyntaxError {
                        port: None,
                        message: format!("expected `IO_LOC \"<port>\" <pin>;`, got `{stmt}`"),
                    }
                } else {
                    let port = toks[1].trim().to_owned();
                    let raw_legs: Vec<&str> = toks[2].split(',').map(str::trim).collect();
                    if raw_legs.is_empty()
                        || raw_legs.len() > 2
                        || raw_legs.iter().any(|leg| leg.is_empty())
                    {
                        CstDirectiveKind::SyntaxError {
                            port: Some(port),
                            message: format!(
                                "expected 1 or 2 non-empty comma-separated pins in `IO_LOC`, got `{}`",
                                toks[2]
                            ),
                        }
                    } else {
                        CstDirectiveKind::IoLoc {
                            port,
                            pins: raw_legs.into_iter().map(str::to_owned).collect(),
                        }
                    }
                }
            }
            "IO_PORT" => {
                if toks.len() < 3 || toks[1].trim().is_empty() {
                    CstDirectiveKind::SyntaxError {
                        port: None,
                        message: format!(
                            "expected `IO_PORT \"<port>\" KEY=VALUE ...;`, got `{stmt}`"
                        ),
                    }
                } else {
                    let port = toks[1].trim().to_owned();
                    let kv_pairs = merge_kv_tokens(&toks[2..]);
                    let attrs = kv_pairs
                        .into_iter()
                        .map(|kv| {
                            let Some((raw_k, raw_v)) = kv.split_once('=') else {
                                return Err(format!(
                                    "expected `KEY=VALUE` in `IO_PORT` for `{port}`, got `{kv}`"
                                ));
                            };
                            let key = raw_k.trim().trim_matches('"').to_ascii_uppercase();
                            let val = raw_v.trim().trim_matches('"').to_ascii_uppercase();
                            if key.is_empty() || val.is_empty() {
                                return Err(format!(
                                    "empty key or value in `IO_PORT` `{kv}` for `{port}`"
                                ));
                            }
                            Ok((key, val))
                        })
                        .collect();
                    CstDirectiveKind::IoPort { port, attrs }
                }
            }
            "CLOCK_LOC" => {
                if toks.len() < 3 || toks[1].trim().is_empty() || toks[2].trim().is_empty() {
                    CstDirectiveKind::SyntaxError {
                        port: toks.get(1).cloned(),
                        message: format!("expected `CLOCK_LOC \"<net>\" <target>;`, got `{stmt}`"),
                    }
                } else {
                    CstDirectiveKind::ClockLoc {
                        net: toks[1].trim().to_owned(),
                        target: toks[2].trim().to_ascii_uppercase(),
                    }
                }
            }
            "INS_LOC" => {
                if toks.len() != 3 || toks[1].trim().is_empty() || toks[2].trim().is_empty() {
                    CstDirectiveKind::SyntaxError {
                        port: toks.get(1).cloned(),
                        message: format!("expected `INS_LOC \"<instance>\" <site>;`, got `{stmt}`"),
                    }
                } else {
                    CstDirectiveKind::InsLoc {
                        instance: toks[1].trim().to_owned(),
                        site: toks[2].trim().to_owned(),
                    }
                }
            }
            other => CstDirectiveKind::Unknown {
                cmd: other.to_owned(),
                raw: stmt,
            },
        };
        out.push(CstDirective {
            line: line_no,
            kind,
        });
    }

    out
}

/// Parse a Gowin `.cst` constraint file into [`ParsedConstraints`].
///
/// Supports `IO_LOC`, `IO_PORT` (joining `IO_TYPE` and other attributes onto matching
/// `IO_LOC` requests regardless of order), and recognizes `CLOCK_LOC` / `INS_LOC` as
/// unchecked directives.
pub fn parse_gowin_cst(src: &str) -> ParsedConstraints {
    let mut out = ParsedConstraints::default();
    let mut port_attrs: BTreeMap<String, (usize, BTreeMap<String, String>)> = BTreeMap::new();

    for dir in parse_gowin_cst_directives(src) {
        let line_no = dir.line;
        match dir.kind {
            CstDirectiveKind::IoLoc { port, pins } => {
                out.requests.push(PinRequest {
                    port,
                    pins,
                    io_standard: None,
                    direction: None,
                    line: Some(line_no),
                    attrs: BTreeMap::new(),
                });
            }
            CstDirectiveKind::IoPort { port, attrs } => {
                let entry = port_attrs
                    .entry(port.clone())
                    .or_insert_with(|| (line_no, BTreeMap::new()));
                for item in attrs {
                    let (key, val) = match item {
                        Ok(kv) => kv,
                        Err(message) => {
                            out.diagnostics.push(ReaderDiagnostic {
                                kind: ReaderDiagnosticKind::SyntaxError,
                                line: line_no,
                                port: Some(port.clone()),
                                message,
                            });
                            continue;
                        }
                    };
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
            CstDirectiveKind::ClockLoc { net, .. } => {
                out.diagnostics.push(ReaderDiagnostic {
                    kind: ReaderDiagnosticKind::IgnoredDirective,
                    line: line_no,
                    port: Some(net),
                    message: "directive `CLOCK_LOC` is not validated by board electrical preflight"
                        .into(),
                });
            }
            CstDirectiveKind::InsLoc { instance, .. } => {
                out.diagnostics.push(ReaderDiagnostic {
                    kind: ReaderDiagnosticKind::IgnoredDirective,
                    line: line_no,
                    port: Some(instance),
                    message: "directive `INS_LOC` is not validated by board electrical preflight"
                        .into(),
                });
            }
            CstDirectiveKind::Unknown { cmd, raw } => {
                out.diagnostics.push(ReaderDiagnostic {
                    kind: ReaderDiagnosticKind::SyntaxError,
                    line: line_no,
                    port: None,
                    message: format!("unrecognized CST directive `{cmd}` in `{raw}`"),
                });
            }
            CstDirectiveKind::SyntaxError { port, message } => {
                out.diagnostics.push(ReaderDiagnostic {
                    kind: ReaderDiagnosticKind::SyntaxError,
                    line: line_no,
                    port,
                    message,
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

/// Parse an iCE40 `.pcf` source into structured [`PcfDirective`]s.
///
/// Shared by the lossless board-preflight reader ([`parse_ice40_pcf`]) and
/// the strict reader [`parse_ice40_set_io`] that PnR and the verifier use.
pub fn parse_ice40_pcf_directives(src: &str) -> Vec<PcfDirective> {
    let src = src.strip_prefix('\u{feff}').unwrap_or(src);
    let mut out = Vec::new();

    for (idx, raw_line) in src.lines().enumerate() {
        let line_no = idx + 1;
        let clean = strip_comment_outside_quotes(raw_line.trim_end_matches('\r'), "#").trim();
        if clean.is_empty() {
            continue;
        }
        let toks = match tokenize_quoted(clean) {
            Ok(t) => t,
            Err(err) => {
                out.push(PcfDirective {
                    line: line_no,
                    kind: PcfDirectiveKind::SyntaxError {
                        message: format!("PCF syntax error ({err}): `{clean}`"),
                    },
                });
                continue;
            }
        };
        if toks.is_empty() {
            continue;
        }
        let kind = match toks[0].as_str() {
            "set_io" => {
                let mut positional = Vec::new();
                let mut attrs = BTreeMap::new();
                let mut i = 1;
                let mut flag_err: Option<String> = None;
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
                                    flag_err = Some(format!("missing value for PCF flag `{t}`"));
                                    break;
                                };
                                let val_trimmed = val.trim();
                                if val_trimmed.starts_with('-') || val_trimmed.is_empty() {
                                    flag_err = Some(format!(
                                        "missing or invalid value `{val}` for PCF flag `{t}`"
                                    ));
                                    break;
                                }
                                let val_upper = val_trimmed.to_ascii_uppercase();
                                if t == "-pullup" && !matches!(val_upper.as_str(), "YES" | "NO") {
                                    flag_err = Some(format!(
                                        "invalid value `{val}` for PCF flag `-pullup` (expected `yes` or `no`)"
                                    ));
                                    break;
                                }
                                if t == "-pullup_resistor"
                                    && !matches!(
                                        val_upper.as_str(),
                                        "3P3K" | "6P8K" | "10K" | "100K"
                                    )
                                {
                                    flag_err = Some(format!(
                                        "invalid value `{val}` for PCF flag `-pullup_resistor` (expected `3P3K`, `6P8K`, `10K`, or `100K`)"
                                    ));
                                    break;
                                }
                                let key = t.trim_start_matches('-').to_ascii_uppercase();
                                attrs.insert(key, val_upper);
                                i += 2;
                            }
                            other => {
                                flag_err =
                                    Some(format!("unsupported PCF flag `{other}` in `{clean}`"));
                                break;
                            }
                        }
                    } else {
                        positional.push(t.clone());
                        i += 1;
                    }
                }
                if let Some(message) = flag_err {
                    PcfDirectiveKind::SyntaxError { message }
                } else if positional.len() != 2 {
                    PcfDirectiveKind::SyntaxError {
                        message: format!("expected `set_io [flags] <signal> <pin>`, got `{clean}`"),
                    }
                } else {
                    PcfDirectiveKind::SetIo {
                        port: positional[0].clone(),
                        pin: positional[1].clone(),
                        attrs,
                    }
                }
            }
            "set_frequency" => PcfDirectiveKind::SetFrequency {
                net: toks.get(1).cloned(),
            },
            other => PcfDirectiveKind::Unknown {
                cmd: other.to_owned(),
                raw: clean.to_owned(),
            },
        };
        out.push(PcfDirective {
            line: line_no,
            kind,
        });
    }

    out
}

/// One iCE40 `set_io`, before it is matched against the design.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Ice40SetIo {
    pub line: usize,
    pub port: String,
    pub pin: String,
    /// `--warn-no-port` or `-nowarn`: skip the line if no port matches.
    pub warn_no_port: bool,
}

/// A `set_io` bound to one top-level port bit.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Ice40IoBinding {
    pub port: String,
    pub bit: usize,
    pub pin: String,
}

/// A PCF line that [`parse_ice40_set_io`] or [`bind_ice40_set_io`] rejects.
#[derive(Debug, Clone, PartialEq, Eq, thiserror::Error)]
#[error("PCF line {line}: {message}")]
pub struct Ice40PcfError {
    pub line: usize,
    pub message: String,
}

/// Parse a PnR-strict iCE40 `.pcf`: only `set_io [--warn-no-port | -nowarn]
/// <port> <pin>` lines. Any other flag, `set_frequency`, an unknown command or
/// a syntax error is rejected.
pub fn parse_ice40_set_io(src: &str) -> Result<Vec<Ice40SetIo>, Ice40PcfError> {
    let mut out = Vec::new();
    for dir in parse_ice40_pcf_directives(src) {
        let line = dir.line;
        let message = match dir.kind {
            PcfDirectiveKind::SetIo { port, pin, attrs } => {
                match attrs.keys().find(|k| *k != "WARN_NO_PORT") {
                    Some(key) => format!("unsupported PCF flag `{key}`"),
                    None => {
                        out.push(Ice40SetIo {
                            line,
                            warn_no_port: attrs.contains_key("WARN_NO_PORT"),
                            port,
                            pin,
                        });
                        continue;
                    }
                }
            }
            PcfDirectiveKind::SetFrequency { .. } => {
                "unsupported PCF command `set_frequency`".into()
            }
            PcfDirectiveKind::Unknown { cmd, .. } => format!("unsupported PCF command `{cmd}`"),
            PcfDirectiveKind::SyntaxError { message } => message,
        };
        return Err(Ice40PcfError { line, message });
    }
    Ok(out)
}

/// Name of bit `bit` of a `width`-bit top-level port: `port` for a 1-bit
/// port, `port[bit]` otherwise. This is nextpnr's IO cell name for a port
/// declared `[width-1:0]`; siloom's netlist drops other HDL ranges.
pub fn ice40_port_bit_name(port: &str, width: usize, bit: usize) -> String {
    if width == 1 {
        port.to_owned()
    } else {
        format!("{port}[{bit}]")
    }
}

/// Bind `set_io` lines to the design's top-level port bits, keyed by
/// [`ice40_port_bit_name`]. PnR and the verifier both call this, so they
/// cannot disagree on which pin a port bit uses.
///
/// Follows nextpnr-ice40 `apply_pcf` and `Context::getCellForPinConstraint`
/// on siloom's zero-based port-bit names (nextpnr also honours a Yosys port's
/// HDL range, such as bit `a[7]` of `[7:7]`; siloom's netlist does not keep
/// it): a name matches a port bit exactly, or, failing that, a trailing `[0]`
/// matches a 1-bit port. A second line for the same port bit is an error.
/// Ignored lines are skipped entirely, as in nextpnr, so their pins stay free.
///
/// Differences from nextpnr:
/// - A line that matches no port is an error unless it carries
///   `--warn-no-port` or `-nowarn`, so a constraint for a misspelled or
///   removed port fails. nextpnr only warns.
/// - Two ports on one pin are rejected here. nextpnr accepts the PCF and
///   fails later, when both IO cells need the same BEL.
/// - Names match top-level port bits only; nextpnr matches any cell name.
pub fn bind_ice40_set_io<'a>(
    set_io: &[Ice40SetIo],
    top_ports: impl IntoIterator<Item = (&'a str, usize)>,
) -> Result<BTreeMap<String, Ice40IoBinding>, Ice40PcfError> {
    let mut bits: BTreeMap<String, (&str, usize)> = BTreeMap::new();
    for (port, width) in top_ports {
        for bit in 0..width {
            bits.insert(ice40_port_bit_name(port, width, bit), (port, bit));
        }
    }
    let mut out: BTreeMap<String, Ice40IoBinding> = BTreeMap::new();
    let mut pin_users: BTreeMap<&str, &str> = BTreeMap::new();
    for io in set_io {
        let err = |message: String| Ice40PcfError {
            line: io.line,
            message,
        };
        let found = bits.get_key_value(io.port.as_str()).or_else(|| {
            io.port
                .strip_suffix("[0]")
                .and_then(|scalar| bits.get_key_value(scalar))
        });
        let Some((name, &(port, bit))) = found else {
            if io.warn_no_port {
                continue;
            }
            return Err(err(format!(
                "unknown port `{}` (not in top module; pass `--warn-no-port` if intentional)",
                io.port
            )));
        };
        if out.contains_key(name) {
            return Err(err(format!(
                "duplicate binding for port `{name}` (`{}`)",
                io.port
            )));
        }
        if let Some(prev) = pin_users.insert(&io.pin, &io.port) {
            return Err(err(format!(
                "duplicate binding for pin `{}` (already bound to `{prev}`)",
                io.pin
            )));
        }
        out.insert(
            name.clone(),
            Ice40IoBinding {
                port: port.to_owned(),
                bit,
                pin: io.pin.clone(),
            },
        );
    }
    Ok(out)
}

/// Parse an iCE40 `.pcf` constraint file into [`ParsedConstraints`].
///
/// Supports `set_io` with `--warn-no-port`, `-nowarn`, `-pullup <yes|no>`, and
/// `-pullup_resistor <val>`, and recognizes `set_frequency` as an unchecked directive.
pub fn parse_ice40_pcf(src: &str) -> ParsedConstraints {
    let mut out = ParsedConstraints::default();

    for dir in parse_ice40_pcf_directives(src) {
        let line_no = dir.line;
        match dir.kind {
            PcfDirectiveKind::SetIo { port, pin, attrs } => {
                out.requests.push(PinRequest {
                    port,
                    pins: vec![pin],
                    io_standard: None,
                    direction: None,
                    line: Some(line_no),
                    attrs,
                });
            }
            PcfDirectiveKind::SetFrequency { net } => {
                out.diagnostics.push(ReaderDiagnostic {
                    kind: ReaderDiagnosticKind::IgnoredDirective,
                    line: line_no,
                    port: net,
                    message:
                        "directive `set_frequency` is not validated by board electrical preflight"
                            .into(),
                });
            }
            PcfDirectiveKind::Unknown { cmd, raw } => {
                out.diagnostics.push(ReaderDiagnostic {
                    kind: ReaderDiagnosticKind::SyntaxError,
                    line: line_no,
                    port: None,
                    message: format!("unsupported PCF command `{cmd}` in `{raw}`"),
                });
            }
            PcfDirectiveKind::SyntaxError { message } => {
                out.diagnostics.push(ReaderDiagnostic {
                    kind: ReaderDiagnosticKind::SyntaxError,
                    line: line_no,
                    port: None,
                    message,
                });
            }
        }
    }

    out
}
