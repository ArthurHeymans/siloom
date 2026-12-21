//! Fail-closed SDC subset parser and constraint data model.

use serde::{Deserialize, Serialize};
use siloom_physdb::DelayPs;
use std::collections::{BTreeMap, BTreeSet};
use thiserror::Error;

/// Selector kind preserved from `[get_ports ...]`, `[get_nets ...]`, `[get_pins ...]`,
/// `[get_clocks ...]`, or bare identifiers.
#[derive(
    Debug, Default, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize,
)]
pub enum TargetKind {
    #[default]
    Any,
    Port,
    Net,
    Pin,
    Clock,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct ClockConstraint {
    pub name: String,
    pub target: String,
    pub period_ps: i32,
    #[serde(default)]
    pub waveform_ps: Option<(i32, i32)>,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct GeneratedClockConstraint {
    pub name: String,
    pub source: String,
    #[serde(default)]
    pub source_kind: TargetKind,
    pub target: String,
    #[serde(default)]
    pub target_kind: TargetKind,
    pub divide_by: u32,
    pub multiply_by: u32,
    /// Signed offset in millionths of a degree of the generated period.
    #[serde(default)]
    pub phase_udeg: i32,
}

/// Keep the decimal exact. Rounding to picoseconds before comparing active
/// edges can turn a narrow setup window into an entire clock period.
fn exact_decimal(value: &str, places: u32) -> Option<i64> {
    let unsigned = value.strip_prefix(['-', '+']).unwrap_or(value);
    let (whole, frac) = unsigned.split_once('.').unwrap_or((unsigned, ""));
    if whole.is_empty() && frac.is_empty()
        || !whole
            .bytes()
            .chain(frac.bytes())
            .all(|b| b.is_ascii_digit())
    {
        return None;
    }
    let frac = frac.trim_end_matches('0');
    let padding = places.checked_sub(u32::try_from(frac.len()).ok()?)?;
    let digits = whole.bytes().chain(frac.bytes()).try_fold(0i64, |n, b| {
        n.checked_mul(10)?.checked_add(i64::from(b - b'0'))
    })?;
    let scaled = digits.checked_mul(10i64.checked_pow(padding)?)?;
    Some(if value.starts_with('-') {
        -scaled
    } else {
        scaled
    })
}

/// One parsed `set_input_delay` or `set_output_delay` entry preserving its
/// exact selector kind so same-name port/net aliases are resolved before
/// merging or checking conflicts.
///
/// Unknown fields are rejected so the pre-`Option` layout (`delay`,
/// `has_min`, `has_max`) fails to load instead of losing both corners.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct IoDelayEntry {
    pub target: String,
    #[serde(default)]
    pub target_kind: TargetKind,
    pub clock: String,
    /// Hold-corner delay, `None` when the entry is `-max` only.
    pub min: Option<DelayPs>,
    /// Setup-corner delay, `None` when the entry is `-min` only.
    pub max: Option<DelayPs>,
}

/// Typed launch or capture selector used in path constraints.
#[derive(Debug, Clone, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub enum PathFilter {
    Clock(String),
    Port(String),
    Net(String),
    Cell(String),
    /// Packed flip-flop name, optionally ending in a single `*`.
    Register(String),
    Pin {
        cell: String,
        pin: String,
    },
    /// Bare identifier (not wrapped in `get_*`), matched against clocks, ports,
    /// nets, cells, or `cell/pin` pins.
    Any(String),
}

impl PathFilter {
    /// Specificity rank for multicycle precedence (higher = more specific).
    pub(crate) fn specificity(&self) -> u8 {
        match self {
            Self::Pin { .. } => 5,
            Self::Register(pattern) if pattern.ends_with('*') => 3,
            Self::Register(_) | Self::Cell(_) | Self::Net(_) | Self::Port(_) => 4,
            Self::Any(_) => 2,
            Self::Clock(_) => 1,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum ExceptionKind {
    FalsePath,
    FalseHold,
    MaxDelay(DelayPs),
    MinDelay(DelayPs),
    /// Independent register-bundle arrival spread, even across a timing cut.
    BusSkew(DelayPs),
    MulticycleSetup(u32),
    MulticycleHold(u32),
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct PathException {
    pub from: Vec<PathFilter>,
    pub to: Vec<PathFilter>,
    pub kind: ExceptionKind,
}

/// Early (min) and late (max) clock latency components in picoseconds.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct ClockLatency {
    pub source_early_ps: i32,
    pub source_late_ps: i32,
    pub network_early_ps: i32,
    pub network_late_ps: i32,
}

impl ClockLatency {
    pub const fn total_early_ps(self) -> i64 {
        self.source_early_ps as i64 + self.network_early_ps as i64
    }

    pub const fn total_late_ps(self) -> i64 {
        self.source_late_ps as i64 + self.network_late_ps as i64
    }
}

/// Setup and hold clock uncertainty margins in picoseconds (non-negative).
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct ClockUncertainty {
    pub setup_ps: i32,
    pub hold_ps: i32,
}

/// Explicitly supported SDC subset (fail-closed on unsupported commands/flags).
#[derive(Debug, Default, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct SdcConstraints {
    pub clocks: BTreeMap<String, ClockConstraint>,
    #[serde(default)]
    pub clock_target_kinds: BTreeMap<String, TargetKind>,
    #[serde(default)]
    pub input_delay_entries: Vec<IoDelayEntry>,
    #[serde(default)]
    pub output_delay_entries: Vec<IoDelayEntry>,
    #[serde(default)]
    pub clock_latencies: BTreeMap<String, ClockLatency>,
    #[serde(default)]
    pub clock_uncertainties: BTreeMap<String, ClockUncertainty>,
    #[serde(default)]
    pub generated_clocks: BTreeMap<String, GeneratedClockConstraint>,
    /// Each entry corresponds to one `set_clock_groups -asynchronous` command
    /// and holds its list of `-group` clock sets.
    #[serde(default)]
    pub async_clock_groups: Vec<Vec<BTreeSet<String>>>,
    /// Path cuts, cycle counts, delay bounds and skew checks in declaration order.
    #[serde(default)]
    pub exceptions: Vec<PathException>,
}

#[derive(Debug, Error)]
pub enum SdcError {
    #[error("unsupported SDC command `{0}` (failing loudly per contract)")]
    UnsupportedCommand(String),
    #[error("malformed SDC line: `{0}`")]
    Malformed(String),
    #[error("invalid clock period `{0}` ns (must be finite and > 0)")]
    InvalidPeriod(f64),
    #[error("invalid delay value `{0}` ns (must be finite and within i32 ps range)")]
    InvalidDelay(f64),
    #[error("wildcard patterns are not supported in SDC selector `{0}`")]
    UnsupportedWildcard(String),
    #[error("conflicting SDC constraint: {0}")]
    Conflict(String),
}

/// Logical lines after joining `\` continuations and stripping `#` comments.
fn preprocess_lines(src: &str) -> Vec<String> {
    let mut out = Vec::new();
    let mut current = String::new();
    for raw in src.lines() {
        let trimmed_end = raw.trim_end();
        if let Some(prefix) = trimmed_end.strip_suffix('\\') {
            current.push_str(prefix);
            current.push(' ');
        } else {
            current.push_str(raw);
            let stripped = strip_comment(&current);
            let clean = stripped.trim();
            if !clean.is_empty() {
                out.push(clean.to_owned());
            }
            current.clear();
        }
    }
    if !current.trim().is_empty() {
        let stripped = strip_comment(&current);
        let clean = stripped.trim();
        if !clean.is_empty() {
            out.push(clean.to_owned());
        }
    }
    out
}

fn strip_comment(line: &str) -> &str {
    let mut in_quotes = false;
    let mut brace_depth = 0usize;
    let mut bracket_depth = 0usize;
    let bytes = line.as_bytes();
    for (idx, ch) in line.char_indices() {
        match ch {
            '"' if brace_depth == 0 => in_quotes = !in_quotes,
            '{' if !in_quotes => brace_depth += 1,
            '}' if !in_quotes && brace_depth > 0 => brace_depth -= 1,
            '[' if !in_quotes && brace_depth == 0 => bracket_depth += 1,
            ']' if !in_quotes && brace_depth == 0 && bracket_depth > 0 => bracket_depth -= 1,
            '#' if !in_quotes && brace_depth == 0 && bracket_depth == 0 => return &line[..idx],
            '/' if !in_quotes
                && brace_depth == 0
                && bracket_depth == 0
                && (idx == 0 || bytes[idx - 1].is_ascii_whitespace())
                && bytes.get(idx + 1) == Some(&b'/') =>
            {
                return &line[..idx];
            }
            _ => {}
        }
    }
    line
}

/// Tokenize one SDC line, keeping `[...]`, `{...}`, and `"..."` grouped.
fn tokenize_line(line: &str) -> Result<Vec<String>, SdcError> {
    let mut tokens = Vec::new();
    let mut cur = String::new();
    let mut chars = line.chars().peekable();

    while let Some(&ch) = chars.peek() {
        if ch.is_whitespace() {
            chars.next();
            if !cur.is_empty() {
                tokens.push(std::mem::take(&mut cur));
            }
            continue;
        }
        match ch {
            '[' => {
                if !cur.is_empty() {
                    tokens.push(std::mem::take(&mut cur));
                }
                let mut depth = 0usize;
                let mut buf = String::new();
                for c in chars.by_ref() {
                    buf.push(c);
                    match c {
                        '[' => depth += 1,
                        ']' => {
                            depth -= 1;
                            if depth == 0 {
                                break;
                            }
                        }
                        _ => {}
                    }
                }
                if depth != 0 {
                    return Err(SdcError::Malformed(line.to_owned()));
                }
                tokens.push(buf);
            }
            '{' => {
                if !cur.is_empty() {
                    tokens.push(std::mem::take(&mut cur));
                }
                let mut depth = 0usize;
                let mut buf = String::new();
                for c in chars.by_ref() {
                    buf.push(c);
                    match c {
                        '{' => depth += 1,
                        '}' => {
                            depth -= 1;
                            if depth == 0 {
                                break;
                            }
                        }
                        _ => {}
                    }
                }
                if depth != 0 {
                    return Err(SdcError::Malformed(line.to_owned()));
                }
                tokens.push(buf);
            }
            '"' => {
                if !cur.is_empty() {
                    tokens.push(std::mem::take(&mut cur));
                }
                chars.next();
                let mut buf = String::new();
                let mut closed = false;
                for c in chars.by_ref() {
                    if c == '"' {
                        closed = true;
                        break;
                    }
                    buf.push(c);
                }
                if !closed {
                    return Err(SdcError::Malformed(line.to_owned()));
                }
                tokens.push(buf);
            }
            ']' | '}' => return Err(SdcError::Malformed(line.to_owned())),
            _ => {
                cur.push(ch);
                chars.next();
            }
        }
    }
    if !cur.is_empty() {
        tokens.push(cur);
    }
    Ok(tokens)
}

fn validate_selector_name(name: &str, line: &str) -> Result<(), SdcError> {
    if name.is_empty() {
        return Err(SdcError::Malformed(line.to_owned()));
    }
    if name.contains('*') || name.contains('?') {
        return Err(SdcError::UnsupportedWildcard(name.to_owned()));
    }
    // Reject nested Tcl command substitutions or braces inside selector names.
    // Allow bus bit selects like `data[0]`, but reject whitespace inside `[...]`
    // or tokens starting with `[` / `{` or containing `{` / `}`.
    if name.starts_with('[') || name.contains('{') || name.contains('}') {
        return Err(SdcError::Malformed(line.to_owned()));
    }
    if let Some(lbr) = name.find('[') {
        let rest = &name[lbr + 1..];
        let Some(rbr) = rest.find(']') else {
            return Err(SdcError::Malformed(line.to_owned()));
        };
        let inside = &rest[..rbr];
        // Only plain integer bus indices like `bus[0]` are valid inside a name.
        if inside.is_empty() || !inside.bytes().all(|b| b.is_ascii_digit()) {
            return Err(SdcError::Malformed(line.to_owned()));
        }
        if rest[rbr + 1..].contains('[') || rest[rbr + 1..].contains(']') {
            return Err(SdcError::Malformed(line.to_owned()));
        }
    } else if name.contains(']') {
        return Err(SdcError::Malformed(line.to_owned()));
    }
    Ok(())
}

/// Extract one or more names from a bare token, `{a b}`, or `"a"`.
fn parse_name_list(tok: &str, line: &str, registers: bool) -> Result<Vec<String>, SdcError> {
    let validate = |name: &str| {
        let literal = if registers {
            name.strip_suffix('*').unwrap_or(name)
        } else {
            name
        };
        validate_selector_name(literal, line)
    };
    let trimmed = tok.trim();
    if trimmed.starts_with('[') {
        // Nested Tcl command substitution like `[get_ports [get_nets foo]]` is unsupported.
        return Err(SdcError::Malformed(line.to_owned()));
    }
    if let Some(inner) = trimmed.strip_prefix('{').and_then(|s| s.strip_suffix('}')) {
        if inner.contains('{') || inner.contains('}') {
            return Err(SdcError::Malformed(line.to_owned()));
        }
        let items: Vec<String> = inner
            .split_whitespace()
            .map(|s| s.trim_matches('"').to_owned())
            .filter(|s| !s.is_empty())
            .collect();
        if items.is_empty() {
            return Err(SdcError::Malformed(line.to_owned()));
        }
        for item in &items {
            validate(item)?;
        }
        Ok(items)
    } else {
        let clean = trimmed.trim_matches('"');
        validate(clean)?;
        Ok(vec![clean.to_owned()])
    }
}

/// Parse a `[get_* ...]` query into `(query_cmd, names)`.
fn parse_bracket_query(tok: &str, line: &str) -> Result<(String, Vec<String>), SdcError> {
    let inner = tok
        .strip_prefix('[')
        .and_then(|s| s.strip_suffix(']'))
        .ok_or_else(|| SdcError::Malformed(line.to_owned()))?
        .trim();
    let parts = tokenize_line(inner)?;
    if parts.len() < 2 {
        return Err(SdcError::Malformed(line.to_owned()));
    }
    let cmd = parts[0].as_str();
    if !matches!(
        cmd,
        "get_nets" | "get_ports" | "get_pins" | "get_cells" | "get_clocks" | "get_regs"
    ) {
        return Err(SdcError::UnsupportedCommand(cmd.to_owned()));
    }
    let mut names = Vec::new();
    for arg in &parts[1..] {
        if arg.starts_with('-') {
            return Err(SdcError::UnsupportedCommand(format!("{cmd} {arg}")));
        }
        names.extend(parse_name_list(arg, line, cmd == "get_regs")?);
    }
    if names.is_empty() {
        return Err(SdcError::Malformed(line.to_owned()));
    }
    Ok((cmd.to_owned(), names))
}

fn query_cmd_to_target_kind(cmd: &str) -> TargetKind {
    match cmd {
        "get_ports" => TargetKind::Port,
        "get_nets" => TargetKind::Net,
        "get_pins" => TargetKind::Pin,
        "get_clocks" => TargetKind::Clock,
        _ => TargetKind::Any,
    }
}

fn parse_single_target(
    tok: &str,
    allowed_queries: &[&str],
    line: &str,
) -> Result<(TargetKind, String), SdcError> {
    let (kind, list) = parse_target_list(tok, allowed_queries, line)?;
    if list.len() != 1 {
        return Err(SdcError::Malformed(line.to_owned()));
    }
    Ok((kind, list.into_iter().next().unwrap()))
}

fn parse_target_list(
    tok: &str,
    allowed_queries: &[&str],
    line: &str,
) -> Result<(TargetKind, Vec<String>), SdcError> {
    if tok.starts_with('[') {
        let (cmd, names) = parse_bracket_query(tok, line)?;
        if !allowed_queries.contains(&cmd.as_str()) {
            return Err(SdcError::UnsupportedCommand(cmd));
        }
        Ok((query_cmd_to_target_kind(&cmd), names))
    } else {
        Ok((TargetKind::Any, parse_name_list(tok, line, false)?))
    }
}

fn parse_pin_spec(raw: &str, line: &str) -> Result<PathFilter, SdcError> {
    let Some((cell, pin)) = raw.rsplit_once('/') else {
        return Err(SdcError::Malformed(line.to_owned()));
    };
    if cell.is_empty() || pin.is_empty() {
        return Err(SdcError::Malformed(line.to_owned()));
    }
    Ok(PathFilter::Pin {
        cell: cell.to_owned(),
        pin: pin.to_owned(),
    })
}

fn parse_path_filters(tok: &str, line: &str) -> Result<Vec<PathFilter>, SdcError> {
    if tok.starts_with('[') {
        let (cmd, names) = parse_bracket_query(tok, line)?;
        let mut filters = Vec::with_capacity(names.len());
        for name in names {
            let f = match cmd.as_str() {
                "get_clocks" => PathFilter::Clock(name),
                "get_ports" => PathFilter::Port(name),
                "get_nets" => PathFilter::Net(name),
                "get_cells" => PathFilter::Cell(name),
                "get_regs" => PathFilter::Register(name),
                "get_pins" => parse_pin_spec(&name, line)?,
                _ => return Err(SdcError::UnsupportedCommand(cmd)),
            };
            filters.push(f);
        }
        Ok(filters)
    } else {
        let names = parse_name_list(tok, line, false)?;
        Ok(names.into_iter().map(PathFilter::Any).collect())
    }
}

fn ns_to_ps_checked(ns: f64) -> Result<i32, SdcError> {
    if !ns.is_finite() {
        return Err(SdcError::InvalidDelay(ns));
    }
    let ps = (ns * 1000.0).round();
    if ps < f64::from(i32::MIN) || ps > f64::from(i32::MAX) {
        return Err(SdcError::InvalidDelay(ns));
    }
    Ok(ps as i32)
}

fn parse_delay_ps(raw: &str, line: &str) -> Result<i32, SdcError> {
    let parsed: f64 = raw
        .parse()
        .map_err(|_| SdcError::Malformed(line.to_owned()))?;
    ns_to_ps_checked(parsed)
}

fn parse_period_ps(raw: &str, line: &str) -> Result<i32, SdcError> {
    let parsed: f64 = raw
        .parse()
        .map_err(|_| SdcError::Malformed(line.to_owned()))?;
    if !parsed.is_finite() || parsed <= 0.0 {
        return Err(SdcError::InvalidPeriod(parsed));
    }
    let ps = (parsed * 1000.0).round();
    if ps < 1.0 || ps > f64::from(i32::MAX) {
        return Err(SdcError::InvalidPeriod(parsed));
    }
    Ok(ps as i32)
}

/// Validate a non-constraint Gowin `report_timing` directive before ignoring it:
/// reject multi-command lines (`;`), unknown options, missing values, and arbitrary
/// `[cmd]` substitutions so a chained constraint like `report_timing -setup; create_clock ...`
/// can never be silently discarded.
fn validate_report_timing(toks: &[String], line: &str) -> Result<(), SdcError> {
    if toks.iter().any(|t| t.contains(';')) {
        return Err(SdcError::Malformed(line.to_owned()));
    }
    let mut i = 1;
    while i < toks.len() {
        match toks[i].as_str() {
            "-setup" | "-hold" | "-summary" | "-detail" | "-append" => {
                i += 1;
            }
            "-from_clock" | "-to_clock" | "-from" | "-to" => {
                i += 1;
                let v = toks
                    .get(i)
                    .ok_or_else(|| SdcError::Malformed(line.to_owned()))?;
                if let Some(inner) = v.strip_prefix('[').and_then(|s| s.strip_suffix(']')) {
                    let qtoks = tokenize_line(inner)?;
                    let Some(qcmd) = qtoks.first().map(String::as_str) else {
                        return Err(SdcError::Malformed(line.to_owned()));
                    };
                    if !matches!(qcmd, "get_clocks" | "get_ports" | "get_nets" | "get_pins")
                        || qtoks.len() < 2
                        || qtoks.iter().any(|t| t.contains(';') || t.starts_with('['))
                    {
                        return Err(SdcError::UnsupportedCommand(qcmd.to_owned()));
                    }
                } else if v.starts_with('-') || v.contains('[') || v.contains(']') {
                    return Err(SdcError::Malformed(line.to_owned()));
                }
                i += 1;
            }
            "-max_paths" | "-max_common_paths" | "-nworst" => {
                i += 1;
                let v = toks
                    .get(i)
                    .ok_or_else(|| SdcError::Malformed(line.to_owned()))?;
                if v.parse::<u32>().is_err() {
                    return Err(SdcError::Malformed(line.to_owned()));
                }
                i += 1;
            }
            "-file" => {
                i += 1;
                let v = toks
                    .get(i)
                    .ok_or_else(|| SdcError::Malformed(line.to_owned()))?;
                if v.starts_with('-') || v.contains('[') || v.contains(']') {
                    return Err(SdcError::Malformed(line.to_owned()));
                }
                i += 1;
            }
            other => {
                return Err(SdcError::UnsupportedCommand(format!(
                    "report_timing {other}"
                )));
            }
        }
    }
    Ok(())
}

impl SdcConstraints {
    /// Parse the supported SDC subset:
    /// - `create_clock -period <ns> [-name <n>] <target>`
    /// - `create_generated_clock -source <src> [-divide_by <d>] [-multiply_by <m>] [-phase <degrees>] [-name <n>] <target>`
    /// - `set_input_delay -clock <clk> [-min] [-max] <ns> <target>`
    /// - `set_output_delay -clock <clk> [-min] [-max] <ns> <target>`
    /// - `set_clock_groups -asynchronous -group <clks> [-group <clks> ...]`
    /// - `set_false_path [-hold] [-from <objs>] [-to <objs>]`
    /// - `set_max_delay` or `set_min_delay` with `-from` and/or `-to`, delay in ns
    /// - `set_bus_skew -from [get_regs ...] -to [get_regs ...] <ns>`
    /// - `set_multicycle_path [-setup | -hold] [-from <objs>] [-to <objs>] <n>`
    ///
    /// Only `get_regs` accepts a trailing `*` after a literal prefix. Unsupported
    /// commands, flags, other wildcards and nested Tcl fail closed.
    pub fn parse_subset(src: &str) -> Result<Self, SdcError> {
        let mut out = Self::default();
        for line in preprocess_lines(src) {
            let toks = tokenize_line(&line)?;
            if toks.is_empty() {
                continue;
            }
            match toks[0].as_str() {
                "create_clock" => out.parse_create_clock(&toks, &line)?,
                "create_generated_clock" => out.parse_create_generated_clock(&toks, &line)?,
                "set_input_delay" => out.parse_io_delay(&toks, &line, true)?,
                "set_output_delay" => out.parse_io_delay(&toks, &line, false)?,
                "set_clock_groups" => out.parse_clock_groups(&toks, &line)?,
                "set_false_path" | "set_min_delay" | "set_max_delay" | "set_bus_skew" => {
                    out.parse_path_check(&toks, &line)?
                }
                "set_multicycle_path" => out.parse_multicycle_path(&toks, &line)?,
                "set_clock_latency" => out.parse_clock_latency(&toks, &line)?,
                "set_clock_uncertainty" => out.parse_clock_uncertainty(&toks, &line)?,
                // Non-constraint reporting directive emitted by Gowin EDA `.sdc` files.
                "report_timing" => validate_report_timing(&toks, &line)?,
                other => return Err(SdcError::UnsupportedCommand(other.to_owned())),
            }
        }
        Ok(out)
    }

    fn parse_create_clock(&mut self, toks: &[String], line: &str) -> Result<(), SdcError> {
        let mut period_ps: Option<i32> = None;
        let mut name: Option<String> = None;
        let mut waveform_ps: Option<(i32, i32)> = None;
        let mut target: Option<(TargetKind, String)> = None;
        let mut i = 1;
        while i < toks.len() {
            match toks[i].as_str() {
                "-period" => {
                    if period_ps.is_some() {
                        return Err(SdcError::Malformed(line.to_owned()));
                    }
                    i += 1;
                    let v = toks
                        .get(i)
                        .ok_or_else(|| SdcError::Malformed(line.to_owned()))?;
                    period_ps = Some(parse_period_ps(v, line)?);
                }
                "-name" => {
                    if name.is_some() {
                        return Err(SdcError::Malformed(line.to_owned()));
                    }
                    i += 1;
                    let v = toks
                        .get(i)
                        .ok_or_else(|| SdcError::Malformed(line.to_owned()))?;
                    let (_, clean) = parse_single_target(v, &[], line)?;
                    name = Some(clean);
                }
                "-waveform" => {
                    if waveform_ps.is_some() {
                        return Err(SdcError::Malformed(line.to_owned()));
                    }
                    i += 1;
                    let v = toks
                        .get(i)
                        .ok_or_else(|| SdcError::Malformed(line.to_owned()))?;
                    let edges = parse_name_list(v, line, false)?;
                    if edges.len() != 2 {
                        return Err(SdcError::Malformed(line.to_owned()));
                    }
                    let rise = parse_delay_ps(&edges[0], line)?;
                    let fall = parse_delay_ps(&edges[1], line)?;
                    if rise < 0 || fall <= rise {
                        return Err(SdcError::Malformed(line.to_owned()));
                    }
                    waveform_ps = Some((rise, fall));
                }
                other if other.starts_with('-') => {
                    return Err(SdcError::UnsupportedCommand(format!(
                        "create_clock {other}"
                    )));
                }
                other => {
                    if target.is_some() {
                        return Err(SdcError::Malformed(line.to_owned()));
                    }
                    target = Some(parse_single_target(
                        other,
                        &["get_nets", "get_ports", "get_pins"],
                        line,
                    )?);
                }
            }
            i += 1;
        }
        let period_ps = period_ps.ok_or_else(|| SdcError::Malformed(line.to_owned()))?;
        if let Some((_, fall)) = waveform_ps
            && fall >= period_ps
        {
            return Err(SdcError::Malformed(line.to_owned()));
        }
        let (tgt_kind, tgt) = target.ok_or_else(|| SdcError::Malformed(line.to_owned()))?;
        let clk_name = name.unwrap_or_else(|| tgt.clone());
        if self.clocks.contains_key(&clk_name) || self.generated_clocks.contains_key(&clk_name) {
            return Err(SdcError::Conflict(format!(
                "duplicate clock name `{clk_name}`"
            )));
        }
        self.clock_target_kinds.insert(clk_name.clone(), tgt_kind);
        self.clocks.insert(
            clk_name.clone(),
            ClockConstraint {
                name: clk_name,
                target: tgt,
                period_ps,
                waveform_ps,
            },
        );
        Ok(())
    }

    fn parse_clock_latency(&mut self, toks: &[String], line: &str) -> Result<(), SdcError> {
        let mut is_source = false;
        let mut is_early = false;
        let mut is_late = false;
        let mut latency_ps: Option<i32> = None;
        let mut targets: Option<Vec<String>> = None;
        let mut i = 1;
        while i < toks.len() {
            match toks[i].as_str() {
                "-source" => is_source = true,
                "-early" | "-min" => is_early = true,
                "-late" | "-max" => is_late = true,
                "-rise" | "-fall" => {
                    return Err(SdcError::UnsupportedCommand(format!(
                        "set_clock_latency {}",
                        toks[i]
                    )));
                }
                other if other.starts_with('-') => {
                    return Err(SdcError::UnsupportedCommand(format!(
                        "set_clock_latency {other}"
                    )));
                }
                other => {
                    if latency_ps.is_none() {
                        latency_ps = Some(parse_delay_ps(other, line)?);
                    } else if targets.is_none() {
                        let (_, names) = parse_target_list(
                            other,
                            &["get_clocks", "get_ports", "get_nets", "get_pins"],
                            line,
                        )?;
                        targets = Some(names);
                    } else {
                        return Err(SdcError::Malformed(line.to_owned()));
                    }
                }
            }
            i += 1;
        }
        if is_early && is_late {
            return Err(SdcError::Malformed(line.to_owned()));
        }
        let latency_ps = latency_ps.ok_or_else(|| SdcError::Malformed(line.to_owned()))?;
        let targets = targets.ok_or_else(|| SdcError::Malformed(line.to_owned()))?;
        let apply_early = is_early || !is_late;
        let apply_late = is_late || !is_early;
        for clk in targets {
            let entry = self.clock_latencies.entry(clk).or_default();
            if is_source {
                if apply_early {
                    entry.source_early_ps = latency_ps;
                }
                if apply_late {
                    entry.source_late_ps = latency_ps;
                }
            } else {
                if apply_early {
                    entry.network_early_ps = latency_ps;
                }
                if apply_late {
                    entry.network_late_ps = latency_ps;
                }
            }
        }
        Ok(())
    }

    fn parse_clock_uncertainty(&mut self, toks: &[String], line: &str) -> Result<(), SdcError> {
        let mut is_setup = false;
        let mut is_hold = false;
        let mut uncertainty_ps: Option<i32> = None;
        let mut targets: Option<Vec<String>> = None;
        let mut i = 1;
        while i < toks.len() {
            match toks[i].as_str() {
                "-setup" => is_setup = true,
                "-hold" => is_hold = true,
                other if other.starts_with('-') => {
                    return Err(SdcError::UnsupportedCommand(format!(
                        "set_clock_uncertainty {other}"
                    )));
                }
                other => {
                    if uncertainty_ps.is_none() {
                        let ps = parse_delay_ps(other, line)?;
                        if ps < 0 {
                            return Err(SdcError::Malformed(line.to_owned()));
                        }
                        uncertainty_ps = Some(ps);
                    } else if targets.is_none() {
                        let (_, names) = parse_target_list(other, &["get_clocks"], line)?;
                        targets = Some(names);
                    } else {
                        return Err(SdcError::Malformed(line.to_owned()));
                    }
                }
            }
            i += 1;
        }
        if is_setup && is_hold {
            return Err(SdcError::Malformed(line.to_owned()));
        }
        let uncertainty_ps = uncertainty_ps.ok_or_else(|| SdcError::Malformed(line.to_owned()))?;
        let targets = targets.ok_or_else(|| SdcError::Malformed(line.to_owned()))?;
        let apply_setup = is_setup || !is_hold;
        let apply_hold = is_hold || !is_setup;
        for clk in targets {
            let entry = self.clock_uncertainties.entry(clk).or_default();
            if apply_setup {
                entry.setup_ps = uncertainty_ps;
            }
            if apply_hold {
                entry.hold_ps = uncertainty_ps;
            }
        }
        Ok(())
    }

    fn parse_create_generated_clock(
        &mut self,
        toks: &[String],
        line: &str,
    ) -> Result<(), SdcError> {
        let mut source: Option<(TargetKind, String)> = None;
        let mut divide_by: Option<u32> = None;
        let mut multiply_by: Option<u32> = None;
        let mut phase = None;
        let mut name: Option<String> = None;
        let mut target: Option<(TargetKind, String)> = None;
        let mut i = 1;
        while i < toks.len() {
            match toks[i].as_str() {
                "-source" => {
                    if source.is_some() {
                        return Err(SdcError::Malformed(line.to_owned()));
                    }
                    i += 1;
                    let v = toks
                        .get(i)
                        .ok_or_else(|| SdcError::Malformed(line.to_owned()))?;
                    source = Some(parse_single_target(
                        v,
                        &["get_nets", "get_ports", "get_pins"],
                        line,
                    )?);
                }
                "-phase" => {
                    i += 1;
                    if phase.is_some() {
                        return Err(SdcError::Malformed(line.to_owned()));
                    }
                    phase = Some(
                        toks.get(i)
                            .and_then(|v| exact_decimal(v, 6))
                            .map(|angle| (angle % 360_000_000) as i32)
                            .ok_or_else(|| SdcError::Malformed(line.to_owned()))?,
                    );
                }
                "-divide_by" => {
                    if divide_by.is_some() {
                        return Err(SdcError::Malformed(line.to_owned()));
                    }
                    i += 1;
                    let v = toks
                        .get(i)
                        .ok_or_else(|| SdcError::Malformed(line.to_owned()))?;
                    let d: u32 = v
                        .parse()
                        .map_err(|_| SdcError::Malformed(line.to_owned()))?;
                    if d == 0 {
                        return Err(SdcError::Malformed(line.to_owned()));
                    }
                    divide_by = Some(d);
                }
                "-multiply_by" => {
                    if multiply_by.is_some() {
                        return Err(SdcError::Malformed(line.to_owned()));
                    }
                    i += 1;
                    let v = toks
                        .get(i)
                        .ok_or_else(|| SdcError::Malformed(line.to_owned()))?;
                    let m: u32 = v
                        .parse()
                        .map_err(|_| SdcError::Malformed(line.to_owned()))?;
                    if m == 0 {
                        return Err(SdcError::Malformed(line.to_owned()));
                    }
                    multiply_by = Some(m);
                }
                "-name" => {
                    if name.is_some() {
                        return Err(SdcError::Malformed(line.to_owned()));
                    }
                    i += 1;
                    let v = toks
                        .get(i)
                        .ok_or_else(|| SdcError::Malformed(line.to_owned()))?;
                    let (_, clean) = parse_single_target(v, &[], line)?;
                    name = Some(clean);
                }
                other if other.starts_with('-') => {
                    return Err(SdcError::UnsupportedCommand(format!(
                        "create_generated_clock {other}"
                    )));
                }
                other => {
                    if target.is_some() {
                        return Err(SdcError::Malformed(line.to_owned()));
                    }
                    target = Some(parse_single_target(
                        other,
                        &["get_nets", "get_ports", "get_pins"],
                        line,
                    )?);
                }
            }
            i += 1;
        }
        if divide_by.is_none() && multiply_by.is_none() {
            return Err(SdcError::Malformed(line.to_owned()));
        }
        let (src_kind, src) = source.ok_or_else(|| SdcError::Malformed(line.to_owned()))?;
        let (tgt_kind, tgt) = target.ok_or_else(|| SdcError::Malformed(line.to_owned()))?;
        let clk_name = name.unwrap_or_else(|| tgt.clone());
        if self.clocks.contains_key(&clk_name) || self.generated_clocks.contains_key(&clk_name) {
            return Err(SdcError::Conflict(format!(
                "duplicate clock name `{clk_name}`"
            )));
        }
        self.generated_clocks.insert(
            clk_name.clone(),
            GeneratedClockConstraint {
                name: clk_name,
                source: src,
                source_kind: src_kind,
                target: tgt,
                target_kind: tgt_kind,
                divide_by: divide_by.unwrap_or(1),
                multiply_by: multiply_by.unwrap_or(1),
                phase_udeg: phase.unwrap_or(0),
            },
        );
        Ok(())
    }

    fn parse_io_delay(
        &mut self,
        toks: &[String],
        line: &str,
        is_input: bool,
    ) -> Result<(), SdcError> {
        let cmd = if is_input {
            "set_input_delay"
        } else {
            "set_output_delay"
        };
        let mut clock: Option<String> = None;
        let mut flag_min = false;
        let mut flag_max = false;
        let mut delay_ps: Option<i32> = None;
        let mut targets: Option<(TargetKind, Vec<String>)> = None;
        let mut i = 1;
        while i < toks.len() {
            match toks[i].as_str() {
                "-clock" => {
                    if clock.is_some() {
                        return Err(SdcError::Malformed(line.to_owned()));
                    }
                    i += 1;
                    let v = toks
                        .get(i)
                        .ok_or_else(|| SdcError::Malformed(line.to_owned()))?;
                    let (_, clk_name) = parse_single_target(v, &["get_clocks"], line)?;
                    clock = Some(clk_name);
                }
                "-min" => {
                    if flag_min {
                        return Err(SdcError::Malformed(line.to_owned()));
                    }
                    flag_min = true;
                }
                "-max" => {
                    if flag_max {
                        return Err(SdcError::Malformed(line.to_owned()));
                    }
                    flag_max = true;
                }
                other
                    if other.starts_with('-')
                        && !(delay_ps.is_none() && other.parse::<f64>().is_ok()) =>
                {
                    return Err(SdcError::UnsupportedCommand(format!("{cmd} {other}")));
                }
                other => {
                    if delay_ps.is_none() {
                        let parsed: f64 = other
                            .parse()
                            .map_err(|_| SdcError::Malformed(line.to_owned()))?;
                        delay_ps = Some(ns_to_ps_checked(parsed)?);
                    } else if targets.is_none() {
                        targets = Some(parse_target_list(other, &["get_ports", "get_nets"], line)?);
                    } else {
                        return Err(SdcError::Malformed(line.to_owned()));
                    }
                }
            }
            i += 1;
        }
        let clk = clock.ok_or_else(|| SdcError::Malformed(line.to_owned()))?;
        let val = delay_ps.ok_or_else(|| SdcError::Malformed(line.to_owned()))?;
        let (tgt_kind, tgts) = targets.ok_or_else(|| SdcError::Malformed(line.to_owned()))?;
        let min = (flag_min || !flag_max).then_some(DelayPs(val));
        let max = (flag_max || !flag_min).then_some(DelayPs(val));

        let entries_vec = if is_input {
            &mut self.input_delay_entries
        } else {
            &mut self.output_delay_entries
        };

        for tgt in tgts {
            entries_vec.push(IoDelayEntry {
                target: tgt,
                target_kind: tgt_kind,
                clock: clk.clone(),
                min,
                max,
            });
        }
        Ok(())
    }

    fn parse_clock_groups(&mut self, toks: &[String], line: &str) -> Result<(), SdcError> {
        let mut is_async = false;
        let mut groups: Vec<BTreeSet<String>> = Vec::new();
        let mut i = 1;
        while i < toks.len() {
            match toks[i].as_str() {
                "-asynchronous" => {
                    if is_async {
                        return Err(SdcError::Malformed(line.to_owned()));
                    }
                    is_async = true;
                }
                "-group" => {
                    i += 1;
                    let v = toks
                        .get(i)
                        .ok_or_else(|| SdcError::Malformed(line.to_owned()))?;
                    let (_, names) = parse_target_list(v, &["get_clocks"], line)?;
                    let set: BTreeSet<String> = names.into_iter().collect();
                    groups.push(set);
                }
                other if other.starts_with('-') => {
                    return Err(SdcError::UnsupportedCommand(format!(
                        "set_clock_groups {other}"
                    )));
                }
                _ => return Err(SdcError::Malformed(line.to_owned())),
            }
            i += 1;
        }
        if !is_async || groups.is_empty() {
            return Err(SdcError::Malformed(line.to_owned()));
        }
        self.async_clock_groups.push(groups);
        Ok(())
    }

    fn parse_path_check(&mut self, toks: &[String], line: &str) -> Result<(), SdcError> {
        let cmd = toks[0].as_str();
        let mut kind = None;
        let mut from: Vec<PathFilter> = Vec::new();
        let mut to: Vec<PathFilter> = Vec::new();
        let mut has_from = false;
        let mut has_to = false;
        let mut i = 1;
        while i < toks.len() {
            match toks[i].as_str() {
                "-from" => {
                    if has_from {
                        return Err(SdcError::Malformed(line.to_owned()));
                    }
                    has_from = true;
                    i += 1;
                    let v = toks
                        .get(i)
                        .ok_or_else(|| SdcError::Malformed(line.to_owned()))?;
                    from = parse_path_filters(v, line)?;
                }
                "-to" => {
                    if has_to {
                        return Err(SdcError::Malformed(line.to_owned()));
                    }
                    has_to = true;
                    i += 1;
                    let v = toks
                        .get(i)
                        .ok_or_else(|| SdcError::Malformed(line.to_owned()))?;
                    to = parse_path_filters(v, line)?;
                }
                "-hold" if cmd == "set_false_path" && kind.is_none() => {
                    kind = Some(ExceptionKind::FalseHold)
                }
                value if cmd != "set_false_path" && kind.is_none() => {
                    // Both a fractional ps and float underflow could silently loosen a bound.
                    let ps = exact_decimal(value, 3)
                        .and_then(|v| i32::try_from(v).ok())
                        .ok_or_else(|| {
                            if value.starts_with('-') {
                                SdcError::UnsupportedCommand(format!("{cmd} {value}"))
                            } else {
                                SdcError::Malformed(line.to_owned())
                            }
                        })?;
                    kind = Some(match cmd {
                        "set_min_delay" => ExceptionKind::MinDelay(DelayPs(ps)),
                        "set_max_delay" => ExceptionKind::MaxDelay(DelayPs(ps)),
                        "set_bus_skew" if ps >= 0 => ExceptionKind::BusSkew(DelayPs(ps)),
                        _ => return Err(SdcError::Malformed(line.to_owned())),
                    });
                }
                other if other.starts_with('-') => {
                    return Err(SdcError::UnsupportedCommand(format!("{cmd} {other}")));
                }
                _ => return Err(SdcError::Malformed(line.to_owned())),
            }
            i += 1;
        }
        if !has_from && !has_to {
            return Err(SdcError::Malformed(line.to_owned()));
        }
        if cmd == "set_bus_skew"
            && (!has_from
                || !has_to
                || !from
                    .iter()
                    .chain(&to)
                    .all(|f| matches!(f, PathFilter::Register(_))))
        {
            return Err(SdcError::Malformed(line.to_owned()));
        }
        let kind = match (cmd, kind) {
            ("set_false_path", None) => ExceptionKind::FalsePath,
            (_, Some(kind)) => kind,
            _ => return Err(SdcError::Malformed(line.to_owned())),
        };
        self.exceptions.push(PathException { from, to, kind });
        Ok(())
    }

    fn parse_multicycle_path(&mut self, toks: &[String], line: &str) -> Result<(), SdcError> {
        let mut is_setup = false;
        let mut is_hold = false;
        let mut from: Vec<PathFilter> = Vec::new();
        let mut to: Vec<PathFilter> = Vec::new();
        let mut has_from = false;
        let mut has_to = false;
        let mut multiplier: Option<u32> = None;
        let mut i = 1;
        while i < toks.len() {
            match toks[i].as_str() {
                "-setup" => {
                    if is_setup || is_hold {
                        return Err(SdcError::Malformed(line.to_owned()));
                    }
                    is_setup = true;
                }
                "-hold" => {
                    if is_setup || is_hold {
                        return Err(SdcError::Malformed(line.to_owned()));
                    }
                    is_hold = true;
                }
                "-from" => {
                    if has_from {
                        return Err(SdcError::Malformed(line.to_owned()));
                    }
                    has_from = true;
                    i += 1;
                    let v = toks
                        .get(i)
                        .ok_or_else(|| SdcError::Malformed(line.to_owned()))?;
                    from = parse_path_filters(v, line)?;
                }
                "-to" => {
                    if has_to {
                        return Err(SdcError::Malformed(line.to_owned()));
                    }
                    has_to = true;
                    i += 1;
                    let v = toks
                        .get(i)
                        .ok_or_else(|| SdcError::Malformed(line.to_owned()))?;
                    to = parse_path_filters(v, line)?;
                }
                other if other.starts_with('-') => {
                    return Err(SdcError::UnsupportedCommand(format!(
                        "set_multicycle_path {other}"
                    )));
                }
                other => {
                    if multiplier.is_some() {
                        return Err(SdcError::Malformed(line.to_owned()));
                    }
                    let m: u32 = other
                        .parse()
                        .map_err(|_| SdcError::Malformed(line.to_owned()))?;
                    multiplier = Some(m);
                }
            }
            i += 1;
        }
        let mult = multiplier.ok_or_else(|| SdcError::Malformed(line.to_owned()))?;
        let kind = if is_hold {
            ExceptionKind::MulticycleHold(mult)
        } else {
            if mult == 0 {
                return Err(SdcError::Malformed(line.to_owned()));
            }
            ExceptionKind::MulticycleSetup(mult)
        };
        self.exceptions.push(PathException { from, to, kind });
        Ok(())
    }
}
