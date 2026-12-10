//! Line-preserving constraint trimming and fail-closed identifier rewriting for PCF, CST, and SDC files.

use crate::bundle::{PinConstraints, PinFormat};
use crate::error::ReproError;
use std::collections::{BTreeMap, BTreeSet};

/// Identifiers that disappeared between a before/after netlist snapshot during reduction.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct RemovedRefs {
    /// Physical top ports (and bus bits) that were removed.
    pub ports: BTreeSet<String>,
    /// Timing-resolvable net/port names (canonical IR nets + numeric top-port bits) that
    /// disappeared or retargeted to a different bit during reduction.
    pub timing_targets: BTreeSet<String>,
    /// Timing-resolvable net/port names that existed before reduction and still resolve to
    /// the exact same numeric bit after reduction.
    pub surviving_timing_targets: BTreeSet<String>,
    /// Cell instance names that were removed.
    pub cells: BTreeSet<String>,
}

impl RemovedRefs {
    /// Returns `true` if no ports, timing targets, or cells were removed.
    pub fn is_empty(&self) -> bool {
        self.ports.is_empty() && self.timing_targets.is_empty() && self.cells.is_empty()
    }
}

/// Split an optional `[index]` bus suffix from a signal name.
///
/// For example `"cnt[11]"` -> `("cnt", Some("[11]"))`, while `"clk"` -> `("clk", None)`.
fn split_bus_suffix(token: &str) -> (&str, Option<&str>) {
    if let Some(open) = token.rfind('[')
        && token.ends_with(']')
        && open > 0
    {
        let idx = &token[open + 1..token.len() - 1];
        if !idx.is_empty() && idx.bytes().all(|b| b.is_ascii_digit()) {
            return (&token[..open], Some(&token[open..]));
        }
    }
    (token, None)
}

/// Resolve a signal token against a set of known names (exact match first, then bus base).
fn matches_name_set(token: &str, names: &BTreeSet<String>) -> bool {
    if names.contains(token) {
        return true;
    }
    let (base, suffix) = split_bus_suffix(token);
    suffix.is_some() && names.contains(base)
}

/// Rewrite a signal token using `rename_map` (exact match first, then bus base + preserved `[idx]`).
fn rewrite_signal_token(token: &str, rename_map: &BTreeMap<String, String>) -> Option<String> {
    if let Some(mapped) = rename_map.get(token) {
        return Some(mapped.clone());
    }
    let (base, suffix) = split_bus_suffix(token);
    if let Some(sfx) = suffix
        && let Some(mapped) = rename_map.get(base)
    {
        return Some(format!("{mapped}{sfx}"));
    }
    None
}

/// Strictly parse a PCF `set_io [--warn-no-port] <signal> <pin>` line and return the signal span.
fn pcf_signal_span(line: &str) -> Option<(usize, usize)> {
    let code = line.split('#').next().unwrap_or("");
    let tokens = tokenize_spans(code);
    if tokens.first().map(|&(s, e)| &code[s..e]) != Some("set_io") {
        return None;
    }
    match tokens.len() {
        3 => {
            let (s, e) = tokens[1];
            let (ps, pe) = tokens[2];
            if code[s..e].starts_with('-') || code[ps..pe].starts_with('-') {
                return None;
            }
            Some((s, e))
        }
        4 => {
            let flag = &code[tokens[1].0..tokens[1].1];
            if flag != "--warn-no-port" {
                return None;
            }
            let (s, e) = tokens[2];
            let (ps, pe) = tokens[3];
            if code[s..e].starts_with('-') || code[ps..pe].starts_with('-') {
                return None;
            }
            Some((s, e))
        }
        _ => None,
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum CstTargetKind {
    PortOnly,
    NetOrPort,
}

/// Extract the target byte span (inside quotes if quoted, or the bare token) for Gowin CST
/// `IO_LOC`, `IO_PORT`, or `CLOCK_LOC` statements.
fn cst_target_span(line: &str) -> Option<(usize, usize, CstTargetKind)> {
    let code = line.split("//").next().unwrap_or("");
    let code_no_semi = code.trim_end().trim_end_matches(';');
    let tokens = tokenize_spans(code_no_semi);
    if tokens.len() < 3 {
        return None;
    }
    let kw = &code_no_semi[tokens[0].0..tokens[0].1];
    let kind = match kw {
        "IO_LOC" => {
            if tokens.len() != 3 {
                return None;
            }
            CstTargetKind::PortOnly
        }
        "IO_PORT" => {
            for &(ks, ke) in &tokens[2..] {
                let kv = &code_no_semi[ks..ke];
                let (k, v) = kv.split_once('=')?;
                if k.trim_matches('"').is_empty() || v.trim_matches('"').is_empty() {
                    return None;
                }
            }
            CstTargetKind::PortOnly
        }
        "CLOCK_LOC" => {
            if tokens.len() != 3 {
                return None;
            }
            CstTargetKind::NetOrPort
        }
        _ => return None,
    };
    let (mut s, mut e) = tokens[1];
    let bytes = code_no_semi.as_bytes();
    if s < e && bytes[s] == b'"' {
        s += 1;
    }
    if e > s && bytes[e - 1] == b'"' {
        e -= 1;
    }
    if s >= e {
        return None;
    }
    Some((s, e, kind))
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum SdcTargetKind {
    Port,
    Net,
    BareNetOrPort,
    CellPin,
}

/// Parsed byte spans within a single SDC `create_clock` line.
struct SdcClockSpans {
    /// Byte span of the target identifier (inside quotes/braces if present).
    target: (usize, usize),
    target_kind: SdcTargetKind,
    /// Optional byte span of the `-name <val>` value.
    clock_name: Option<(usize, usize)>,
    /// Byte offset right after `-period <val>` for inserting `-name k<n>` when unnamed.
    insert_name_at: usize,
}

fn sdc_create_clock_spans(line: &str) -> Option<SdcClockSpans> {
    let code = line.split('#').next().unwrap_or("");
    let tokens = tokenize_spans(code);
    if tokens.first().map(|&(s, e)| &code[s..e]) != Some("create_clock") {
        return None;
    }
    let mut i = 1;
    let mut seen_period = false;
    let mut insert_name_at = None;
    let mut clock_name = None;
    let mut target = None;
    let mut target_kind = SdcTargetKind::BareNetOrPort;
    while i < tokens.len() {
        let (s, e) = tokens[i];
        let tok = &code[s..e];
        match tok {
            "-period" => {
                if seen_period || i + 1 >= tokens.len() {
                    return None;
                }
                let (ps, pe) = tokens[i + 1];
                let parsed: f64 = code[ps..pe].parse().ok()?;
                if !parsed.is_finite() || parsed <= 0.0 {
                    return None;
                }
                seen_period = true;
                insert_name_at = Some(pe);
                i += 2;
                continue;
            }
            "-name" => {
                if clock_name.is_some() {
                    return None;
                }
                let &(ns, ne) = tokens.get(i + 1)?;
                clock_name = Some((ns, ne));
                i += 2;
                continue;
            }
            other if other.starts_with('-') => {
                return None;
            }
            other if other.starts_with('[') => {
                if target.is_some() {
                    return None;
                }
                let start_bracket = s;
                let mut end_idx = i;
                while end_idx < tokens.len()
                    && !code[tokens[end_idx].0..tokens[end_idx].1].ends_with(']')
                {
                    end_idx += 1;
                }
                if end_idx >= tokens.len() {
                    return None;
                }
                let end_bracket = tokens[end_idx].1;
                let inner_start = start_bracket + 1;
                let inner_end = end_bracket - 1;
                let inner = &code[inner_start..inner_end];
                let inner_toks = tokenize_spans(inner);
                if inner_toks.len() != 2 {
                    return None;
                }
                let cmd = &inner[inner_toks[0].0..inner_toks[0].1];
                target_kind = match cmd {
                    "get_ports" => SdcTargetKind::Port,
                    "get_nets" => SdcTargetKind::Net,
                    "get_pins" => SdcTargetKind::CellPin,
                    _ => return None,
                };
                let (ts, te) = strip_wrappers(inner, inner_toks[1].0, inner_toks[1].1);
                if ts >= te {
                    return None;
                }
                target = Some((inner_start + ts, inner_start + te));
                i = end_idx + 1;
                continue;
            }
            _ => {
                if target.is_some() {
                    return None;
                }
                let (ts, te) = strip_wrappers(code, s, e);
                if ts >= te {
                    return None;
                }
                target = Some((ts, te));
                target_kind = SdcTargetKind::BareNetOrPort;
                i += 1;
                continue;
            }
        }
    }
    Some(SdcClockSpans {
        target: target?,
        target_kind,
        clock_name,
        insert_name_at: insert_name_at?,
    })
}

fn strip_wrappers(s: &str, mut start: usize, mut end: usize) -> (usize, usize) {
    let bytes = s.as_bytes();
    while start < end && matches!(bytes[start], b'{' | b'"') {
        start += 1;
    }
    while end > start && matches!(bytes[end - 1], b'}' | b'"') {
        end -= 1;
    }
    (start, end)
}

fn tokenize_spans(s: &str) -> Vec<(usize, usize)> {
    let mut out = Vec::new();
    let mut in_tok = false;
    let mut start = 0;
    for (idx, ch) in s.char_indices() {
        if ch.is_whitespace() {
            if in_tok {
                out.push((start, idx));
                in_tok = false;
            }
        } else if !in_tok {
            start = idx;
            in_tok = true;
        }
    }
    if in_tok {
        out.push((start, s.len()));
    }
    out
}

/// Drop pin constraint lines whose target matches `removed`.
///
/// Unrecognized lines, comments, and pre-existing targets not in `removed` are preserved.
pub fn trim_pin_constraints(pins: &PinConstraints, removed: &RemovedRefs) -> PinConstraints {
    if removed.is_empty() {
        return pins.clone();
    }
    let mut out = String::with_capacity(pins.text.len());
    for line in pins.text.split_inclusive('\n') {
        let stripped = line.strip_suffix('\n').unwrap_or(line);
        let should_drop = match pins.format {
            PinFormat::Pcf => pcf_signal_span(stripped)
                .is_some_and(|(s, e)| matches_name_set(&stripped[s..e], &removed.ports)),
            PinFormat::Cst => cst_target_span(stripped).is_some_and(|(s, e, kind)| {
                let tok = &stripped[s..e];
                match kind {
                    CstTargetKind::PortOnly => matches_name_set(tok, &removed.ports),
                    CstTargetKind::NetOrPort => removed.timing_targets.contains(tok),
                }
            }),
        };
        if should_drop {
            continue;
        }
        out.push_str(line);
    }
    PinConstraints {
        format: pins.format,
        text: out,
    }
}

/// Drop SDC `create_clock` lines whose target matches `removed`.
///
/// Uses `removed.timing_targets` (not physical port existence) for port/net clock targets so
/// clocks on ports tied to constant `"0"` are trimmed while their physical pin bindings stay.
pub fn trim_sdc_constraints(sdc: &str, removed: &RemovedRefs) -> String {
    if removed.is_empty() {
        return sdc.to_owned();
    }
    let mut out = String::with_capacity(sdc.len());
    for line in sdc.split_inclusive('\n') {
        let stripped = line.strip_suffix('\n').unwrap_or(line);
        if let Some(spans) = sdc_create_clock_spans(stripped) {
            let target = &stripped[spans.target.0..spans.target.1];
            let drop = match spans.target_kind {
                SdcTargetKind::Port | SdcTargetKind::Net | SdcTargetKind::BareNetOrPort => {
                    removed.timing_targets.contains(target)
                }
                SdcTargetKind::CellPin => {
                    if removed.timing_targets.contains(target) {
                        true
                    } else if removed.surviving_timing_targets.contains(target) {
                        false
                    } else {
                        target
                            .rsplit_once('/')
                            .is_some_and(|(inst, _)| removed.cells.contains(inst))
                    }
                }
            };
            if drop {
                continue;
            }
        }
        out.push_str(line);
    }
    out
}

/// Rewrite pin constraint targets using `port_map` (for `set_io`/`IO_LOC`/`IO_PORT`) and
/// `timing_map` (for `CLOCK_LOC`). Fails closed on any unrecognized non-comment statement
/// or unmapped target so proprietary names cannot leak silently.
pub fn rewrite_pin_constraints(
    pins: &PinConstraints,
    port_map: &BTreeMap<String, String>,
    timing_map: &BTreeMap<String, String>,
    strip_comments: bool,
) -> Result<PinConstraints, ReproError> {
    let mut out = String::with_capacity(pins.text.len());
    for (idx, line) in pins.text.split_inclusive('\n').enumerate() {
        let line_no = idx + 1;
        let has_nl = line.ends_with('\n');
        let stripped = line.strip_suffix('\n').unwrap_or(line);
        let code_line = match pins.format {
            PinFormat::Pcf => {
                if strip_comments {
                    stripped.split('#').next().unwrap_or("").trim_end()
                } else {
                    stripped
                }
            }
            PinFormat::Cst => {
                if strip_comments {
                    stripped.split("//").next().unwrap_or("").trim_end()
                } else {
                    stripped
                }
            }
        };
        let trimmed = code_line.trim();
        if trimmed.is_empty() {
            if !strip_comments {
                out.push_str(stripped);
                if has_nl {
                    out.push('\n');
                }
            }
            continue;
        }
        let is_comment_only = match pins.format {
            PinFormat::Pcf => trimmed.starts_with('#'),
            PinFormat::Cst => trimmed.starts_with("//"),
        };
        if is_comment_only {
            if !strip_comments {
                out.push_str(stripped);
                if has_nl {
                    out.push('\n');
                }
            }
            continue;
        }

        let (s, e, map) = match pins.format {
            PinFormat::Pcf => {
                let Some((s, e)) = pcf_signal_span(code_line) else {
                    return Err(ReproError::UnsupportedTransform(format!(
                        "unsupported PCF statement on line {line_no}: `{trimmed}`"
                    )));
                };
                (s, e, port_map)
            }
            PinFormat::Cst => {
                let Some((s, e, kind)) = cst_target_span(code_line) else {
                    return Err(ReproError::UnsupportedTransform(format!(
                        "unsupported CST statement on line {line_no}: `{trimmed}`"
                    )));
                };
                let map = match kind {
                    CstTargetKind::PortOnly => port_map,
                    CstTargetKind::NetOrPort => timing_map,
                };
                (s, e, map)
            }
        };
        let target = &code_line[s..e];
        let Some(replacement) = rewrite_signal_token(target, map) else {
            return Err(ReproError::UnsupportedTransform(format!(
                "unmapped constraint target `{target}` on line {line_no}"
            )));
        };
        out.push_str(&code_line[..s]);
        out.push_str(&replacement);
        out.push_str(&code_line[e..]);
        if has_nl {
            out.push('\n');
        }
    }
    Ok(PinConstraints {
        format: pins.format,
        text: out,
    })
}

/// Rewrite SDC `create_clock` targets and preserve distinct clock identities via `-name k<n>`.
///
/// Fails closed on any unrecognized non-comment statement or unmapped target.
pub fn rewrite_sdc_constraints(
    sdc: &str,
    port_map: &BTreeMap<String, String>,
    timing_map: &BTreeMap<String, String>,
    cell_map: &BTreeMap<String, String>,
    strip_comments: bool,
) -> Result<String, ReproError> {
    let mut out = String::with_capacity(sdc.len());
    let mut clock_idx = 0usize;
    let mut clock_name_map: BTreeMap<String, String> = BTreeMap::new();
    let mut alloc_clock_name = |key: &str| -> String {
        clock_name_map
            .entry(key.to_owned())
            .or_insert_with(|| {
                let name = format!("k{clock_idx}");
                clock_idx += 1;
                name
            })
            .clone()
    };

    for (idx, line) in sdc.split_inclusive('\n').enumerate() {
        let line_no = idx + 1;
        let has_nl = line.ends_with('\n');
        let stripped = line.strip_suffix('\n').unwrap_or(line);
        let code_line = if strip_comments {
            stripped.split('#').next().unwrap_or("").trim_end()
        } else {
            stripped
        };
        let trimmed = code_line.trim();
        if trimmed.is_empty() || trimmed.starts_with('#') {
            if !strip_comments {
                out.push_str(stripped);
                if has_nl {
                    out.push('\n');
                }
            }
            continue;
        }

        let Some(spans) = sdc_create_clock_spans(code_line) else {
            return Err(ReproError::UnsupportedTransform(format!(
                "unsupported SDC statement on line {line_no}: `{trimmed}`"
            )));
        };

        let mut edits: Vec<(usize, usize, String)> = Vec::new();
        let tgt = &code_line[spans.target.0..spans.target.1];
        let mapped_target = match spans.target_kind {
            SdcTargetKind::Port => port_map.get(tgt).cloned(),
            SdcTargetKind::Net | SdcTargetKind::BareNetOrPort => timing_map.get(tgt).cloned(),
            SdcTargetKind::CellPin => timing_map.get(tgt).cloned().or_else(|| {
                tgt.rsplit_once('/')
                    .and_then(|(inst, pin)| cell_map.get(inst).map(|m| format!("{m}/{pin}")))
            }),
        };
        let Some(mapped) = mapped_target else {
            return Err(ReproError::UnsupportedTransform(format!(
                "unmapped SDC target `{tgt}` on line {line_no}"
            )));
        };
        edits.push((spans.target.0, spans.target.1, mapped));

        if strip_comments {
            if let Some((ns, ne)) = spans.clock_name {
                let old_clk = &code_line[ns..ne];
                let new_clk = alloc_clock_name(old_clk);
                edits.push((ns, ne, new_clk));
            } else {
                // Preserve distinct clock identity (originally keyed by `tgt` in STA) so two
                // unnamed clocks on aliased signals never overwrite each other after renaming.
                let new_clk = alloc_clock_name(tgt);
                edits.push((
                    spans.insert_name_at,
                    spans.insert_name_at,
                    format!(" -name {new_clk}"),
                ));
            }
        }

        // Apply edits from right to left so earlier byte offsets stay valid.
        edits.sort_by_key(|&(s, e, _)| (std::cmp::Reverse(s), std::cmp::Reverse(e)));
        let mut rewritten = code_line.to_owned();
        for (s, e, rep) in edits {
            rewritten.replace_range(s..e, &rep);
        }
        out.push_str(&rewritten);
        if has_nl {
            out.push('\n');
        }
    }
    Ok(out)
}
