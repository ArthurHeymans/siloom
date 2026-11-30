//! Strict Lattice `.lpf` constraint parser (`LOCATE COMP`, `IOBUF PORT`,
//! `FREQUENCY`, `SYSCONFIG`) with line-numbered errors and direct SDC conversion.

use crate::device::Ecp5Error;
use rustc_hash::{FxHashMap, FxHashSet};
use siloom_sta::{ClockConstraint, SdcConstraints};
use std::collections::BTreeMap;

/// A parsed `FREQUENCY PORT|NET "<target>" <mhz> <unit>;` constraint.
#[derive(Debug, Clone, PartialEq)]
pub struct LpfFrequency {
    pub is_port: bool,
    pub target: String,
    pub mhz: f64,
    pub line: usize,
}

/// Parsed Lattice `.lpf` physical and timing constraints.
#[derive(Debug, Default, Clone, PartialEq)]
pub struct Ecp5Lpf {
    /// `LOCATE COMP "<port_or_comp>" SITE "<site>";`
    pub locate: BTreeMap<String, String>,
    /// `IOBUF PORT "<port>" KEY=VAL ...;`
    pub iobuf: BTreeMap<String, BTreeMap<String, String>>,
    /// `FREQUENCY PORT|NET "<target>" <val> <unit>;`
    pub frequencies: Vec<LpfFrequency>,
    /// `SYSCONFIG KEY=VAL ...;`
    pub sysconfig: BTreeMap<String, String>,
}

#[derive(Debug, Clone)]
enum TokenKind {
    Word(String),
    Quoted(String),
    Equals,
    Semi,
}

#[derive(Debug, Clone)]
struct Token {
    kind: TokenKind,
    line: usize,
}

fn lex_lpf(src: &str) -> Result<Vec<Token>, Ecp5Error> {
    let mut tokens = Vec::new();
    let chars: Vec<char> = src.chars().collect();
    let n = chars.len();
    let mut i = 0usize;
    let mut line = 1usize;

    while i < n {
        let ch = chars[i];
        if ch == '\n' {
            line += 1;
            i += 1;
            continue;
        }
        if ch.is_whitespace() {
            i += 1;
            continue;
        }
        if ch == '#' {
            while i < n && chars[i] != '\n' {
                i += 1;
            }
            continue;
        }
        if ch == '/' && i + 1 < n && chars[i + 1] == '/' {
            while i < n && chars[i] != '\n' {
                i += 1;
            }
            continue;
        }
        if ch == '=' {
            tokens.push(Token {
                kind: TokenKind::Equals,
                line,
            });
            i += 1;
            continue;
        }
        if ch == ';' {
            tokens.push(Token {
                kind: TokenKind::Semi,
                line,
            });
            i += 1;
            continue;
        }
        if ch == '"' {
            let start_line = line;
            i += 1;
            let mut buf = String::new();
            let mut closed = false;
            while i < n {
                if chars[i] == '"' {
                    i += 1;
                    closed = true;
                    break;
                }
                if chars[i] == '\n' {
                    line += 1;
                }
                buf.push(chars[i]);
                i += 1;
            }
            if !closed {
                return Err(Ecp5Error::LpfParse {
                    line: start_line,
                    msg: "unterminated quoted string".into(),
                });
            }
            tokens.push(Token {
                kind: TokenKind::Quoted(buf),
                line: start_line,
            });
            continue;
        }

        let start_line = line;
        let mut word = String::new();
        while i < n {
            let c = chars[i];
            if c.is_whitespace() || matches!(c, '=' | ';' | '"' | '#') {
                break;
            }
            if c == '/' && i + 1 < n && chars[i + 1] == '/' {
                break;
            }
            word.push(c);
            i += 1;
        }
        if !word.is_empty() {
            tokens.push(Token {
                kind: TokenKind::Word(word),
                line: start_line,
            });
        }
    }

    Ok(tokens)
}

fn expect_word_ci(
    toks: &[Token],
    idx: usize,
    expected: &str,
    stmt_line: usize,
) -> Result<(), Ecp5Error> {
    match toks.get(idx) {
        Some(Token {
            kind: TokenKind::Word(w),
            ..
        }) if w.eq_ignore_ascii_case(expected) => Ok(()),
        Some(other) => Err(Ecp5Error::LpfParse {
            line: other.line,
            msg: format!("expected keyword `{expected}`"),
        }),
        None => Err(Ecp5Error::LpfParse {
            line: stmt_line,
            msg: format!("unexpected end of statement; expected `{expected}`"),
        }),
    }
}

fn expect_ident(
    toks: &[Token],
    idx: usize,
    what: &str,
    stmt_line: usize,
) -> Result<String, Ecp5Error> {
    match toks.get(idx) {
        Some(Token {
            kind: TokenKind::Quoted(s) | TokenKind::Word(s),
            ..
        }) if !s.is_empty() => Ok(s.clone()),
        Some(other) => Err(Ecp5Error::LpfParse {
            line: other.line,
            msg: format!("expected {what}"),
        }),
        None => Err(Ecp5Error::LpfParse {
            line: stmt_line,
            msg: format!("unexpected end of statement; expected {what}"),
        }),
    }
}

/// Implemented `IOBUF PORT` attributes (fail-closed on unsupported electrical options).
const ALLOWED_IOBUF_KEYS: &[&str] = &[
    "IO_TYPE",
    "DRIVE",
    "SLEWRATE",
    "PULLMODE",
    "OPENDRAIN",
    "HYSTERESIS",
    "CLAMP",
];

/// Implemented single-ended LVCMOS/LVTTL I/O standards (differential/VREF standards fail closed
/// until differential pad-pair and VREF bank emission are implemented).
const ALLOWED_IO_TYPES: &[&str] = &[
    "LVCMOS33", "LVCMOS25", "LVCMOS18", "LVCMOS15", "LVCMOS12", "LVTTL33",
];

const ALLOWED_SYSCONFIG_KEYS: &[&str] = &[
    "CONFIG_IOVOLTAGE",
    "COMPRESS_CONFIG",
    "MCCLK_FREQ",
    "MASTER_SPI_PORT",
    "SLAVE_SPI_PORT",
    "SLAVE_PARALLEL_PORT",
    "BACKGROUND_RECONFIG",
    "DONE_EX",
    "DONE_OD",
    "DONE_PULL",
    "INIT_PULL",
    "TRANSFR",
    "CONFIG_MODE",
    "WAKE_UP",
    "INBUF",
];

fn validate_iobuf_kv(key: &str, val: &str, line: usize) -> Result<(), Ecp5Error> {
    if !ALLOWED_IOBUF_KEYS.contains(&key) {
        return Err(Ecp5Error::LpfParse {
            line,
            msg: format!("unsupported IOBUF attribute `{key}`"),
        });
    }
    match key {
        "IO_TYPE" if !ALLOWED_IO_TYPES.contains(&val) => {
            return Err(Ecp5Error::LpfParse {
                line,
                msg: format!("unsupported IO_TYPE `{val}`"),
            });
        }
        "PULLMODE" if !matches!(val, "NONE" | "UP" | "DOWN" | "KEEPER") => {
            return Err(Ecp5Error::LpfParse {
                line,
                msg: format!("unsupported PULLMODE `{val}`"),
            });
        }
        "SLEWRATE" if !matches!(val, "SLOW" | "FAST") => {
            return Err(Ecp5Error::LpfParse {
                line,
                msg: format!("unsupported SLEWRATE `{val}`"),
            });
        }
        "OPENDRAIN" | "CLAMP" if !matches!(val, "ON" | "OFF") => {
            return Err(Ecp5Error::LpfParse {
                line,
                msg: format!("unsupported {key} value `{val}` (expected ON or OFF)"),
            });
        }
        "HYSTERESIS" if !matches!(val, "ON" | "OFF" | "NA") => {
            return Err(Ecp5Error::LpfParse {
                line,
                msg: format!("unsupported HYSTERESIS value `{val}`"),
            });
        }
        "DRIVE" if !matches!(val, "4" | "8" | "12" | "16" | "NA") => {
            return Err(Ecp5Error::LpfParse {
                line,
                msg: format!("unsupported DRIVE `{val}`"),
            });
        }
        _ => {}
    }
    Ok(())
}

/// Return the nominal bank VCCIO voltage in millivolts for a supported ECP5 `IO_TYPE`.
pub(crate) fn io_type_vccio_mv(io_type: &str) -> Option<u16> {
    match io_type {
        "LVCMOS33" | "LVTTL33" => Some(3300),
        "LVCMOS25" => Some(2500),
        "LVCMOS18" => Some(1800),
        "LVCMOS15" => Some(1500),
        "LVCMOS12" => Some(1200),
        _ => None,
    }
}

/// Format millivolts as a Trellis `BANK.VCCIO` enum string (e.g. `3300 -> "3V3"`).
pub(crate) fn vccio_mv_to_trellis(mv: u16) -> Option<&'static str> {
    match mv {
        3300 => Some("3V3"),
        2500 => Some("2V5"),
        1800 => Some("1V8"),
        1500 => Some("1V5"),
        1200 => Some("1V2"),
        _ => None,
    }
}

impl Ecp5Lpf {
    /// Strictly parse a Lattice `.lpf` constraint string.
    pub fn parse(src: &str) -> Result<Self, Ecp5Error> {
        let tokens = lex_lpf(src)?;
        let mut out = Self::default();
        let mut site_to_comp: FxHashMap<String, String> = FxHashMap::default();
        let mut seen_freq_targets: FxHashSet<String> = FxHashSet::default();

        let mut start = 0usize;
        while start < tokens.len() {
            let semi_rel = tokens[start..]
                .iter()
                .position(|t| matches!(t.kind, TokenKind::Semi))
                .ok_or_else(|| Ecp5Error::LpfParse {
                    line: tokens[start].line,
                    msg: "missing trailing `;` on LPF statement".into(),
                })?;
            let stmt = &tokens[start..start + semi_rel];
            start += semi_rel + 1;

            if stmt.is_empty() {
                continue;
            }
            let stmt_line = stmt[0].line;
            let cmd = match &stmt[0].kind {
                TokenKind::Word(w) => w.to_ascii_uppercase(),
                _ => {
                    return Err(Ecp5Error::LpfParse {
                        line: stmt_line,
                        msg: "LPF statement must begin with a command keyword".into(),
                    });
                }
            };

            match cmd.as_str() {
                "LOCATE" => {
                    expect_word_ci(stmt, 1, "COMP", stmt_line)?;
                    let comp = expect_ident(stmt, 2, "component/port name", stmt_line)?;
                    expect_word_ci(stmt, 3, "SITE", stmt_line)?;
                    let site = expect_ident(stmt, 4, "site name", stmt_line)?;
                    if stmt.len() != 5 {
                        return Err(Ecp5Error::LpfParse {
                            line: stmt[5].line,
                            msg: "unexpected trailing tokens in LOCATE statement".into(),
                        });
                    }
                    if out.locate.contains_key(&comp) {
                        return Err(Ecp5Error::LpfParse {
                            line: stmt_line,
                            msg: format!("duplicate LOCATE COMP for `{comp}`"),
                        });
                    }
                    if let Some(prev) = site_to_comp.get(&site) {
                        return Err(Ecp5Error::LpfParse {
                            line: stmt_line,
                            msg: format!(
                                "duplicate LOCATE SITE `{site}` (already bound to `{prev}`)"
                            ),
                        });
                    }
                    site_to_comp.insert(site.clone(), comp.clone());
                    out.locate.insert(comp, site);
                }
                "IOBUF" => {
                    expect_word_ci(stmt, 1, "PORT", stmt_line)?;
                    let port = expect_ident(stmt, 2, "port name", stmt_line)?;
                    if stmt.len() <= 3 {
                        return Err(Ecp5Error::LpfParse {
                            line: stmt_line,
                            msg: format!("IOBUF PORT `{port}` requires at least one KEY=VALUE"),
                        });
                    }
                    let attrs = out.iobuf.entry(port.clone()).or_default();
                    let mut idx = 3usize;
                    while idx < stmt.len() {
                        let key_raw = expect_ident(stmt, idx, "attribute key", stmt_line)?;
                        let key = key_raw.to_ascii_uppercase();
                        if !matches!(stmt.get(idx + 1).map(|t| &t.kind), Some(TokenKind::Equals)) {
                            return Err(Ecp5Error::LpfParse {
                                line: stmt.get(idx + 1).map_or(stmt_line, |t| t.line),
                                msg: format!("expected `=` after IOBUF key `{key}`"),
                            });
                        }
                        let val_raw = expect_ident(stmt, idx + 2, "attribute value", stmt_line)?;
                        let val = val_raw.to_ascii_uppercase();
                        let kv_line = stmt[idx].line;
                        validate_iobuf_kv(&key, &val, kv_line)?;
                        if attrs.contains_key(&key) {
                            return Err(Ecp5Error::LpfParse {
                                line: kv_line,
                                msg: format!("duplicate IOBUF attribute `{key}` for port `{port}`"),
                            });
                        }
                        attrs.insert(key, val);
                        idx += 3;
                    }
                }
                "FREQUENCY" => {
                    let target_kind = match stmt.get(1).map(|t| &t.kind) {
                        Some(TokenKind::Word(w)) => w.to_ascii_uppercase(),
                        _ => {
                            return Err(Ecp5Error::LpfParse {
                                line: stmt_line,
                                msg: "expected `PORT` or `NET` after `FREQUENCY`".into(),
                            });
                        }
                    };
                    let is_port = match target_kind.as_str() {
                        "PORT" => true,
                        "NET" => false,
                        other => {
                            return Err(Ecp5Error::LpfParse {
                                line: stmt[1].line,
                                msg: format!(
                                    "unsupported FREQUENCY target kind `{other}` (expected PORT or NET)"
                                ),
                            });
                        }
                    };
                    let target = expect_ident(stmt, 2, "clock target name", stmt_line)?;
                    let val_str = expect_ident(stmt, 3, "frequency value", stmt_line)?;
                    let val: f64 = val_str.parse().map_err(|_| Ecp5Error::LpfParse {
                        line: stmt[3].line,
                        msg: format!("invalid frequency value `{val_str}`"),
                    })?;
                    if !val.is_finite() || val <= 0.0 {
                        return Err(Ecp5Error::LpfParse {
                            line: stmt[3].line,
                            msg: format!("frequency must be finite and > 0 (got `{val_str}`)"),
                        });
                    }
                    let unit_raw = expect_ident(stmt, 4, "frequency unit (MHZ/KHZ/HZ)", stmt_line)?;
                    let unit = unit_raw.to_ascii_uppercase();
                    let mhz = match unit.as_str() {
                        "MHZ" => val,
                        "KHZ" => val / 1_000.0,
                        "HZ" => val / 1_000_000.0,
                        other => {
                            return Err(Ecp5Error::LpfParse {
                                line: stmt[4].line,
                                msg: format!(
                                    "unsupported frequency unit `{other}` (expected MHZ, KHZ, or HZ)"
                                ),
                            });
                        }
                    };
                    if stmt.len() != 5 {
                        return Err(Ecp5Error::LpfParse {
                            line: stmt[5].line,
                            msg: "unexpected trailing tokens in FREQUENCY statement".into(),
                        });
                    }
                    if !seen_freq_targets.insert(target.clone()) {
                        return Err(Ecp5Error::LpfParse {
                            line: stmt_line,
                            msg: format!("duplicate FREQUENCY constraint for `{target}`"),
                        });
                    }
                    out.frequencies.push(LpfFrequency {
                        is_port,
                        target,
                        mhz,
                        line: stmt_line,
                    });
                }
                "SYSCONFIG" => {
                    if stmt.len() <= 1 {
                        return Err(Ecp5Error::LpfParse {
                            line: stmt_line,
                            msg: "SYSCONFIG requires at least one KEY=VALUE".into(),
                        });
                    }
                    let mut idx = 1usize;
                    while idx < stmt.len() {
                        let key = expect_ident(stmt, idx, "SYSCONFIG key", stmt_line)?
                            .to_ascii_uppercase();
                        if !ALLOWED_SYSCONFIG_KEYS.contains(&key.as_str()) {
                            return Err(Ecp5Error::LpfParse {
                                line: stmt[idx].line,
                                msg: format!("unsupported SYSCONFIG key `{key}`"),
                            });
                        }
                        if !matches!(stmt.get(idx + 1).map(|t| &t.kind), Some(TokenKind::Equals)) {
                            return Err(Ecp5Error::LpfParse {
                                line: stmt.get(idx + 1).map_or(stmt_line, |t| t.line),
                                msg: format!("expected `=` after SYSCONFIG key `{key}`"),
                            });
                        }
                        let val = expect_ident(stmt, idx + 2, "SYSCONFIG value", stmt_line)?
                            .to_ascii_uppercase();
                        if out.sysconfig.contains_key(&key) {
                            return Err(Ecp5Error::LpfParse {
                                line: stmt[idx].line,
                                msg: format!("duplicate SYSCONFIG key `{key}`"),
                            });
                        }
                        out.sysconfig.insert(key, val);
                        idx += 3;
                    }
                }
                other => {
                    return Err(Ecp5Error::LpfParse {
                        line: stmt_line,
                        msg: format!("unsupported LPF command `{other}`"),
                    });
                }
            }
        }

        Ok(out)
    }

    /// Convert parsed `FREQUENCY` constraints directly into typed [`SdcConstraints`]
    /// for `siloom-sta` without whitespace-tokenized string round-tripping.
    pub fn to_sdc(&self) -> Result<SdcConstraints, Ecp5Error> {
        let mut sdc = SdcConstraints::default();
        for f in &self.frequencies {
            let period_ps_f = (1_000_000.0 / f.mhz).round();
            if !period_ps_f.is_finite() || period_ps_f < 1.0 || period_ps_f > i32::MAX as f64 {
                return Err(Ecp5Error::LpfParse {
                    line: f.line,
                    msg: format!("frequency {} MHz produces out-of-range period", f.mhz),
                });
            }
            let period_ps = period_ps_f as i32;
            sdc.clocks.insert(
                f.target.clone(),
                ClockConstraint {
                    name: f.target.clone(),
                    target: f.target.clone(),
                    period_ps,
                },
            );
        }
        Ok(sdc)
    }
}
