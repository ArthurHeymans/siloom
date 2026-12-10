//! Failure signature normalization and matching.

use serde::{Deserialize, Serialize};

/// Deterministic failure signature matching a stage/error kind and message.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct FailureSignature {
    /// Stable error category or stage-qualified kind (e.g. `"route::Unroutable"`).
    pub kind: String,
    /// Normalized message (when `match_mode` is `Normalized`) or exact/pattern text.
    pub message: String,
    /// How `message` is compared against candidate error messages.
    #[serde(default)]
    pub match_mode: SignatureMatchMode,
}

/// Strategy used by [`FailureSignature::matches`].
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SignatureMatchMode {
    /// Normalize whitespace, backticked identifiers, and decimal numbers before comparing.
    #[default]
    Normalized,
    /// Require exact equality after line-ending (`\r\n` -> `\n`) normalization only.
    Exact,
    /// Anchored wildcard pattern (`*` matches any sequence of characters) against
    /// line-ending-normalized text.
    GlobPattern,
}

impl FailureSignature {
    /// Build a signature that matches the normalized form of `raw_message`.
    pub fn from_error(kind: impl Into<String>, raw_message: &str) -> Self {
        Self {
            kind: kind.into(),
            message: normalize_message(raw_message),
            match_mode: SignatureMatchMode::Normalized,
        }
    }

    /// Build a signature requiring exact message equality (modulo `\r\n` -> `\n`).
    pub fn exact(kind: impl Into<String>, message: &str) -> Self {
        Self {
            kind: kind.into(),
            message: normalize_line_endings(message),
            match_mode: SignatureMatchMode::Exact,
        }
    }

    /// Build a signature using an anchored `*`-wildcard pattern.
    pub fn glob(kind: impl Into<String>, pattern: impl Into<String>) -> Self {
        Self {
            kind: kind.into(),
            message: normalize_line_endings(&pattern.into()),
            match_mode: SignatureMatchMode::GlobPattern,
        }
    }

    /// Returns `true` iff `(kind, raw_message)` matches this signature.
    pub fn matches(&self, kind: &str, raw_message: &str) -> bool {
        if self.kind != kind {
            return false;
        }
        match self.match_mode {
            SignatureMatchMode::Normalized => normalize_message(raw_message) == self.message,
            SignatureMatchMode::Exact => normalize_line_endings(raw_message) == self.message,
            SignatureMatchMode::GlobPattern => {
                let text = normalize_line_endings(raw_message);
                anchored_glob_matches(&self.message, &text)
            }
        }
    }
}

/// Normalize CRLF/CR line endings to LF.
pub fn normalize_line_endings(s: &str) -> String {
    s.replace("\r\n", "\n").replace('\r', "\n")
}

/// Deterministically normalize an error message so it survives cell/net reduction and renaming:
/// - normalizes line endings and collapses whitespace runs to a single space,
/// - replaces backticked identifiers (`` `foo` ``) with `` `*` ``,
/// - replaces runs of ASCII digits with `#`.
pub fn normalize_message(raw: &str) -> String {
    let lf = normalize_line_endings(raw);
    let mut out = String::with_capacity(lf.len());
    let mut chars = lf.chars().peekable();
    let mut last_was_space = true; // trim leading whitespace

    while let Some(c) = chars.next() {
        if c == '`' {
            // Check if there is a closing backtick.
            let mut lookahead = chars.clone();
            if lookahead.any(|ch| ch == '`') {
                for ch in chars.by_ref() {
                    if ch == '`' {
                        break;
                    }
                }
                out.push_str("`*`");
                last_was_space = false;
                continue;
            }
        }
        if c.is_whitespace() {
            if !last_was_space {
                out.push(' ');
                last_was_space = true;
            }
            continue;
        }
        if c.is_ascii_digit() {
            while chars.peek().is_some_and(char::is_ascii_digit) {
                chars.next();
            }
            out.push('#');
            last_was_space = false;
            continue;
        }
        out.push(c);
        last_was_space = false;
    }

    if out.ends_with(' ') {
        out.pop();
    }
    out
}

/// Linear-time anchored glob match supporting `*` wildcards.
fn anchored_glob_matches(pattern: &str, text: &str) -> bool {
    let p: Vec<char> = pattern.chars().collect();
    let t: Vec<char> = text.chars().collect();
    let (mut pi, mut ti) = (0usize, 0usize);
    let (mut star_pi, mut star_ti) = (None, 0usize);

    while ti < t.len() {
        if pi < p.len() && p[pi] == '*' {
            star_pi = Some(pi);
            pi += 1;
            star_ti = ti;
        } else if pi < p.len() && p[pi] == t[ti] {
            pi += 1;
            ti += 1;
        } else if let Some(sp) = star_pi {
            pi = sp + 1;
            star_ti += 1;
            ti = star_ti;
        } else {
            return false;
        }
    }

    while pi < p.len() && p[pi] == '*' {
        pi += 1;
    }
    pi == p.len()
}
