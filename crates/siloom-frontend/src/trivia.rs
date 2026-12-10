//! Comment and string-literal skipping shared by the source-level rewriters.

/// Source text the rewriters must not look inside.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Trivia {
    /// `// ...` up to (not including) the newline, or `/* ... */`.
    Comment,
    /// `"..."`, honoring backslash escapes.
    String,
}

/// If a comment or string literal starts at `bytes[i]`, return its kind and
/// the index just past it. Unterminated trivia runs to the end of `bytes`.
pub(crate) fn skip(bytes: &[u8], mut i: usize) -> Option<(Trivia, usize)> {
    let len = bytes.len();
    match (bytes.get(i), bytes.get(i + 1)) {
        (Some(b'/'), Some(b'/')) => {
            i += 2;
            while i < len && bytes[i] != b'\n' {
                i += 1;
            }
            Some((Trivia::Comment, i))
        }
        (Some(b'/'), Some(b'*')) => {
            i += 2;
            while i + 1 < len && !(bytes[i] == b'*' && bytes[i + 1] == b'/') {
                i += 1;
            }
            Some((Trivia::Comment, (i + 2).min(len)))
        }
        (Some(b'"'), _) => {
            i += 1;
            while i < len {
                if bytes[i] == b'\\' && i + 1 < len {
                    i += 2;
                } else if bytes[i] == b'"' {
                    i += 1;
                    break;
                } else {
                    i += 1;
                }
            }
            Some((Trivia::String, i))
        }
        _ => None,
    }
}
