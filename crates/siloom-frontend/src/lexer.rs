//! Verilog-2001 lexer with 1-based line and column tracking.

use crate::FrontendError;
use crate::ast::{IntLiteral, Span};

/// Lexical token kind.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum TokenKind {
    // Keywords
    Module,
    EndModule,
    Input,
    Output,
    Inout,
    Wire,
    Reg,
    Parameter,
    Localparam,
    Assign,
    Always,
    Posedge,
    Negedge,
    Or,
    Begin,
    End,
    If,
    Else,
    Case,
    EndCase,

    // Identifiers and literals
    Ident(String),
    Number(IntLiteral),
    StringLit(String),

    // Multi-character operators
    Le,         // <=
    Ge,         // >=
    EqEq,       // ==
    BangEq,     // !=
    AmpAmp,     // &&
    PipePipe,   // ||
    Shl,        // <<
    Shr,        // >>
    TildeCaret, // ~^ or ^~

    // Single-character operators and punctuation
    LParen,    // (
    RParen,    // )
    LBracket,  // [
    RBracket,  // ]
    LBrace,    // {
    RBrace,    // }
    Comma,     // ,
    Semicolon, // ;
    Colon,     // :
    Dot,       // .
    Hash,      // #
    At,        // @
    Star,      // *
    Eq,        // =
    Question,  // ?
    Tilde,     // ~
    Bang,      // !
    Amp,       // &
    Pipe,      // |
    Caret,     // ^
    Plus,      // +
    Minus,     // -
    Lt,        // <
    Gt,        // >

    Eof,
}

/// A token paired with its source span.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Token {
    pub kind: TokenKind,
    pub span: Span,
}

/// Tokenize Verilog-2001 source text into a vector of tokens ending with [`TokenKind::Eof`].
pub fn tokenize(src: &str) -> Result<Vec<Token>, FrontendError> {
    let mut lexer = Lexer::new(src);
    let mut tokens = Vec::new();
    loop {
        let tok = lexer.next_token()?;
        let is_eof = tok.kind == TokenKind::Eof;
        tokens.push(tok);
        if is_eof {
            break;
        }
    }
    Ok(tokens)
}

struct Lexer<'a> {
    bytes: &'a [u8],
    pos: usize,
    line: u32,
    col: u32,
}

impl<'a> Lexer<'a> {
    fn new(src: &'a str) -> Self {
        Self {
            bytes: src.as_bytes(),
            pos: 0,
            line: 1,
            col: 1,
        }
    }

    fn peek(&self) -> Option<u8> {
        self.bytes.get(self.pos).copied()
    }

    fn peek_at(&self, offset: usize) -> Option<u8> {
        self.bytes.get(self.pos + offset).copied()
    }

    fn bump(&mut self) -> Option<u8> {
        let b = self.peek()?;
        self.pos += 1;
        if b == b'\n' {
            self.line += 1;
            self.col = 1;
        } else {
            self.col += 1;
        }
        Some(b)
    }

    fn skip_ws_and_comments(&mut self) -> Result<(), FrontendError> {
        loop {
            while let Some(b) = self.peek() {
                if b.is_ascii_whitespace() {
                    self.bump();
                } else {
                    break;
                }
            }
            if self.peek() == Some(b'/') && self.peek_at(1) == Some(b'/') {
                while let Some(b) = self.bump() {
                    if b == b'\n' {
                        break;
                    }
                }
                continue;
            }
            if self.peek() == Some(b'/') && self.peek_at(1) == Some(b'*') {
                let start_line = self.line;
                let start_col = self.col;
                self.bump();
                self.bump();
                let mut closed = false;
                while let Some(b) = self.bump() {
                    if b == b'*' && self.peek() == Some(b'/') {
                        self.bump();
                        closed = true;
                        break;
                    }
                }
                if !closed {
                    return Err(FrontendError::Lex {
                        line: start_line,
                        col: start_col,
                        message: "unterminated block comment".into(),
                    });
                }
                continue;
            }
            break;
        }
        Ok(())
    }

    fn next_token(&mut self) -> Result<Token, FrontendError> {
        self.skip_ws_and_comments()?;
        let start_line = self.line;
        let start_col = self.col;

        let Some(b) = self.peek() else {
            return Ok(Token {
                kind: TokenKind::Eof,
                span: Span::new(start_line, start_col, start_line, start_col),
            });
        };

        // Identifiers and keywords
        if b.is_ascii_alphabetic() || b == b'_' {
            let start = self.pos;
            while let Some(c) = self.peek() {
                if c.is_ascii_alphanumeric() || c == b'_' || c == b'$' {
                    self.bump();
                } else {
                    break;
                }
            }
            let text = std::str::from_utf8(&self.bytes[start..self.pos]).unwrap();
            let kind = match text {
                "module" => TokenKind::Module,
                "endmodule" => TokenKind::EndModule,
                "input" => TokenKind::Input,
                "output" => TokenKind::Output,
                "inout" => TokenKind::Inout,
                "wire" => TokenKind::Wire,
                "reg" => TokenKind::Reg,
                "parameter" => TokenKind::Parameter,
                "localparam" => TokenKind::Localparam,
                "assign" => TokenKind::Assign,
                "always" => TokenKind::Always,
                "posedge" => TokenKind::Posedge,
                "negedge" => TokenKind::Negedge,
                "or" => TokenKind::Or,
                "begin" => TokenKind::Begin,
                "end" => TokenKind::End,
                "if" => TokenKind::If,
                "else" => TokenKind::Else,
                "case" => TokenKind::Case,
                "endcase" => TokenKind::EndCase,
                _ => TokenKind::Ident(text.to_owned()),
            };
            return Ok(Token {
                kind,
                span: Span::new(start_line, start_col, self.line, self.col),
            });
        }

        // Numbers (unsized decimal, sized based, or unsized based like 'b0)
        if b.is_ascii_digit() || b == b'\'' {
            let lit = self.lex_number(start_line, start_col)?;
            return Ok(Token {
                kind: TokenKind::Number(lit),
                span: Span::new(start_line, start_col, self.line, self.col),
            });
        }

        // String literals (for primitive parameters)
        if b == b'"' {
            self.bump();
            let mut s = String::new();
            let mut closed = false;
            while let Some(c) = self.bump() {
                if c == b'"' {
                    closed = true;
                    break;
                }
                if c == b'\n' {
                    return Err(FrontendError::Lex {
                        line: start_line,
                        col: start_col,
                        message: "unterminated string literal".into(),
                    });
                }
                s.push(c as char);
            }
            if !closed {
                return Err(FrontendError::Lex {
                    line: start_line,
                    col: start_col,
                    message: "unterminated string literal".into(),
                });
            }
            return Ok(Token {
                kind: TokenKind::StringLit(s),
                span: Span::new(start_line, start_col, self.line, self.col),
            });
        }

        // Two-character operators
        if let Some(b2) = self.peek_at(1) {
            let two = match (b, b2) {
                (b'<', b'=') => Some(TokenKind::Le),
                (b'>', b'=') => Some(TokenKind::Ge),
                (b'=', b'=') => Some(TokenKind::EqEq),
                (b'!', b'=') => Some(TokenKind::BangEq),
                (b'&', b'&') => Some(TokenKind::AmpAmp),
                (b'|', b'|') => Some(TokenKind::PipePipe),
                (b'<', b'<') => Some(TokenKind::Shl),
                (b'>', b'>') => Some(TokenKind::Shr),
                (b'~', b'^') | (b'^', b'~') => Some(TokenKind::TildeCaret),
                _ => None,
            };
            if let Some(kind) = two {
                self.bump();
                self.bump();
                return Ok(Token {
                    kind,
                    span: Span::new(start_line, start_col, self.line, self.col),
                });
            }
        }

        // Single-character operators and punctuation
        let single = match b {
            b'(' => Some(TokenKind::LParen),
            b')' => Some(TokenKind::RParen),
            b'[' => Some(TokenKind::LBracket),
            b']' => Some(TokenKind::RBracket),
            b'{' => Some(TokenKind::LBrace),
            b'}' => Some(TokenKind::RBrace),
            b',' => Some(TokenKind::Comma),
            b';' => Some(TokenKind::Semicolon),
            b':' => Some(TokenKind::Colon),
            b'.' => Some(TokenKind::Dot),
            b'#' => Some(TokenKind::Hash),
            b'@' => Some(TokenKind::At),
            b'*' => Some(TokenKind::Star),
            b'=' => Some(TokenKind::Eq),
            b'?' => Some(TokenKind::Question),
            b'~' => Some(TokenKind::Tilde),
            b'!' => Some(TokenKind::Bang),
            b'&' => Some(TokenKind::Amp),
            b'|' => Some(TokenKind::Pipe),
            b'^' => Some(TokenKind::Caret),
            b'+' => Some(TokenKind::Plus),
            b'-' => Some(TokenKind::Minus),
            b'<' => Some(TokenKind::Lt),
            b'>' => Some(TokenKind::Gt),
            _ => None,
        };
        if let Some(kind) = single {
            self.bump();
            return Ok(Token {
                kind,
                span: Span::new(start_line, start_col, self.line, self.col),
            });
        }

        Err(FrontendError::Lex {
            line: start_line,
            col: start_col,
            message: format!("unexpected character `{}`", b as char),
        })
    }

    fn lex_number(&mut self, start_line: u32, start_col: u32) -> Result<IntLiteral, FrontendError> {
        let mut prefix_digits = String::new();
        while let Some(c) = self.peek() {
            if c.is_ascii_digit() {
                prefix_digits.push(c as char);
                self.bump();
            } else if c == b'_' {
                self.bump();
            } else {
                break;
            }
        }

        // Check for sized/based literal (`<width>'<base><digits>` or `'<base><digits>`)
        if self.peek() == Some(b'\'') {
            self.bump();
            let width = if prefix_digits.is_empty() {
                None
            } else {
                let w = prefix_digits
                    .parse::<u32>()
                    .map_err(|_| FrontendError::Lex {
                        line: start_line,
                        col: start_col,
                        message: format!("invalid literal width `{prefix_digits}`"),
                    })?;
                if w == 0 || w > 128 {
                    return Err(FrontendError::Lex {
                        line: start_line,
                        col: start_col,
                        message: format!("literal width {w} out of supported range 1..=128"),
                    });
                }
                Some(w)
            };

            // Signed literals (`'s` / `'S`) are not yet supported; fail closed instead of
            // silently interpreting them as unsigned.
            if matches!(self.peek(), Some(b's' | b'S')) {
                return Err(FrontendError::Unsupported {
                    line: start_line,
                    col: start_col,
                    message: "signed numeric literals (`'s`) are not yet supported".into(),
                });
            }

            let base_char = self.bump().ok_or_else(|| FrontendError::Lex {
                line: start_line,
                col: start_col,
                message: "expected base specifier (b, o, d, h) after `'`".into(),
            })?;
            let radix: u32 = match base_char {
                b'b' | b'B' => 2,
                b'o' | b'O' => 8,
                b'd' | b'D' => 10,
                b'h' | b'H' => 16,
                other => {
                    return Err(FrontendError::Lex {
                        line: start_line,
                        col: start_col,
                        message: format!("unsupported number base `{}`", other as char),
                    });
                }
            };

            let mut digits = String::new();
            while let Some(c) = self.peek() {
                if c == b'_' {
                    self.bump();
                } else if (c as char).is_ascii_alphanumeric() || c == b'?' {
                    if matches!(c, b'x' | b'X' | b'z' | b'Z' | b'?') {
                        return Err(FrontendError::Lex {
                            line: start_line,
                            col: start_col,
                            message: "4-state X/Z literal bits are not supported in synthesizable RTL".into(),
                        });
                    }
                    digits.push(c as char);
                    self.bump();
                } else {
                    break;
                }
            }
            if digits.is_empty() {
                return Err(FrontendError::Lex {
                    line: start_line,
                    col: start_col,
                    message: "expected digits in based integer literal".into(),
                });
            }
            let value = u128::from_str_radix(&digits, radix).map_err(|_| FrontendError::Lex {
                line: start_line,
                col: start_col,
                message: format!("invalid base-{radix} literal `{digits}`"),
            })?;
            return Ok(IntLiteral { width, value });
        }

        // Unsized decimal integer
        let value = prefix_digits
            .parse::<u128>()
            .map_err(|_| FrontendError::Lex {
                line: start_line,
                col: start_col,
                message: format!("invalid decimal literal `{prefix_digits}`"),
            })?;
        Ok(IntLiteral { width: None, value })
    }
}
