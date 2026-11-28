//! Recursive-descent parser for synthesizable Verilog-2001 modules.

use crate::FrontendError;
use crate::ast::{
    BinaryOp, Expr, Module, ModuleItem, NetKind, ParamDecl, PortDirection, PortHeader, Range, Span,
    Stmt, UnaryOp,
};
use crate::lexer::{Token, TokenKind, tokenize};

/// Parse one or more Verilog-2001 modules from source text.
pub fn parse_modules(src: &str) -> Result<Vec<Module>, FrontendError> {
    let tokens = tokenize(src)?;
    let mut parser = Parser::new(tokens);
    let mut modules = Vec::new();
    while !parser.at_eof() {
        modules.push(parser.parse_module()?);
    }
    if modules.is_empty() {
        return Err(FrontendError::Parse {
            line: 1,
            col: 1,
            message: "expected `module` declaration".into(),
        });
    }
    Ok(modules)
}

/// Parse a single Verilog-2001 module from source text.
pub fn parse_module(src: &str) -> Result<Module, FrontendError> {
    let mut modules = parse_modules(src)?;
    if modules.len() != 1 {
        let span = modules[1].span;
        return Err(FrontendError::Parse {
            line: span.start_line,
            col: span.start_col,
            message: format!("expected a single module, found {}", modules.len()),
        });
    }
    Ok(modules.pop().unwrap())
}

struct Parser {
    tokens: Vec<Token>,
    pos: usize,
}

impl Parser {
    fn new(tokens: Vec<Token>) -> Self {
        Self { tokens, pos: 0 }
    }

    fn peek(&self) -> &Token {
        &self.tokens[self.pos.min(self.tokens.len() - 1)]
    }

    fn peek_at(&self, offset: usize) -> &Token {
        let idx = (self.pos + offset).min(self.tokens.len() - 1);
        &self.tokens[idx]
    }

    fn at_eof(&self) -> bool {
        self.peek().kind == TokenKind::Eof
    }

    fn bump(&mut self) -> Token {
        let tok = self.peek().clone();
        if self.pos + 1 < self.tokens.len() {
            self.pos += 1;
        }
        tok
    }

    fn parse_err(&self, span: Span, msg: impl Into<String>) -> FrontendError {
        FrontendError::Parse {
            line: span.start_line,
            col: span.start_col,
            message: msg.into(),
        }
    }

    fn unsupported_err(&self, span: Span, msg: impl Into<String>) -> FrontendError {
        FrontendError::Unsupported {
            line: span.start_line,
            col: span.start_col,
            message: msg.into(),
        }
    }

    fn expect(&mut self, expected: TokenKind, desc: &str) -> Result<Token, FrontendError> {
        let tok = self.peek().clone();
        if tok.kind == expected {
            Ok(self.bump())
        } else {
            Err(self.parse_err(tok.span, format!("expected {desc}, found {:?}", tok.kind)))
        }
    }

    fn expect_ident(&mut self, desc: &str) -> Result<(String, Span), FrontendError> {
        let tok = self.peek().clone();
        if let TokenKind::Ident(name) = tok.kind {
            self.bump();
            Ok((name, tok.span))
        } else {
            Err(self.parse_err(tok.span, format!("expected {desc}, found {:?}", tok.kind)))
        }
    }

    fn parse_module(&mut self) -> Result<Module, FrontendError> {
        let start = self.expect(TokenKind::Module, "`module`")?.span;
        let (name, _) = self.expect_ident("module name")?;

        let mut header_params = Vec::new();
        if self.peek().kind == TokenKind::Hash {
            self.bump();
            self.expect(TokenKind::LParen, "`(`")?;
            if self.peek().kind != TokenKind::RParen {
                loop {
                    let is_local = match self.peek().kind {
                        TokenKind::Parameter => {
                            self.bump();
                            false
                        }
                        TokenKind::Localparam => {
                            self.bump();
                            true
                        }
                        _ => false,
                    };
                    let range = self.try_parse_range()?;
                    let (pname, pspan) = self.expect_ident("parameter name")?;
                    self.expect(TokenKind::Eq, "`=`")?;
                    let value = self.parse_expr()?;
                    let span = pspan.merge(value.span());
                    header_params.push(ParamDecl {
                        is_local,
                        name: pname,
                        range,
                        value,
                        span,
                    });
                    if self.peek().kind == TokenKind::Comma {
                        self.bump();
                    } else {
                        break;
                    }
                }
            }
            self.expect(TokenKind::RParen, "`)`")?;
        }

        let mut ports = Vec::new();
        if self.peek().kind == TokenKind::LParen {
            self.bump();
            if self.peek().kind != TokenKind::RParen {
                ports = self.parse_port_header_list()?;
            }
            self.expect(TokenKind::RParen, "`)`")?;
        }
        self.expect(TokenKind::Semicolon, "`;`")?;

        let mut items = Vec::new();
        while self.peek().kind != TokenKind::EndModule && !self.at_eof() {
            items.push(self.parse_module_item()?);
        }
        let end = self.expect(TokenKind::EndModule, "`endmodule`")?.span;

        Ok(Module {
            name,
            header_params,
            ports,
            items,
            span: start.merge(end),
        })
    }

    fn parse_port_header_list(&mut self) -> Result<Vec<PortHeader>, FrontendError> {
        let mut ports = Vec::new();
        let mut last_ansi: Option<(PortDirection, Option<NetKind>, Option<Range>)> = None;

        loop {
            if let Some(dir) = self.try_parse_port_dir() {
                let start = self.peek_at(0).span;
                let net_kind = self.try_parse_net_kind();
                let range = self.try_parse_range()?;
                let (name, nspan) = self.expect_ident("port name")?;
                last_ansi = Some((dir, net_kind, range.clone()));
                ports.push(PortHeader::Ansi {
                    dir,
                    net_kind,
                    range,
                    name,
                    span: start.merge(nspan),
                });
            } else if let Some((dir, net_kind, ref range)) = last_ansi {
                let (name, nspan) = self.expect_ident("port name")?;
                ports.push(PortHeader::Ansi {
                    dir,
                    net_kind,
                    range: range.clone(),
                    name,
                    span: nspan,
                });
            } else {
                let (name, nspan) = self.expect_ident("port name")?;
                ports.push(PortHeader::Name { name, span: nspan });
            }

            if self.peek().kind == TokenKind::Comma {
                self.bump();
                if self.peek().kind == TokenKind::RParen {
                    break;
                }
            } else {
                break;
            }
        }
        Ok(ports)
    }

    fn try_parse_port_dir(&mut self) -> Option<PortDirection> {
        let dir = match self.peek().kind {
            TokenKind::Input => PortDirection::Input,
            TokenKind::Output => PortDirection::Output,
            TokenKind::Inout => PortDirection::Inout,
            _ => return None,
        };
        self.bump();
        Some(dir)
    }

    fn try_parse_net_kind(&mut self) -> Option<NetKind> {
        let kind = match self.peek().kind {
            TokenKind::Wire => NetKind::Wire,
            TokenKind::Reg => NetKind::Reg,
            _ => return None,
        };
        self.bump();
        Some(kind)
    }

    fn try_parse_range(&mut self) -> Result<Option<Range>, FrontendError> {
        if self.peek().kind != TokenKind::LBracket {
            return Ok(None);
        }
        let start = self.bump().span;
        let msb = self.parse_expr()?;
        self.expect(TokenKind::Colon, "`:` in bit range")?;
        let lsb = self.parse_expr()?;
        let end = self.expect(TokenKind::RBracket, "`]`")?.span;
        Ok(Some(Range {
            msb,
            lsb,
            span: start.merge(end),
        }))
    }

    fn parse_module_item(&mut self) -> Result<ModuleItem, FrontendError> {
        let tok = self.peek().clone();
        match tok.kind {
            TokenKind::Input | TokenKind::Output | TokenKind::Inout => {
                let dir = self.try_parse_port_dir().unwrap();
                let net_kind = self.try_parse_net_kind();
                let range = self.try_parse_range()?;
                let mut names = Vec::new();
                loop {
                    names.push(self.expect_ident("port name")?);
                    if self.peek().kind == TokenKind::Comma {
                        self.bump();
                    } else {
                        break;
                    }
                }
                let end = self.expect(TokenKind::Semicolon, "`;`")?.span;
                Ok(ModuleItem::PortDecl {
                    dir,
                    net_kind,
                    range,
                    names,
                    span: tok.span.merge(end),
                })
            }
            TokenKind::Wire | TokenKind::Reg => {
                let kind = self.try_parse_net_kind().unwrap();
                let range = self.try_parse_range()?;
                let mut decls = Vec::new();
                loop {
                    let (name, nspan) = self.expect_ident("signal name")?;
                    let init = if self.peek().kind == TokenKind::Eq {
                        let eq_span = self.bump().span;
                        if kind == NetKind::Reg {
                            return Err(self.unsupported_err(
                                eq_span,
                                "inline initializers on `reg` declarations are not supported; use synchronous reset",
                            ));
                        }
                        Some(self.parse_expr()?)
                    } else {
                        None
                    };
                    decls.push((name, init, nspan));
                    if self.peek().kind == TokenKind::Comma {
                        self.bump();
                    } else {
                        break;
                    }
                }
                let end = self.expect(TokenKind::Semicolon, "`;`")?.span;
                Ok(ModuleItem::NetDecl {
                    kind,
                    range,
                    decls,
                    span: tok.span.merge(end),
                })
            }
            TokenKind::Parameter | TokenKind::Localparam => {
                let is_local = tok.kind == TokenKind::Localparam;
                self.bump();
                let range = self.try_parse_range()?;
                let (name, _) = self.expect_ident("parameter name")?;
                self.expect(TokenKind::Eq, "`=`")?;
                let value = self.parse_expr()?;
                let end = self.expect(TokenKind::Semicolon, "`;`")?.span;
                Ok(ModuleItem::ParamDecl(ParamDecl {
                    is_local,
                    name,
                    range,
                    value,
                    span: tok.span.merge(end),
                }))
            }
            TokenKind::Assign => {
                self.bump();
                let lhs = self.parse_lhs()?;
                self.expect(TokenKind::Eq, "`=`")?;
                let rhs = self.parse_expr()?;
                let end = self.expect(TokenKind::Semicolon, "`;`")?.span;
                Ok(ModuleItem::Assign {
                    lhs,
                    rhs,
                    span: tok.span.merge(end),
                })
            }
            TokenKind::Always => self.parse_always(),
            TokenKind::Ident(_) => self.parse_instance(),
            _ => Err(self.parse_err(
                tok.span,
                format!("unexpected token {:?} in module body", tok.kind),
            )),
        }
    }

    fn parse_always(&mut self) -> Result<ModuleItem, FrontendError> {
        let start = self.expect(TokenKind::Always, "`always`")?.span;
        self.expect(TokenKind::At, "`@` after `always`")?;

        if self.peek().kind == TokenKind::Star {
            return Err(self.unsupported_err(
                self.peek().span,
                "combinational `always @*` blocks (and inferred latches) are not supported; use continuous `assign`",
            ));
        }

        self.expect(TokenKind::LParen, "`(` in sensitivity list")?;

        match self.peek().kind {
            TokenKind::Star => {
                return Err(self.unsupported_err(
                    self.peek().span,
                    "combinational `always @(*)` blocks (and inferred latches) are not supported; use continuous `assign`",
                ));
            }
            TokenKind::Negedge => {
                return Err(self.unsupported_err(
                    self.peek().span,
                    "`negedge` clock sensitivity is not supported; use `posedge`",
                ));
            }
            TokenKind::Posedge => {
                self.bump();
            }
            _ => {
                return Err(self.unsupported_err(
                    self.peek().span,
                    "level-sensitive `always` blocks (and latches) are not supported; use `always @(posedge clk)` or continuous `assign`",
                ));
            }
        }

        let (clk, clk_span) = self.expect_ident("clock signal name")?;

        if matches!(self.peek().kind, TokenKind::Or | TokenKind::Comma) {
            return Err(self.unsupported_err(
                self.peek().span,
                "asynchronous reset / multi-event sensitivity lists are not supported; use synchronous reset inside `always @(posedge clk)`",
            ));
        }
        self.expect(TokenKind::RParen, "`)` after sensitivity list")?;

        let body = self.parse_stmt()?;
        let end = match &body {
            Stmt::Block { span, .. }
            | Stmt::NonBlockingAssign { span, .. }
            | Stmt::If { span, .. } => *span,
        };

        Ok(ModuleItem::Always {
            clk,
            clk_span,
            body,
            span: start.merge(end),
        })
    }

    fn parse_stmt(&mut self) -> Result<Stmt, FrontendError> {
        let tok = self.peek().clone();
        match tok.kind {
            TokenKind::Begin => {
                self.bump();
                let mut stmts = Vec::new();
                while self.peek().kind != TokenKind::End && !self.at_eof() {
                    stmts.push(self.parse_stmt()?);
                }
                let end = self.expect(TokenKind::End, "`end`")?.span;
                Ok(Stmt::Block {
                    stmts,
                    span: tok.span.merge(end),
                })
            }
            TokenKind::If => {
                self.bump();
                self.expect(TokenKind::LParen, "`(` after `if`")?;
                let cond = self.parse_expr()?;
                self.expect(TokenKind::RParen, "`)` after `if` condition")?;
                let then_branch = Box::new(self.parse_stmt()?);
                let else_branch = if self.peek().kind == TokenKind::Else {
                    self.bump();
                    Some(Box::new(self.parse_stmt()?))
                } else {
                    None
                };
                let end = match &else_branch {
                    Some(b) => stmt_span(b),
                    None => stmt_span(&then_branch),
                };
                Ok(Stmt::If {
                    cond,
                    then_branch,
                    else_branch,
                    span: tok.span.merge(end),
                })
            }
            TokenKind::Case => Err(self.unsupported_err(
                tok.span,
                "`case` statements are not supported; use `if`/`else` or ternary expressions",
            )),
            _ => {
                let lhs = self.parse_lhs()?;
                match self.peek().kind {
                    TokenKind::Le => {
                        self.bump();
                        let rhs = self.parse_expr()?;
                        let end = self.expect(TokenKind::Semicolon, "`;`")?.span;
                        Ok(Stmt::NonBlockingAssign {
                            lhs,
                            rhs,
                            span: tok.span.merge(end),
                        })
                    }
                    TokenKind::Eq => Err(self.unsupported_err(
                        self.peek().span,
                        "blocking assignment `=` is not supported inside sequential `always` blocks; use non-blocking `<=`",
                    )),
                    _ => Err(self.parse_err(
                        self.peek().span,
                        format!("expected `<=` in sequential assignment, found {:?}", self.peek().kind),
                    )),
                }
            }
        }
    }

    fn parse_instance(&mut self) -> Result<ModuleItem, FrontendError> {
        let (cell_type, start) = self.expect_ident("cell type")?;
        let mut params = Vec::new();
        if self.peek().kind == TokenKind::Hash {
            self.bump();
            self.expect(TokenKind::LParen, "`(`")?;
            if self.peek().kind != TokenKind::RParen {
                loop {
                    let dot_span = self.expect(TokenKind::Dot, "`.` before parameter name")?.span;
                    let (pname, _) = self.expect_ident("parameter name")?;
                    self.expect(TokenKind::LParen, "`(`")?;
                    let expr = self.parse_expr()?;
                    let rparen = self.expect(TokenKind::RParen, "`)`")?.span;
                    params.push((pname, expr, dot_span.merge(rparen)));
                    if self.peek().kind == TokenKind::Comma {
                        self.bump();
                    } else {
                        break;
                    }
                }
            }
            self.expect(TokenKind::RParen, "`)`")?;
        }

        let (inst_name, _) = self.expect_ident("instance name")?;
        self.expect(TokenKind::LParen, "`(`")?;
        let mut conns = Vec::new();
        if self.peek().kind != TokenKind::RParen {
            loop {
                let dot_span = self.expect(TokenKind::Dot, "`.` before port name")?.span;
                let (port_name, _) = self.expect_ident("port name")?;
                self.expect(TokenKind::LParen, "`(`")?;
                let expr = self.parse_expr()?;
                let rparen = self.expect(TokenKind::RParen, "`)`")?.span;
                conns.push((port_name, expr, dot_span.merge(rparen)));
                if self.peek().kind == TokenKind::Comma {
                    self.bump();
                    if self.peek().kind == TokenKind::RParen {
                        break;
                    }
                } else {
                    break;
                }
            }
        }
        self.expect(TokenKind::RParen, "`)`")?;
        let end = self.expect(TokenKind::Semicolon, "`;`")?.span;

        Ok(ModuleItem::Instance {
            cell_type,
            params,
            inst_name,
            conns,
            span: start.merge(end),
        })
    }

    fn parse_lhs(&mut self) -> Result<Expr, FrontendError> {
        let tok = self.peek().clone();
        match tok.kind {
            TokenKind::LBrace => self.parse_concat_or_repeat(false),
            TokenKind::Ident(_) => self.parse_ident_or_select(),
            _ => Err(self.parse_err(
                tok.span,
                format!("expected assignment target, found {:?}", tok.kind),
            )),
        }
    }

    fn parse_expr(&mut self) -> Result<Expr, FrontendError> {
        self.parse_ternary()
    }

    fn parse_ternary(&mut self) -> Result<Expr, FrontendError> {
        let cond = self.parse_log_or()?;
        if self.peek().kind == TokenKind::Question {
            self.bump();
            let then_expr = self.parse_expr()?;
            self.expect(TokenKind::Colon, "`:` in ternary expression")?;
            let else_expr = self.parse_ternary()?;
            let span = cond.span().merge(else_expr.span());
            Ok(Expr::Ternary {
                cond: Box::new(cond),
                then_expr: Box::new(then_expr),
                else_expr: Box::new(else_expr),
                span,
            })
        } else {
            Ok(cond)
        }
    }

    fn parse_log_or(&mut self) -> Result<Expr, FrontendError> {
        let mut lhs = self.parse_log_and()?;
        while self.peek().kind == TokenKind::PipePipe {
            self.bump();
            let rhs = self.parse_log_and()?;
            let span = lhs.span().merge(rhs.span());
            lhs = Expr::Binary {
                op: BinaryOp::LogOr,
                lhs: Box::new(lhs),
                rhs: Box::new(rhs),
                span,
            };
        }
        Ok(lhs)
    }

    fn parse_log_and(&mut self) -> Result<Expr, FrontendError> {
        let mut lhs = self.parse_bit_or()?;
        while self.peek().kind == TokenKind::AmpAmp {
            self.bump();
            let rhs = self.parse_bit_or()?;
            let span = lhs.span().merge(rhs.span());
            lhs = Expr::Binary {
                op: BinaryOp::LogAnd,
                lhs: Box::new(lhs),
                rhs: Box::new(rhs),
                span,
            };
        }
        Ok(lhs)
    }

    fn parse_bit_or(&mut self) -> Result<Expr, FrontendError> {
        let mut lhs = self.parse_bit_xor()?;
        while self.peek().kind == TokenKind::Pipe {
            self.bump();
            let rhs = self.parse_bit_xor()?;
            let span = lhs.span().merge(rhs.span());
            lhs = Expr::Binary {
                op: BinaryOp::BitOr,
                lhs: Box::new(lhs),
                rhs: Box::new(rhs),
                span,
            };
        }
        Ok(lhs)
    }

    fn parse_bit_xor(&mut self) -> Result<Expr, FrontendError> {
        let mut lhs = self.parse_bit_and()?;
        loop {
            let op = match self.peek().kind {
                TokenKind::Caret => BinaryOp::BitXor,
                TokenKind::TildeCaret => BinaryOp::BitXnor,
                _ => break,
            };
            self.bump();
            let rhs = self.parse_bit_and()?;
            let span = lhs.span().merge(rhs.span());
            lhs = Expr::Binary {
                op,
                lhs: Box::new(lhs),
                rhs: Box::new(rhs),
                span,
            };
        }
        Ok(lhs)
    }

    fn parse_bit_and(&mut self) -> Result<Expr, FrontendError> {
        let mut lhs = self.parse_equality()?;
        while self.peek().kind == TokenKind::Amp {
            self.bump();
            let rhs = self.parse_equality()?;
            let span = lhs.span().merge(rhs.span());
            lhs = Expr::Binary {
                op: BinaryOp::BitAnd,
                lhs: Box::new(lhs),
                rhs: Box::new(rhs),
                span,
            };
        }
        Ok(lhs)
    }

    fn parse_equality(&mut self) -> Result<Expr, FrontendError> {
        let mut lhs = self.parse_relational()?;
        loop {
            let op = match self.peek().kind {
                TokenKind::EqEq => BinaryOp::Eq,
                TokenKind::BangEq => BinaryOp::Ne,
                _ => break,
            };
            self.bump();
            let rhs = self.parse_relational()?;
            let span = lhs.span().merge(rhs.span());
            lhs = Expr::Binary {
                op,
                lhs: Box::new(lhs),
                rhs: Box::new(rhs),
                span,
            };
        }
        Ok(lhs)
    }

    fn parse_relational(&mut self) -> Result<Expr, FrontendError> {
        let mut lhs = self.parse_shift()?;
        loop {
            let op = match self.peek().kind {
                TokenKind::Lt => BinaryOp::Lt,
                TokenKind::Le => BinaryOp::Le,
                TokenKind::Gt => BinaryOp::Gt,
                TokenKind::Ge => BinaryOp::Ge,
                _ => break,
            };
            self.bump();
            let rhs = self.parse_shift()?;
            let span = lhs.span().merge(rhs.span());
            lhs = Expr::Binary {
                op,
                lhs: Box::new(lhs),
                rhs: Box::new(rhs),
                span,
            };
        }
        Ok(lhs)
    }

    fn parse_shift(&mut self) -> Result<Expr, FrontendError> {
        let mut lhs = self.parse_additive()?;
        loop {
            let op = match self.peek().kind {
                TokenKind::Shl => BinaryOp::Shl,
                TokenKind::Shr => BinaryOp::Shr,
                _ => break,
            };
            self.bump();
            let rhs = self.parse_additive()?;
            let span = lhs.span().merge(rhs.span());
            lhs = Expr::Binary {
                op,
                lhs: Box::new(lhs),
                rhs: Box::new(rhs),
                span,
            };
        }
        Ok(lhs)
    }

    fn parse_additive(&mut self) -> Result<Expr, FrontendError> {
        let mut lhs = self.parse_unary()?;
        loop {
            let op = match self.peek().kind {
                TokenKind::Plus => BinaryOp::Add,
                TokenKind::Minus => BinaryOp::Sub,
                _ => break,
            };
            self.bump();
            let rhs = self.parse_unary()?;
            let span = lhs.span().merge(rhs.span());
            lhs = Expr::Binary {
                op,
                lhs: Box::new(lhs),
                rhs: Box::new(rhs),
                span,
            };
        }
        Ok(lhs)
    }

    fn parse_unary(&mut self) -> Result<Expr, FrontendError> {
        let tok = self.peek().clone();
        let op = match tok.kind {
            TokenKind::Tilde => Some(UnaryOp::BitNot),
            TokenKind::Bang => Some(UnaryOp::LogNot),
            TokenKind::Minus => Some(UnaryOp::Neg),
            TokenKind::Plus => Some(UnaryOp::Pos),
            TokenKind::Amp => Some(UnaryOp::RedAnd),
            TokenKind::Pipe => Some(UnaryOp::RedOr),
            TokenKind::Caret => Some(UnaryOp::RedXor),
            _ => None,
        };
        if let Some(op) = op {
            self.bump();
            let expr = self.parse_unary()?;
            let span = tok.span.merge(expr.span());
            Ok(Expr::Unary {
                op,
                expr: Box::new(expr),
                span,
            })
        } else {
            self.parse_primary()
        }
    }

    fn parse_primary(&mut self) -> Result<Expr, FrontendError> {
        let tok = self.peek().clone();
        match tok.kind {
            TokenKind::Ident(_) => self.parse_ident_or_select(),
            TokenKind::Number(lit) => {
                self.bump();
                Ok(Expr::Number(lit, tok.span))
            }
            TokenKind::StringLit(s) => {
                self.bump();
                Ok(Expr::StringLit(s, tok.span))
            }
            TokenKind::LParen => {
                self.bump();
                let expr = self.parse_expr()?;
                self.expect(TokenKind::RParen, "`)`")?;
                Ok(expr)
            }
            TokenKind::LBrace => self.parse_concat_or_repeat(true),
            _ => Err(self.parse_err(
                tok.span,
                format!("expected expression, found {:?}", tok.kind),
            )),
        }
    }

    fn parse_ident_or_select(&mut self) -> Result<Expr, FrontendError> {
        let (name, start) = self.expect_ident("identifier")?;
        if self.peek().kind == TokenKind::LBracket {
            self.bump();
            let first = self.parse_expr()?;
            if self.peek().kind == TokenKind::Colon {
                self.bump();
                let second = self.parse_expr()?;
                let end = self.expect(TokenKind::RBracket, "`]`")?.span;
                Ok(Expr::PartSelect {
                    target: name,
                    msb: Box::new(first),
                    lsb: Box::new(second),
                    span: start.merge(end),
                })
            } else {
                let end = self.expect(TokenKind::RBracket, "`]`")?.span;
                Ok(Expr::BitSelect {
                    target: name,
                    index: Box::new(first),
                    span: start.merge(end),
                })
            }
        } else {
            Ok(Expr::Ident(name, start))
        }
    }

    fn parse_concat_or_repeat(&mut self, allow_repeat: bool) -> Result<Expr, FrontendError> {
        let start = self.expect(TokenKind::LBrace, "`{`")?.span;
        let first = self.parse_expr()?;
        if allow_repeat && self.peek().kind == TokenKind::LBrace {
            self.bump();
            let mut items = vec![self.parse_expr()?];
            while self.peek().kind == TokenKind::Comma {
                self.bump();
                items.push(self.parse_expr()?);
            }
            self.expect(TokenKind::RBrace, "`}` in replication")?;
            let end = self.expect(TokenKind::RBrace, "`}`")?.span;
            return Ok(Expr::Repeat {
                count: Box::new(first),
                items,
                span: start.merge(end),
            });
        }
        let mut items = vec![first];
        while self.peek().kind == TokenKind::Comma {
            self.bump();
            items.push(self.parse_expr()?);
        }
        let end = self.expect(TokenKind::RBrace, "`}`")?.span;
        Ok(Expr::Concat {
            items,
            span: start.merge(end),
        })
    }
}

fn stmt_span(stmt: &Stmt) -> Span {
    match stmt {
        Stmt::Block { span, .. }
        | Stmt::NonBlockingAssign { span, .. }
        | Stmt::If { span, .. } => *span,
    }
}
