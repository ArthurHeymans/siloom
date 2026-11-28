//! Abstract syntax tree for synthesizable Verilog-2001 modules.

/// 1-based source location span in a Verilog file.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct Span {
    pub start_line: u32,
    pub start_col: u32,
    pub end_line: u32,
    pub end_col: u32,
}

impl Span {
    pub const fn new(start_line: u32, start_col: u32, end_line: u32, end_col: u32) -> Self {
        Self {
            start_line,
            start_col,
            end_line,
            end_col,
        }
    }

    pub const fn merge(self, other: Self) -> Self {
        Self {
            start_line: self.start_line,
            start_col: self.start_col,
            end_line: other.end_line,
            end_col: other.end_col,
        }
    }
}

/// Sized or unsized Verilog integer literal.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct IntLiteral {
    /// Explicit bit width if specified (e.g. `8` in `8'hFF`), or `None` for unsized literals.
    pub width: Option<u32>,
    /// Numeric value (up to 128 bits).
    pub value: u128,
}

/// Port direction in a module declaration.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum PortDirection {
    Input,
    Output,
    Inout,
}

/// Net or variable storage class.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum NetKind {
    Wire,
    Reg,
}

/// Bit-vector range `[msb:lsb]`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Range {
    pub msb: Expr,
    pub lsb: Expr,
    pub span: Span,
}

/// Parameter or localparam declaration.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ParamDecl {
    pub is_local: bool,
    pub name: String,
    pub range: Option<Range>,
    pub value: Expr,
    pub span: Span,
}

/// A single port entry in a module header.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum PortHeader {
    /// ANSI-style port declaration inside the module header.
    Ansi {
        dir: PortDirection,
        net_kind: Option<NetKind>,
        range: Option<Range>,
        name: String,
        span: Span,
    },
    /// Non-ANSI port name reference (declared in module body).
    Name { name: String, span: Span },
}

/// Top-level parsed Verilog module.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Module {
    pub name: String,
    pub header_params: Vec<ParamDecl>,
    pub ports: Vec<PortHeader>,
    pub items: Vec<ModuleItem>,
    pub span: Span,
}

/// Item inside a `module ... endmodule` body.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ModuleItem {
    /// Non-ANSI port declaration in the module body.
    PortDecl {
        dir: PortDirection,
        net_kind: Option<NetKind>,
        range: Option<Range>,
        names: Vec<(String, Span)>,
        span: Span,
    },
    /// `wire` or `reg` declaration (with optional inline `= expr` for `wire`).
    NetDecl {
        kind: NetKind,
        range: Option<Range>,
        decls: Vec<(String, Option<Expr>, Span)>,
        span: Span,
    },
    /// `parameter` or `localparam` declaration.
    ParamDecl(ParamDecl),
    /// Continuous assignment `assign lhs = rhs;`.
    Assign { lhs: Expr, rhs: Expr, span: Span },
    /// Sequential block `always @(posedge clk) stmt`.
    Always {
        clk: String,
        clk_span: Span,
        body: Stmt,
        span: Span,
    },
    /// Structural primitive or submodule instantiation.
    Instance {
        cell_type: String,
        params: Vec<(String, Expr, Span)>,
        inst_name: String,
        conns: Vec<(String, Expr, Span)>,
        span: Span,
    },
}

/// Statement inside a sequential `always @(posedge clk)` block.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Stmt {
    Block {
        stmts: Vec<Stmt>,
        span: Span,
    },
    NonBlockingAssign {
        lhs: Expr,
        rhs: Expr,
        span: Span,
    },
    If {
        cond: Expr,
        then_branch: Box<Stmt>,
        else_branch: Option<Box<Stmt>>,
        span: Span,
    },
}

/// Unary operator.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum UnaryOp {
    BitNot,
    LogNot,
    Neg,
    Pos,
    RedAnd,
    RedOr,
    RedXor,
}

/// Binary operator.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum BinaryOp {
    Add,
    Sub,
    BitAnd,
    BitOr,
    BitXor,
    BitXnor,
    LogAnd,
    LogOr,
    Eq,
    Ne,
    Lt,
    Le,
    Gt,
    Ge,
    Shl,
    Shr,
}

/// Verilog expression.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Expr {
    Ident(String, Span),
    Number(IntLiteral, Span),
    StringLit(String, Span),
    BitSelect {
        target: String,
        index: Box<Expr>,
        span: Span,
    },
    PartSelect {
        target: String,
        msb: Box<Expr>,
        lsb: Box<Expr>,
        span: Span,
    },
    Concat {
        items: Vec<Expr>,
        span: Span,
    },
    Repeat {
        count: Box<Expr>,
        items: Vec<Expr>,
        span: Span,
    },
    Unary {
        op: UnaryOp,
        expr: Box<Expr>,
        span: Span,
    },
    Binary {
        op: BinaryOp,
        lhs: Box<Expr>,
        rhs: Box<Expr>,
        span: Span,
    },
    Ternary {
        cond: Box<Expr>,
        then_expr: Box<Expr>,
        else_expr: Box<Expr>,
        span: Span,
    },
}

impl Expr {
    pub fn span(&self) -> Span {
        match self {
            Self::Ident(_, s)
            | Self::Number(_, s)
            | Self::StringLit(_, s)
            | Self::BitSelect { span: s, .. }
            | Self::PartSelect { span: s, .. }
            | Self::Concat { span: s, .. }
            | Self::Repeat { span: s, .. }
            | Self::Unary { span: s, .. }
            | Self::Binary { span: s, .. }
            | Self::Ternary { span: s, .. } => *s,
        }
    }
}
