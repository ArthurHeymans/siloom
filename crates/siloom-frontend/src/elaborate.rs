//! Bit-blasting elaborator from Verilog AST into [`siloom_ir::Netlist`].
//!
//! Lowers combinational logic into LUT primitives and sequential `always @(posedge clk)`
//! registers into DFF primitives from a configurable [`siloom_synth::TechLibrary`].

use crate::FrontendError;
use crate::ast::{
    BinaryOp, Expr, Module, ModuleItem, NetKind, PortDirection, PortHeader, Range, Span, Stmt,
    UnaryOp,
};
use siloom_ir::{ConstBit, FileId, NetId, Netlist, PortDir, Signal, SourceSpan, SpanId, TopPort};
use siloom_synth::{LutSpec, TechLibrary};
use std::collections::{BTreeMap, BTreeSet};

const LUT_INPUT_PORTS: [&str; 4] = ["I0", "I1", "I2", "I3"];

/// Configuration for elaborating Verilog AST into a [`Netlist`].
#[derive(Debug, Clone)]
pub struct ElaborateConfig {
    /// Technology library supplying LUT, flop, and combinational primitive schemas.
    pub tech_library: TechLibrary,
    /// Optional logical source filename recorded in [`siloom_ir::ProvenanceTable`].
    pub source_name: String,
}

impl Default for ElaborateConfig {
    fn default() -> Self {
        Self {
            tech_library: TechLibrary::generic(),
            source_name: "<verilog>".to_owned(),
        }
    }
}

/// Elaborate a parsed Verilog [`Module`] into a [`Netlist`].
pub fn elaborate_module(module: &Module, config: &ElaborateConfig) -> Result<Netlist, FrontendError> {
    let mut elab = Elaborator::new(module, config)?;
    elab.run(module)?;
    Ok(elab.nl)
}

#[derive(Debug, Clone)]
struct SignalDecl {
    name: String,
    kind: NetKind,
    port_dir: Option<PortDirection>,
    msb: i64,
    lsb: i64,
    /// LSB-first net IDs: `nets[0]` corresponds to Verilog index `lsb`.
    nets: Vec<NetId>,
}

impl SignalDecl {
    fn width(&self) -> usize {
        self.nets.len()
    }

    fn bit_offset(&self, index: i64) -> Option<usize> {
        if self.msb >= self.lsb {
            if index >= self.lsb && index <= self.msb {
                Some((index - self.lsb) as usize)
            } else {
                None
            }
        } else if index >= self.msb && index <= self.lsb {
            Some((self.lsb - index) as usize)
        } else {
            None
        }
    }

    fn part_offsets(&self, msb: i64, lsb: i64) -> Option<(usize, usize)> {
        let hi = self.bit_offset(msb)?;
        let lo = self.bit_offset(lsb)?;
        if hi >= lo {
            Some((lo, hi))
        } else {
            None
        }
    }
}

#[derive(Debug, Clone)]
struct EvalBits {
    bits: Vec<Signal>,
    /// True if this value came from an unsized integer literal and may be resized to match a peer.
    unsized_val: Option<u128>,
}

impl EvalBits {
    fn sized(bits: Vec<Signal>) -> Self {
        Self {
            bits,
            unsized_val: None,
        }
    }

    fn len(&self) -> usize {
        self.bits.len()
    }

    fn resize_unsized(&self, target_width: usize, span: Span) -> Result<Vec<Signal>, FrontendError> {
        if let Some(val) = self.unsized_val {
            Ok(const_bits(val, target_width))
        } else if self.bits.len() == target_width {
            Ok(self.bits.clone())
        } else {
            Err(FrontendError::WidthMismatch {
                expected: target_width,
                found: self.bits.len(),
                line: span.start_line,
                col: span.start_col,
            })
        }
    }
}

struct Elaborator<'a> {
    lib: &'a TechLibrary,
    lut_family: &'static str,
    flop_kind: String,
    flop_clk_port: &'static str,
    nl: Netlist,
    file_id: FileId,
    params: BTreeMap<String, i64>,
    signals: BTreeMap<String, SignalDecl>,
    port_order: Vec<String>,
    next_cell: usize,
    next_net: usize,
}

impl<'a> Elaborator<'a> {
    fn new(module: &Module, config: &'a ElaborateConfig) -> Result<Self, FrontendError> {
        let lib = &config.tech_library;
        let lut_family = lib
            .luts
            .first()
            .ok_or_else(|| FrontendError::Elaborate {
                line: module.span.start_line,
                col: module.span.start_col,
                message: "TechLibrary defines no LUT primitives".into(),
            })?
            .family;
        let flop = lib.flops.first().ok_or_else(|| FrontendError::Elaborate {
            line: module.span.start_line,
            col: module.span.start_col,
            message: "TechLibrary defines no flip-flop primitives".into(),
        })?;
        let flop_suffix = flop.suffixes.first().copied().unwrap_or("");
        let flop_kind = format!("{}{flop_suffix}", flop.kind_prefix);
        let flop_clk_port = flop.clk_port;

        let mut nl = Netlist::new(&module.name);
        let file_id = nl.provenance.intern_file(&config.source_name);

        Ok(Self {
            lib,
            lut_family,
            flop_kind,
            flop_clk_port,
            nl,
            file_id,
            params: BTreeMap::new(),
            signals: BTreeMap::new(),
            port_order: Vec::new(),
            next_cell: 0,
            next_net: 0,
        })
    }

    fn add_span(&mut self, span: Span) -> SpanId {
        self.nl.provenance.add_span(SourceSpan {
            file: self.file_id,
            start_line: span.start_line,
            start_col: span.start_col,
            end_line: span.end_line,
            end_col: span.end_col,
        })
    }

    fn run(&mut self, module: &Module) -> Result<(), FrontendError> {
        // 1. Evaluate parameters and localparams.
        for p in &module.header_params {
            let val = self.eval_const_int(&p.value)?;
            self.params.insert(p.name.clone(), val);
        }
        for item in &module.items {
            if let ModuleItem::ParamDecl(p) = item {
                let val = self.eval_const_int(&p.value)?;
                self.params.insert(p.name.clone(), val);
            }
        }

        // 2. Collect ports and signal declarations.
        self.collect_declarations(module)?;

        // 3. Elaborate continuous assignments (both `assign` and inline `wire w = expr;`).
        for item in &module.items {
            match item {
                ModuleItem::Assign { lhs, rhs, span } => {
                    self.elaborate_assign(lhs, rhs, *span)?;
                }
                ModuleItem::NetDecl {
                    kind: NetKind::Wire,
                    decls,
                    ..
                } => {
                    for (name, init, span) in decls {
                        if let Some(rhs) = init {
                            let lhs = Expr::Ident(name.clone(), *span);
                            self.elaborate_assign(&lhs, rhs, *span)?;
                        }
                    }
                }
                _ => {}
            }
        }

        // 4. Elaborate sequential `always @(posedge clk)` blocks.
        for item in &module.items {
            if let ModuleItem::Always {
                clk,
                clk_span,
                body,
                span,
            } = item
            {
                self.elaborate_always(clk, *clk_span, body, *span)?;
            }
        }

        // 5. Elaborate structural primitive instantiations.
        for item in &module.items {
            if let ModuleItem::Instance {
                cell_type,
                params,
                inst_name,
                conns,
                span,
            } = item
            {
                self.elaborate_instance(cell_type, params, inst_name, conns, *span)?;
            }
        }

        // 6. Validate that all top outputs and used internal nets are driven.
        self.validate_drivers()?;
        Ok(())
    }

    fn collect_declarations(&mut self, module: &Module) -> Result<(), FrontendError> {
        let mut non_ansi_names: Vec<(String, Span)> = Vec::new();
        let mut is_ansi = false;

        for ph in &module.ports {
            match ph {
                PortHeader::Ansi {
                    dir,
                    net_kind,
                    range,
                    name,
                    span,
                } => {
                    is_ansi = true;
                    let (msb, lsb) = self.eval_range(range.as_ref())?;
                    let kind = net_kind.unwrap_or(NetKind::Wire);
                    self.declare_signal(name, kind, Some(*dir), msb, lsb, *span)?;
                    self.port_order.push(name.clone());
                }
                PortHeader::Name { name, span } => {
                    if is_ansi {
                        return Err(FrontendError::Elaborate {
                            line: span.start_line,
                            col: span.start_col,
                            message: format!("cannot mix ANSI and non-ANSI port `{name}`"),
                        });
                    }
                    non_ansi_names.push((name.clone(), *span));
                    self.port_order.push(name.clone());
                }
            }
        }

        // Process body PortDecls (non-ANSI).
        let non_ansi_set: BTreeSet<&str> = non_ansi_names.iter().map(|(n, _)| n.as_str()).collect();
        for item in &module.items {
            if let ModuleItem::PortDecl {
                dir,
                net_kind,
                range,
                names,
                ..
            } = item
            {
                let (msb, lsb) = self.eval_range(range.as_ref())?;
                for (name, span) in names {
                    if !non_ansi_set.contains(name.as_str()) {
                        return Err(FrontendError::Elaborate {
                            line: span.start_line,
                            col: span.start_col,
                            message: format!("port `{name}` is not listed in module header"),
                        });
                    }
                    let kind = net_kind.unwrap_or(NetKind::Wire);
                    self.declare_signal(name, kind, Some(*dir), msb, lsb, *span)?;
                }
            }
        }

        // Ensure every non-ANSI header port was declared.
        for (name, span) in &non_ansi_names {
            if !self.signals.contains_key(name) {
                return Err(FrontendError::Elaborate {
                    line: span.start_line,
                    col: span.start_col,
                    message: format!("port `{name}` missing input/output/inout declaration"),
                });
            }
        }

        // Process body NetDecls (`wire` / `reg`).
        for item in &module.items {
            if let ModuleItem::NetDecl {
                kind, range, decls, ..
            } = item
            {
                let (msb, lsb) = self.eval_range(range.as_ref())?;
                for (name, _, span) in decls {
                    if let Some(existing) = self.signals.get_mut(name) {
                        // In non-ANSI Verilog, a port may be re-declared as `reg` or `wire`.
                        if existing.port_dir.is_some() {
                            if range.is_some() && (existing.msb != msb || existing.lsb != lsb) {
                                return Err(FrontendError::WidthMismatch {
                                    expected: existing.width(),
                                    found: (msb - lsb).unsigned_abs() as usize + 1,
                                    line: span.start_line,
                                    col: span.start_col,
                                });
                            }
                            existing.kind = *kind;
                            continue;
                        }
                        return Err(FrontendError::Elaborate {
                            line: span.start_line,
                            col: span.start_col,
                            message: format!("duplicate declaration of signal `{name}`"),
                        });
                    }
                    self.declare_signal(name, *kind, None, msb, lsb, *span)?;
                }
            }
        }

        // Register TopPorts in module header order.
        for name in &self.port_order {
            let decl = &self.signals[name];
            let dir = match decl.port_dir.unwrap() {
                PortDirection::Input => PortDir::Input,
                PortDirection::Output => PortDir::Output,
                PortDirection::Inout => PortDir::Inout,
            };
            let bits = decl.nets.iter().copied().map(Signal::Net).collect();
            self.nl.top_ports.push(TopPort {
                name: name.clone(),
                dir,
                bits,
            });
        }

        Ok(())
    }

    fn declare_signal(
        &mut self,
        name: &str,
        kind: NetKind,
        port_dir: Option<PortDirection>,
        msb: i64,
        lsb: i64,
        span: Span,
    ) -> Result<(), FrontendError> {
        if self.signals.contains_key(name) {
            return Err(FrontendError::Elaborate {
                line: span.start_line,
                col: span.start_col,
                message: format!("duplicate declaration of signal `{name}`"),
            });
        }
        let width = (msb - lsb).unsigned_abs() as usize + 1;
        if width > 1024 {
            return Err(FrontendError::Elaborate {
                line: span.start_line,
                col: span.start_col,
                message: format!("signal `{name}` width {width} exceeds limit 1024"),
            });
        }
        let sp_id = self.add_span(span);
        let mut nets = Vec::with_capacity(width);
        let step: i64 = if msb >= lsb { 1 } else { -1 };
        for i in 0..width {
            let verilog_idx = lsb + step * (i as i64);
            let net_name = if width == 1 {
                name.to_owned()
            } else {
                format!("{name}[{verilog_idx}]")
            };
            let nid = self.nl.add_net(net_name);
            self.nl.provenance.attach_net_span(nid, sp_id);
            nets.push(nid);
        }
        self.signals.insert(
            name.to_owned(),
            SignalDecl {
                name: name.to_owned(),
                kind,
                port_dir,
                msb,
                lsb,
                nets,
            },
        );
        Ok(())
    }

    fn eval_range(&self, range: Option<&Range>) -> Result<(i64, i64), FrontendError> {
        match range {
            None => Ok((0, 0)),
            Some(r) => Ok((self.eval_const_int(&r.msb)?, self.eval_const_int(&r.lsb)?)),
        }
    }

    fn eval_const_int(&self, expr: &Expr) -> Result<i64, FrontendError> {
        match expr {
            Expr::Number(lit, span) => i64::try_from(lit.value).map_err(|_| {
                FrontendError::Elaborate {
                    line: span.start_line,
                    col: span.start_col,
                    message: "constant integer overflows i64".into(),
                }
            }),
            Expr::Ident(name, span) => {
                self.params
                    .get(name)
                    .copied()
                    .ok_or_else(|| FrontendError::Elaborate {
                        line: span.start_line,
                        col: span.start_col,
                        message: format!("`{name}` is not a constant parameter"),
                    })
            }
            Expr::Unary { op, expr, span } => {
                let v = self.eval_const_int(expr)?;
                match op {
                    UnaryOp::Neg => Ok(-v),
                    UnaryOp::Pos => Ok(v),
                    UnaryOp::BitNot => Ok(!v),
                    UnaryOp::LogNot => Ok(i64::from(v == 0)),
                    _ => Err(FrontendError::Elaborate {
                        line: span.start_line,
                        col: span.start_col,
                        message: "unsupported unary operator in constant expression".into(),
                    }),
                }
            }
            Expr::Binary { op, lhs, rhs, span } => {
                let a = self.eval_const_int(lhs)?;
                let b = self.eval_const_int(rhs)?;
                match op {
                    BinaryOp::Add => Ok(a.wrapping_add(b)),
                    BinaryOp::Sub => Ok(a.wrapping_sub(b)),
                    BinaryOp::BitAnd => Ok(a & b),
                    BinaryOp::BitOr => Ok(a | b),
                    BinaryOp::BitXor => Ok(a ^ b),
                    BinaryOp::Shl => Ok(a.wrapping_shl(b as u32)),
                    BinaryOp::Shr => Ok(a.wrapping_shr(b as u32)),
                    BinaryOp::Eq => Ok(i64::from(a == b)),
                    BinaryOp::Ne => Ok(i64::from(a != b)),
                    BinaryOp::Lt => Ok(i64::from(a < b)),
                    BinaryOp::Le => Ok(i64::from(a <= b)),
                    BinaryOp::Gt => Ok(i64::from(a > b)),
                    BinaryOp::Ge => Ok(i64::from(a >= b)),
                    _ => Err(FrontendError::Elaborate {
                        line: span.start_line,
                        col: span.start_col,
                        message: "unsupported binary operator in constant expression".into(),
                    }),
                }
            }
            Expr::Ternary {
                cond,
                then_expr,
                else_expr,
                ..
            } => {
                if self.eval_const_int(cond)? != 0 {
                    self.eval_const_int(then_expr)
                } else {
                    self.eval_const_int(else_expr)
                }
            }
            other => {
                let span = other.span();
                Err(FrontendError::Elaborate {
                    line: span.start_line,
                    col: span.start_col,
                    message: "expected constant integer expression".into(),
                })
            }
        }
    }

    fn elaborate_assign(
        &mut self,
        lhs: &Expr,
        rhs: &Expr,
        span: Span,
    ) -> Result<(), FrontendError> {
        let targets = self.resolve_lhs_nets(lhs, false)?;
        let val = self.elaborate_expr(rhs)?;
        let bits = val.resize_unsized(targets.len(), span)?;
        for (dst, src) in targets.into_iter().zip(bits) {
            self.drive_net(dst, src, span)?;
        }
        Ok(())
    }

    fn resolve_lhs_nets(&self, lhs: &Expr, expect_reg: bool) -> Result<Vec<NetId>, FrontendError> {
        match lhs {
            Expr::Ident(name, span) => {
                let decl = self.lookup_signal(name, *span)?;
                self.check_lhs_kind(decl, expect_reg, *span)?;
                Ok(decl.nets.clone())
            }
            Expr::BitSelect {
                target,
                index,
                span,
            } => {
                let decl = self.lookup_signal(target, *span)?;
                self.check_lhs_kind(decl, expect_reg, *span)?;
                let idx = self.eval_const_int(index)?;
                let off = decl
                    .bit_offset(idx)
                    .ok_or_else(|| FrontendError::Elaborate {
                        line: span.start_line,
                        col: span.start_col,
                        message: format!(
                            "bit index {idx} out of range [{}:{}] for `{target}`",
                            decl.msb, decl.lsb
                        ),
                    })?;
                Ok(vec![decl.nets[off]])
            }
            Expr::PartSelect {
                target,
                msb,
                lsb,
                span,
            } => {
                let decl = self.lookup_signal(target, *span)?;
                self.check_lhs_kind(decl, expect_reg, *span)?;
                let hi = self.eval_const_int(msb)?;
                let lo = self.eval_const_int(lsb)?;
                let (lo_off, hi_off) =
                    decl.part_offsets(hi, lo)
                        .ok_or_else(|| FrontendError::Elaborate {
                            line: span.start_line,
                            col: span.start_col,
                            message: format!(
                                "part-select [{hi}:{lo}] out of range [{}:{}] for `{target}`",
                                decl.msb, decl.lsb
                            ),
                        })?;
                Ok(decl.nets[lo_off..=hi_off].to_vec())
            }
            Expr::Concat { items, .. } => {
                // Verilog concatenation is MSB-first, whereas our Vec is LSB-first.
                let mut out = Vec::new();
                for item in items.iter().rev() {
                    out.extend(self.resolve_lhs_nets(item, expect_reg)?);
                }
                Ok(out)
            }
            other => {
                let span = other.span();
                Err(FrontendError::Elaborate {
                    line: span.start_line,
                    col: span.start_col,
                    message: "invalid assignment target".into(),
                })
            }
        }
    }

    fn check_lhs_kind(
        &self,
        decl: &SignalDecl,
        expect_reg: bool,
        span: Span,
    ) -> Result<(), FrontendError> {
        if decl.port_dir == Some(PortDirection::Input) {
            return Err(FrontendError::Elaborate {
                line: span.start_line,
                col: span.start_col,
                message: format!("cannot assign to input port `{}`", decl.name),
            });
        }
        if expect_reg && decl.kind != NetKind::Reg {
            return Err(FrontendError::Elaborate {
                line: span.start_line,
                col: span.start_col,
                message: format!(
                    "signal `{}` assigned in `always` block must be declared `reg`",
                    decl.name
                ),
            });
        }
        if !expect_reg && decl.kind == NetKind::Reg {
            return Err(FrontendError::Elaborate {
                line: span.start_line,
                col: span.start_col,
                message: format!(
                    "cannot continuously `assign` to `reg` signal `{}`",
                    decl.name
                ),
            });
        }
        Ok(())
    }

    fn lookup_signal(&self, name: &str, span: Span) -> Result<&SignalDecl, FrontendError> {
        self.signals
            .get(name)
            .ok_or_else(|| FrontendError::UndeclaredSignal {
                name: name.to_owned(),
                line: span.start_line,
                col: span.start_col,
            })
    }

    fn elaborate_always(
        &mut self,
        clk: &str,
        clk_span: Span,
        body: &Stmt,
        span: Span,
    ) -> Result<(), FrontendError> {
        let clk_decl = self.lookup_signal(clk, clk_span)?.clone();
        if clk_decl.width() != 1 {
            return Err(FrontendError::WidthMismatch {
                expected: 1,
                found: clk_decl.width(),
                line: clk_span.start_line,
                col: clk_span.start_col,
            });
        }
        let clk_net = clk_decl.nets[0];
        self.nl.nets[clk_net.0 as usize].is_clock = true;

        // Collect all reg nets assigned inside this always block.
        let mut target_nets = BTreeSet::new();
        self.collect_stmt_targets(body, &mut target_nets)?;

        // Default next state of every assigned reg bit is its current Q (hold value).
        let mut next_state: BTreeMap<NetId, Signal> = target_nets
            .iter()
            .map(|&nid| (nid, Signal::Net(nid)))
            .collect();

        self.elaborate_stmt(body, &mut next_state)?;

        let sp_id = self.add_span(span);
        for (q_net, d_sig) in next_state {
            let q_name = self.nl.nets[q_net.0 as usize].hier_name.clone();
            let cell_name = self.fresh_cell_name(&format!("dff_{q_name}"));
            let kind = self.flop_kind.clone();
            let cid = self.nl.add_cell(cell_name, &kind);
            self.nl.provenance.attach_cell_span(cid, sp_id);
            self.nl
                .connect_signal(cid, self.flop_clk_port, PortDir::Input, Signal::Net(clk_net))?;
            self.nl.connect_signal(cid, "D", PortDir::Input, d_sig)?;
            self.nl
                .connect_signal(cid, "Q", PortDir::Output, Signal::Net(q_net))?;
        }

        Ok(())
    }

    fn collect_stmt_targets(
        &self,
        stmt: &Stmt,
        out: &mut BTreeSet<NetId>,
    ) -> Result<(), FrontendError> {
        match stmt {
            Stmt::Block { stmts, .. } => {
                for s in stmts {
                    self.collect_stmt_targets(s, out)?;
                }
            }
            Stmt::NonBlockingAssign { lhs, .. } => {
                for nid in self.resolve_lhs_nets(lhs, true)? {
                    out.insert(nid);
                }
            }
            Stmt::If {
                then_branch,
                else_branch,
                ..
            } => {
                self.collect_stmt_targets(then_branch, out)?;
                if let Some(eb) = else_branch {
                    self.collect_stmt_targets(eb, out)?;
                }
            }
        }
        Ok(())
    }

    fn elaborate_stmt(
        &mut self,
        stmt: &Stmt,
        next_state: &mut BTreeMap<NetId, Signal>,
    ) -> Result<(), FrontendError> {
        match stmt {
            Stmt::Block { stmts, .. } => {
                for s in stmts {
                    self.elaborate_stmt(s, next_state)?;
                }
            }
            Stmt::NonBlockingAssign { lhs, rhs, span } => {
                let targets = self.resolve_lhs_nets(lhs, true)?;
                let val = self.elaborate_expr(rhs)?;
                let bits = val.resize_unsized(targets.len(), *span)?;
                for (dst, sig) in targets.into_iter().zip(bits) {
                    next_state.insert(dst, sig);
                }
            }
            Stmt::If {
                cond,
                then_branch,
                else_branch,
                span,
            } => {
                let cond_val = self.elaborate_expr(cond)?;
                let cond_bit = self.reduce_or(&cond_val.bits, *span)?;

                let mut then_state = next_state.clone();
                let mut else_state = next_state.clone();
                self.elaborate_stmt(then_branch, &mut then_state)?;
                if let Some(eb) = else_branch {
                    self.elaborate_stmt(eb, &mut else_state)?;
                }

                let keys: Vec<NetId> = next_state.keys().copied().collect();
                for k in keys {
                    let t = then_state[&k];
                    let f = else_state[&k];
                    let merged = self.emit_mux(cond_bit, t, f, *span)?;
                    next_state.insert(k, merged);
                }
            }
        }
        Ok(())
    }

    fn elaborate_expr(&mut self, expr: &Expr) -> Result<EvalBits, FrontendError> {
        match expr {
            Expr::Number(lit, _) => {
                if let Some(w) = lit.width {
                    Ok(EvalBits::sized(const_bits(lit.value, w as usize)))
                } else {
                    // Verilog-2001: unsized integer literals are at least 32 bits wide.
                    let min_bits = if lit.value == 0 {
                        1
                    } else {
                        (128 - lit.value.leading_zeros()) as usize
                    };
                    let width = min_bits.max(32);
                    Ok(EvalBits {
                        bits: const_bits(lit.value, width),
                        unsized_val: Some(lit.value),
                    })
                }
            }
            Expr::StringLit(_, span) => Err(FrontendError::Elaborate {
                line: span.start_line,
                col: span.start_col,
                message: "string literal is only valid as a primitive parameter".into(),
            }),
            Expr::Ident(name, span) => {
                if let Some(&val) = self.params.get(name) {
                    let uval = val as u64 as u128;
                    let width = if uval == 0 {
                        1
                    } else {
                        (128 - uval.leading_zeros()) as usize
                    };
                    return Ok(EvalBits {
                        bits: const_bits(uval, width),
                        unsized_val: Some(uval),
                    });
                }
                let decl = self.lookup_signal(name, *span)?;
                Ok(EvalBits::sized(
                    decl.nets.iter().copied().map(Signal::Net).collect(),
                ))
            }
            Expr::BitSelect {
                target,
                index,
                span,
            } => {
                let decl = self.lookup_signal(target, *span)?.clone();
                let idx = self.eval_const_int(index)?;
                let off = decl
                    .bit_offset(idx)
                    .ok_or_else(|| FrontendError::Elaborate {
                        line: span.start_line,
                        col: span.start_col,
                        message: format!(
                            "bit index {idx} out of range [{}:{}] for `{target}`",
                            decl.msb, decl.lsb
                        ),
                    })?;
                Ok(EvalBits::sized(vec![Signal::Net(decl.nets[off])]))
            }
            Expr::PartSelect {
                target,
                msb,
                lsb,
                span,
            } => {
                let decl = self.lookup_signal(target, *span)?.clone();
                let hi = self.eval_const_int(msb)?;
                let lo = self.eval_const_int(lsb)?;
                let (lo_off, hi_off) =
                    decl.part_offsets(hi, lo)
                        .ok_or_else(|| FrontendError::Elaborate {
                            line: span.start_line,
                            col: span.start_col,
                            message: format!(
                                "part-select [{hi}:{lo}] out of range [{}:{}] for `{target}`",
                                decl.msb, decl.lsb
                            ),
                        })?;
                Ok(EvalBits::sized(
                    decl.nets[lo_off..=hi_off]
                        .iter()
                        .copied()
                        .map(Signal::Net)
                        .collect(),
                ))
            }
            Expr::Concat { items, span } => {
                let mut out = Vec::new();
                for item in items.iter().rev() {
                    let ev = self.elaborate_expr(item)?;
                    if ev.unsized_val.is_some() {
                        return Err(FrontendError::Elaborate {
                            line: span.start_line,
                            col: span.start_col,
                            message: "unsized literal is not allowed inside concatenation `{...}`"
                                .into(),
                        });
                    }
                    out.extend(ev.bits);
                }
                Ok(EvalBits::sized(out))
            }
            Expr::Repeat { count, items, span } => {
                let n = self.eval_const_int(count)?;
                if n <= 0 || n > 1024 {
                    return Err(FrontendError::Elaborate {
                        line: span.start_line,
                        col: span.start_col,
                        message: format!("replication count {n} out of range 1..=1024"),
                    });
                }
                let mut unit = Vec::new();
                for item in items.iter().rev() {
                    let ev = self.elaborate_expr(item)?;
                    if ev.unsized_val.is_some() {
                        return Err(FrontendError::Elaborate {
                            line: span.start_line,
                            col: span.start_col,
                            message: "unsized literal is not allowed inside replication `{N{...}}`"
                                .into(),
                        });
                    }
                    unit.extend(ev.bits);
                }
                let mut out = Vec::with_capacity(unit.len() * (n as usize));
                for _ in 0..n {
                    out.extend_from_slice(&unit);
                }
                Ok(EvalBits::sized(out))
            }
            Expr::Unary { op, expr, span } => {
                let v = self.elaborate_expr(expr)?;
                match op {
                    UnaryOp::Pos => Ok(v),
                    UnaryOp::BitNot => {
                        let bits = v
                            .bits
                            .iter()
                            .map(|&b| self.emit_not(b, *span))
                            .collect::<Result<Vec<_>, _>>()?;
                        Ok(EvalBits::sized(bits))
                    }
                    UnaryOp::LogNot => {
                        let any = self.reduce_or(&v.bits, *span)?;
                        let res = self.emit_not(any, *span)?;
                        Ok(EvalBits::sized(vec![res]))
                    }
                    UnaryOp::RedAnd => {
                        let res = self.reduce_and(&v.bits, *span)?;
                        Ok(EvalBits::sized(vec![res]))
                    }
                    UnaryOp::RedOr => {
                        let res = self.reduce_or(&v.bits, *span)?;
                        Ok(EvalBits::sized(vec![res]))
                    }
                    UnaryOp::RedXor => {
                        let res = self.reduce_xor(&v.bits, *span)?;
                        Ok(EvalBits::sized(vec![res]))
                    }
                    UnaryOp::Neg => {
                        let inv = v
                            .bits
                            .iter()
                            .map(|&b| self.emit_not(b, *span))
                            .collect::<Result<Vec<_>, _>>()?;
                        let zero = vec![Signal::Const(ConstBit::Zero); inv.len()];
                        let (sum, _) =
                            self.emit_adder(&inv, &zero, Signal::Const(ConstBit::One), *span)?;
                        Ok(EvalBits::sized(sum))
                    }
                }
            }
            Expr::Binary { op, lhs, rhs, span } => self.elaborate_binary(*op, lhs, rhs, *span),
            Expr::Ternary {
                cond,
                then_expr,
                else_expr,
                span,
            } => {
                let c_val = self.elaborate_expr(cond)?;
                let c_bit = self.reduce_or(&c_val.bits, *span)?;
                let t_val = self.elaborate_expr(then_expr)?;
                let f_val = self.elaborate_expr(else_expr)?;
                let (t_bits, f_bits) = align_pair(&t_val, &f_val, *span)?;
                let bits = t_bits
                    .into_iter()
                    .zip(f_bits)
                    .map(|(t, f)| self.emit_mux(c_bit, t, f, *span))
                    .collect::<Result<Vec<_>, _>>()?;
                Ok(EvalBits::sized(bits))
            }
        }
    }

    fn elaborate_binary(
        &mut self,
        op: BinaryOp,
        lhs: &Expr,
        rhs: &Expr,
        span: Span,
    ) -> Result<EvalBits, FrontendError> {
        match op {
            BinaryOp::LogAnd => {
                let a = self.elaborate_expr(lhs)?;
                let b = self.elaborate_expr(rhs)?;
                let a1 = self.reduce_or(&a.bits, span)?;
                let b1 = self.reduce_or(&b.bits, span)?;
                Ok(EvalBits::sized(vec![self.emit_and(a1, b1, span)?]))
            }
            BinaryOp::LogOr => {
                let a = self.elaborate_expr(lhs)?;
                let b = self.elaborate_expr(rhs)?;
                let a1 = self.reduce_or(&a.bits, span)?;
                let b1 = self.reduce_or(&b.bits, span)?;
                Ok(EvalBits::sized(vec![self.emit_or(a1, b1, span)?]))
            }
            BinaryOp::Shl | BinaryOp::Shr => {
                let a = self.elaborate_expr(lhs)?;
                let width = a.len();
                let shift = self.eval_const_int(rhs)?;
                if shift < 0 {
                    return Err(FrontendError::Elaborate {
                        line: span.start_line,
                        col: span.start_col,
                        message: "negative shift amount is not supported".into(),
                    });
                }
                let s = shift as usize;
                let mut out = vec![Signal::Const(ConstBit::Zero); width];
                if s < width {
                    let count = width - s;
                    if op == BinaryOp::Shl {
                        out[s..].copy_from_slice(&a.bits[..count]);
                    } else {
                        out[..count].copy_from_slice(&a.bits[s..]);
                    }
                }
                Ok(EvalBits::sized(out))
            }
            _ => {
                let a_ev = self.elaborate_expr(lhs)?;
                let b_ev = self.elaborate_expr(rhs)?;
                let (a, b) = align_pair(&a_ev, &b_ev, span)?;
                match op {
                    BinaryOp::BitAnd => {
                        let bits = a
                            .into_iter()
                            .zip(b)
                            .map(|(x, y)| self.emit_and(x, y, span))
                            .collect::<Result<Vec<_>, _>>()?;
                        Ok(EvalBits::sized(bits))
                    }
                    BinaryOp::BitOr => {
                        let bits = a
                            .into_iter()
                            .zip(b)
                            .map(|(x, y)| self.emit_or(x, y, span))
                            .collect::<Result<Vec<_>, _>>()?;
                        Ok(EvalBits::sized(bits))
                    }
                    BinaryOp::BitXor => {
                        let bits = a
                            .into_iter()
                            .zip(b)
                            .map(|(x, y)| self.emit_xor(x, y, span))
                            .collect::<Result<Vec<_>, _>>()?;
                        Ok(EvalBits::sized(bits))
                    }
                    BinaryOp::BitXnor => {
                        let bits = a
                            .into_iter()
                            .zip(b)
                            .map(|(x, y)| self.emit_xnor(x, y, span))
                            .collect::<Result<Vec<_>, _>>()?;
                        Ok(EvalBits::sized(bits))
                    }
                    BinaryOp::Add => {
                        let (sum, _) =
                            self.emit_adder(&a, &b, Signal::Const(ConstBit::Zero), span)?;
                        Ok(EvalBits::sized(sum))
                    }
                    BinaryOp::Sub => {
                        let b_inv = b
                            .iter()
                            .map(|&bit| self.emit_not(bit, span))
                            .collect::<Result<Vec<_>, _>>()?;
                        let (diff, _) =
                            self.emit_adder(&a, &b_inv, Signal::Const(ConstBit::One), span)?;
                        Ok(EvalBits::sized(diff))
                    }
                    BinaryOp::Eq => {
                        let xnor_bits = a
                            .into_iter()
                            .zip(b)
                            .map(|(x, y)| self.emit_xnor(x, y, span))
                            .collect::<Result<Vec<_>, _>>()?;
                        Ok(EvalBits::sized(vec![self.reduce_and(&xnor_bits, span)?]))
                    }
                    BinaryOp::Ne => {
                        let xor_bits = a
                            .into_iter()
                            .zip(b)
                            .map(|(x, y)| self.emit_xor(x, y, span))
                            .collect::<Result<Vec<_>, _>>()?;
                        Ok(EvalBits::sized(vec![self.reduce_or(&xor_bits, span)?]))
                    }
                    BinaryOp::Lt | BinaryOp::Ge => {
                        let b_inv = b
                            .iter()
                            .map(|&bit| self.emit_not(bit, span))
                            .collect::<Result<Vec<_>, _>>()?;
                        let (_, cout) =
                            self.emit_adder(&a, &b_inv, Signal::Const(ConstBit::One), span)?;
                        let res = if op == BinaryOp::Lt {
                            self.emit_not(cout, span)?
                        } else {
                            cout
                        };
                        Ok(EvalBits::sized(vec![res]))
                    }
                    BinaryOp::Gt | BinaryOp::Le => {
                        let a_inv = a
                            .iter()
                            .map(|&bit| self.emit_not(bit, span))
                            .collect::<Result<Vec<_>, _>>()?;
                        let (_, cout) =
                            self.emit_adder(&b, &a_inv, Signal::Const(ConstBit::One), span)?;
                        let res = if op == BinaryOp::Gt {
                            self.emit_not(cout, span)?
                        } else {
                            cout
                        };
                        Ok(EvalBits::sized(vec![res]))
                    }
                    BinaryOp::LogAnd | BinaryOp::LogOr | BinaryOp::Shl | BinaryOp::Shr => {
                        unreachable!()
                    }
                }
            }
        }
    }

    fn elaborate_instance(
        &mut self,
        cell_type: &str,
        params: &[(String, Expr, Span)],
        inst_name: &str,
        conns: &[(String, Expr, Span)],
        span: Span,
    ) -> Result<(), FrontendError> {
        let sp_id = self.add_span(span);
        let cid = self.nl.add_cell(inst_name, cell_type);
        self.nl.provenance.attach_cell_span(cid, sp_id);

        for (pname, expr, _) in params {
            let formatted = match expr {
                Expr::StringLit(s, _) => s.clone(),
                Expr::Number(lit, _) => {
                    if let Some(w) = lit.width {
                        let w = w as usize;
                        let mask = if w >= 128 { u128::MAX } else { (1u128 << w) - 1 };
                        format!("{:0w$b}", lit.value & mask)
                    } else {
                        // Emit 32-bit binary (matching Yosys JSON) to avoid decimal/binary ambiguity.
                        format!("{:032b}", lit.value as u32)
                    }
                }
                other => format!("{:032b}", self.eval_const_int(other)? as u32),
            };
            self.nl.cells[cid.0 as usize]
                .params
                .insert(pname.clone(), formatted);
        }

        let flop_clk = self.lib.match_flop_clk(cell_type);
        let comb_spec = self.lib.match_comb_cell(cell_type);
        let lut_idx = self
            .lib
            .match_lut(cell_type, |out_port| conns.iter().any(|(p, _, _)| p == out_port));

        for (port_name, expr, pspan) in conns {
            let dir = if let Some(idx) = lut_idx {
                if self.lib.luts[idx].output_port == port_name {
                    PortDir::Output
                } else {
                    PortDir::Input
                }
            } else if flop_clk.is_some() {
                if port_name == "Q" {
                    PortDir::Output
                } else {
                    PortDir::Input
                }
            } else if let Some(comb) = comb_spec {
                if comb.output == port_name {
                    PortDir::Output
                } else {
                    PortDir::Input
                }
            } else if matches!(port_name.as_str(), "O" | "Q" | "Y" | "F" | "OUT" | "COUT") {
                PortDir::Output
            } else {
                PortDir::Input
            };

            let bits = match dir {
                PortDir::Output => self
                    .resolve_lhs_nets(expr, false)
                    .or_else(|_| self.resolve_lhs_nets(expr, true))?
                    .into_iter()
                    .map(Signal::Net)
                    .collect::<Vec<_>>(),
                PortDir::Input | PortDir::Inout => self.elaborate_expr(expr)?.bits,
            };

            if bits.is_empty() {
                return Err(FrontendError::Elaborate {
                    line: pspan.start_line,
                    col: pspan.start_col,
                    message: format!("empty connection on port `{port_name}` of `{inst_name}`"),
                });
            }

            for (i, sig) in bits.iter().copied().enumerate() {
                let p_name = if bits.len() == 1 {
                    port_name.clone()
                } else {
                    format!("{port_name}[{i}]")
                };
                if flop_clk == Some(port_name.as_str())
                    && let Signal::Net(net_id) = sig
                {
                    self.nl.nets[net_id.0 as usize].is_clock = true;
                }
                self.nl.connect_signal(cid, &p_name, dir, sig)?;
            }
        }

        Ok(())
    }

    fn validate_drivers(&self) -> Result<(), FrontendError> {
        let top_inputs: BTreeSet<NetId> = self
            .nl
            .top_ports
            .iter()
            .filter(|p| p.dir == PortDir::Input || p.dir == PortDir::Inout)
            .flat_map(|p| p.bits.iter())
            .filter_map(|sig| match sig {
                Signal::Net(n) => Some(*n),
                _ => None,
            })
            .collect();

        for port in &self.nl.top_ports {
            if port.dir == PortDir::Output {
                for &sig in &port.bits {
                    if let Signal::Net(nid) = sig
                        && !top_inputs.contains(&nid)
                        && self.nl.nets[nid.0 as usize].driver.is_none()
                    {
                        return Err(FrontendError::UndrivenSignal {
                            name: self.nl.nets[nid.0 as usize].hier_name.clone(),
                        });
                    }
                }
            }
        }

        for net in &self.nl.nets {
            if !net.users.is_empty() && net.driver.is_none() && !top_inputs.contains(&net.id) {
                return Err(FrontendError::UndrivenSignal {
                    name: net.hier_name.clone(),
                });
            }
        }
        Ok(())
    }

    // --- Primitive LUT emitters ---

    fn select_lut_spec(&self, min_inputs: usize) -> &LutSpec {
        let needed = min_inputs.max(1);
        self.lib
            .luts
            .iter()
            .filter(|s| s.family == self.lut_family && s.arity >= needed)
            .min_by_key(|s| s.arity)
            .unwrap_or(&self.lib.luts[0])
    }

    fn fresh_cell_name(&mut self, prefix: &str) -> String {
        let id = self.next_cell;
        self.next_cell += 1;
        format!("$fe${prefix}${id}")
    }

    fn fresh_net(&mut self, prefix: &str) -> NetId {
        let id = self.next_net;
        self.next_net += 1;
        self.nl.add_net(format!("$fe${prefix}${id}"))
    }

    fn emit_lut_into(
        &mut self,
        inputs: &[Signal],
        table: u16,
        out_net: NetId,
        label: &str,
        span: Span,
    ) -> Result<(), FrontendError> {
        let spec = self.select_lut_spec(inputs.len()).clone();
        let arity = spec.arity;
        let width = 1usize << arity;
        let in_mask = (1usize << inputs.len()) - 1;
        let mut init: u16 = 0;
        for row in 0..width {
            let src_row = row & in_mask;
            init |= ((table >> src_row) & 1) << row;
        }
        let cell_name = self.fresh_cell_name(label);
        let cid = self.nl.add_cell(cell_name, spec.kind);
        let sp_id = self.add_span(span);
        self.nl.provenance.attach_cell_span(cid, sp_id);
        self.nl.cells[cid.0 as usize]
            .params
            .insert(spec.init_param.to_owned(), format!("{init:0width$b}"));
        for (i, pin) in LUT_INPUT_PORTS[..arity].iter().enumerate() {
            let sig = inputs.get(i).copied().unwrap_or(Signal::Const(ConstBit::Zero));
            self.nl.connect_signal(cid, pin, PortDir::Input, sig)?;
        }
        self.nl
            .connect_signal(cid, spec.output_port, PortDir::Output, Signal::Net(out_net))?;
        Ok(())
    }

    fn emit_lut(
        &mut self,
        inputs: &[Signal],
        table: u16,
        label: &str,
        span: Span,
    ) -> Result<Signal, FrontendError> {
        let out = self.fresh_net(label);
        self.emit_lut_into(inputs, table, out, label, span)?;
        Ok(Signal::Net(out))
    }

    fn drive_net(&mut self, dst: NetId, src: Signal, span: Span) -> Result<(), FrontendError> {
        if src == Signal::Net(dst) {
            return Err(FrontendError::Elaborate {
                line: span.start_line,
                col: span.start_col,
                message: format!(
                    "combinational self-loop on signal `{}`",
                    self.nl.nets[dst.0 as usize].hier_name
                ),
            });
        }
        match src {
            Signal::Const(ConstBit::Zero) => self.emit_lut_into(&[], 0b0, dst, "const0", span),
            Signal::Const(ConstBit::One) => self.emit_lut_into(&[], 0b1, dst, "const1", span),
            Signal::Net(_) => self.emit_lut_into(&[src], 0b10, dst, "buf", span),
            Signal::Const(ConstBit::X | ConstBit::Z) => Err(FrontendError::Elaborate {
                line: span.start_line,
                col: span.start_col,
                message: "4-state X/Z constant is not supported".into(),
            }),
        }
    }

    fn emit_not(&mut self, a: Signal, span: Span) -> Result<Signal, FrontendError> {
        match a {
            Signal::Const(ConstBit::Zero) => Ok(Signal::Const(ConstBit::One)),
            Signal::Const(ConstBit::One) => Ok(Signal::Const(ConstBit::Zero)),
            _ => self.emit_lut(&[a], 0b01, "not", span),
        }
    }

    fn emit_and(&mut self, a: Signal, b: Signal, span: Span) -> Result<Signal, FrontendError> {
        match (a, b) {
            (Signal::Const(ConstBit::Zero), _) | (_, Signal::Const(ConstBit::Zero)) => {
                Ok(Signal::Const(ConstBit::Zero))
            }
            (Signal::Const(ConstBit::One), x) | (x, Signal::Const(ConstBit::One)) => Ok(x),
            (x, y) if x == y => Ok(x),
            _ => self.emit_lut(&[a, b], 0b1000, "and", span),
        }
    }

    fn emit_or(&mut self, a: Signal, b: Signal, span: Span) -> Result<Signal, FrontendError> {
        match (a, b) {
            (Signal::Const(ConstBit::One), _) | (_, Signal::Const(ConstBit::One)) => {
                Ok(Signal::Const(ConstBit::One))
            }
            (Signal::Const(ConstBit::Zero), x) | (x, Signal::Const(ConstBit::Zero)) => Ok(x),
            (x, y) if x == y => Ok(x),
            _ => self.emit_lut(&[a, b], 0b1110, "or", span),
        }
    }

    fn emit_xor(&mut self, a: Signal, b: Signal, span: Span) -> Result<Signal, FrontendError> {
        match (a, b) {
            (Signal::Const(ConstBit::Zero), x) | (x, Signal::Const(ConstBit::Zero)) => Ok(x),
            (Signal::Const(ConstBit::One), x) | (x, Signal::Const(ConstBit::One)) => {
                self.emit_not(x, span)
            }
            (x, y) if x == y => Ok(Signal::Const(ConstBit::Zero)),
            _ => self.emit_lut(&[a, b], 0b0110, "xor", span),
        }
    }

    fn emit_xnor(&mut self, a: Signal, b: Signal, span: Span) -> Result<Signal, FrontendError> {
        match (a, b) {
            (Signal::Const(ConstBit::One), x) | (x, Signal::Const(ConstBit::One)) => Ok(x),
            (Signal::Const(ConstBit::Zero), x) | (x, Signal::Const(ConstBit::Zero)) => {
                self.emit_not(x, span)
            }
            (x, y) if x == y => Ok(Signal::Const(ConstBit::One)),
            _ => self.emit_lut(&[a, b], 0b1001, "xnor", span),
        }
    }

    fn emit_mux(
        &mut self,
        sel: Signal,
        t: Signal,
        f: Signal,
        span: Span,
    ) -> Result<Signal, FrontendError> {
        if t == f {
            return Ok(t);
        }
        match sel {
            Signal::Const(ConstBit::One) => Ok(t),
            Signal::Const(ConstBit::Zero) => Ok(f),
            _ => self.emit_lut(&[sel, t, f], 0xD8, "mux", span),
        }
    }

    fn emit_adder(
        &mut self,
        a: &[Signal],
        b: &[Signal],
        cin: Signal,
        span: Span,
    ) -> Result<(Vec<Signal>, Signal), FrontendError> {
        let mut sum = Vec::with_capacity(a.len());
        let mut carry = cin;
        for (&ai, &bi) in a.iter().zip(b.iter()) {
            let s = self.emit_full_adder_sum(ai, bi, carry, span)?;
            carry = self.emit_full_adder_carry(ai, bi, carry, span)?;
            sum.push(s);
        }
        Ok((sum, carry))
    }

    fn emit_full_adder_sum(
        &mut self,
        a: Signal,
        b: Signal,
        cin: Signal,
        span: Span,
    ) -> Result<Signal, FrontendError> {
        if cin == Signal::Const(ConstBit::Zero) {
            return self.emit_xor(a, b, span);
        }
        if cin == Signal::Const(ConstBit::One) {
            return self.emit_xnor(a, b, span);
        }
        if b == Signal::Const(ConstBit::Zero) {
            return self.emit_xor(a, cin, span);
        }
        if a == Signal::Const(ConstBit::Zero) {
            return self.emit_xor(b, cin, span);
        }
        self.emit_lut(&[a, b, cin], 0x96, "add_s", span)
    }

    fn emit_full_adder_carry(
        &mut self,
        a: Signal,
        b: Signal,
        cin: Signal,
        span: Span,
    ) -> Result<Signal, FrontendError> {
        if cin == Signal::Const(ConstBit::Zero) {
            return self.emit_and(a, b, span);
        }
        if cin == Signal::Const(ConstBit::One) {
            return self.emit_or(a, b, span);
        }
        if b == Signal::Const(ConstBit::Zero) {
            return self.emit_and(a, cin, span);
        }
        if a == Signal::Const(ConstBit::Zero) {
            return self.emit_and(b, cin, span);
        }
        self.emit_lut(&[a, b, cin], 0xE8, "add_c", span)
    }

    fn reduce_or(&mut self, bits: &[Signal], span: Span) -> Result<Signal, FrontendError> {
        let mut acc = Signal::Const(ConstBit::Zero);
        for &b in bits {
            acc = self.emit_or(acc, b, span)?;
        }
        Ok(acc)
    }

    fn reduce_and(&mut self, bits: &[Signal], span: Span) -> Result<Signal, FrontendError> {
        let mut acc = Signal::Const(ConstBit::One);
        for &b in bits {
            acc = self.emit_and(acc, b, span)?;
        }
        Ok(acc)
    }

    fn reduce_xor(&mut self, bits: &[Signal], span: Span) -> Result<Signal, FrontendError> {
        let mut acc = Signal::Const(ConstBit::Zero);
        for &b in bits {
            acc = self.emit_xor(acc, b, span)?;
        }
        Ok(acc)
    }
}

fn const_bits(value: u128, width: usize) -> Vec<Signal> {
    (0..width)
        .map(|i| {
            if i < 128 && ((value >> i) & 1) != 0 {
                Signal::Const(ConstBit::One)
            } else {
                Signal::Const(ConstBit::Zero)
            }
        })
        .collect()
}

fn zero_extend(bits: &[Signal], width: usize) -> Vec<Signal> {
    let mut out = Vec::with_capacity(width);
    out.extend_from_slice(&bits[..bits.len().min(width)]);
    out.resize(width, Signal::Const(ConstBit::Zero));
    out
}

fn align_pair(
    a: &EvalBits,
    b: &EvalBits,
    span: Span,
) -> Result<(Vec<Signal>, Vec<Signal>), FrontendError> {
    match (a.unsized_val, b.unsized_val) {
        (Some(av), None) => {
            let min_a = if av == 0 {
                1
            } else {
                (128 - av.leading_zeros()) as usize
            };
            let w = b.len().max(min_a);
            Ok((const_bits(av, w), zero_extend(&b.bits, w)))
        }
        (None, Some(bv)) => {
            let min_b = if bv == 0 {
                1
            } else {
                (128 - bv.leading_zeros()) as usize
            };
            let w = a.len().max(min_b);
            Ok((zero_extend(&a.bits, w), const_bits(bv, w)))
        }
        (Some(av), Some(bv)) => {
            let w = a.len().max(b.len());
            Ok((const_bits(av, w), const_bits(bv, w)))
        }
        (None, None) => {
            if a.len() == b.len() {
                Ok((a.bits.clone(), b.bits.clone()))
            } else {
                Err(FrontendError::WidthMismatch {
                    expected: a.len(),
                    found: b.len(),
                    line: span.start_line,
                    col: span.start_col,
                })
            }
        }
    }
}
