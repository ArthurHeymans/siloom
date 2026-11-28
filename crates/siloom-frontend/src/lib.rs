//! Pure-Rust IEEE 1800-2023 SystemVerilog frontend powered by [`svlang`].
//!
//! Uses `svlang` for full SystemVerilog preprocessing, parsing, semantic analysis,
//! cross-module elaboration, and word-level RTL netlist lowering (`sv_netlist`), then
//! bit-blasts the resulting word-level netlist into a technology-mapped [`siloom_ir::Netlist`]
//! targeting any [`siloom_synth::TechLibrary`] (ready for [`siloom_synth::AigLutMapper`] and
//! [`siloom_synth::ConeEquivOracle`]).

use std::path::PathBuf;

use siloom_ir::{ConstBit, NetId, Netlist, PortDir, Signal, TopPort};
use siloom_synth::TechLibrary;
use svlang::netlist::{Edge, LowerConfig, LowerOutcome, NetOp, Netlist as SvNetlist, ValueId, ValueKind};
use svlang::{BitState, Compilation, Driver, Severity};
use thiserror::Error;

/// Errors returned by the SystemVerilog frontend.
#[derive(Debug, Error)]
pub enum FrontendError {
    #[error("filelist / driver error: {0}")]
    Driver(String),
    #[error("SystemVerilog compile error:\n{0}")]
    Compile(String),
    #[error("SystemVerilog netlist lowering error:\n{0}")]
    Lower(String),
    #[error("unsupported SystemVerilog construct: {0}")]
    Unsupported(String),
    #[error("netlist construction error: {0}")]
    Netlist(String),
}

/// Configuration for SystemVerilog elaboration and bit-blasting into [`siloom_ir::Netlist`].
#[derive(Debug, Clone)]
pub struct FrontendOptions {
    /// Target technology library used when emitting LUTs and flip-flops.
    pub lib: TechLibrary,
    /// Optional explicit top-level module name (`-top`).
    pub top: Option<String>,
    /// Compile all files as a single compilation unit (`--single-unit`).
    pub single_unit: bool,
    /// Extra preprocessor defines (`NAME` or `(NAME, Some(VALUE))`).
    pub defines: Vec<(String, Option<String>)>,
    /// Extra `` `include `` search directories.
    pub include_dirs: Vec<PathBuf>,
    /// Optional `(ibuf_kind, obuf_kind)` cell kinds inserted on top-level input/output ports
    /// (e.g., `Some(("IBUF".into(), "OBUF".into()))` for architectures that require explicit IO cells).
    pub io_buffers: Option<(String, String)>,
    /// Maximum memory depth (words) to blast into registers before failing closed.
    pub blast_memories_up_to: usize,
    /// Lower wide arithmetic (`+`, `-`, `<`, `<=`) directly to Gowin `ALU` carry chains
    /// instead of LUT4 ripple carry.
    pub use_gowin_alu: bool,
}

impl Default for FrontendOptions {
    fn default() -> Self {
        Self {
            lib: TechLibrary::generic(),
            top: None,
            single_unit: false,
            defines: vec![("SYNTHESIS".into(), None)],
            include_dirs: Vec::new(),
            io_buffers: None,
            blast_memories_up_to: 64,
            use_gowin_alu: false,
        }
    }
}

/// Parse, elaborate, and lower a single in-memory SystemVerilog source string into [`siloom_ir::Netlist`].
pub fn elaborate_sv_source(
    name: &str,
    src: &str,
    opts: &FrontendOptions,
) -> Result<Netlist, FrontendError> {
    let mut driver = Driver::new().single_unit(opts.single_unit);
    for dir in &opts.include_dirs {
        driver = driver.include_dir(dir);
    }
    for (k, v) in &opts.defines {
        driver = driver.define(k, v.clone());
    }
    if let Some(ref top) = opts.top {
        driver = driver.top(top);
    }
    driver = driver.add_source(name, src);
    let comp = driver
        .compile()
        .map_err(|e| FrontendError::Driver(e.to_string()))?;
    compile_and_lower(&comp, opts)
}

/// Parse, elaborate, and lower SystemVerilog CLI/filelist arguments (`-f`, `-F`, `+incdir+`,
/// `+define+`, `-top`, `-G`, `.sv`/`.v` paths) into [`siloom_ir::Netlist`].
pub fn elaborate_sv_args<I, S>(args: I, opts: &FrontendOptions) -> Result<Netlist, FrontendError>
where
    I: IntoIterator<Item = S>,
    S: AsRef<str>,
{
    let mut driver = Driver::new().single_unit(opts.single_unit);
    for dir in &opts.include_dirs {
        driver = driver.include_dir(dir);
    }
    for (k, v) in &opts.defines {
        driver = driver.define(k, v.clone());
    }
    if let Some(ref top) = opts.top {
        driver = driver.top(top);
    }
    driver
        .add_args(args)
        .map_err(|e| FrontendError::Driver(e.to_string()))?;
    let comp = driver
        .compile()
        .map_err(|e| FrontendError::Driver(e.to_string()))?;
    compile_and_lower(&comp, opts)
}

fn compile_and_lower(comp: &Compilation, opts: &FrontendOptions) -> Result<Netlist, FrontendError> {
    let (diags, _elab) = comp.check();
    let errs: Vec<String> = diags
        .iter()
        .filter(|d| d.severity == Severity::Error)
        .map(ToString::to_string)
        .collect();
    if !errs.is_empty() {
        return Err(FrontendError::Compile(errs.join("\n")));
    }
    let cfg = LowerConfig {
        top: opts.top.clone(),
        blast_memories_up_to: Some(opts.blast_memories_up_to),
        ..LowerConfig::default()
    };
    let sv_nl = match comp.lower_netlist(&cfg) {
        LowerOutcome::Lowered(nl) => nl,
        LowerOutcome::Unsupported(ds) => {
            let msg = ds
                .iter()
                .map(|d| format!("{}:{}: {}", d.file, d.loc.line, d.message))
                .collect::<Vec<_>>()
                .join("\n");
            return Err(FrontendError::Unsupported(msg));
        }
        LowerOutcome::Error(ds) => {
            let msg = ds
                .iter()
                .map(|d| format!("{}:{}: {}", d.file, d.loc.line, d.message))
                .collect::<Vec<_>>()
                .join("\n");
            return Err(FrontendError::Lower(msg));
        }
    };
    lower_sv_netlist(&sv_nl, opts)
}

/// Bit-blast a word-level [`svlang::Netlist`] into a technology-mapped [`siloom_ir::Netlist`].
pub fn lower_sv_netlist(sv: &SvNetlist, opts: &FrontendOptions) -> Result<Netlist, FrontendError> {
    if !sv.memories.is_empty() {
        return Err(FrontendError::Unsupported(format!(
            "unblasted memory array `{}` ({}x{}) is not yet supported in bit-blasting",
            sv.memories[0].name, sv.memories[0].depth, sv.memories[0].width
        )));
    }
    let mut b = Blaster::new(&sv.top, &opts.lib, opts.use_gowin_alu)?;

    // 1. Pre-allocate top-level input port nets (and optional IBUF cells).
    let mut input_bits: Vec<Vec<Signal>> = Vec::with_capacity(sv.inputs.len());
    for inp in &sv.inputs {
        let w = inp.width as usize;
        let mut pad_bits = Vec::with_capacity(w);
        let mut fab_bits = Vec::with_capacity(w);
        for i in 0..w {
            let pname = if w == 1 {
                inp.name.clone()
            } else {
                format!("{}[{i}]", inp.name)
            };
            let pad_net = b.nl.add_net(pname.clone());
            pad_bits.push(Signal::Net(pad_net));
            if let Some((ref ibuf_kind, _)) = opts.io_buffers {
                let fab_net = b.nl.add_net(format!("{pname}$ibuf"));
                let cid = b.nl.add_cell(format!("{pname}$ibuf_cell"), ibuf_kind);
                b.connect(cid, "I", PortDir::Input, Signal::Net(pad_net))?;
                b.connect(cid, "O", PortDir::Output, Signal::Net(fab_net))?;
                fab_bits.push(Signal::Net(fab_net));
            } else {
                fab_bits.push(Signal::Net(pad_net));
            }
        }
        b.nl.top_ports.push(TopPort {
            name: inp.name.clone(),
            dir: PortDir::Input,
            bits: pad_bits,
        });
        input_bits.push(fab_bits);
    }

    // 2. Pre-allocate Q nets for all flip-flop states (validating sequential constraints).
    let mut state_q: Vec<Vec<Signal>> = Vec::with_capacity(sv.states.len());
    for st in &sv.states {
        if st.latch_enable.is_some() {
            return Err(FrontendError::Unsupported(format!(
                "level-sensitive latch `{}` is not supported",
                st.name
            )));
        }
        if st.async_reset.is_some() {
            return Err(FrontendError::Unsupported(format!(
                "asynchronous reset on `{}` is not yet supported in generic lowering",
                st.name
            )));
        }
        let Some(clk) = st.clock else {
            return Err(FrontendError::Unsupported(format!(
                "state `{}` has no clock",
                st.name
            )));
        };
        if clk.edge != Edge::Posedge {
            return Err(FrontendError::Unsupported(format!(
                "negedge clock on `{}` is not yet supported in generic lowering",
                st.name
            )));
        }
        let w = st.width as usize;
        let mut qs = Vec::with_capacity(w);
        for i in 0..w {
            let qname = if w == 1 {
                st.name.clone()
            } else {
                format!("{}[{i}]", st.name)
            };
            qs.push(Signal::Net(b.nl.add_net(qname)));
        }
        state_q.push(qs);
    }

    // 3. Lower every value node in topological order.
    let mut val_bits: Vec<Vec<Signal>> = Vec::with_capacity(sv.values.len());
    for v in &sv.values {
        let bits = match &v.kind {
            ValueKind::Input(idx) => input_bits[*idx].clone(),
            ValueKind::Const(cval) => (0..v.width)
                .map(|i| match cval.bit_state(i) {
                    BitState::Zero => Signal::Const(ConstBit::Zero),
                    BitState::One => Signal::Const(ConstBit::One),
                    BitState::X => Signal::Const(ConstBit::X),
                    BitState::Z => Signal::Const(ConstBit::Z),
                })
                .collect(),
            ValueKind::StateOut(sid) => state_q[sid.0 as usize].clone(),
            ValueKind::Op { op, args } => b.lower_op(op, args, v.width as usize, &val_bits)?,
            ValueKind::MemRead { .. } => {
                return Err(FrontendError::Unsupported(
                    "unblasted memory read is not supported".into(),
                ));
            }
            ValueKind::Sampled(_) => {
                return Err(FrontendError::Unsupported(
                    "SVA sampled-value expression is not synthesizable".into(),
                ));
            }
            ValueKind::Undriven(idx) => {
                let u = &sv.undriven[*idx];
                return Err(FrontendError::Unsupported(format!(
                    "undriven signal `{}`[{}:{}] ({:?})",
                    u.signal, u.hi, u.lo, u.free
                )));
            }
        };
        debug_assert_eq!(bits.len(), v.width as usize);
        val_bits.push(bits);
    }

    // 4. Emit DFF cells for every sequential state.
    for (si, st) in sv.states.iter().enumerate() {
        let clk_spec = st.clock.expect("validated above");
        let clk_sig = val_bits[clk_spec.signal.0 as usize][0];
        if let Signal::Net(cn) = clk_sig {
            b.nl.nets[cn.0 as usize].is_clock = true;
        }
        let next_bits = &val_bits[st.next.0 as usize];
        let q_bits = &state_q[si];
        for i in 0..st.width as usize {
            let d_sig = next_bits[i];
            let q_sig = q_bits[i];
            let cell_name = if st.width == 1 {
                format!("{}$dff", st.name)
            } else {
                format!("{}_{i}$dff", st.name)
            };
            b.emit_dff(&cell_name, clk_sig, d_sig, q_sig)?;
        }
    }

    // 5. Connect top-level output ports (and optional OBUF cells).
    for out in &sv.outputs {
        let w = out.width as usize;
        let src_bits = &val_bits[out.value.0 as usize];
        let mut pad_bits = Vec::with_capacity(w);
        for (i, &src_sig) in src_bits.iter().enumerate().take(w) {
            let pname = if w == 1 {
                out.name.clone()
            } else {
                format!("{}[{i}]", out.name)
            };
            if let Some((_, ref obuf_kind)) = opts.io_buffers {
                let pad_net = b.nl.add_net(pname.clone());
                let cid = b.nl.add_cell(format!("{pname}$obuf_cell"), obuf_kind);
                let in_net = b.ensure_net(src_sig)?;
                b.connect(cid, "I", PortDir::Input, Signal::Net(in_net))?;
                b.connect(cid, "O", PortDir::Output, Signal::Net(pad_net))?;
                pad_bits.push(Signal::Net(pad_net));
            } else {
                let out_net = b.ensure_net(src_sig)?;
                pad_bits.push(Signal::Net(out_net));
            }
        }
        b.nl.top_ports.push(TopPort {
            name: out.name.clone(),
            dir: PortDir::Output,
            bits: pad_bits,
        });
    }

    Ok(b.nl)
}

struct Blaster<'a> {
    nl: Netlist,
    lib: &'a TechLibrary,
    next_id: u32,
    use_gowin_alu: bool,
}

impl<'a> Blaster<'a> {
    fn new(top: &str, lib: &'a TechLibrary, use_gowin_alu: bool) -> Result<Self, FrontendError> {
        if lib.luts.is_empty() || lib.flops.is_empty() {
            return Err(FrontendError::Unsupported(
                "TechLibrary must define at least one LUT and one flip-flop".into(),
            ));
        }
        Ok(Self {
            nl: Netlist::new(top),
            lib,
            next_id: 0,
            use_gowin_alu,
        })
    }

    fn fresh_name(&mut self, prefix: &str) -> String {
        let id = self.next_id;
        self.next_id += 1;
        format!("${prefix}${id}")
    }

    fn connect(
        &mut self,
        cell: siloom_ir::CellId,
        port: &str,
        dir: PortDir,
        sig: Signal,
    ) -> Result<(), FrontendError> {
        self.nl
            .connect_signal(cell, port, dir, sig)
            .map_err(|e| FrontendError::Netlist(e.to_string()))
    }

    fn ensure_net(&mut self, sig: Signal) -> Result<NetId, FrontendError> {
        match sig {
            Signal::Net(n) => Ok(n),
            Signal::Const(cb) => {
                let tt = match cb {
                    ConstBit::One => 0b11u16,
                    _ => 0b00u16,
                };
                self.emit_lut(&[], tt)
            }
        }
    }

    fn emit_dff(
        &mut self,
        name: &str,
        clk: Signal,
        d: Signal,
        q: Signal,
    ) -> Result<(), FrontendError> {
        let ff = &self.lib.flops[0];
        let kind = format!("{}{}", ff.kind_prefix, ff.suffixes.first().copied().unwrap_or(""));
        let cid = self.nl.add_cell(name, &kind);
        let d_net = self.ensure_net(d)?;
        self.connect(cid, ff.clk_port, PortDir::Input, clk)?;
        self.connect(cid, "D", PortDir::Input, Signal::Net(d_net))?;
        self.connect(cid, "Q", PortDir::Output, q)?;
        Ok(())
    }

    /// Emit a LUT cell from `self.lib` implementing truth table `tt` (LSB-first in `inputs`).
    fn emit_lut(&mut self, inputs: &[Signal], tt: u16) -> Result<NetId, FrontendError> {
        let k = inputs.len();
        let primary_family = self.lib.luts[0].family;
        let spec = self
            .lib
            .luts
            .iter()
            .filter(|s| s.family == primary_family && s.arity >= k)
            .min_by_key(|s| s.arity)
            .or_else(|| self.lib.luts.iter().filter(|s| s.arity >= k).min_by_key(|s| s.arity))
            .ok_or_else(|| {
                FrontendError::Unsupported(format!("TechLibrary has no LUT with >= {k} inputs"))
            })?;
        let arity = spec.arity;
        let rows = 1usize << arity;
        let src_mask = (1usize << k) - 1;
        let mut init = String::with_capacity(rows);
        // MSB-first string where bit `r` is row `r` (r & src_mask).
        for r in (0..rows).rev() {
            let bit = (tt >> (r & src_mask)) & 1;
            init.push(if bit != 0 { '1' } else { '0' });
        }
        let cname = self.fresh_name("lut");
        let nname = self.fresh_name("n");
        let out_net = self.nl.add_net(nname);
        let cid = self.nl.add_cell(cname, spec.kind);
        self.nl.cells[cid.0 as usize]
            .params
            .insert(spec.init_param.to_owned(), init);
        const LUT_PORTS: [&str; 4] = ["I0", "I1", "I2", "I3"];
        for (i, &port) in LUT_PORTS.iter().enumerate().take(arity) {
            let sig = if i < k {
                inputs[i]
            } else {
                Signal::Const(ConstBit::Zero)
            };
            self.connect(cid, port, PortDir::Input, sig)?;
        }
        self.connect(cid, spec.output_port, PortDir::Output, Signal::Net(out_net))?;
        Ok(out_net)
    }

    fn not1(&mut self, a: Signal) -> Result<Signal, FrontendError> {
        match a {
            Signal::Const(ConstBit::Zero) => Ok(Signal::Const(ConstBit::One)),
            Signal::Const(ConstBit::One) => Ok(Signal::Const(ConstBit::Zero)),
            _ => Ok(Signal::Net(self.emit_lut(&[a], 0b01)?)),
        }
    }

    fn and2(&mut self, a: Signal, b: Signal) -> Result<Signal, FrontendError> {
        match (a, b) {
            (Signal::Const(ConstBit::Zero), _) | (_, Signal::Const(ConstBit::Zero)) => {
                Ok(Signal::Const(ConstBit::Zero))
            }
            (Signal::Const(ConstBit::One), x) | (x, Signal::Const(ConstBit::One)) => Ok(x),
            _ => Ok(Signal::Net(self.emit_lut(&[a, b], 0b1000)?)),
        }
    }

    fn or2(&mut self, a: Signal, b: Signal) -> Result<Signal, FrontendError> {
        match (a, b) {
            (Signal::Const(ConstBit::One), _) | (_, Signal::Const(ConstBit::One)) => {
                Ok(Signal::Const(ConstBit::One))
            }
            (Signal::Const(ConstBit::Zero), x) | (x, Signal::Const(ConstBit::Zero)) => Ok(x),
            _ => Ok(Signal::Net(self.emit_lut(&[a, b], 0b1110)?)),
        }
    }

    fn xor2(&mut self, a: Signal, b: Signal) -> Result<Signal, FrontendError> {
        match (a, b) {
            (Signal::Const(ConstBit::Zero), x) | (x, Signal::Const(ConstBit::Zero)) => Ok(x),
            (Signal::Const(ConstBit::One), x) | (x, Signal::Const(ConstBit::One)) => self.not1(x),
            _ => Ok(Signal::Net(self.emit_lut(&[a, b], 0b0110)?)),
        }
    }

    fn xnor2(&mut self, a: Signal, b: Signal) -> Result<Signal, FrontendError> {
        match (a, b) {
            (Signal::Const(ConstBit::One), x) | (x, Signal::Const(ConstBit::One)) => Ok(x),
            (Signal::Const(ConstBit::Zero), x) | (x, Signal::Const(ConstBit::Zero)) => {
                self.not1(x)
            }
            _ => Ok(Signal::Net(self.emit_lut(&[a, b], 0b1001)?)),
        }
    }

    /// 2:1 mux: `sel ? t : f` (inputs: [f, t, sel], truth table 0xCA = 0b1100_1010).
    fn mux2(&mut self, sel: Signal, t: Signal, f: Signal) -> Result<Signal, FrontendError> {
        if t == f {
            return Ok(t);
        }
        match sel {
            Signal::Const(ConstBit::One) => Ok(t),
            Signal::Const(ConstBit::Zero) => Ok(f),
            _ => Ok(Signal::Net(self.emit_lut(&[f, t, sel], 0b1100_1010)?)),
        }
    }

    /// Full adder: returns `(sum, cout)` for `a + b + cin`.
    fn full_add(
        &mut self,
        a: Signal,
        b: Signal,
        cin: Signal,
    ) -> Result<(Signal, Signal), FrontendError> {
        // Constant-fold trivial cases.
        if let (Signal::Const(ca), Signal::Const(cb), Signal::Const(cc)) = (a, b, cin) {
            let s = u8::from(ca == ConstBit::One)
                + u8::from(cb == ConstBit::One)
                + u8::from(cc == ConstBit::One);
            let sum = if (s & 1) != 0 {
                Signal::Const(ConstBit::One)
            } else {
                Signal::Const(ConstBit::Zero)
            };
            let cout = if (s >> 1) != 0 {
                Signal::Const(ConstBit::One)
            } else {
                Signal::Const(ConstBit::Zero)
            };
            return Ok((sum, cout));
        }
        let sum = Signal::Net(self.emit_lut(&[a, b, cin], 0b1001_0110)?);
        let cout = Signal::Net(self.emit_lut(&[a, b, cin], 0b1110_1000)?);
        Ok((sum, cout))
    }

    /// Emit a Gowin `ALU` carry chain (`alu_mode = "0"` for ADD, `"1"` for SUB).
    fn gowin_alu_chain(
        &mut self,
        a: &[Signal],
        b: &[Signal],
        mut carry: Signal,
        alu_mode: &str,
    ) -> Result<(Vec<Signal>, Signal), FrontendError> {
        let mut out = Vec::with_capacity(a.len());
        for (&ab, &bb) in a.iter().zip(b.iter()) {
            let cname = self.fresh_name("alu");
            let sum_name = self.fresh_name("sum");
            let cout_name = self.fresh_name("cout");
            let sum_net = self.nl.add_net(sum_name);
            let cout_net = self.nl.add_net(cout_name);
            let cid = self.nl.add_cell(cname, "ALU");
            self.nl.cells[cid.0 as usize]
                .params
                .insert("ALU_MODE".into(), alu_mode.to_owned());
            self.connect(cid, "I0", PortDir::Input, ab)?;
            self.connect(cid, "I1", PortDir::Input, bb)?;
            self.connect(cid, "I3", PortDir::Input, Signal::Const(ConstBit::Zero))?;
            self.connect(cid, "CIN", PortDir::Input, carry)?;
            self.connect(cid, "SUM", PortDir::Output, Signal::Net(sum_net))?;
            self.connect(cid, "COUT", PortDir::Output, Signal::Net(cout_net))?;
            out.push(Signal::Net(sum_net));
            carry = Signal::Net(cout_net);
        }
        Ok((out, carry))
    }

    fn ripple_add(
        &mut self,
        a: &[Signal],
        b: &[Signal],
        mut carry: Signal,
    ) -> Result<(Vec<Signal>, Signal), FrontendError> {
        if self.use_gowin_alu && (4..=64).contains(&a.len()) {
            return self.gowin_alu_chain(a, b, carry, "0");
        }
        let mut out = Vec::with_capacity(a.len());
        for (&ab, &bb) in a.iter().zip(b.iter()) {
            let (s, c) = self.full_add(ab, bb, carry)?;
            out.push(s);
            carry = c;
        }
        Ok((out, carry))
    }

    fn ripple_sub(
        &mut self,
        a: &[Signal],
        b: &[Signal],
    ) -> Result<(Vec<Signal>, Signal), FrontendError> {
        if self.use_gowin_alu && (4..=64).contains(&a.len()) {
            return self.gowin_alu_chain(a, b, Signal::Const(ConstBit::One), "1");
        }
        let nb: Vec<Signal> = b
            .iter()
            .map(|&bit| self.not1(bit))
            .collect::<Result<_, _>>()?;
        self.ripple_add(a, &nb, Signal::Const(ConstBit::One))
    }

    fn red_or(&mut self, bits: &[Signal]) -> Result<Signal, FrontendError> {
        let mut acc = Signal::Const(ConstBit::Zero);
        for &bit in bits {
            acc = self.or2(acc, bit)?;
        }
        Ok(acc)
    }

    fn red_and(&mut self, bits: &[Signal]) -> Result<Signal, FrontendError> {
        let mut acc = Signal::Const(ConstBit::One);
        for &bit in bits {
            acc = self.and2(acc, bit)?;
        }
        Ok(acc)
    }

    fn red_xor(&mut self, bits: &[Signal]) -> Result<Signal, FrontendError> {
        let mut acc = Signal::Const(ConstBit::Zero);
        for &bit in bits {
            acc = self.xor2(acc, bit)?;
        }
        Ok(acc)
    }

    fn lower_op(
        &mut self,
        op: &NetOp,
        args: &[ValueId],
        width: usize,
        vals: &[Vec<Signal>],
    ) -> Result<Vec<Signal>, FrontendError> {
        let arg = |i: usize| &vals[args[i].0 as usize];
        match op {
            NetOp::And => arg(0)
                .iter()
                .zip(arg(1))
                .map(|(&a, &b)| self.and2(a, b))
                .collect(),
            NetOp::Or => arg(0)
                .iter()
                .zip(arg(1))
                .map(|(&a, &b)| self.or2(a, b))
                .collect(),
            NetOp::Xor => arg(0)
                .iter()
                .zip(arg(1))
                .map(|(&a, &b)| self.xor2(a, b))
                .collect(),
            NetOp::Xnor => arg(0)
                .iter()
                .zip(arg(1))
                .map(|(&a, &b)| self.xnor2(a, b))
                .collect(),
            NetOp::Not => arg(0).iter().map(|&a| self.not1(a)).collect(),
            NetOp::Neg => {
                let zero = vec![Signal::Const(ConstBit::Zero); width];
                Ok(self.ripple_sub(&zero, arg(0))?.0)
            }
            NetOp::Add => Ok(self
                .ripple_add(arg(0), arg(1), Signal::Const(ConstBit::Zero))?
                .0),
            NetOp::Sub => Ok(self.ripple_sub(arg(0), arg(1))?.0),
            NetOp::Mul => {
                let a = arg(0).clone();
                let b = arg(1).clone();
                let mut acc = vec![Signal::Const(ConstBit::Zero); width];
                for (i, &bb) in b.iter().enumerate().take(width) {
                    let mut pp = vec![Signal::Const(ConstBit::Zero); width];
                    for j in 0..(width - i) {
                        pp[i + j] = self.and2(a[j], bb)?;
                    }
                    acc = self.ripple_add(&acc, &pp, Signal::Const(ConstBit::Zero))?.0;
                }
                Ok(acc)
            }
            NetOp::RedAnd => Ok(vec![self.red_and(arg(0))?]),
            NetOp::RedOr => Ok(vec![self.red_or(arg(0))?]),
            NetOp::RedXor => Ok(vec![self.red_xor(arg(0))?]),
            NetOp::LogNot => {
                let any = self.red_or(arg(0))?;
                Ok(vec![self.not1(any)?])
            }
            NetOp::LogAnd => {
                let a = self.red_or(arg(0))?;
                let b = self.red_or(arg(1))?;
                Ok(vec![self.and2(a, b)?])
            }
            NetOp::LogOr => {
                let a = self.red_or(arg(0))?;
                let b = self.red_or(arg(1))?;
                Ok(vec![self.or2(a, b)?])
            }
            NetOp::Eq | NetOp::CaseEq => {
                let mut eq = Signal::Const(ConstBit::One);
                for (&a, &b) in arg(0).iter().zip(arg(1)) {
                    let bit_eq = self.xnor2(a, b)?;
                    eq = self.and2(eq, bit_eq)?;
                }
                Ok(vec![eq])
            }
            NetOp::Neq | NetOp::CaseNeq => {
                let mut neq = Signal::Const(ConstBit::Zero);
                for (&a, &b) in arg(0).iter().zip(arg(1)) {
                    let bit_neq = self.xor2(a, b)?;
                    neq = self.or2(neq, bit_neq)?;
                }
                Ok(vec![neq])
            }
            NetOp::WildEq { rhs } | NetOp::WildNeq { rhs } => {
                let mut eq = Signal::Const(ConstBit::One);
                for (i, &a) in arg(0).iter().enumerate() {
                    let bit_eq = match rhs.bit_state(i as u32) {
                        BitState::Zero => self.not1(a)?,
                        BitState::One => a,
                        BitState::X | BitState::Z => continue,
                    };
                    eq = self.and2(eq, bit_eq)?;
                }
                let res = if matches!(op, NetOp::WildNeq { .. }) {
                    self.not1(eq)?
                } else {
                    eq
                };
                Ok(vec![res])
            }
            NetOp::ULt => {
                let (_, cout) = self.ripple_sub(arg(0), arg(1))?;
                // Unsigned a < b iff borrow occurred (cout == 0).
                Ok(vec![self.not1(cout)?])
            }
            NetOp::ULe => {
                // Unsigned a <= b iff !(b < a), i.e. borrow(b - a) == 0 => cout(b - a) == 1.
                let (_, cout) = self.ripple_sub(arg(1), arg(0))?;
                Ok(vec![cout])
            }
            NetOp::SLt => {
                let a = arg(0);
                let b = arg(1);
                if a.is_empty() {
                    return Ok(vec![Signal::Const(ConstBit::Zero)]);
                }
                // Signed a < b: flip MSBs and compare unsigned!
                let mut af = a.clone();
                let mut bf = b.clone();
                let last = af.len() - 1;
                af[last] = self.not1(af[last])?;
                bf[last] = self.not1(bf[last])?;
                let (_, cout) = self.ripple_sub(&af, &bf)?;
                Ok(vec![self.not1(cout)?])
            }
            NetOp::SLe => {
                let a = arg(0);
                let b = arg(1);
                if a.is_empty() {
                    return Ok(vec![Signal::Const(ConstBit::One)]);
                }
                let mut af = a.clone();
                let mut bf = b.clone();
                let last = af.len() - 1;
                af[last] = self.not1(af[last])?;
                bf[last] = self.not1(bf[last])?;
                let (_, cout) = self.ripple_sub(&bf, &af)?;
                Ok(vec![cout])
            }
            NetOp::Mux => {
                let sel = arg(0)[0];
                let t = arg(1);
                let f = arg(2);
                t.iter()
                    .zip(f)
                    .map(|(&tb, &fb)| self.mux2(sel, tb, fb))
                    .collect()
            }
            NetOp::Concat => {
                // `args[0]` is MSB, last arg is LSB; our bit vectors are LSB-first.
                let mut out = Vec::with_capacity(width);
                for id in args.iter().rev() {
                    out.extend_from_slice(&vals[id.0 as usize]);
                }
                Ok(out)
            }
            NetOp::Slice { hi, lo } => Ok(arg(0)[(*lo as usize)..=(*hi as usize)].to_vec()),
            NetOp::ZeroExt { width: target_w } => {
                let mut out = arg(0).clone();
                out.resize(*target_w as usize, Signal::Const(ConstBit::Zero));
                Ok(out)
            }
            NetOp::SignExt { width: target_w } => {
                let mut out = arg(0).clone();
                let sign = out
                    .last()
                    .copied()
                    .unwrap_or(Signal::Const(ConstBit::Zero));
                out.resize(*target_w as usize, sign);
                Ok(out)
            }
            NetOp::CastFourState { .. } => Ok(arg(0).clone()),
            NetOp::Shl | NetOp::LShr | NetOp::AShr => {
                let mut cur = arg(0).clone();
                let sh = arg(1).clone();
                let fill = match op {
                    NetOp::AShr => cur
                        .last()
                        .copied()
                        .unwrap_or(Signal::Const(ConstBit::Zero)),
                    _ => Signal::Const(ConstBit::Zero),
                };
                for (stage, &sbit) in sh.iter().enumerate() {
                    let shift = 1usize.checked_shl(stage as u32);
                    let mut next = Vec::with_capacity(width);
                    for i in 0..width {
                        let shifted = match (op, shift) {
                            (NetOp::Shl, Some(s)) if i >= s => cur[i - s],
                            (NetOp::LShr | NetOp::AShr, Some(s)) if i + s < width => cur[i + s],
                            _ => fill,
                        };
                        next.push(self.mux2(sbit, shifted, cur[i])?);
                    }
                    cur = next;
                }
                Ok(cur)
            }
            NetOp::CountOnes => {
                let mut acc = vec![Signal::Const(ConstBit::Zero); width];
                for &bit in arg(0) {
                    let mut one = vec![Signal::Const(ConstBit::Zero); width];
                    one[0] = bit;
                    acc = self.ripple_add(&acc, &one, Signal::Const(ConstBit::Zero))?.0;
                }
                Ok(acc)
            }
            NetOp::OneHot | NetOp::OneHot0 => {
                let mut seen1 = Signal::Const(ConstBit::Zero);
                let mut seen2 = Signal::Const(ConstBit::Zero);
                for &bit in arg(0) {
                    let both = self.and2(seen1, bit)?;
                    seen2 = self.or2(seen2, both)?;
                    seen1 = self.or2(seen1, bit)?;
                }
                let not2 = self.not1(seen2)?;
                let res = if matches!(op, NetOp::OneHot) {
                    self.and2(seen1, not2)?
                } else {
                    not2
                };
                Ok(vec![res])
            }
            NetOp::UDiv | NetOp::SDiv | NetOp::UMod | NetOp::SMod | NetOp::Pow | NetOp::IsUnknown => {
                Err(FrontendError::Unsupported(format!(
                    "operator `{op:?}` is not supported for direct bit-blasting"
                )))
            }
        }
    }
}
