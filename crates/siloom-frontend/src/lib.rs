//! Pure-Rust IEEE 1800-2023 SystemVerilog frontend powered by [`svlang`].
//!
//! Uses `svlang` for full SystemVerilog preprocessing, parsing, semantic analysis,
//! cross-module elaboration, and word-level RTL netlist lowering (`sv_netlist`), then
//! bit-blasts the resulting word-level netlist into a technology-mapped [`siloom_ir::Netlist`]
//! targeting any [`siloom_synth::TechLibrary`] (ready for [`siloom_synth::AigLutMapper`] and
//! [`siloom_synth::ConeEquivOracle`]).

use rustc_hash::{FxHashMap, FxHashSet};
mod bsram;
mod dff_opt;
mod inout;

use std::path::{Path, PathBuf};

use siloom_ir::{ConstBit, NetId, Netlist, PortDir, Signal, TopPort};
use siloom_synth::TechLibrary;
use svlang::netlist::{
    Edge, LowerConfig, LowerOutcome, NetOp, Netlist as SvNetlist, ValueId, ValueKind,
};
use svlang::semantic::elab_ir::{ElaboratedDesign, PortDir as SvPortDir, SymbolId, SymbolKind};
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

/// Target-architecture lowering capabilities opted into by the caller.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct TargetCapabilities {
    /// Lower wide arithmetic (`+`, `-`, `<`, `<=`) directly to `ALU` carry chains.
    pub alu_carry_chains: bool,
    /// Emit extended flip-flop primitives (`DFFN`/`DFFC`/`DFFP`/`DFFE`/`DFFR`/`DFFS`…).
    pub extended_dffs: bool,
    /// Infer synchronous 18Kbit SDP block RAMs (`SDPB`/`SDPX9B`) before memory blasting.
    pub infer_block_ram: bool,
    /// Maximum number of `MULT9X9` DSP blocks to infer (`0` disables `MULT9X9`).
    pub max_dsp_mult9x9: usize,
    /// Maximum number of `MULT18X18` DSP blocks to infer (`0` disables `MULT18X18`).
    pub max_dsp_mult18x18: usize,
    /// Infer Gowin `RAM16SDP4` distributed SSRAMs for small (`4..=16`-deep) memories.
    pub infer_ram16: bool,
}

impl TargetCapabilities {
    /// Enable all optional target-assisted lowering passes (carry ALU, extended DFFs, block RAM, DSP, RAM16).
    pub const fn all() -> Self {
        Self {
            alu_carry_chains: true,
            extended_dffs: true,
            infer_block_ram: true,
            max_dsp_mult9x9: usize::MAX,
            max_dsp_mult18x18: usize::MAX,
            infer_ram16: true,
        }
    }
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
    /// Optional `IOBUF` cell kind inserted for top-level `inout` tri-state ports.
    pub iobuf_kind: Option<String>,
    /// Maximum memory depth (words) to blast into registers before failing closed.
    pub blast_memories_up_to: usize,
    /// Target-architecture lowering capabilities (carry chains, extended DFFs, block RAM).
    pub target: TargetCapabilities,
    /// Optional `(module_name, verilog_stub)` vendor primitive stubs; only stubs
    /// referenced by the design are injected and preserved as black-box cells.
    pub black_box_stubs: Vec<(String, String)>,
    /// Optional `(cell_kind, pad_port_name, is_input)` entries for explicit vendor IO
    /// primitives (e.g., `TLVDS_OBUF`/`ELVDS_OBUF`). When `io_buffers` is enabled and a
    /// top-level pad port is exclusively connected to one of these primitives through a
    /// frontend-inserted `IBUF`/`OBUF`, the redundant wrapper buffer is bypassed and removed.
    pub explicit_io_pad_ports: Vec<(String, String, bool)>,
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
            iobuf_kind: None,
            blast_memories_up_to: 64,
            target: TargetCapabilities::default(),
            black_box_stubs: Vec::new(),
            explicit_io_pad_ports: Vec::new(),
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
    let effective = inout::rewrite_inout_source(src);
    let body = effective.as_deref().unwrap_or(src);
    driver = driver.add_source(name, body);
    for (mod_name, stub_src) in &opts.black_box_stubs {
        if body.contains(mod_name.as_str()) {
            driver = driver.add_source(format!("$stub_{mod_name}.v"), stub_src.clone());
        }
    }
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
    let mut pass_args: Vec<String> = Vec::new();
    let mut hdl_files: Vec<(String, String)> = Vec::new();
    let mut child_inout_ports: std::collections::BTreeSet<String> =
        std::collections::BTreeSet::new();
    let mut all_text = String::new();
    for raw in args {
        let s = raw.as_ref();
        let p = Path::new(s);
        let is_hdl = matches!(
            p.extension().and_then(|e| e.to_str()),
            Some("v" | "sv" | "vh" | "svh")
        );
        if is_hdl && p.is_file() {
            let text = std::fs::read_to_string(p)
                .map_err(|e| FrontendError::Driver(format!("cannot read `{s}`: {e}")))?;
            all_text.push_str(&text);
            all_text.push('\n');
            child_inout_ports.extend(inout::collect_inout_ports(&text));
            hdl_files.push((s.to_owned(), text));
            continue;
        }
        pass_args.push(s.to_owned());
    }
    for (s, text) in hdl_files {
        if let Some(rewritten) =
            inout::rewrite_inout_source_with_children(&text, &child_inout_ports)
        {
            driver = driver.add_source(s, rewritten);
        } else {
            pass_args.push(s);
        }
    }
    if !pass_args.is_empty() {
        driver
            .add_args(&pass_args)
            .map_err(|e| FrontendError::Driver(e.to_string()))?;
    }
    for (mod_name, stub_src) in &opts.black_box_stubs {
        if all_text.contains(mod_name.as_str()) {
            driver = driver.add_source(format!("$stub_{mod_name}.v"), stub_src.clone());
        }
    }
    let comp = driver
        .compile()
        .map_err(|e| FrontendError::Driver(e.to_string()))?;
    compile_and_lower(&comp, opts)
}

fn compile_and_lower(comp: &Compilation, opts: &FrontendOptions) -> Result<Netlist, FrontendError> {
    let (diags, elab) = comp.check();
    let errs: Vec<String> = diags
        .iter()
        .filter(|d| {
            d.severity == Severity::Error && !d.message.ends_with("used before its declaration")
        })
        .map(ToString::to_string)
        .collect();
    if !errs.is_empty() {
        return Err(FrontendError::Compile(errs.join("\n")));
    }
    let stub_names: FxHashSet<&str> = opts
        .black_box_stubs
        .iter()
        .map(|(n, _)| n.as_str())
        .collect();
    let mut active_blackboxes: Vec<String> = Vec::new();
    for inst in &elab.design.instances {
        if stub_names.contains(inst.definition.as_str())
            && !active_blackboxes.contains(&inst.definition)
        {
            active_blackboxes.push(inst.definition.clone());
        }
    }
    let defer_mem_blast = opts.target.infer_block_ram || opts.target.infer_ram16;
    let cfg = LowerConfig {
        top: opts.top.clone(),
        // When Gowin memory primitives are enabled, keep memories unblasted until after
        // BSRAM / RAM16 inference so eligible arrays map to hard primitives and only
        // remaining small/multi-port arrays fall back to register blasting.
        blast_memories_up_to: (!defer_mem_blast).then_some(opts.blast_memories_up_to),
        black_box_modules: active_blackboxes.clone(),
        ..LowerConfig::default()
    };
    let mut sv_nl = match svlang::netlist::lower_design(comp.trees(), &elab.design, &cfg) {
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
    if defer_mem_blast && !sv_nl.memories.is_empty() {
        // Temporarily mark BSRAM/RAM16-eligible memories by `MemId` with a sentinel
        // depth so `blast_memories` blasts only remaining memories and preserves
        // relative order of kept memories (even when flattened names collide).
        let mut kept_ids: FxHashSet<svlang::netlist::MemId> = FxHashSet::default();
        if opts.target.infer_block_ram {
            for p in bsram::analyze_sdp_bsrams(&sv_nl) {
                kept_ids.insert(p.mem_id);
            }
        }
        if opts.target.infer_ram16 {
            let bb_roots = collect_bb_input_roots(&sv_nl, Some(&elab.design), &active_blackboxes);
            for p in bsram::analyze_ram16s(&sv_nl, &kept_ids, &bb_roots) {
                kept_ids.insert(p.mem_id);
            }
        }
        let mut kept_depths: Vec<u32> = Vec::with_capacity(kept_ids.len());
        for m in &mut sv_nl.memories {
            if kept_ids.contains(&m.id) {
                kept_depths.push(m.depth);
                m.depth = u32::MAX;
            }
        }
        sv_nl.blast_memories(opts.blast_memories_up_to);
        let mut kept_iter = kept_depths.into_iter();
        for m in &mut sv_nl.memories {
            if m.depth == u32::MAX {
                m.depth = kept_iter.next().expect("kept memory depth order preserved");
            }
        }
        debug_assert!(kept_iter.next().is_none());
    }
    lower_sv_netlist_with_elab(&sv_nl, Some(&elab.design), &active_blackboxes, opts)
}

fn collect_bb_input_roots(
    sv: &SvNetlist,
    elab: Option<&ElaboratedDesign>,
    active_blackboxes: &[String],
) -> Vec<ValueId> {
    let Some(design) = elab else {
        return Vec::new();
    };
    if active_blackboxes.is_empty() {
        return Vec::new();
    }
    let sym_to_val: FxHashMap<SymbolId, ValueId> = sv.symbol_values.iter().copied().collect();
    let bb_set: FxHashSet<&str> = active_blackboxes.iter().map(String::as_str).collect();
    let mut roots = Vec::new();
    for inst in &design.instances {
        if !bb_set.contains(inst.definition.as_str()) {
            continue;
        }
        for &sym_id in &inst.ports {
            let sym = design.symbol(sym_id);
            if matches!(
                sym.kind,
                SymbolKind::Port {
                    dir: SvPortDir::Input,
                    ..
                }
            ) && let Some(&vid) = sym_to_val.get(&sym_id)
            {
                roots.push(vid);
            }
        }
    }
    roots
}

/// Bit-blast a word-level [`svlang::Netlist`] into a technology-mapped [`siloom_ir::Netlist`].
pub fn lower_sv_netlist(sv: &SvNetlist, opts: &FrontendOptions) -> Result<Netlist, FrontendError> {
    lower_sv_netlist_with_elab(sv, None, &[], opts)
}
/// Format an elaborated `svlang` parameter [`CVal`] as either a printable ASCII
/// string (matching Verilog string literals like `"27"`, `"false"`, `"0000"`) or
/// a binary bit-string (matching Yosys/Gowin parameter encoding).
fn format_sv_param(cval: &svlang::CVal) -> String {
    let w = cval.w;
    if w >= 8 && w.is_multiple_of(8) {
        let nbytes = (w / 8) as usize;
        let mut bytes = Vec::with_capacity(nbytes);
        let mut all_printable = true;
        for byte_idx in (0..nbytes).rev() {
            let mut b = 0u8;
            for bit in 0..8 {
                let idx = (byte_idx * 8 + bit) as u32;
                match cval.bit_state(idx) {
                    BitState::One => b |= 1 << bit,
                    BitState::Zero => {}
                    _ => {
                        all_printable = false;
                        break;
                    }
                }
            }
            if !all_printable || !(0x20..=0x7e).contains(&b) {
                all_printable = false;
                break;
            }
            bytes.push(b);
        }
        if all_printable
            && !bytes.is_empty()
            && bytes[0] != 0
            && let Ok(s) = String::from_utf8(bytes)
        {
            return s;
        }
    }
    let mut bits = String::with_capacity(w as usize);
    for i in (0..w).rev() {
        bits.push(match cval.bit_state(i) {
            BitState::One => '1',
            BitState::Zero => '0',
            BitState::X => 'x',
            BitState::Z => 'z',
        });
    }
    bits
}

fn lower_sv_netlist_with_elab(
    sv: &SvNetlist,
    elab: Option<&ElaboratedDesign>,
    active_blackboxes: &[String],
    opts: &FrontendOptions,
) -> Result<Netlist, FrontendError> {
    let bsram_plans = if opts.target.infer_block_ram && !sv.memories.is_empty() {
        bsram::analyze_sdp_bsrams(sv)
    } else {
        Vec::new()
    };
    let mut inferred_mems: FxHashSet<svlang::netlist::MemId> =
        bsram_plans.iter().map(|p| p.mem_id).collect();
    let ram16_plans = if opts.target.infer_ram16 && !sv.memories.is_empty() {
        let bb_roots = collect_bb_input_roots(sv, elab, active_blackboxes);
        bsram::analyze_ram16s(sv, &inferred_mems, &bb_roots)
    } else {
        Vec::new()
    };
    inferred_mems.extend(ram16_plans.iter().map(|p| p.mem_id));
    if let Some(unhandled) = sv.memories.iter().find(|m| !inferred_mems.contains(&m.id)) {
        return Err(FrontendError::Unsupported(format!(
            "unblasted memory array `{}` ({}x{}) is not yet supported in bit-blasting",
            unhandled.name, unhandled.depth, unhandled.width
        )));
    }
    let bsram_states: FxHashSet<svlang::netlist::StateId> = bsram_plans
        .iter()
        .flat_map(|p| p.reads.iter().map(|r| r.state_id))
        .collect();
    let bsram_mem_reads: FxHashSet<ValueId> = bsram_plans
        .iter()
        .flat_map(|p| p.reads.iter().map(|r| r.mem_read_vid))
        .collect();
    let mut b = Blaster::new(
        &sv.top,
        &opts.lib,
        opts.target.alu_carry_chains,
        opts.target.max_dsp_mult9x9,
        opts.target.max_dsp_mult18x18,
    )?;

    // Pre-allocate output nets for inferred `RAM16SDP4` async read ports so
    // Step 3 (`ValueKind::MemRead`) can wire consumers before Step 4d emits cells.
    let mut ram16_read_bits: FxHashMap<ValueId, Vec<Signal>> = FxHashMap::default();
    for plan in &ram16_plans {
        for (ri, rp) in plan.reads.iter().enumerate() {
            let mut bits = Vec::with_capacity(plan.width as usize);
            for bit in 0..plan.width {
                let n = b.nl.add_net(format!(
                    "{}$m{}$ram16_r{ri}_do[{bit}]",
                    plan.mem_name, plan.mem_id.0
                ));
                bits.push(Signal::Net(n));
            }
            ram16_read_bits.insert(rp.mem_read_vid, bits);
        }
    }

    // 0. Identify synthetic top-level `inout` triples (`P__siloom_{in,out,oe}`)
    //    rewritten by `inout::rewrite_inout_source`.
    let out_by_name: FxHashMap<&str, usize> = sv
        .outputs
        .iter()
        .enumerate()
        .map(|(i, o)| (o.name.as_str(), i))
        .collect();
    let mut inout_bases: FxHashSet<String> = FxHashSet::default();
    for inp in &sv.inputs {
        if let Some(base) = inp.name.strip_suffix(inout::IN_SUFFIX) {
            let out_name = format!("{base}{}", inout::OUT_SUFFIX);
            let oe_name = format!("{base}{}", inout::OE_SUFFIX);
            if let (Some(&oi), Some(&ei)) = (
                out_by_name.get(out_name.as_str()),
                out_by_name.get(oe_name.as_str()),
            ) && sv.outputs[oi].width == inp.width
                && sv.outputs[ei].width == inp.width
            {
                inout_bases.insert(base.to_owned());
            }
        }
    }

    // 0b. Pre-allocate nets for black-box instance output ports so `ValueKind::Undriven`
    //     for those outputs resolves to the cell's output nets instead of erroring.
    let sym_to_val: FxHashMap<SymbolId, ValueId> = sv.symbol_values.iter().copied().collect();
    let bb_set: FxHashSet<&str> = active_blackboxes.iter().map(String::as_str).collect();
    let mut bb_insts: Vec<&svlang::semantic::elab_ir::Instance> = Vec::new();
    let mut bb_output_bits: FxHashMap<ValueId, Vec<Signal>> = FxHashMap::default();
    if let Some(design) = elab {
        // Map ValueIds aliased by top-level internal wires to their short top-level
        // names (e.g. `clk`, `aux_clk`) so SDC `get_nets {clk}` matches PLLA/rPLL outputs.
        // Skip names that collide with top-level I/O pad ports when `io_buffers` are enabled
        // so fabric clock nets and pad nets never share the same name.
        let top_port_names: FxHashSet<&str> = if opts.io_buffers.is_some() {
            sv.inputs
                .iter()
                .map(|i| i.name.as_str())
                .chain(sv.outputs.iter().map(|o| o.name.as_str()))
                .collect()
        } else {
            FxHashSet::default()
        };
        let mut top_val_name: FxHashMap<ValueId, &str> = FxHashMap::default();
        if let Some(top_inst) = design.instances.iter().find(|i| i.path == sv.top) {
            for &sym_id in &top_inst.symbols {
                if let Some(&vid) = sym_to_val.get(&sym_id) {
                    let sym = design.symbol(sym_id);
                    let name = sym.name.as_str();
                    if name.is_empty() || top_port_names.contains(name) {
                        continue;
                    }
                    top_val_name
                        .entry(vid)
                        .and_modify(|cur| {
                            if (name.len(), name) < (cur.len(), *cur) {
                                *cur = name;
                            }
                        })
                        .or_insert(name);
                }
            }
        }
        for inst in &design.instances {
            if !bb_set.contains(inst.definition.as_str()) {
                continue;
            }
            bb_insts.push(inst);
            for &sym_id in &inst.ports {
                let sym = design.symbol(sym_id);
                if matches!(
                    sym.kind,
                    SymbolKind::Port {
                        dir: SvPortDir::Output,
                        ..
                    }
                ) && let Some(&vid) = sym_to_val.get(&sym_id)
                {
                    let w = sv.values[vid.0 as usize].width as usize;
                    let base_name = top_val_name
                        .get(&vid)
                        .map(|s| (*s).to_owned())
                        .unwrap_or_else(|| format!("{}.{}", inst.path, sym.name));
                    let mut nets = Vec::with_capacity(w);
                    for i in 0..w {
                        let nname = if w == 1 {
                            base_name.clone()
                        } else {
                            format!("{base_name}[{i}]")
                        };
                        let nid = b.nl.add_net(nname);
                        if matches!(inst.definition.as_str(), "rPLL" | "PLLVR" | "PLLA")
                            && sym.name.starts_with("CLKOUT")
                        {
                            b.nl.nets[nid.0 as usize].is_clock = true;
                        }
                        nets.push(Signal::Net(nid));
                    }
                    bb_output_bits.insert(vid, nets);
                }
            }
        }
    }

    // 0c. Extract Gowin DFF sync-reset / clock-enable controls and compute backward
    //     liveness so peeled muxes and dead registers are never bit-blasted.
    let dff_ctrls: Vec<Option<dff_opt::ExtractedDffCtrl>> = sv
        .states
        .iter()
        .enumerate()
        .map(|(si, _)| {
            let sid = svlang::netlist::StateId(si as u32);
            (opts.target.extended_dffs && !bsram_states.contains(&sid))
                .then(|| dff_opt::extract_dff_ctrl(sv, sid))
        })
        .collect();
    let (live_val, live_state) = dff_opt::compute_liveness(
        sv,
        elab,
        &bb_insts,
        &sym_to_val,
        &bsram_plans,
        &ram16_plans,
        &bsram_states,
        &dff_ctrls,
    );

    // 1. Pre-allocate top-level input port nets (and optional IBUF cells).
    let mut input_bits: Vec<Vec<Signal>> = Vec::with_capacity(sv.inputs.len());
    let mut inout_in_nets: FxHashMap<String, Vec<NetId>> = FxHashMap::default();
    for inp in &sv.inputs {
        let w = inp.width as usize;
        if let Some(base) = inp.name.strip_suffix(inout::IN_SUFFIX)
            && inout_bases.contains(base)
        {
            let mut fab_nets = Vec::with_capacity(w);
            let mut fab_sigs = Vec::with_capacity(w);
            for i in 0..w {
                let pname = if w == 1 {
                    format!("{base}$iobuf_o")
                } else {
                    format!("{base}[{i}]$iobuf_o")
                };
                let n = b.nl.add_net(pname);
                fab_nets.push(n);
                fab_sigs.push(Signal::Net(n));
            }
            inout_in_nets.insert(base.to_owned(), fab_nets);
            input_bits.push(fab_sigs);
            continue;
        }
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

    // 2. Pre-allocate Q nets for all live flip-flop states (validating sequential constraints).
    let mut state_q: Vec<Vec<Signal>> = Vec::with_capacity(sv.states.len());
    for (si, st) in sv.states.iter().enumerate() {
        if !live_state[si] {
            state_q.push(Vec::new());
            continue;
        }
        if st.latch_enable.is_some() {
            return Err(FrontendError::Unsupported(format!(
                "level-sensitive latch `{}` is not supported",
                st.name
            )));
        }
        if st.async_reset.is_some() && !opts.target.extended_dffs {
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
        if clk.edge != Edge::Posedge && !opts.target.extended_dffs {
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

    // 2b. Identify single-use linear `NetOp::Mux` chains (`Mux(c, t, Mux(...))`)
    //     so their root lowers as a decoded binary mux tree or balanced O(log N)
    //     priority-mux tree instead of an O(N)-deep linear chain.
    let mut val_uses = vec![0u32; sv.values.len()];
    let mut mark_root = |vid: ValueId| {
        if let Some(slot) = val_uses.get_mut(vid.0 as usize) {
            *slot = slot.saturating_add(2);
        }
    };
    for out in &sv.outputs {
        mark_root(out.value);
    }
    for (si, st) in sv.states.iter().enumerate() {
        if !live_state[si] || bsram_states.contains(&svlang::netlist::StateId(si as u32)) {
            continue;
        }
        if let Some(clk) = &st.clock {
            mark_root(clk.signal);
        }
        if let Some(arst) = &st.async_reset {
            mark_root(arst.signal);
            mark_root(arst.value);
        }
        if let Some(ctrl) = &dff_ctrls[si] {
            mark_root(ctrl.data);
            for &(ce, _) in &ctrl.ce_terms {
                mark_root(ce);
            }
            if let Some((sr, _, _)) = ctrl.sync_rst {
                mark_root(sr);
            }
        } else {
            mark_root(st.next);
        }
    }
    for plan in &bsram_plans {
        if let Some(wp) = plan.write {
            mark_root(wp.wr_clk);
            mark_root(wp.wr_en);
            mark_root(wp.wr_addr);
            mark_root(wp.wr_data);
        }
        for rp in &plan.reads {
            mark_root(rp.rd_clk);
            mark_root(rp.rd_addr);
            if let Some((en_vid, _)) = rp.rd_en {
                mark_root(en_vid);
            }
        }
    }
    for plan in &ram16_plans {
        mark_root(plan.write.wr_clk);
        mark_root(plan.write.wr_en);
        mark_root(plan.write.wr_addr);
        mark_root(plan.write.wr_data);
        for rp in &plan.reads {
            mark_root(rp.rd_addr);
        }
    }
    if let Some(design) = elab {
        for inst in &bb_insts {
            for &sym_id in &inst.ports {
                let sym = design.symbol(sym_id);
                if matches!(
                    sym.kind,
                    SymbolKind::Port {
                        dir: SvPortDir::Input,
                        ..
                    }
                ) && let Some(&vid) = sym_to_val.get(&sym_id)
                {
                    mark_root(vid);
                }
            }
        }
    }
    for (vi, v) in sv.values.iter().enumerate() {
        if !live_val[vi] {
            continue;
        }
        if let ValueKind::Op { op, args } = &v.kind {
            if args.len() == 2 && try_fold_affine_cmp(sv, op, args[0], args[1]).is_some() {
                continue;
            }
            if let Some((idx_vid, _, _)) = effective_shift_affine(sv, op, args) {
                for a in [args[0], idx_vid] {
                    if let Some(slot) = val_uses.get_mut(a.0 as usize) {
                        *slot = slot.saturating_add(1);
                    }
                }
            } else {
                for &a in args {
                    if let Some(slot) = val_uses.get_mut(a.0 as usize) {
                        *slot = slot.saturating_add(1);
                    }
                }
            }
        }
    }
    let mut absorbed_mux = vec![false; sv.values.len()];
    for (vi, v) in sv.values.iter().enumerate() {
        if !live_val[vi] {
            continue;
        }
        if let ValueKind::Op {
            op: NetOp::Mux,
            args,
        } = &v.kind
            && args.len() == 3
        {
            let f_idx = args[2].0 as usize;
            if live_val[f_idx]
                && val_uses[f_idx] == 1
                && matches!(sv.values[f_idx].kind, ValueKind::Op { op: NetOp::Mux, .. })
            {
                absorbed_mux[f_idx] = true;
            }
        }
    }

    // 3. Lower every live value node in topological order.
    let mut val_bits: Vec<Vec<Signal>> = Vec::with_capacity(sv.values.len());
    for (vi, v) in sv.values.iter().enumerate() {
        if !live_val[vi] || absorbed_mux[vi] {
            val_bits.push(Vec::new());
            continue;
        }
        let vid = ValueId(vi as u32);
        let bits = match &v.kind {
            ValueKind::Input(idx) => input_bits[*idx].clone(),
            ValueKind::Const(cval) => (0..v.width)
                .map(|i| match cval.bit_state(i) {
                    BitState::One => Signal::Const(ConstBit::One),
                    // 2-state FPGA synthesis lowers X/Z don't-care constants to 0.
                    BitState::Zero | BitState::X | BitState::Z => Signal::Const(ConstBit::Zero),
                })
                .collect(),
            ValueKind::StateOut(sid) => state_q[sid.0 as usize].clone(),
            ValueKind::Op {
                op: NetOp::Mux,
                args,
            } if args.len() == 3 && absorbed_mux[args[2].0 as usize] => {
                b.lower_mux_chain(sv, vid, &absorbed_mux, &val_bits)?
            }
            ValueKind::Op { op, args } => {
                if args.len() == 2
                    && let Some(const_res) = try_fold_affine_cmp(sv, op, args[0], args[1])
                {
                    vec![Signal::Const(if const_res {
                        ConstBit::One
                    } else {
                        ConstBit::Zero
                    })]
                } else if let Some((idx_vid, stride, offset)) = effective_shift_affine(sv, op, args)
                {
                    b.lower_affine_shift(
                        op,
                        &val_bits[args[0].0 as usize],
                        idx_vid,
                        &val_bits[idx_vid.0 as usize],
                        stride,
                        offset,
                        v.width as usize,
                    )?
                } else {
                    b.lower_op(op, args, v.width as usize, &val_bits)?
                }
            }
            ValueKind::MemRead { .. } => {
                if bsram_mem_reads.contains(&vid) {
                    vec![Signal::Const(ConstBit::Zero); v.width as usize]
                } else if let Some(bits) = ram16_read_bits.get(&vid) {
                    bits.clone()
                } else {
                    return Err(FrontendError::Unsupported(
                        "unblasted memory read is not supported".into(),
                    ));
                }
            }
            ValueKind::Sampled(_) => {
                return Err(FrontendError::Unsupported(
                    "SVA sampled-value expression is not synthesizable".into(),
                ));
            }
            ValueKind::Undriven(idx) => {
                if let Some(bb_nets) = bb_output_bits.get(&vid) {
                    bb_nets.clone()
                } else {
                    let u = &sv.undriven[*idx];
                    return Err(FrontendError::Unsupported(format!(
                        "undriven signal `{}`[{}:{}] ({:?})",
                        u.signal, u.hi, u.lo, u.free
                    )));
                }
            }
        };
        debug_assert_eq!(bits.len(), v.width as usize);
        val_bits.push(bits);
    }

    // 4. Emit DFF cells for every live sequential state (skipping states absorbed into BSRAMs).
    for (si, st) in sv.states.iter().enumerate() {
        if !live_state[si] || bsram_states.contains(&svlang::netlist::StateId(si as u32)) {
            continue;
        }
        let clk_spec = st.clock.expect("validated above");
        let clk_sig = val_bits[clk_spec.signal.0 as usize][0];
        if let Signal::Net(cn) = clk_sig {
            b.nl.nets[cn.0 as usize].is_clock = true;
        }
        let negedge = clk_spec.edge == Edge::Negedge;
        let ctrl = dff_ctrls[si].as_ref();
        let next_vid = ctrl.map_or(st.next, |c| c.data);
        let next_bits = &val_bits[next_vid.0 as usize];
        let q_bits = &state_q[si];

        let mut base_ce_sig: Option<Signal> = None;
        if let Some(c) = ctrl {
            for &(ce_vid, active_hi) in &c.ce_terms {
                let raw_ce = val_bits[ce_vid.0 as usize][0];
                let ce_hi = if active_hi { raw_ce } else { b.not1(raw_ce)? };
                base_ce_sig = match (base_ce_sig, ce_hi) {
                    (cur, Signal::Const(ConstBit::One)) => cur,
                    (_, Signal::Const(ConstBit::Zero)) => Some(Signal::Const(ConstBit::Zero)),
                    (Some(Signal::Const(ConstBit::Zero)), _) => Some(Signal::Const(ConstBit::Zero)),
                    (None, sig) => Some(sig),
                    (Some(prev), sig) => Some(b.and2(prev, sig)?),
                };
            }
        }
        let ce_sig_opt = match base_ce_sig {
            None | Some(Signal::Const(ConstBit::One)) => None,
            Some(other) => Some(Signal::Net(b.ensure_net(other)?)),
        };

        let async_rst = match st.async_reset {
            Some(ar) => {
                let raw_rst = val_bits[ar.signal.0 as usize][0];
                let rst_hi = if ar.active_high {
                    raw_rst
                } else {
                    b.not1(raw_rst)?
                };
                let rst_net = b.ensure_net(rst_hi)?;
                Some((Signal::Net(rst_net), ar.value))
            }
            None => None,
        };

        let sync_rst = match ctrl.and_then(|c| c.sync_rst.as_ref()) {
            Some((rst_vid, active_hi, cv)) => {
                let raw_rst = val_bits[rst_vid.0 as usize][0];
                let rst_hi = if *active_hi {
                    raw_rst
                } else {
                    b.not1(raw_rst)?
                };
                match rst_hi {
                    Signal::Const(ConstBit::Zero) => None,
                    other => Some((Signal::Net(b.ensure_net(other)?), cv)),
                }
            }
            None => None,
        };

        // Flatten single-use next-state mux trees into mutually exclusive
        // `(path_cond, leaf)` arms so nested hold branches become native CE
        // and sibling-hold selects are pruned from `D` conditions.
        let flat = if opts.target.extended_dffs {
            flatten_next_state_mux_tree(&mut b, sv, next_vid, q_bits, &val_bits, &val_uses)?
        } else {
            None
        };

        // Fallback per-bit Q-feedback mux pre-scan when `flat` did not apply.
        let mut peeled_bits: Vec<(Signal, Vec<(Signal, bool)>)> =
            Vec::with_capacity(st.width as usize);
        let mut chain_counts: FxHashMap<Vec<(Signal, bool)>, usize> = FxHashMap::default();
        if flat.is_none() && opts.target.extended_dffs {
            for i in 0..st.width as usize {
                let mut cur_d = next_bits[i];
                let q_sig = q_bits[i];
                let mut terms: Vec<(Signal, bool)> = Vec::new();
                for _ in 0..4 {
                    if let Some((nd, sel, active_hi)) = b.try_peel_lut_ce_raw(cur_d, q_sig) {
                        terms.push((sel, active_hi));
                        cur_d = nd;
                    } else {
                        break;
                    }
                }
                if !terms.is_empty() {
                    *chain_counts.entry(terms.clone()).or_insert(0) += 1;
                }
                peeled_bits.push((cur_d, terms));
            }
        }
        let mut ce_cache: FxHashMap<Vec<(Signal, bool)>, Option<Signal>> = FxHashMap::default();

        for i in 0..st.width as usize {
            let mut d_sig = next_bits[i];
            let q_sig = q_bits[i];
            let mut bit_ce_opt = ce_sig_opt;
            if let Some(fl) = &flat {
                d_sig = fl[i].0;
                bit_ce_opt = match (base_ce_sig, fl[i].1) {
                    (base, None) | (base, Some(Signal::Const(ConstBit::One))) => match base {
                        None | Some(Signal::Const(ConstBit::One)) => None,
                        Some(o) => Some(Signal::Net(b.ensure_net(o)?)),
                    },
                    (None, Some(c)) | (Some(Signal::Const(ConstBit::One)), Some(c)) => {
                        Some(Signal::Net(b.ensure_net(c)?))
                    }
                    (Some(base), Some(c)) => {
                        let a = b.and2(base, c)?;
                        Some(Signal::Net(b.ensure_net(a)?))
                    }
                };
            } else if opts.target.extended_dffs
                && let Some((peeled_d, terms)) = peeled_bits.get(i)
                && !terms.is_empty()
            {
                let shared = chain_counts.get(terms).copied().unwrap_or(0);
                // Without an existing CE, peeling always saves a feedback LUT.
                // With an existing CE, composing saves `shared - 1` LUTs when
                // >= 2 bits share the same lane enable chain.
                if ce_sig_opt.is_none() || shared >= 2 {
                    d_sig = *peeled_d;
                    bit_ce_opt = if let Some(&cached) = ce_cache.get(terms) {
                        cached
                    } else {
                        let mut acc = base_ce_sig;
                        for &(sel, active_hi) in terms {
                            let ce_hi = if active_hi { sel } else { b.not1(sel)? };
                            acc = match (acc, ce_hi) {
                                (cur, Signal::Const(ConstBit::One)) => cur,
                                (_, Signal::Const(ConstBit::Zero)) => {
                                    Some(Signal::Const(ConstBit::Zero))
                                }
                                (Some(Signal::Const(ConstBit::Zero)), _) => {
                                    Some(Signal::Const(ConstBit::Zero))
                                }
                                (None, sig) => Some(sig),
                                (Some(prev), sig) => Some(b.and2(prev, sig)?),
                            };
                        }
                        let resolved = match acc {
                            None | Some(Signal::Const(ConstBit::One)) => None,
                            Some(other) => Some(Signal::Net(b.ensure_net(other)?)),
                        };
                        ce_cache.insert(terms.clone(), resolved);
                        resolved
                    };
                }
            }
            let cell_name = if st.width == 1 {
                format!("{}$dff", st.name)
            } else {
                format!("{}_{i}$dff", st.name)
            };
            if let Some((rst_sig, val_id)) = async_rst {
                let rst_val = val_bits[val_id.0 as usize][i];
                let is_one = match rst_val {
                    Signal::Const(ConstBit::One) => true,
                    Signal::Const(ConstBit::Zero | ConstBit::X | ConstBit::Z) => false,
                    Signal::Net(_) => {
                        return Err(FrontendError::Unsupported(format!(
                            "non-constant asynchronous reset value on `{}`[{i}]",
                            st.name
                        )));
                    }
                };
                let (kind, rst_port) = match (negedge, is_one, bit_ce_opt.is_some()) {
                    (false, false, false) => ("DFFC", "CLEAR"),
                    (false, false, true) => ("DFFCE", "CLEAR"),
                    (false, true, false) => ("DFFP", "PRESET"),
                    (false, true, true) => ("DFFPE", "PRESET"),
                    (true, false, false) => ("DFFNC", "CLEAR"),
                    (true, false, true) => ("DFFNCE", "CLEAR"),
                    (true, true, false) => ("DFFNP", "PRESET"),
                    (true, true, true) => ("DFFNPE", "PRESET"),
                };
                let cid = b.nl.add_cell(&cell_name, kind);
                let d_net = b.ensure_net(d_sig)?;
                b.connect(cid, "CLK", PortDir::Input, clk_sig)?;
                b.connect(cid, "D", PortDir::Input, Signal::Net(d_net))?;
                b.connect(cid, rst_port, PortDir::Input, rst_sig)?;
                if let Some(ce_sig) = bit_ce_opt {
                    b.connect(cid, "CE", PortDir::Input, ce_sig)?;
                }
                b.connect(cid, "Q", PortDir::Output, q_sig)?;
            } else if let Some((rst_sig, cv)) = sync_rst {
                let is_one = cv.bit_state(i as u32) == BitState::One;
                let (kind, rst_port) = match (negedge, is_one, bit_ce_opt.is_some()) {
                    (false, false, false) => ("DFFR", "RESET"),
                    (false, false, true) => ("DFFRE", "RESET"),
                    (false, true, false) => ("DFFS", "SET"),
                    (false, true, true) => ("DFFSE", "SET"),
                    (true, false, false) => ("DFFNR", "RESET"),
                    (true, false, true) => ("DFFNRE", "RESET"),
                    (true, true, false) => ("DFFNS", "SET"),
                    (true, true, true) => ("DFFNSE", "SET"),
                };
                let cid = b.nl.add_cell(&cell_name, kind);
                let d_net = b.ensure_net(d_sig)?;
                b.connect(cid, "CLK", PortDir::Input, clk_sig)?;
                b.connect(cid, "D", PortDir::Input, Signal::Net(d_net))?;
                b.connect(cid, rst_port, PortDir::Input, rst_sig)?;
                if let Some(ce_sig) = bit_ce_opt {
                    b.connect(cid, "CE", PortDir::Input, ce_sig)?;
                }
                b.connect(cid, "Q", PortDir::Output, q_sig)?;
            } else if let Some(ce_sig) = bit_ce_opt {
                let kind = if negedge { "DFFNE" } else { "DFFE" };
                let cid = b.nl.add_cell(&cell_name, kind);
                let d_net = b.ensure_net(d_sig)?;
                b.connect(cid, "CLK", PortDir::Input, clk_sig)?;
                b.connect(cid, "D", PortDir::Input, Signal::Net(d_net))?;
                b.connect(cid, "CE", PortDir::Input, ce_sig)?;
                b.connect(cid, "Q", PortDir::Output, q_sig)?;
            } else if negedge {
                let cid = b.nl.add_cell(&cell_name, "DFFN");
                let d_net = b.ensure_net(d_sig)?;
                b.connect(cid, "CLK", PortDir::Input, clk_sig)?;
                b.connect(cid, "D", PortDir::Input, Signal::Net(d_net))?;
                b.connect(cid, "Q", PortDir::Output, q_sig)?;
            } else {
                b.emit_dff(&cell_name, clk_sig, d_sig, q_sig)?;
            }
        }
    }

    // 4b. Emit black-box primitive instances (e.g. `rPLL`, `BUFG`, `OSC*`, `GSR`).
    if let Some(design) = elab {
        for inst in bb_insts {
            let cid = b.nl.add_cell(inst.path.clone(), &inst.definition);
            for (pname, cval_opt) in &inst.params {
                if let Some(cv) = cval_opt {
                    b.nl.cells[cid.0 as usize]
                        .params
                        .insert(pname.clone(), format_sv_param(cv));
                }
            }
            for &sym_id in &inst.ports {
                let sym = design.symbol(sym_id);
                let SymbolKind::Port { dir, .. } = sym.kind else {
                    continue;
                };
                let Some(&vid) = sym_to_val.get(&sym_id) else {
                    continue;
                };
                let bits = &val_bits[vid.0 as usize];
                let w = bits.len();
                let pdir = match dir {
                    SvPortDir::Output => PortDir::Output,
                    SvPortDir::Inout => PortDir::Inout,
                    _ => PortDir::Input,
                };
                for (i, &sig) in bits.iter().enumerate() {
                    let port_name = if w == 1 {
                        sym.name.clone()
                    } else {
                        format!("{}[{i}]", sym.name)
                    };
                    b.connect(cid, &port_name, pdir, sig)?;
                }
            }
        }
    }

    // 4c. Emit inferred Gowin BSRAM (`SDPB` / `SDPX9B`) primitives (with optional width slicing & INIT_RAM_*).
    for plan in &bsram_plans {
        let mem = &sv.memories[plan.mem_id.0 as usize];
        let write_sigs = plan.write.map(|wp| {
            let wr_clk = val_bits[wp.wr_clk.0 as usize][0];
            if let Signal::Net(cn) = wr_clk {
                b.nl.nets[cn.0 as usize].is_clock = true;
            }
            (
                wr_clk,
                val_bits[wp.wr_en.0 as usize][0],
                &val_bits[wp.wr_addr.0 as usize],
                &val_bits[wp.wr_data.0 as usize],
            )
        });
        for (ri, rp) in plan.reads.iter().enumerate() {
            let rd_clk = val_bits[rp.rd_clk.0 as usize][0];
            if let Signal::Net(cn) = rd_clk {
                b.nl.nets[cn.0 as usize].is_clock = true;
            }
            let rd_en = match rp.rd_en {
                None => Signal::Const(ConstBit::One),
                Some((s, true)) => val_bits[s.0 as usize][0],
                Some((s, false)) => b.not1(val_bits[s.0 as usize][0])?,
            };
            let rd_addr = &val_bits[rp.rd_addr.0 as usize];
            let q_bits = &state_q[rp.state_id.0 as usize];

            for (si, slice) in plan.slices.iter().enumerate() {
                let cname = match (plan.reads.len() == 1, plan.slices.len() == 1) {
                    (true, true) => format!("{}$m{}$bsram", plan.mem_name, plan.mem_id.0),
                    (true, false) => format!("{}$m{}$bsram_s{si}", plan.mem_name, plan.mem_id.0),
                    (false, true) => format!("{}$m{}$bsram_{ri}", plan.mem_name, plan.mem_id.0),
                    (false, false) => {
                        format!("{}$m{}$bsram_{ri}_s{si}", plan.mem_name, plan.mem_id.0)
                    }
                };
                let cid = b.nl.add_cell(cname, slice.prim_kind);
                {
                    let params = &mut b.nl.cells[cid.0 as usize].params;
                    params.insert("BIT_WIDTH_0".into(), slice.bit_width.to_string());
                    params.insert("BIT_WIDTH_1".into(), slice.bit_width.to_string());
                    params.insert("READ_MODE".into(), "0".into());
                    params.insert("BLK_SEL_0".into(), "000".into());
                    params.insert("BLK_SEL_1".into(), "000".into());
                    params.insert("RESET_MODE".into(), "SYNC".into());
                    if plan.has_init {
                        let row_width: usize = if slice.prim_kind == "SDPX9B" {
                            288
                        } else {
                            256
                        };
                        let mut rows: std::collections::BTreeMap<usize, Vec<u8>> =
                            std::collections::BTreeMap::new();
                        let bw = slice.bit_width as usize;
                        for &(word_idx, ref cval) in &mem.init {
                            let base_bit = (word_idx as usize) * bw;
                            for local_bit in 0..(slice.bit_hi - slice.bit_lo) {
                                let src_bit = slice.bit_lo + local_bit;
                                if src_bit < cval.w && cval.bit_state(src_bit) == BitState::One {
                                    let bit_pos = base_bit + local_bit as usize;
                                    let row_idx = bit_pos / row_width;
                                    let col_idx = bit_pos % row_width;
                                    if row_idx < 64 {
                                        let row = rows
                                            .entry(row_idx)
                                            .or_insert_with(|| vec![b'0'; row_width]);
                                        row[row_width - 1 - col_idx] = b'1';
                                    }
                                }
                            }
                        }
                        // Always emit `INIT_RAM_00` when any row is non-zero (Apycula
                        // gates all BSRAM init processing on the presence of `INIT_RAM_00`).
                        if !rows.is_empty() {
                            rows.entry(0).or_insert_with(|| vec![b'0'; row_width]);
                        }
                        for (row_idx, bits) in rows {
                            let s = String::from_utf8(bits).unwrap_or_default();
                            params.insert(format!("INIT_RAM_{row_idx:02X}"), s);
                        }
                    }
                }

                // Port A (write; tied disabled for read-only ROMs)
                let (wr_clk, wr_en, wr_addr_opt, wr_data_opt) = match write_sigs {
                    Some((c, e, a, d)) => (c, e, Some(a), Some(d)),
                    None => (rd_clk, Signal::Const(ConstBit::Zero), None, None),
                };
                b.connect(cid, "CLKA", PortDir::Input, wr_clk)?;
                b.connect(cid, "CEA", PortDir::Input, wr_en)?;
                b.connect(cid, "RESETA", PortDir::Input, Signal::Const(ConstBit::Zero))?;
                for k in 0..3 {
                    b.connect(
                        cid,
                        &format!("BLKSELA[{k}]"),
                        PortDir::Input,
                        Signal::Const(ConstBit::Zero),
                    )?;
                }
                for bit_idx in 0..14u32 {
                    let sig = if (slice.bit_width == 16 || slice.bit_width == 18) && bit_idx < 2
                        || (slice.bit_width == 32 || slice.bit_width == 36) && bit_idx < 4
                    {
                        Signal::Const(ConstBit::One)
                    } else if let Some(wr_addr) = wr_addr_opt
                        && bit_idx >= slice.addr_shift
                        && ((bit_idx - slice.addr_shift) as usize) < wr_addr.len()
                    {
                        wr_addr[(bit_idx - slice.addr_shift) as usize]
                    } else {
                        Signal::Const(ConstBit::Zero)
                    };
                    b.connect(cid, &format!("ADA[{bit_idx}]"), PortDir::Input, sig)?;
                }
                for i in 0..slice.bit_width as usize {
                    let word_bit = slice.bit_lo as usize + i;
                    let sig = if word_bit < slice.bit_hi as usize {
                        wr_data_opt
                            .and_then(|wd| wd.get(word_bit).copied())
                            .unwrap_or(Signal::Const(ConstBit::Zero))
                    } else {
                        Signal::Const(ConstBit::Zero)
                    };
                    b.connect(cid, &format!("DI[{i}]"), PortDir::Input, sig)?;
                }

                // Port B (read)
                b.connect(cid, "CLKB", PortDir::Input, rd_clk)?;
                b.connect(cid, "CEB", PortDir::Input, rd_en)?;
                b.connect(cid, "RESETB", PortDir::Input, Signal::Const(ConstBit::Zero))?;
                b.connect(cid, "OCE", PortDir::Input, Signal::Const(ConstBit::One))?;
                for k in 0..3 {
                    b.connect(
                        cid,
                        &format!("BLKSELB[{k}]"),
                        PortDir::Input,
                        Signal::Const(ConstBit::Zero),
                    )?;
                }
                for bit_idx in 0..14u32 {
                    let sig = if bit_idx >= slice.addr_shift
                        && ((bit_idx - slice.addr_shift) as usize) < rd_addr.len()
                    {
                        rd_addr[(bit_idx - slice.addr_shift) as usize]
                    } else {
                        Signal::Const(ConstBit::Zero)
                    };
                    b.connect(cid, &format!("ADB[{bit_idx}]"), PortDir::Input, sig)?;
                }
                for i in 0..(slice.bit_hi - slice.bit_lo) as usize {
                    if let Some(&q_sig) = q_bits.get(slice.bit_lo as usize + i) {
                        b.connect(cid, &format!("DO[{i}]"), PortDir::Output, q_sig)?;
                    }
                }
            }
        }
    }

    // 4d. Emit inferred Gowin `RAM16SDP4` distributed SSRAM primitives (with optional INIT_0..3).
    for plan in &ram16_plans {
        let mem = &sv.memories[plan.mem_id.0 as usize];
        let wr_clk = val_bits[plan.write.wr_clk.0 as usize][0];
        if let Signal::Net(cn) = wr_clk {
            b.nl.nets[cn.0 as usize].is_clock = true;
        }
        let wr_en = val_bits[plan.write.wr_en.0 as usize][0];
        let wr_addr = &val_bits[plan.write.wr_addr.0 as usize];
        let wr_data = &val_bits[plan.write.wr_data.0 as usize];
        let num_slices = plan.width.div_ceil(4) as usize;

        for (ri, rp) in plan.reads.iter().enumerate() {
            let rd_addr = &val_bits[rp.rd_addr.0 as usize];
            let do_bits = &ram16_read_bits[&rp.mem_read_vid];

            for si in 0..num_slices {
                let bit_lo = (si * 4) as u32;
                let bit_hi = ((si + 1) * 4).min(plan.width as usize) as u32;
                let cname = match (plan.reads.len() == 1, num_slices == 1) {
                    (true, true) => format!("{}$m{}$ram16", plan.mem_name, plan.mem_id.0),
                    (true, false) => format!("{}$m{}$ram16_s{si}", plan.mem_name, plan.mem_id.0),
                    (false, true) => format!("{}$m{}$ram16_r{ri}", plan.mem_name, plan.mem_id.0),
                    (false, false) => {
                        format!("{}$m{}$ram16_r{ri}_s{si}", plan.mem_name, plan.mem_id.0)
                    }
                };
                let cid = b.nl.add_cell(cname, "RAM16SDP4");
                {
                    let params = &mut b.nl.cells[cid.0 as usize].params;
                    let mut init_rows = [[b'0'; 16]; 4];
                    if plan.has_init {
                        for &(word_idx, ref cval) in &mem.init {
                            if word_idx >= 16 {
                                continue;
                            }
                            for local_bit in 0..(bit_hi - bit_lo) {
                                let src_bit = bit_lo + local_bit;
                                if src_bit < cval.w && cval.bit_state(src_bit) == BitState::One {
                                    // `gowin_pack` reads `INIT_{i}` MSB-first (`init[::-1]`),
                                    // so address `word_idx` sits at index `15 - word_idx`.
                                    init_rows[local_bit as usize][15 - word_idx as usize] = b'1';
                                }
                            }
                        }
                    }
                    for (i, row) in init_rows.iter().enumerate() {
                        params.insert(
                            format!("INIT_{i}"),
                            String::from_utf8(row.to_vec()).unwrap_or_default(),
                        );
                    }
                }
                b.connect(cid, "CLK", PortDir::Input, wr_clk)?;
                b.connect(cid, "WRE", PortDir::Input, wr_en)?;
                for k in 0..4usize {
                    let wa = wr_addr
                        .get(k)
                        .copied()
                        .unwrap_or(Signal::Const(ConstBit::Zero));
                    let ra = rd_addr
                        .get(k)
                        .copied()
                        .unwrap_or(Signal::Const(ConstBit::Zero));
                    b.connect(cid, &format!("WAD[{k}]"), PortDir::Input, wa)?;
                    b.connect(cid, &format!("RAD[{k}]"), PortDir::Input, ra)?;
                }
                for k in 0..4usize {
                    let word_bit = bit_lo as usize + k;
                    let di = if word_bit < bit_hi as usize {
                        wr_data
                            .get(word_bit)
                            .copied()
                            .unwrap_or(Signal::Const(ConstBit::Zero))
                    } else {
                        Signal::Const(ConstBit::Zero)
                    };
                    b.connect(cid, &format!("DI[{k}]"), PortDir::Input, di)?;
                    if let Some(&do_sig) = do_bits.get(word_bit) {
                        b.connect(cid, &format!("DO[{k}]"), PortDir::Output, do_sig)?;
                    }
                }
            }
        }
    }

    // 5. Connect top-level output ports (and optional OBUF cells) + stitch `inout` IOBUFs.
    let mut inout_out_sigs: FxHashMap<String, Vec<Signal>> = FxHashMap::default();
    let mut inout_oe_sigs: FxHashMap<String, Vec<Signal>> = FxHashMap::default();
    for out in &sv.outputs {
        if let Some(base) = out.name.strip_suffix(inout::OUT_SUFFIX)
            && inout_bases.contains(base)
        {
            inout_out_sigs.insert(base.to_owned(), val_bits[out.value.0 as usize].clone());
            continue;
        }
        if let Some(base) = out.name.strip_suffix(inout::OE_SUFFIX)
            && inout_bases.contains(base)
        {
            inout_oe_sigs.insert(base.to_owned(), val_bits[out.value.0 as usize].clone());
            continue;
        }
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

    let mut sorted_inouts: Vec<String> = inout_bases.into_iter().collect();
    sorted_inouts.sort();
    for base in sorted_inouts {
        let in_nets = &inout_in_nets[&base];
        let out_sigs = &inout_out_sigs[&base];
        let oe_sigs = &inout_oe_sigs[&base];
        let w = in_nets.len();
        let iobuf_kind = opts.iobuf_kind.as_deref().unwrap_or("IOBUF");
        let mut pad_bits = Vec::with_capacity(w);
        for i in 0..w {
            let pname = if w == 1 {
                base.clone()
            } else {
                format!("{base}[{i}]")
            };
            let pad_net = b.nl.add_net(pname.clone());
            let cid = b.nl.add_cell(format!("{pname}$iobuf_cell"), iobuf_kind);
            let i_net = b.ensure_net(out_sigs[i])?;
            let oen_sig = b.not1(oe_sigs[i])?;
            let oen_net = b.ensure_net(oen_sig)?;
            b.connect(cid, "I", PortDir::Input, Signal::Net(i_net))?;
            b.connect(cid, "OEN", PortDir::Input, Signal::Net(oen_net))?;
            b.connect(cid, "O", PortDir::Output, Signal::Net(in_nets[i]))?;
            b.connect(cid, "IO", PortDir::Inout, Signal::Net(pad_net))?;
            pad_bits.push(Signal::Net(pad_net));
        }
        b.nl.top_ports.push(TopPort {
            name: base,
            dir: PortDir::Inout,
            bits: pad_bits,
        });
    }

    if let Some((ref ibuf_kind, ref obuf_kind)) = opts.io_buffers
        && !opts.explicit_io_pad_ports.is_empty()
    {
        unwrap_explicit_io_wrappers(&mut b.nl, ibuf_kind, obuf_kind, &opts.explicit_io_pad_ports);
    }

    Ok(dff_opt::sweep_dead_cells(&b.nl))
}

/// Bypass and disconnect redundant frontend-inserted `IBUF`/`OBUF` wrappers on top-level
/// pad ports that connect exclusively to an explicit vendor IO primitive (e.g. `TLVDS_OBUF`).
/// `sweep_dead_cells` subsequently removes the disconnected wrapper cells.
fn unwrap_explicit_io_wrappers(
    nl: &mut Netlist,
    ibuf_kind: &str,
    obuf_kind: &str,
    explicit_io_pad_ports: &[(String, String, bool)],
) {
    let mut top_port_nets: FxHashSet<NetId> = FxHashSet::default();
    for tp in &nl.top_ports {
        for sig in &tp.bits {
            if let Signal::Net(nid) = *sig {
                top_port_nets.insert(nid);
            }
        }
    }
    let mut by_kind: FxHashMap<&str, Vec<(&str, bool)>> = FxHashMap::default();
    for (kind, port, is_input) in explicit_io_pad_ports {
        by_kind
            .entry(kind.as_str())
            .or_default()
            .push((port.as_str(), *is_input));
    }

    let mut rewires: Vec<(siloom_ir::CellId, String, siloom_ir::CellId, NetId, bool)> = Vec::new();
    for ci in 0..nl.cells.len() {
        let cid = siloom_ir::CellId(ci as u32);
        let kind = nl.interner.resolve(nl.cells[ci].kind);
        let Some(pad_specs) = by_kind.get(kind) else {
            continue;
        };
        for &(port_name, is_input) in pad_specs {
            let cur_net = nl.cells[ci]
                .ports
                .iter()
                .find(|p| nl.interner.resolve(p.port) == port_name)
                .and_then(|p| match p.signal {
                    Signal::Net(n) => Some(n),
                    _ => None,
                });
            let Some(cur_net) = cur_net else {
                continue;
            };
            if top_port_nets.contains(&cur_net) {
                continue;
            }
            if is_input {
                let Some(drv) = nl.nets[cur_net.0 as usize].driver.as_ref() else {
                    continue;
                };
                if nl.nets[cur_net.0 as usize].users.len() != 1 {
                    continue;
                }
                let w_cid = drv.cell;
                if nl.interner.resolve(nl.cells[w_cid.0 as usize].kind) != ibuf_kind
                    || nl.interner.resolve(drv.port) != "O"
                {
                    continue;
                }
                let pad_net = nl.cells[w_cid.0 as usize]
                    .ports
                    .iter()
                    .find(|p| nl.interner.resolve(p.port) == "I")
                    .and_then(|p| match p.signal {
                        Signal::Net(n) => Some(n),
                        _ => None,
                    });
                if let Some(pad_net) = pad_net
                    && top_port_nets.contains(&pad_net)
                    && nl.nets[pad_net.0 as usize].driver.is_none()
                    && nl.nets[pad_net.0 as usize].users.len() == 1
                {
                    rewires.push((cid, port_name.to_owned(), w_cid, pad_net, true));
                }
            } else {
                let users = &nl.nets[cur_net.0 as usize].users;
                if users.len() != 1 {
                    continue;
                }
                let w_cid = users[0].cell;
                if nl.interner.resolve(nl.cells[w_cid.0 as usize].kind) != obuf_kind
                    || nl.interner.resolve(users[0].port) != "I"
                {
                    continue;
                }
                let pad_net = nl.cells[w_cid.0 as usize]
                    .ports
                    .iter()
                    .find(|p| nl.interner.resolve(p.port) == "O")
                    .and_then(|p| match p.signal {
                        Signal::Net(n) => Some(n),
                        _ => None,
                    });
                if let Some(pad_net) = pad_net
                    && top_port_nets.contains(&pad_net)
                    && nl.nets[pad_net.0 as usize].users.is_empty()
                    && nl.nets[pad_net.0 as usize]
                        .driver
                        .as_ref()
                        .is_some_and(|d| d.cell == w_cid)
                {
                    rewires.push((cid, port_name.to_owned(), w_cid, pad_net, false));
                }
            }
        }
    }

    if rewires.is_empty() {
        return;
    }
    let mut removed_wrappers: FxHashSet<siloom_ir::CellId> = FxHashSet::default();
    for (cid, port_name, w_cid, pad_net, is_input) in rewires {
        removed_wrappers.insert(w_cid);
        let p_sym = nl.interner.intern(&port_name);
        let old_net = nl.cells[cid.0 as usize]
            .ports
            .iter()
            .find(|p| p.port == p_sym)
            .and_then(|p| match p.signal {
                Signal::Net(n) => Some(n),
                _ => None,
            });
        if let Some(old_net) = old_net {
            let net = &mut nl.nets[old_net.0 as usize];
            if net
                .driver
                .as_ref()
                .is_some_and(|d| d.cell == cid || d.cell == w_cid)
            {
                net.driver = None;
            }
            net.users.retain(|u| u.cell != cid && u.cell != w_cid);
        }
        nl.cells[w_cid.0 as usize].ports.clear();
        for p in &mut nl.cells[cid.0 as usize].ports {
            if p.port == p_sym {
                p.signal = Signal::Net(pad_net);
            }
        }
        if is_input {
            nl.nets[pad_net.0 as usize].users.clear();
            nl.nets[pad_net.0 as usize].users.push(siloom_ir::PinRef {
                cell: cid,
                port: p_sym,
            });
        } else {
            nl.nets[pad_net.0 as usize].driver = Some(siloom_ir::PinRef {
                cell: cid,
                port: p_sym,
            });
        }
    }

    // Compact out the bypassed wrapper cells and renumber remaining cell references.
    let old_cells = std::mem::take(&mut nl.cells);
    let mut remap: Vec<Option<siloom_ir::CellId>> = vec![None; old_cells.len()];
    for mut c in old_cells {
        if removed_wrappers.contains(&c.id) {
            continue;
        }
        let new_id = siloom_ir::CellId(nl.cells.len() as u32);
        remap[c.id.0 as usize] = Some(new_id);
        c.id = new_id;
        nl.cells.push(c);
    }
    for net in &mut nl.nets {
        net.driver = net.driver.take().and_then(|mut d| {
            d.cell = remap[d.cell.0 as usize]?;
            Some(d)
        });
        net.users.retain_mut(|u| match remap[u.cell.0 as usize] {
            Some(nc) => {
                u.cell = nc;
                true
            }
            None => false,
        });
    }
}

type FlattenedBitDff = (Signal, Option<Signal>);
type AluMemoKey = (Vec<Signal>, Vec<Signal>, Signal, String);
type AluMemoVal = (Vec<Signal>, Signal);

/// Flatten a single-use next-state `NetOp::Mux` tree into mutually exclusive
/// `(path_cond, leaf)` arms. Per bit `i`, leaves equal to `q_bits[i]` become
/// hold regions folded into native `CE`, and selects whose entire sibling
/// subtree holds the full state are pruned from `D` path conditions (never `CE`).
fn flatten_next_state_mux_tree(
    b: &mut Blaster<'_>,
    sv: &SvNetlist,
    next_vid: ValueId,
    q_bits: &[Signal],
    val_bits: &[Vec<Signal>],
    val_uses: &[u32],
) -> Result<Option<Vec<FlattenedBitDff>>, FrontendError> {
    const MAX_FLAT_LEAVES: usize = 4096;
    const MAX_FLAT_DEPTH: usize = 64;
    const MAX_FLAT_PATH_LITERALS: usize = 16_384;
    const MAX_ALL_HOLD_STEPS: usize = 256;

    let w = q_bits.len();
    let shared_root = val_uses[next_vid.0 as usize] > 1;
    let all_hold = |root: ValueId| -> bool {
        let mut stack = vec![root];
        let mut steps = 0usize;
        while let Some(vid) = stack.pop() {
            steps += 1;
            if steps > MAX_ALL_HOLD_STEPS {
                return false;
            }
            let v = &sv.values[vid.0 as usize];
            if let ValueKind::Op {
                op: NetOp::Mux,
                args,
            } = &v.kind
                && args.len() == 3
                && val_uses[vid.0 as usize] == 1
                && !val_bits[args[0].0 as usize].is_empty()
            {
                stack.push(args[1]);
                stack.push(args[2]);
            } else if val_bits[vid.0 as usize].as_slice() != q_bits {
                return false;
            }
        }
        true
    };

    // Collect leaf paths before emitting any LUTs so we can bail cleanly on
    // hold-free mux trees (avoiding shared-root duplication) or depth/work caps.
    type PathLits = Vec<(Signal, bool)>;
    let mut raw_leaves: Vec<(ValueId, PathLits, PathLits)> = Vec::new();
    let mut stack: Vec<(ValueId, PathLits, PathLits, bool)> =
        vec![(next_vid, Vec::new(), Vec::new(), true)];
    let mut total_literals = 0usize;

    while let Some((vid, path, dpath, is_root)) = stack.pop() {
        if raw_leaves.len() + stack.len() > MAX_FLAT_LEAVES {
            return Ok(None);
        }
        let v = &sv.values[vid.0 as usize];
        if let ValueKind::Op {
            op: NetOp::Mux,
            args,
        } = &v.kind
            && args.len() == 3
            && (is_root || val_uses[vid.0 as usize] == 1)
            && !val_bits[args[0].0 as usize].is_empty()
        {
            let sb = val_bits[args[0].0 as usize][0];
            match sb {
                Signal::Const(ConstBit::One) => stack.push((args[1], path, dpath, false)),
                Signal::Const(_) => stack.push((args[2], path, dpath, false)),
                _ => {
                    if path.len() >= MAX_FLAT_DEPTH {
                        return Ok(None);
                    }
                    let t_hold = all_hold(args[1]);
                    let f_hold = all_hold(args[2]);
                    let mut pf = path.clone();
                    pf.push((sb, false));
                    let mut pt = path;
                    pt.push((sb, true));
                    let mut df = dpath.clone();
                    if !t_hold {
                        df.push((sb, false));
                    }
                    let mut dt = dpath;
                    if !f_hold {
                        dt.push((sb, true));
                    }
                    stack.push((args[2], pf, df, false));
                    stack.push((args[1], pt, dt, false));
                }
            }
        } else {
            if val_bits[vid.0 as usize].len() != w {
                return Ok(None);
            }
            total_literals += path.len() + dpath.len();
            if total_literals > MAX_FLAT_PATH_LITERALS {
                return Ok(None);
            }
            raw_leaves.push((vid, path, dpath));
        }
    }

    if raw_leaves.len() < 2 {
        return Ok(None);
    }
    let has_any_hold = raw_leaves.iter().any(|(lv, _, _)| {
        val_bits[lv.0 as usize]
            .iter()
            .zip(q_bits)
            .any(|(&s, &q)| s == q)
    });
    if shared_root && !has_any_hold {
        return Ok(None);
    }

    let mut leaves: Vec<(ValueId, Signal)> = Vec::with_capacity(raw_leaves.len());
    let mut dconds: Vec<Signal> = Vec::with_capacity(raw_leaves.len());
    let resolve_path =
        |b: &mut Blaster<'_>, lits: &[(Signal, bool)]| -> Result<Signal, FrontendError> {
            let mut sigs = Vec::with_capacity(lits.len());
            for &(s, pos) in lits {
                sigs.push(if pos { s } else { b.not1(s)? });
            }
            b.red_and(&sigs)
        };
    for (vid, path, dpath) in &raw_leaves {
        let cond = resolve_path(b, path)?;
        if cond != Signal::Const(ConstBit::Zero) {
            leaves.push((*vid, cond));
            dconds.push(resolve_path(b, dpath)?);
        }
    }
    if leaves.len() < 2 {
        return Ok(None);
    }

    let mut ce_or_memo: FxHashMap<Vec<usize>, Signal> = FxHashMap::default();
    let mut d_or_memo: FxHashMap<Vec<usize>, Signal> = FxHashMap::default();
    let mut res = Vec::with_capacity(w);
    for (i, &q) in q_bits.iter().enumerate() {
        let mut hold: Vec<usize> = Vec::new();
        let mut taken: Vec<usize> = Vec::new();
        let mut groups: Vec<(Signal, Vec<usize>)> = Vec::new();
        let mut group_idx: FxHashMap<Signal, usize> = FxHashMap::default();
        for (li, &(lv, _)) in leaves.iter().enumerate() {
            let sig = val_bits[lv.0 as usize][i];
            if sig == q {
                hold.push(li);
                continue;
            }
            taken.push(li);
            if let Some(&gi) = group_idx.get(&sig) {
                groups[gi].1.push(li);
            } else {
                group_idx.insert(sig, groups.len());
                groups.push((sig, vec![li]));
            }
        }
        if hold.is_empty() && shared_root && val_bits[next_vid.0 as usize].len() == w {
            res.push((val_bits[next_vid.0 as usize][i], None));
            continue;
        }
        let mut or_ce = |b: &mut Blaster<'_>, idxs: &Vec<usize>| -> Result<Signal, FrontendError> {
            if let Some(&s) = ce_or_memo.get(idxs) {
                return Ok(s);
            }
            let conds: Vec<Signal> = idxs.iter().map(|&k| leaves[k].1).collect();
            let s = b.red_or(&conds)?;
            ce_or_memo.insert(idxs.clone(), s);
            Ok(s)
        };
        let ce = if hold.is_empty() {
            None
        } else if taken.is_empty() {
            Some(Signal::Const(ConstBit::Zero))
        } else if hold.len() < taken.len() {
            let h = or_ce(b, &hold)?;
            Some(b.not1(h)?)
        } else {
            Some(or_ce(b, &taken)?)
        };
        let d = if groups.is_empty() {
            q
        } else if groups.len() == 1 {
            groups[0].0
        } else {
            let mut terms = Vec::with_capacity(groups.len());
            for (sig, idxs) in &groups {
                if *sig == Signal::Const(ConstBit::Zero) {
                    continue;
                }
                let c = if let Some(&s) = d_or_memo.get(idxs) {
                    s
                } else {
                    let dc: Vec<Signal> = idxs.iter().map(|&k| dconds[k]).collect();
                    let s = b.red_or(&dc)?;
                    d_or_memo.insert(idxs.clone(), s);
                    s
                };
                terms.push(b.and2(c, *sig)?);
            }
            b.red_or(&terms)?
        };
        res.push((d, ce));
    }
    Ok(Some(res))
}

struct Blaster<'a> {
    nl: Netlist,
    lib: &'a TechLibrary,
    next_id: u32,
    alu_carry_chains: bool,
    rem_mult9x9: usize,
    rem_mult18x18: usize,
    shared_dsp_macros: bool,
    onehot_cache: FxHashMap<ValueId, Vec<Signal>>,
    lut_memo: FxHashMap<(Vec<Signal>, u16), NetId>,
    alu_memo: FxHashMap<AluMemoKey, AluMemoVal>,
}

impl<'a> Blaster<'a> {
    fn new(
        top: &str,
        lib: &'a TechLibrary,
        alu_carry_chains: bool,
        max_dsp_mult9x9: usize,
        max_dsp_mult18x18: usize,
    ) -> Result<Self, FrontendError> {
        if lib.luts.is_empty() || lib.flops.is_empty() {
            return Err(FrontendError::Unsupported(
                "TechLibrary must define at least one LUT and one flip-flop".into(),
            ));
        }
        // On GW1N/GW2A, each DSP macro holds either 1 MULT18X18 or 2 MULT9X9s.
        let shared_dsp_macros = max_dsp_mult18x18 > 0
            && max_dsp_mult18x18 < usize::MAX
            && max_dsp_mult9x9 == max_dsp_mult18x18.saturating_mul(2);
        Ok(Self {
            nl: Netlist::new(top),
            lib,
            next_id: 0,
            alu_carry_chains,
            rem_mult9x9: max_dsp_mult9x9,
            rem_mult18x18: max_dsp_mult18x18,
            shared_dsp_macros,
            onehot_cache: FxHashMap::default(),
            lut_memo: FxHashMap::default(),
            alu_memo: FxHashMap::default(),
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

    /// Read-only inspection: if `d_sig` is driven by a 2:1 mux LUT (`sel ? t : f`,
    /// truth table `0xCA`) feeding back `q_sig`, return `Some((data, sel, active_high))`
    /// without mutating the netlist.
    fn try_peel_lut_ce_raw(&self, d_sig: Signal, q_sig: Signal) -> Option<(Signal, Signal, bool)> {
        let Signal::Net(d_net) = d_sig else {
            return None;
        };
        let drv = self.nl.nets[d_net.0 as usize].driver.as_ref()?;
        let cell = &self.nl.cells[drv.cell.0 as usize];
        let kind = self.nl.interner.resolve(cell.kind);
        let init = cell.params.get("INIT").map(String::as_str);
        let is_mux2 = matches!(
            (kind, init),
            ("LUT3", Some("11001010")) | ("LUT4", Some("1100101011001010"))
        );
        if !is_mux2 {
            return None;
        }
        let port_of = |name: &str| -> Option<Signal> {
            cell.ports
                .iter()
                .find(|p| p.dir == PortDir::Input && self.nl.interner.resolve(p.port) == name)
                .map(|p| p.signal)
        };
        let (i0, i1, i2) = (port_of("I0")?, port_of("I1")?, port_of("I2")?);
        if i0 == q_sig && i1 != q_sig {
            Some((i1, i2, true))
        } else if i1 == q_sig && i0 != q_sig {
            Some((i0, i2, false))
        } else {
            None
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
        let kind = format!(
            "{}{}",
            ff.kind_prefix,
            ff.suffixes.first().copied().unwrap_or("")
        );
        let cid = self.nl.add_cell(name, &kind);
        let d_net = self.ensure_net(d)?;
        self.connect(cid, ff.clk_port, PortDir::Input, clk)?;
        self.connect(cid, "D", PortDir::Input, Signal::Net(d_net))?;
        self.connect(cid, "Q", PortDir::Output, q)?;
        Ok(())
    }

    /// Emit a LUT cell from `self.lib` implementing truth table `tt` (LSB-first in `inputs`).
    fn emit_lut(&mut self, inputs: &[Signal], tt: u16) -> Result<NetId, FrontendError> {
        let memo_key = (inputs.to_vec(), tt);
        if let Some(&cached) = self.lut_memo.get(&memo_key) {
            return Ok(cached);
        }
        let k = inputs.len();
        let primary_family = self.lib.luts[0].family;
        let spec = self
            .lib
            .luts
            .iter()
            .filter(|s| s.family == primary_family && s.arity >= k)
            .min_by_key(|s| s.arity)
            .or_else(|| {
                self.lib
                    .luts
                    .iter()
                    .filter(|s| s.arity >= k)
                    .min_by_key(|s| s.arity)
            })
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
        self.lut_memo.insert(memo_key, out_net);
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
            (Signal::Const(ConstBit::Zero), x) | (x, Signal::Const(ConstBit::Zero)) => self.not1(x),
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
    fn alu_carry_chain(
        &mut self,
        a: &[Signal],
        b: &[Signal],
        mut carry: Signal,
        alu_mode: &str,
    ) -> Result<(Vec<Signal>, Signal), FrontendError> {
        let memo_key = (a.to_vec(), b.to_vec(), carry, alu_mode.to_owned());
        if let Some(hit) = self.alu_memo.get(&memo_key) {
            return Ok(hit.clone());
        }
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
        self.alu_memo.insert(memo_key, (out.clone(), carry));
        Ok((out, carry))
    }

    fn is_two_state_const(bits: &[Signal]) -> bool {
        bits.iter()
            .all(|s| matches!(s, Signal::Const(ConstBit::Zero | ConstBit::One)))
    }

    /// Balanced unsigned `a < b` via associative `(eq, lt)` predicate pairs.
    /// Constant operand bits fold away naturally, avoiding long carry chains.
    fn cmp_tree_lt(&mut self, a: &[Signal], b: &[Signal]) -> Result<Signal, FrontendError> {
        if a.is_empty() {
            return Ok(Signal::Const(ConstBit::Zero));
        }
        let mut layer: Vec<(Signal, Signal)> = Vec::with_capacity(a.len());
        for (&ab, &bb) in a.iter().zip(b.iter()) {
            let eq = self.xnor2(ab, bb)?;
            let na = self.not1(ab)?;
            let lt = self.and2(na, bb)?;
            layer.push((eq, lt));
        }
        while layer.len() > 1 {
            let mut next = Vec::with_capacity(layer.len().div_ceil(2));
            let mut it = layer.into_iter();
            while let Some(lo) = it.next() {
                if let Some(hi) = it.next() {
                    let eq = self.and2(hi.0, lo.0)?;
                    let t = self.and2(hi.0, lo.1)?;
                    let lt = self.or2(hi.1, t)?;
                    next.push((eq, lt));
                } else {
                    next.push(lo);
                }
            }
            layer = next;
        }
        Ok(layer[0].1)
    }

    fn all_zero(bits: &[Signal]) -> bool {
        bits.iter()
            .all(|s| matches!(s, Signal::Const(ConstBit::Zero)))
    }

    fn active_hi(a: &[Signal], b: &[Signal]) -> usize {
        let mut hi = a.len();
        while hi > 0
            && matches!(a[hi - 1], Signal::Const(ConstBit::Zero))
            && matches!(b[hi - 1], Signal::Const(ConstBit::Zero))
        {
            hi -= 1;
        }
        hi
    }

    fn use_alu_for(&self, a: &[Signal], b: &[Signal]) -> bool {
        if !self.alu_carry_chains || !(5..=48).contains(&a.len()) {
            return false;
        }
        let non_const = a
            .iter()
            .zip(b.iter())
            .filter(|(ab, bb)| !matches!(ab, Signal::Const(_)) || !matches!(bb, Signal::Const(_)))
            .count();
        non_const >= 5
    }

    fn ripple_add(
        &mut self,
        a: &[Signal],
        b: &[Signal],
        mut carry: Signal,
    ) -> Result<(Vec<Signal>, Signal), FrontendError> {
        let n = a.len();
        // Constant-fold immediately when all operand bits and carry-in are constant
        // so downstream ops (especially shifts and muxes) never emit hardware on constants.
        if let Some(mut c) = match carry {
            Signal::Const(ConstBit::Zero) => Some(0u8),
            Signal::Const(ConstBit::One) => Some(1u8),
            _ => None,
        } && a
            .iter()
            .all(|s| matches!(s, Signal::Const(ConstBit::Zero | ConstBit::One)))
            && b.iter()
                .all(|s| matches!(s, Signal::Const(ConstBit::Zero | ConstBit::One)))
        {
            let mut out = Vec::with_capacity(n);
            for (&ab, &bb) in a.iter().zip(b.iter()) {
                let av = u8::from(matches!(ab, Signal::Const(ConstBit::One)));
                let bv = u8::from(matches!(bb, Signal::Const(ConstBit::One)));
                let sum = av + bv + c;
                out.push(Signal::Const(if (sum & 1) != 0 {
                    ConstBit::One
                } else {
                    ConstBit::Zero
                }));
                c = sum >> 1;
            }
            return Ok((
                out,
                Signal::Const(if c != 0 {
                    ConstBit::One
                } else {
                    ConstBit::Zero
                }),
            ));
        }
        let mut out = vec![Signal::Const(ConstBit::Zero); n];
        // Trim trailing positions where carry==0 and at least one operand bit is 0.
        let mut lo = 0usize;
        if matches!(carry, Signal::Const(ConstBit::Zero)) {
            while lo < n {
                if matches!(a[lo], Signal::Const(ConstBit::Zero)) {
                    out[lo] = b[lo];
                    lo += 1;
                } else if matches!(b[lo], Signal::Const(ConstBit::Zero)) {
                    out[lo] = a[lo];
                    lo += 1;
                } else {
                    break;
                }
            }
        }
        let hi = Self::active_hi(a, b);
        if lo >= hi {
            if lo < n {
                out[lo] = carry;
                return Ok((out, Signal::Const(ConstBit::Zero)));
            }
            return Ok((out, carry));
        }
        let aslice = &a[lo..hi];
        let bslice = &b[lo..hi];
        let (mid, mid_cout) =
            if matches!(carry, Signal::Const(ConstBit::Zero)) && Self::all_zero(aslice) {
                (bslice.to_vec(), Signal::Const(ConstBit::Zero))
            } else if matches!(carry, Signal::Const(ConstBit::Zero)) && Self::all_zero(bslice) {
                (aslice.to_vec(), Signal::Const(ConstBit::Zero))
            } else if self.use_alu_for(aslice, bslice) {
                self.alu_carry_chain(aslice, bslice, carry, "0")?
            } else {
                let mut mid = Vec::with_capacity(aslice.len());
                for (&ab, &bb) in aslice.iter().zip(bslice.iter()) {
                    let (s, c) = self.full_add(ab, bb, carry)?;
                    mid.push(s);
                    carry = c;
                }
                (mid, carry)
            };
        out[lo..hi].copy_from_slice(&mid);
        if hi < n {
            out[hi] = mid_cout;
            Ok((out, Signal::Const(ConstBit::Zero)))
        } else {
            Ok((out, mid_cout))
        }
    }

    fn ripple_sub(
        &mut self,
        a: &[Signal],
        b: &[Signal],
    ) -> Result<(Vec<Signal>, Signal), FrontendError> {
        let n = a.len();
        if a.iter()
            .all(|s| matches!(s, Signal::Const(ConstBit::Zero | ConstBit::One)))
            && b.iter()
                .all(|s| matches!(s, Signal::Const(ConstBit::Zero | ConstBit::One)))
        {
            let mut out = Vec::with_capacity(n);
            let mut c = 1u8;
            for (&ab, &bb) in a.iter().zip(b.iter()) {
                let av = u8::from(matches!(ab, Signal::Const(ConstBit::One)));
                let bv = u8::from(!matches!(bb, Signal::Const(ConstBit::One)));
                let sum = av + bv + c;
                out.push(Signal::Const(if (sum & 1) != 0 {
                    ConstBit::One
                } else {
                    ConstBit::Zero
                }));
                c = sum >> 1;
            }
            return Ok((
                out,
                Signal::Const(if c != 0 {
                    ConstBit::One
                } else {
                    ConstBit::Zero
                }),
            ));
        }
        let mut out = vec![Signal::Const(ConstBit::Zero); n];
        // Trailing positions where b[lo] == 0 have diff = a[lo] and no borrow (cout = 1).
        let mut lo = 0usize;
        while lo < n && matches!(b[lo], Signal::Const(ConstBit::Zero)) {
            out[lo] = a[lo];
            lo += 1;
        }
        let hi = Self::active_hi(a, b);
        if lo >= hi {
            out[lo..n].copy_from_slice(&a[lo..n]);
            return Ok((out, Signal::Const(ConstBit::One)));
        }
        let aslice = &a[lo..hi];
        let bslice = &b[lo..hi];
        let (mid, mid_cout) = if self.use_alu_for(aslice, bslice) {
            self.alu_carry_chain(aslice, bslice, Signal::Const(ConstBit::One), "1")?
        } else {
            let nb: Vec<Signal> = bslice
                .iter()
                .map(|&bit| self.not1(bit))
                .collect::<Result<_, _>>()?;
            let mut carry = Signal::Const(ConstBit::One);
            let mut mid = Vec::with_capacity(aslice.len());
            for (&ab, &bb) in aslice.iter().zip(nb.iter()) {
                let (s, c) = self.full_add(ab, bb, carry)?;
                mid.push(s);
                carry = c;
            }
            (mid, carry)
        };
        out[lo..hi].copy_from_slice(&mid);
        if hi < n {
            let borrow = self.not1(mid_cout)?;
            out[hi..n].fill(borrow);
        }
        Ok((out, mid_cout))
    }

    /// Balanced binary-tree reduction for associative 2-input operators (`O(log W)` depth).
    fn reduce_tree(
        &mut self,
        mut layer: Vec<Signal>,
        identity: ConstBit,
        mut combine: impl FnMut(&mut Self, Signal, Signal) -> Result<Signal, FrontendError>,
    ) -> Result<Signal, FrontendError> {
        if layer.is_empty() {
            return Ok(Signal::Const(identity));
        }
        while layer.len() > 1 {
            let mut next = Vec::with_capacity(layer.len().div_ceil(2));
            let mut it = layer.into_iter();
            while let Some(a) = it.next() {
                if let Some(b) = it.next() {
                    next.push(combine(self, a, b)?);
                } else {
                    next.push(a);
                }
            }
            layer = next;
        }
        Ok(layer[0])
    }

    fn red_or(&mut self, bits: &[Signal]) -> Result<Signal, FrontendError> {
        self.reduce_tree(bits.to_vec(), ConstBit::Zero, Self::or2)
    }

    fn red_and(&mut self, bits: &[Signal]) -> Result<Signal, FrontendError> {
        self.reduce_tree(bits.to_vec(), ConstBit::One, Self::and2)
    }

    fn red_xor(&mut self, bits: &[Signal]) -> Result<Signal, FrontendError> {
        self.reduce_tree(bits.to_vec(), ConstBit::Zero, Self::xor2)
    }

    fn mux2_vec(
        &mut self,
        sel: Signal,
        t: &[Signal],
        f: &[Signal],
    ) -> Result<Vec<Signal>, FrontendError> {
        t.iter()
            .zip(f)
            .map(|(&tb, &fb)| self.mux2(sel, tb, fb))
            .collect()
    }

    /// Lower a linear chain of single-use `NetOp::Mux` nodes as either:
    /// - a decoded binary mux tree (when every condition compares the same index
    ///   against a small integer constant), or
    /// - an associative balanced `O(log N)` priority-mux tree.
    fn lower_mux_chain(
        &mut self,
        sv: &SvNetlist,
        root: ValueId,
        absorbed_mux: &[bool],
        vals: &[Vec<Signal>],
    ) -> Result<Vec<Signal>, FrontendError> {
        let mut arms: Vec<(ValueId, ValueId)> = Vec::new();
        let mut cur = root;
        while cur == root || absorbed_mux[cur.0 as usize] {
            match &sv.values[cur.0 as usize].kind {
                ValueKind::Op {
                    op: NetOp::Mux,
                    args,
                } if args.len() == 3 => {
                    arms.push((args[0], args[1]));
                    cur = args[2];
                }
                _ => break,
            }
        }
        let default = cur;

        // Try Case A: every arm condition is `idx == const_k` (k < 256) on the same `idx`.
        let parse_const_u8 = |vid: ValueId| -> Option<usize> {
            let v = &sv.values[vid.0 as usize];
            let ValueKind::Const(cv) = &v.kind else {
                return None;
            };
            let mut val = 0usize;
            for i in 0..v.width {
                match cv.bit_state(i) {
                    BitState::Zero => {}
                    BitState::One => {
                        if i >= 8 {
                            return None;
                        }
                        val |= 1usize << i;
                    }
                    BitState::X | BitState::Z => return None,
                }
            }
            Some(val)
        };
        let match_eq_const = |cond: ValueId| -> Option<(ValueId, usize)> {
            let ValueKind::Op {
                op: NetOp::Eq | NetOp::CaseEq,
                args,
            } = &sv.values[cond.0 as usize].kind
            else {
                return None;
            };
            if args.len() != 2 {
                return None;
            }
            if let Some(k) = parse_const_u8(args[1]) {
                Some((args[0], k))
            } else {
                parse_const_u8(args[0]).map(|k| (args[1], k))
            }
        };

        if arms.len() >= 3 {
            let mut decoded_idx: Option<ValueId> = None;
            let mut decoded_arms: Vec<(usize, ValueId)> = Vec::with_capacity(arms.len());
            let mut all_decoded = true;
            for &(cond, data) in &arms {
                if let Some((idx, k)) = match_eq_const(cond) {
                    if let Some(prev) = decoded_idx {
                        if prev != idx {
                            all_decoded = false;
                            break;
                        }
                    } else {
                        decoded_idx = Some(idx);
                    }
                    decoded_arms.push((k, data));
                } else {
                    all_decoded = false;
                    break;
                }
            }
            if all_decoded && let Some(idx_val) = decoded_idx {
                let idx_bits = vals[idx_val.0 as usize].clone();
                if !idx_bits.is_empty() {
                    let idx_cap = if idx_bits.len() >= 9 {
                        256usize
                    } else {
                        1usize << idx_bits.len()
                    };
                    let max_k = decoded_arms
                        .iter()
                        .filter_map(|&(k, _)| (k < idx_cap).then_some(k))
                        .max()
                        .unwrap_or(0);
                    let sel_bits = ((max_k + 1).next_power_of_two().trailing_zeros() as usize)
                        .clamp(1, idx_bits.len().min(8));
                    let table_len = 1usize << sel_bits;
                    if table_len <= decoded_arms.len() * 2 {
                        let mut table: Vec<Option<ValueId>> = vec![None; table_len];
                        for (k, data) in decoded_arms {
                            if k < table_len && table[k].is_none() {
                                table[k] = Some(data);
                            }
                        }
                        let mut layer: Vec<Vec<Signal>> = table
                            .into_iter()
                            .map(|opt| vals[opt.unwrap_or(default).0 as usize].clone())
                            .collect();
                        for &s in &idx_bits[..sel_bits] {
                            let mut next = Vec::with_capacity(layer.len() / 2);
                            let mut it = layer.into_iter();
                            while let (Some(d0), Some(d1)) = (it.next(), it.next()) {
                                next.push(self.mux2_vec(s, &d1, &d0)?);
                            }
                            layer = next;
                        }
                        let mut out = layer.pop().unwrap();
                        if idx_bits.len() > sel_bits && !Self::all_zero(&idx_bits[sel_bits..]) {
                            let out_of_range = self.red_or(&idx_bits[sel_bits..])?;
                            out = self.mux2_vec(out_of_range, &vals[default.0 as usize], &out)?;
                        }
                        return Ok(out);
                    }
                }
            }
        }

        // Fallback: balanced priority-mux tree for deep chains (>= 4 arms),
        // keeping linear fold for tiny chains. Carries `(taken, value_when_taken)`
        // and applies `default` once at the root so no extra muxes are emitted.
        let def_bits = &vals[default.0 as usize];
        if arms.len() < 4 {
            let mut acc = def_bits.clone();
            for (c, d) in arms.into_iter().rev() {
                let sel = vals[c.0 as usize][0];
                acc = self.mux2_vec(sel, &vals[d.0 as usize], &acc)?;
            }
            return Ok(acc);
        }
        let (any_taken, taken_val) = self.lower_priority_mux_tree(&arms, vals)?;
        self.mux2_vec(any_taken, &taken_val, def_bits)
    }

    fn lower_priority_mux_tree(
        &mut self,
        arms: &[(ValueId, ValueId)],
        vals: &[Vec<Signal>],
    ) -> Result<(Signal, Vec<Signal>), FrontendError> {
        if arms.len() == 1 {
            let (c, d) = arms[0];
            return Ok((vals[c.0 as usize][0], vals[d.0 as usize].clone()));
        }
        let mid = arms.len() / 2;
        let (left_taken, left_val) = self.lower_priority_mux_tree(&arms[..mid], vals)?;
        let (right_taken, right_val) = self.lower_priority_mux_tree(&arms[mid..], vals)?;
        let any_taken = self.or2(left_taken, right_taken)?;
        let out = self.mux2_vec(left_taken, &left_val, &right_val)?;
        Ok((any_taken, out))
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
                let raw_a = arg(0);
                let raw_b = arg(1);
                let active_w = |v: &[Signal]| -> usize {
                    v.iter()
                        .take(width)
                        .rposition(|s| !matches!(s, Signal::Const(ConstBit::Zero)))
                        .map_or(0, |i| i + 1)
                };
                let is_const = |v: &[Signal]| -> bool {
                    v.iter().take(width).all(|s| matches!(s, Signal::Const(_)))
                };
                let aw = active_w(raw_a);
                let bw = active_w(raw_b);
                let dsp_choice = if width >= 5
                    && (5..=18).contains(&aw)
                    && (5..=18).contains(&bw)
                    && !is_const(raw_a)
                    && !is_const(raw_b)
                {
                    if aw <= 9 && bw <= 9 && self.rem_mult9x9 > 0 {
                        if self.rem_mult9x9 != usize::MAX {
                            self.rem_mult9x9 -= 1;
                            if self.shared_dsp_macros && self.rem_mult9x9 % 2 == 1 {
                                self.rem_mult18x18 = self.rem_mult18x18.saturating_sub(1);
                            }
                        }
                        Some(("MULT9X9", 9usize, 18usize))
                    } else if self.rem_mult18x18 > 0 {
                        if self.rem_mult18x18 != usize::MAX {
                            self.rem_mult18x18 -= 1;
                            if self.shared_dsp_macros {
                                self.rem_mult9x9 = self.rem_mult9x9.saturating_sub(2);
                            }
                        }
                        Some(("MULT18X18", 18usize, 36usize))
                    } else {
                        None
                    }
                } else {
                    None
                };
                if let Some((kind, in_w, out_w)) = dsp_choice {
                    let cname = self.fresh_name("dsp_mul");
                    let cid = self.nl.add_cell(cname, kind);
                    {
                        let params = &mut self.nl.cells[cid.0 as usize].params;
                        for reg_p in [
                            "AREG",
                            "BREG",
                            "OUT_REG",
                            "PIPE_REG",
                            "ASIGN_REG",
                            "BSIGN_REG",
                            "ASEL_REG",
                            "BSEL_REG",
                        ] {
                            params.insert(reg_p.into(), "0".into());
                        }
                        params.insert("MULT_RESET_MODE".into(), "SYNC".into());
                    }
                    let zero = Signal::Const(ConstBit::Zero);
                    for i in 0..in_w {
                        let sa = if i < width {
                            raw_a.get(i).copied().unwrap_or(zero)
                        } else {
                            zero
                        };
                        let sb = if i < width {
                            raw_b.get(i).copied().unwrap_or(zero)
                        } else {
                            zero
                        };
                        self.connect(cid, &format!("A[{i}]"), PortDir::Input, sa)?;
                        self.connect(cid, &format!("B[{i}]"), PortDir::Input, sb)?;
                    }
                    for ctrl in ["ASIGN", "BSIGN", "ASEL", "BSEL", "CLK", "CE", "RESET"] {
                        self.connect(cid, ctrl, PortDir::Input, zero)?;
                    }
                    let mut out = Vec::with_capacity(width);
                    let active_out = width.min(out_w);
                    for i in 0..active_out {
                        let net_name = self.fresh_name("dsp_dout");
                        let nid = self.nl.add_net(net_name);
                        self.connect(
                            cid,
                            &format!("DOUT[{i}]"),
                            PortDir::Output,
                            Signal::Net(nid),
                        )?;
                        out.push(Signal::Net(nid));
                    }
                    out.resize(width, zero);
                    return Ok(out);
                }

                let mut a = raw_a.clone();
                let mut b = raw_b.clone();
                let nz = |v: &[Signal]| {
                    v.iter()
                        .filter(|s| !matches!(s, Signal::Const(ConstBit::Zero)))
                        .count()
                };
                if nz(&a) < nz(&b) {
                    std::mem::swap(&mut a, &mut b);
                }
                let mut acc = vec![Signal::Const(ConstBit::Zero); width];
                for (i, &bb) in b.iter().enumerate().take(width) {
                    if matches!(bb, Signal::Const(ConstBit::Zero)) {
                        continue;
                    }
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
                let bits: Vec<Signal> = arg(0)
                    .iter()
                    .zip(arg(1))
                    .map(|(&a, &b)| self.xnor2(a, b))
                    .collect::<Result<_, _>>()?;
                Ok(vec![self.red_and(&bits)?])
            }
            NetOp::Neq | NetOp::CaseNeq => {
                let bits: Vec<Signal> = arg(0)
                    .iter()
                    .zip(arg(1))
                    .map(|(&a, &b)| self.xor2(a, b))
                    .collect::<Result<_, _>>()?;
                Ok(vec![self.red_or(&bits)?])
            }
            NetOp::WildEq { rhs } | NetOp::WildNeq { rhs } => {
                let mut bits = Vec::new();
                for (i, &a) in arg(0).iter().enumerate() {
                    let bit_eq = match rhs.bit_state(i as u32) {
                        BitState::Zero => self.not1(a)?,
                        BitState::One => a,
                        BitState::X | BitState::Z => continue,
                    };
                    bits.push(bit_eq);
                }
                let eq = self.red_and(&bits)?;
                let res = if matches!(op, NetOp::WildNeq { .. }) {
                    self.not1(eq)?
                } else {
                    eq
                };
                Ok(vec![res])
            }
            NetOp::ULt if Self::is_two_state_const(arg(0)) || Self::is_two_state_const(arg(1)) => {
                let (a, b) = (arg(0).clone(), arg(1).clone());
                Ok(vec![self.cmp_tree_lt(&a, &b)?])
            }
            NetOp::ULe if Self::is_two_state_const(arg(0)) || Self::is_two_state_const(arg(1)) => {
                let (a, b) = (arg(0).clone(), arg(1).clone());
                let gt = self.cmp_tree_lt(&b, &a)?;
                Ok(vec![self.not1(gt)?])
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
                let sign = out.last().copied().unwrap_or(Signal::Const(ConstBit::Zero));
                out.resize(*target_w as usize, sign);
                Ok(out)
            }
            NetOp::CastFourState { .. } => Ok(arg(0).clone()),
            NetOp::Shl | NetOp::LShr | NetOp::AShr => {
                let mut cur = arg(0).clone();
                let sh = arg(1).clone();
                let fill = match op {
                    NetOp::AShr => cur.last().copied().unwrap_or(Signal::Const(ConstBit::Zero)),
                    _ => Signal::Const(ConstBit::Zero),
                };
                // Fast path: constant shift amount produces zero LUTs.
                let const_shift =
                    sh.iter()
                        .enumerate()
                        .try_fold(0usize, |acc, (bit, &s)| match s {
                            Signal::Const(ConstBit::Zero) => Some(acc),
                            Signal::Const(ConstBit::One) => Some(
                                1usize
                                    .checked_shl(bit as u32)
                                    .map_or(usize::MAX, |v| acc.saturating_add(v)),
                            ),
                            _ => None,
                        });
                if let Some(s) = const_shift {
                    let mut out = Vec::with_capacity(width);
                    for i in 0..width {
                        let bit = match op {
                            NetOp::Shl if i >= s => cur[i - s],
                            NetOp::LShr | NetOp::AShr if i.saturating_add(s) < width => cur[i + s],
                            _ => fill,
                        };
                        out.push(bit);
                    }
                    return Ok(out);
                }
                let mut overflow_bits: Vec<Signal> = Vec::new();
                for (stage, &sbit) in sh.iter().enumerate() {
                    if matches!(sbit, Signal::Const(ConstBit::Zero)) {
                        continue;
                    }
                    let shift = 1usize.checked_shl(stage as u32);
                    if shift.is_none_or(|s| s >= width) {
                        overflow_bits.push(sbit);
                        continue;
                    }
                    let s = shift.unwrap();
                    let mut next = Vec::with_capacity(width);
                    for i in 0..width {
                        let shifted = match op {
                            NetOp::Shl if i >= s => cur[i - s],
                            NetOp::LShr | NetOp::AShr if i + s < width => cur[i + s],
                            _ => fill,
                        };
                        next.push(self.mux2(sbit, shifted, cur[i])?);
                    }
                    cur = next;
                }
                if !overflow_bits.is_empty() {
                    let ov = self.red_or(&overflow_bits)?;
                    let mut next = Vec::with_capacity(width);
                    for bit in cur {
                        next.push(self.mux2(ov, fill, bit)?);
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
                    acc = self
                        .ripple_add(&acc, &one, Signal::Const(ConstBit::Zero))?
                        .0;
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
            NetOp::UDiv
            | NetOp::SDiv
            | NetOp::UMod
            | NetOp::SMod
            | NetOp::Pow
            | NetOp::IsUnknown => Err(FrontendError::Unsupported(format!(
                "operator `{op:?}` is not supported for direct bit-blasting"
            ))),
        }
    }

    /// Cached one-hot decoder `eq[v] = (idx == v)` for narrow unsigned indices (`width <= 5`).
    fn decode_onehot(
        &mut self,
        idx_vid: ValueId,
        idx_bits: &[Signal],
    ) -> Result<Vec<Signal>, FrontendError> {
        if let Some(cached) = self.onehot_cache.get(&idx_vid) {
            return Ok(cached.clone());
        }
        let k = idx_bits.len();
        let n = 1usize << k;
        let mut out = Vec::with_capacity(n);
        for v in 0..n {
            let mut terms = Vec::with_capacity(k);
            for (bit, &sig) in idx_bits.iter().enumerate() {
                let want_one = ((v >> bit) & 1) != 0;
                terms.push(if want_one { sig } else { self.not1(sig)? });
            }
            out.push(self.red_and(&terms)?);
        }
        self.onehot_cache.insert(idx_vid, out.clone());
        Ok(out)
    }

    /// Lower `Shl`/`LShr`/`AShr` whose shift amount is `unsigned(idx) * stride + offset`
    /// with a narrow index (`width <= 5`, at most 32 values), avoiding full barrel shifters.
    #[allow(clippy::too_many_arguments)]
    fn lower_affine_shift(
        &mut self,
        op: &NetOp,
        val: &[Signal],
        idx_vid: ValueId,
        idx_bits: &[Signal],
        stride: i64,
        offset: i64,
        width: usize,
    ) -> Result<Vec<Signal>, FrontendError> {
        let onehot = self.decode_onehot(idx_vid, idx_bits)?;
        let fill = match op {
            NetOp::AShr => val.last().copied().unwrap_or(Signal::Const(ConstBit::Zero)),
            _ => Signal::Const(ConstBit::Zero),
        };
        let mut out = Vec::with_capacity(width);
        for i in 0..width {
            let mut terms: Vec<Signal> = Vec::new();
            for (v, &eq_v) in onehot.iter().enumerate() {
                let s = (v as i64) * stride + offset;
                let src = if s < 0 {
                    fill
                } else {
                    let su = s as usize;
                    match op {
                        NetOp::Shl if i >= su => val[i - su],
                        NetOp::LShr | NetOp::AShr if i.saturating_add(su) < width => val[i + su],
                        _ => fill,
                    }
                };
                if matches!(src, Signal::Const(ConstBit::Zero)) {
                    continue;
                }
                terms.push(self.and2(eq_v, src)?);
            }
            out.push(if terms.is_empty() {
                Signal::Const(ConstBit::Zero)
            } else {
                self.red_or(&terms)?
            });
        }
        Ok(out)
    }
}

fn parse_const_i64(sv: &SvNetlist, vid: ValueId) -> Option<i64> {
    let v = &sv.values[vid.0 as usize];
    let ValueKind::Const(cv) = &v.kind else {
        return None;
    };
    if v.width == 0 || v.width > 63 {
        return None;
    }
    let mut acc = 0u64;
    for i in 0..v.width {
        match cv.bit_state(i) {
            BitState::Zero => {}
            BitState::One => acc |= 1u64 << i,
            BitState::X | BitState::Z => return None,
        }
    }
    if cv.s && (acc & (1u64 << (v.width - 1))) != 0 {
        let mask = !((1u64 << v.width) - 1);
        Some((acc | mask) as i64)
    } else {
        Some(acc as i64)
    }
}

/// Match an unsigned affine expression `unsigned(idx) * stride + offset` where
/// `idx` is a narrow (`1..=5` bit) signal, guaranteed not to overflow its intermediate widths.
pub(crate) fn match_affine_shift(sv: &SvNetlist, vid: ValueId) -> Option<(ValueId, i64, i64)> {
    fn rec(sv: &SvNetlist, vid: ValueId, depth: usize) -> Option<(ValueId, i64, i64, u32)> {
        if depth > 8 {
            return None;
        }
        let v = &sv.values[vid.0 as usize];
        match &v.kind {
            ValueKind::Const(_) => None,
            ValueKind::Op {
                op: NetOp::ZeroExt { .. } | NetOp::CastFourState { .. },
                args,
            } if args.len() == 1 => rec(sv, args[0], depth + 1),
            ValueKind::Op {
                op: NetOp::SignExt { .. },
                args,
            } if args.len() == 1 => {
                // Peel SignExt whenever the inner unsigned affine expression is
                // strictly below 2^(child_width - 1), guaranteeing sign bit == 0.
                let child_w = sv.values[args[0].0 as usize].width;
                let (idx, stride, off, max_w) = rec(sv, args[0], depth + 1)?;
                let max_val = ((1i64 << max_w) - 1)
                    .checked_mul(stride)?
                    .checked_add(off)?;
                if child_w >= 2 && off >= 0 && max_val < (1i64 << (child_w - 1).min(62)) {
                    Some((idx, stride, off, max_w))
                } else {
                    None
                }
            }
            ValueKind::Op {
                op: NetOp::Add,
                args,
            } if args.len() == 2 => {
                let (inner, c) = if let Some(c) = parse_const_i64(sv, args[1]) {
                    (args[0], c)
                } else {
                    let c = parse_const_i64(sv, args[0])?;
                    (args[1], c)
                };
                let (idx, stride, off, max_w) = rec(sv, inner, depth + 1)?;
                let new_off = off.checked_add(c)?;
                let max_val = ((1i64 << max_w) - 1)
                    .checked_mul(stride)?
                    .checked_add(new_off)?;
                if new_off < 0 || max_val >= (1i64 << v.width.min(62)) {
                    return None;
                }
                Some((idx, stride, new_off, max_w))
            }
            ValueKind::Op {
                op: NetOp::Sub,
                args,
            } if args.len() == 2 => {
                let c = parse_const_i64(sv, args[1])?;
                let (idx, stride, off, max_w) = rec(sv, args[0], depth + 1)?;
                let new_off = off.checked_sub(c)?;
                let max_val = ((1i64 << max_w) - 1)
                    .checked_mul(stride)?
                    .checked_add(new_off)?;
                if new_off < 0 || max_val >= (1i64 << v.width.min(62)) {
                    return None;
                }
                Some((idx, stride, new_off, max_w))
            }
            ValueKind::Op {
                op: NetOp::Mul,
                args,
            } if args.len() == 2 => {
                let (inner, c) = if let Some(c) = parse_const_i64(sv, args[1]) {
                    (args[0], c)
                } else {
                    let c = parse_const_i64(sv, args[0])?;
                    (args[1], c)
                };
                if !(0..=256).contains(&c) {
                    return None;
                }
                let (idx, stride, off, max_w) = rec(sv, inner, depth + 1)?;
                let new_stride = stride.checked_mul(c)?;
                let new_off = off.checked_mul(c)?;
                let max_val = ((1i64 << max_w) - 1)
                    .checked_mul(new_stride)?
                    .checked_add(new_off)?;
                if max_val >= (1i64 << v.width.min(62)) {
                    return None;
                }
                Some((idx, new_stride, new_off, max_w))
            }
            ValueKind::Op {
                op: NetOp::Shl,
                args,
            } if args.len() == 2 => {
                let c = parse_const_i64(sv, args[1])?;
                if !(0..=8).contains(&c) {
                    return None;
                }
                let factor = 1i64 << c;
                let (idx, stride, off, max_w) = rec(sv, args[0], depth + 1)?;
                let new_stride = stride.checked_mul(factor)?;
                let new_off = off.checked_mul(factor)?;
                let max_val = ((1i64 << max_w) - 1)
                    .checked_mul(new_stride)?
                    .checked_add(new_off)?;
                if max_val >= (1i64 << v.width.min(62)) {
                    return None;
                }
                Some((idx, new_stride, new_off, max_w))
            }
            _ => {
                if (1..=5).contains(&v.width) {
                    Some((vid, 1, 0, v.width))
                } else {
                    None
                }
            }
        }
    }
    let (idx, stride, offset, _) = rec(sv, vid, 0)?;
    (stride >= 0 && offset >= 0).then_some((idx, stride, offset))
}

/// Shared decision for whether a shift op should use one-hot affine lowering
/// (used identically by `compute_liveness`, `val_uses`, and lowering).
/// Plain identity shifts (`stride == 1 && offset == 0`) on dense operands stay on
/// the `O(W log W)` barrel shifter unless the shifted value is sparse (`<= 2` active bits).
pub(crate) fn effective_shift_affine(
    sv: &SvNetlist,
    op: &NetOp,
    args: &[ValueId],
) -> Option<(ValueId, i64, i64)> {
    if !matches!(op, NetOp::Shl | NetOp::LShr | NetOp::AShr) || args.len() != 2 {
        return None;
    }
    let (idx, stride, offset) = match_affine_shift(sv, args[1])?;
    if stride > 1 || offset > 0 {
        return Some((idx, stride, offset));
    }
    let val = &sv.values[args[0].0 as usize];
    let is_sparse = match &val.kind {
        ValueKind::Const(cv) => {
            (0..val.width)
                .filter(|&i| cv.bit_state(i) == BitState::One)
                .count()
                <= 2
        }
        ValueKind::Op {
            op: NetOp::ZeroExt { .. },
            args: zargs,
        } if zargs.len() == 1 => sv.values[zargs[0].0 as usize].width <= 2,
        _ => val.width <= 2,
    };
    is_sparse.then_some((idx, stride, offset))
}

/// If a comparison (`ULt`/`ULe`/`SLt`/`SLe`) compares a narrow non-negative affine
/// expression (`unsigned(idx) * stride + offset`, `idx.width <= 5`) against a constant
/// and the entire range `[min_val, max_val]` falls strictly on one side, fold it to a
/// constant `bool` (eliminating wide out-of-bounds guard ALUs on indexed part-selects).
pub(crate) fn try_fold_affine_cmp(
    sv: &SvNetlist,
    op: &NetOp,
    a: ValueId,
    b: ValueId,
) -> Option<bool> {
    if !matches!(op, NetOp::ULt | NetOp::ULe | NetOp::SLt | NetOp::SLe) {
        return None;
    }
    let is_signed = matches!(op, NetOp::SLt | NetOp::SLe);
    let is_le = matches!(op, NetOp::ULe | NetOp::SLe);
    let parse_cmp_const = |vid: ValueId| -> Option<i64> {
        let v = &sv.values[vid.0 as usize];
        let ValueKind::Const(cv) = &v.kind else {
            return None;
        };
        if v.width == 0 || v.width > 62 {
            return None;
        }
        let mut acc = 0u64;
        for i in 0..v.width {
            match cv.bit_state(i) {
                BitState::Zero => {}
                BitState::One => acc |= 1u64 << i,
                BitState::X | BitState::Z => return None,
            }
        }
        if is_signed && (acc & (1u64 << (v.width - 1))) != 0 {
            let mask = !((1u64 << v.width) - 1);
            Some((acc | mask) as i64)
        } else {
            Some(acc as i64)
        }
    };
    let affine_bounds = |vid: ValueId| -> Option<(i64, i64)> {
        let (idx, stride, off) = match_affine_shift(sv, vid)?;
        let w = sv.values[idx.0 as usize].width;
        let max_v = ((1i64 << w) - 1).checked_mul(stride)?.checked_add(off)?;
        let container_w = sv.values[vid.0 as usize].width;
        if is_signed && (container_w < 2 || max_v >= (1i64 << (container_w - 1).min(62))) {
            return None;
        }
        Some((off, max_v))
    };
    if let (Some((lo, hi)), Some(c)) = (affine_bounds(a), parse_cmp_const(b)) {
        if is_le {
            if hi <= c {
                return Some(true);
            }
            if lo > c {
                return Some(false);
            }
        } else {
            if hi < c {
                return Some(true);
            }
            if lo >= c {
                return Some(false);
            }
        }
    } else if let (Some(c), Some((lo, hi))) = (parse_cmp_const(a), affine_bounds(b)) {
        if is_le {
            if c <= lo {
                return Some(true);
            }
            if c > hi {
                return Some(false);
            }
        } else {
            if c < lo {
                return Some(true);
            }
            if c >= hi {
                return Some(false);
            }
        }
    }
    None
}
