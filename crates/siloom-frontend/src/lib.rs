//! Pure-Rust IEEE 1800-2023 SystemVerilog frontend powered by [`svlang`].
//!
//! Uses `svlang` for full SystemVerilog preprocessing, parsing, semantic analysis,
//! cross-module elaboration, and word-level RTL netlist lowering (`sv_netlist`), then
//! bit-blasts the resulting word-level netlist into a technology-mapped [`siloom_ir::Netlist`]
//! targeting any [`siloom_synth::TechLibrary`] (ready for [`siloom_synth::AigLutMapper`] and
//! [`siloom_synth::ConeEquivOracle`]).
//!
//! The output uses the generic cell set documented in [`siloom_synth::generic`]
//! (LUTs, `DFF*`, `ALU`, IO buffers), which every packer accepts. The optional
//! [`TargetCapabilities`] block-RAM, distributed-RAM and DSP inference passes
//! emit generic macro cells (`$siloom_sdp_ram`, `$siloom_dist_ram`,
//! `$siloom_mul`) lowered by target packers; targets without those capabilities
//! keep those memories and multipliers as fabric logic.

use rustc_hash::{FxHashMap, FxHashSet};
mod affine;
mod blaster;
mod bsram;
mod dff_opt;
mod escape;
mod forward_ports;
mod inout;
mod lower;
mod trivia;

pub(crate) use affine::{effective_shift_affine, try_fold_affine_cmp};
use lower::lower_sv_netlist_with_elab;

use std::num::NonZeroUsize;
use std::path::PathBuf;

use siloom_ir::Netlist;
use siloom_synth::TechLibrary;
use svlang::netlist::{LowerConfig, LowerOutcome, Netlist as SvNetlist, ValueId};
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
///
/// All passes emit generic cells documented in [`siloom_synth::generic`]
/// (`ALU`, `DFF*`, `$siloom_sdp_ram`, `$siloom_dist_ram`, `$siloom_mul`), which
/// target packers lower to architecture-specific primitives.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct TargetCapabilities {
    /// Lower wide arithmetic (`+`, `-`, `<`, `<=`) directly to `ALU` carry
    /// chains. `Some(min_width)` uses them for `+`/`-` on operands at least
    /// `min_width` bits wide; `None` keeps all arithmetic in LUTs.
    pub alu_carry_chains: Option<NonZeroUsize>,
    /// Emit the full generic flip-flop set (negative edge, clock enable,
    /// synchronous and asynchronous reset/set; see [`siloom_synth::generic::GenericDff`]).
    pub extended_dffs: bool,
    /// Infer generic 18Kbit SDP block RAMs (`$siloom_sdp_ram`) before memory blasting.
    pub infer_block_ram: bool,
    /// Hard multipliers (`$siloom_mul`) lowering may infer.
    pub dsp: DspBudget,
    /// Infer generic 16-deep distributed RAMs (`$siloom_dist_ram`) for small (`4..=16`-deep) memories.
    pub infer_ram16: bool,
}

impl TargetCapabilities {
    /// Enable all optional target-assisted lowering passes (carry ALU, extended DFFs, block RAM, DSP, RAM16).
    pub const fn all() -> Self {
        Self {
            alu_carry_chains: Some(NonZeroUsize::new(5).unwrap()),
            extended_dffs: true,
            infer_block_ram: true,
            dsp: DspBudget::Separate {
                mult9x9: Budget::Unlimited,
                mult18x18: Budget::Unlimited,
            },
            infer_ram16: true,
        }
    }
}

/// How hard multipliers draw on the target's DSP resources. A multiply whose
/// operands fit 9x9 takes a 9x9 multiplier if one is left, else an 18x18 one.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DspBudget {
    /// Independent pools of `<= 9x9` and `<= 18x18` multipliers.
    Separate { mult9x9: Budget, mult18x18: Budget },
    /// Slots that each hold one `<= 18x18` or two `<= 9x9` multipliers, as a
    /// Gowin GW1N/GW2A `MULT18X18` slot doubles as two `MULT9X9` slots.
    Shared { mult18x18_slots: Budget },
}

impl Default for DspBudget {
    fn default() -> Self {
        Self::Separate {
            mult9x9: Budget::Off,
            mult18x18: Budget::Off,
        }
    }
}

/// How many units of a hard resource lowering may use.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub enum Budget {
    /// None.
    #[default]
    Off,
    /// At most this many.
    AtMost(NonZeroUsize),
    /// As many as the design needs.
    Unlimited,
}

impl Budget {
    /// `AtMost(n)`, or `Off` when `n` is 0.
    pub const fn at_most(n: usize) -> Self {
        match NonZeroUsize::new(n) {
            Some(n) => Self::AtMost(n),
            None => Self::Off,
        }
    }

    /// Use one unit. Returns `false`, and changes nothing, when none is left.
    pub(crate) fn take(&mut self) -> bool {
        match *self {
            Self::Off => false,
            Self::AtMost(n) => {
                *self = Self::at_most(n.get() - 1);
                true
            }
            Self::Unlimited => true,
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
    /// Names of modules in the design to keep as opaque black-box cells
    /// instead of flattening them (e.g. memory wrappers a later tool infers
    /// block RAM from).
    pub black_box_modules: Vec<String>,
    /// Tie internal signals that nothing drives to `0` instead of failing.
    pub undriven_as_zero: bool,
    /// Optional `(cell_kind, pad_port_name, is_input)` entries for explicit vendor IO
    /// primitives (e.g., `TLVDS_OBUF`/`ELVDS_OBUF`). When `io_buffers` is enabled and a
    /// top-level pad port is exclusively connected to one of these primitives through a
    /// frontend-inserted `IBUF`/`OBUF`, the redundant wrapper buffer is bypassed and removed.
    pub explicit_io_pad_ports: Vec<(String, String, bool)>,
    /// Optional `(cell_kind, port_prefix)` entries for clock-generating black-box
    /// primitives (e.g., `("rPLL", "CLKOUT")`) whose matching output nets should
    /// be marked `is_clock = true`.
    pub clock_output_ports: Vec<(String, String)>,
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
            black_box_modules: Vec::new(),
            undriven_as_zero: false,
            explicit_io_pad_ports: Vec::new(),
            clock_output_ports: Vec::new(),
        }
    }
}

/// Parse, elaborate, and lower a single in-memory SystemVerilog source string into [`siloom_ir::Netlist`].
pub fn elaborate_sv_source(
    name: &str,
    src: &str,
    opts: &FrontendOptions,
) -> Result<Netlist, FrontendError> {
    let mut driver = new_driver(opts);
    let unescaped = escape::rewrite_escaped_identifiers(src);
    let src_after_escape = unescaped.as_deref().unwrap_or(src);
    reject_inout_black_boxes(&inout::collect_module_inout_ports(src_after_escape), opts)?;
    let effective =
        inout::rewrite_inout_source(src_after_escape).map_err(FrontendError::Unsupported)?;
    let body = effective.as_deref().unwrap_or(src_after_escape);
    driver = driver.add_source(name, body);
    compile_with_stubs(driver, body, opts)
}

/// Parse, elaborate, and lower SystemVerilog CLI/filelist arguments (`-f`, `-F`, `+incdir+`,
/// `+define+`, `-top`, `-G`, `.sv`/`.v` paths) into [`siloom_ir::Netlist`].
///
/// Filelists are expanded first (nested lists, `$VAR` environment variables,
/// comments and `-F` relative paths as `svlang` reads them), so a source file
/// is treated the same whether it is named directly or in a filelist.
pub fn elaborate_sv_args<I, S>(args: I, opts: &FrontendOptions) -> Result<Netlist, FrontendError>
where
    I: IntoIterator<Item = S>,
    S: AsRef<str>,
{
    let mut driver = new_driver(opts);
    let args = expand_sv_args(args)?;
    for dir in args.include_dirs {
        driver = driver.include_dir(dir);
    }
    for (name, value) in args.defines {
        driver = driver.define(name, value);
    }
    for top in args.tops {
        driver = driver.top(top);
    }
    for (name, value) in args.params {
        driver = driver.param(name, value);
    }
    if args.single_unit {
        driver = driver.single_unit(true);
    }
    if args.separate_units {
        driver = driver.separate_units(true);
    }
    let sources = args.sources;

    // Read every HDL source so identifiers and tri-states can be rewritten
    // with knowledge of all modules, then hand the sources over in order.
    let mut texts: Vec<Option<(String, bool)>> = Vec::with_capacity(sources.len());
    let mut child_inout_ports = inout::ModuleInoutMap::new();
    let mut all_text = String::new();
    for path in &sources {
        let is_hdl = matches!(
            path.extension().and_then(|e| e.to_str()),
            Some("v" | "sv" | "vh" | "svh")
        );
        if !(is_hdl && path.is_file()) {
            texts.push(None);
            continue;
        }
        let raw_text = std::fs::read_to_string(path)
            .map_err(|e| FrontendError::Driver(format!("cannot read `{}`: {e}", path.display())))?;
        let (text, escaped_changed) = match escape::rewrite_escaped_identifiers(&raw_text) {
            Some(rewritten) => (rewritten, true),
            None => (raw_text, false),
        };
        all_text.push_str(&text);
        all_text.push('\n');
        for (m, info) in inout::collect_module_inout_ports(&text) {
            let entry = child_inout_ports.entry(m).or_default();
            entry.inouts.extend(info.inouts);
            entry.outputs.extend(info.outputs);
            if entry.ports.is_empty() {
                entry.ports = info.ports;
            }
        }
        texts.push(Some((text, escaped_changed)));
    }
    reject_inout_black_boxes(&child_inout_ports, opts)?;
    // A rewritten source is handed over as text. svlang then parses every
    // source as its own unit, so with `single_unit` the sources still share
    // macros but no longer `$unit` declarations.
    for (path, text) in sources.iter().zip(texts) {
        let name = path.display().to_string();
        let Some((text, escaped_changed)) = text else {
            driver = driver.add_file(path);
            continue;
        };
        if let Some(rewritten) =
            inout::rewrite_inout_source_with_children(&text, &child_inout_ports)
                .map_err(FrontendError::Unsupported)?
        {
            driver = driver.add_source(name, rewritten);
        } else if escaped_changed {
            driver = driver.add_source(name, text);
        } else {
            driver = driver.add_file(path);
        }
    }
    if !args.library_args.is_empty() {
        driver
            .add_args(&args.library_args)
            .map_err(|e| FrontendError::Driver(e.to_string()))?;
    }
    compile_with_stubs(driver, &all_text, opts)
}

/// Every file that `args` name for [`elaborate_sv_args`]: sources, library
/// files and the filelists themselves, nested ones included. Files found
/// later, through `` `include `` or a library directory, are not listed.
pub fn sv_input_files<I, S>(args: I) -> Result<Vec<PathBuf>, FrontendError>
where
    I: IntoIterator<Item = S>,
    S: AsRef<str>,
{
    let args: Vec<String> = args.into_iter().map(|a| a.as_ref().to_owned()).collect();
    let list = read_sv_args(&args)?;
    let named = list.sources.into_iter().chain(list.library_files);
    Ok(named.map(|f| f.value).chain(list.lists).collect())
}

/// A [`Driver`] configured with the compilation-unit mode, include dirs,
/// defines and top module from `opts`.
fn new_driver(opts: &FrontendOptions) -> Driver {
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
}

/// Add the black-box stub of every module in `opts` that `design_text`
/// mentions, then compile and lower.
fn compile_with_stubs(
    mut driver: Driver,
    design_text: &str,
    opts: &FrontendOptions,
) -> Result<Netlist, FrontendError> {
    for (mod_name, stub_src) in &opts.black_box_stubs {
        if design_text.contains(mod_name.as_str()) {
            driver = driver.add_source(format!("$stub_{mod_name}.v"), stub_src.clone());
        }
    }
    let comp = driver
        .compile()
        .map_err(|e| FrontendError::Driver(e.to_string()))?;
    compile_and_lower(&comp, opts)
}

/// Driver arguments with filelists expanded.
struct SvArgs {
    /// Source files in the order they were named.
    sources: Vec<PathBuf>,
    include_dirs: Vec<PathBuf>,
    defines: Vec<(String, Option<String>)>,
    tops: Vec<String>,
    params: Vec<(String, String)>,
    single_unit: bool,
    separate_units: bool,
    /// `-y`, `-v` and `+libext+`, which only `Driver::add_args` can take.
    library_args: Vec<String>,
}

/// Read driver arguments once, with svlang's filelist reader, and keep each
/// kind of option as a value. Passing them on as text would parse them a
/// second time, which mangles values that contain `+` or `$`.
const UNIT_FLAGS: [&str; 2] = ["--single-unit", "--separate-units"];

/// Read `raw` and its filelists, rejecting anything `svlang` does not know.
fn read_sv_args(raw: &[String]) -> Result<svlang::FileList, FrontendError> {
    let cwd = std::env::current_dir().unwrap_or_else(|_| ".".into());
    let list = svlang::FileList::read_args(
        raw.iter()
            .map(String::as_str)
            .filter(|a| !UNIT_FLAGS.contains(a)),
        &cwd,
        svlang::Dialect::Any,
        &svlang::source::ProcessEnv,
    );
    if let Some(unknown) = list.ignored.iter().find(|o| o.value.starts_with("--")) {
        return Err(FrontendError::Driver(format!(
            "{}: unknown command line argument '{}'",
            unknown.origin, unknown.value
        )));
    }
    let errors: Vec<String> = list
        .diagnostics
        .iter()
        .filter(|d| d.severity == Severity::Error)
        .map(|d| format!("{}: {}", d.origin, d.message))
        .collect();
    if !errors.is_empty() {
        return Err(FrontendError::Driver(errors.join("; ")));
    }
    Ok(list)
}

fn expand_sv_args<I, S>(args: I) -> Result<SvArgs, FrontendError>
where
    I: IntoIterator<Item = S>,
    S: AsRef<str>,
{
    let raw: Vec<String> = args.into_iter().map(|a| a.as_ref().to_owned()).collect();
    let list = read_sv_args(&raw)?;
    let mut library_args = Vec::new();
    for dir in &list.library_dirs {
        library_args.extend(["-y".to_owned(), dir.value.display().to_string()]);
    }
    for file in &list.library_files {
        library_args.extend(["-v".to_owned(), file.value.display().to_string()]);
    }
    if !list.library_exts.is_empty() && !library_args.is_empty() {
        library_args.push(format!("+libext+{}", list.library_exts.join("+")));
    }
    Ok(SvArgs {
        sources: list.sources.iter().map(|s| s.value.clone()).collect(),
        include_dirs: list.include_dirs.iter().map(|d| d.value.clone()).collect(),
        defines: list.effective_defines().into_iter().collect(),
        tops: list.top.iter().map(|t| t.value.clone()).collect(),
        params: list
            .param_overrides
            .iter()
            .map(|p| p.value.clone())
            .collect(),
        single_unit: raw.iter().any(|a| a == UNIT_FLAGS[0]),
        separate_units: raw.iter().any(|a| a == UNIT_FLAGS[1]),
        library_args,
    })
}

/// A black-box module keeps its ports as they are written, and an `inout`
/// port can neither be kept (svlang rejects it) nor be rewritten into the
/// input, output and enable ports that the rest of the design would see.
fn reject_inout_black_boxes(
    modules: &inout::ModuleInoutMap,
    opts: &FrontendOptions,
) -> Result<(), FrontendError> {
    for name in &opts.black_box_modules {
        if let Some(info) = modules.get(name)
            && let Some(port) = info.inouts.iter().next()
        {
            return Err(FrontendError::Unsupported(format!(
                "black-box module `{name}` has the inout port `{port}`; inout ports are not \
                 supported on black boxes"
            )));
        }
    }
    Ok(())
}

/// The instances of `black_boxes` that lowering keeps as cells: an instance
/// inside another black box disappears with it.
pub(crate) fn black_box_instances<'a>(
    design: &'a ElaboratedDesign,
    black_boxes: &FxHashSet<&str>,
) -> Vec<&'a svlang::semantic::elab_ir::Instance> {
    let boxed =
        |inst: &svlang::semantic::elab_ir::Instance| black_boxes.contains(inst.definition.as_str());
    design
        .instances
        .iter()
        .filter(|inst| boxed(inst))
        .filter(|inst| {
            let mut parent = inst.parent;
            while let Some(id) = parent {
                let ancestor = design.instance(id);
                if boxed(ancestor) {
                    return false;
                }
                parent = ancestor.parent;
            }
            true
        })
        .collect()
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
    forward_ports::check(comp.trees(), &elab.design).map_err(FrontendError::Unsupported)?;
    let stub_names: FxHashSet<&str> = opts
        .black_box_stubs
        .iter()
        .map(|(n, _)| n.as_str())
        .chain(opts.black_box_modules.iter().map(String::as_str))
        .collect();
    // A module the caller asked to keep must exist, or a misspelt name would
    // silently flatten it.
    for name in &opts.black_box_modules {
        if !elab
            .design
            .instances
            .iter()
            .any(|inst| &inst.definition == name)
        {
            return Err(FrontendError::Unsupported(format!(
                "black-box module `{name}` is not instantiated in the design"
            )));
        }
    }
    let mut active_blackboxes: Vec<String> = Vec::new();
    for inst in black_box_instances(&elab.design, &stub_names) {
        if !active_blackboxes.contains(&inst.definition) {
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

pub(crate) fn collect_bb_input_roots(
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
    for inst in black_box_instances(design, &bb_set) {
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

/// Format an elaborated `svlang` parameter [`CVal`] as either a printable ASCII
/// string (matching Verilog string literals like `"27"`, `"false"`, `"0000"`) or
/// a binary bit-string (matching Yosys/Gowin parameter encoding).
pub(crate) fn format_sv_param(cval: &svlang::CVal) -> String {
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
