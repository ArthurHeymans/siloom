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
//! emit Gowin hard-block primitives directly and are only meant for the Gowin
//! flow; other targets get those memories and multipliers as logic.

use rustc_hash::{FxHashMap, FxHashSet};
mod affine;
mod blaster;
mod bsram;
mod dff_opt;
mod escape;
mod inout;
mod lower;

pub(crate) use affine::{effective_shift_affine, try_fold_affine_cmp};
use lower::lower_sv_netlist_with_elab;

use std::path::{Path, PathBuf};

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
/// `alu_carry_chains` and `extended_dffs` only use generic cells (see
/// [`siloom_synth::generic`]); `infer_block_ram`, `infer_ram16` and the DSP
/// budgets emit Gowin primitives (`SDPB`/`SDPX9B`, `RAM16SDP4`,
/// `MULT9X9`/`MULT18X18`).
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct TargetCapabilities {
    /// Lower wide arithmetic (`+`, `-`, `<`, `<=`) directly to `ALU` carry chains.
    pub alu_carry_chains: bool,
    /// Emit the full generic flip-flop set (negative edge, clock enable,
    /// synchronous and asynchronous reset/set; see [`siloom_synth::generic::GenericDff`]).
    pub extended_dffs: bool,
    /// Infer Gowin synchronous 18Kbit SDP block RAMs (`SDPB`/`SDPX9B`) before memory blasting.
    pub infer_block_ram: bool,
    /// Maximum number of Gowin `MULT9X9` DSP blocks to infer (`0` disables `MULT9X9`).
    pub max_dsp_mult9x9: usize,
    /// Maximum number of Gowin `MULT18X18` DSP blocks to infer (`0` disables `MULT18X18`).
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
    /// Module names already present in the input HDL to preserve as opaque black-box
    /// instances (e.g. `ecc_ram_tdp_file` or `caliptra_sram` for Vivado BRAM inference).
    pub black_box_modules: Vec<String>,
    /// Tie non-blackbox undriven internal signals to `0` instead of failing closed.
    pub allow_undriven_zero: bool,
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
            black_box_modules: Vec::new(),
            allow_undriven_zero: false,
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
    let unescaped = escape::rewrite_escaped_identifiers(src);
    let src_after_escape = unescaped.as_deref().unwrap_or(src);
    let effective = inout::rewrite_inout_source(src_after_escape);
    let body = effective.as_deref().unwrap_or(src_after_escape);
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
    let expanded = expand_sv_args(args)?;
    let mut pass_args: Vec<String> = Vec::new();
    let mut hdl_files: Vec<(String, String, bool)> = Vec::new();
    let mut child_inout_ports: std::collections::BTreeSet<String> =
        std::collections::BTreeSet::new();
    let mut all_text = String::new();
    for s in expanded {
        let p = Path::new(&s);
        let is_hdl = matches!(
            p.extension().and_then(|e| e.to_str()),
            Some("v" | "sv" | "vh" | "svh")
        );
        if is_hdl && p.is_file() {
            let raw_text = std::fs::read_to_string(p)
                .map_err(|e| FrontendError::Driver(format!("cannot read `{s}`: {e}")))?;
            let (text, escaped_changed) = match escape::rewrite_escaped_identifiers(&raw_text) {
                Some(rewritten) => (rewritten, true),
                None => (raw_text, false),
            };
            all_text.push_str(&text);
            all_text.push('\n');
            child_inout_ports.extend(inout::collect_inout_ports(&text));
            hdl_files.push((s, text, escaped_changed));
            continue;
        }
        pass_args.push(s);
    }
    for (s, text, escaped_changed) in hdl_files {
        if let Some(rewritten) =
            inout::rewrite_inout_source_with_children(&text, &child_inout_ports)
        {
            driver = driver.add_source(s, rewritten);
        } else if escaped_changed {
            driver = driver.add_source(s, text);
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

/// Expand `-f` / `-F` filelists (with `$VAR` and `${VAR}` environment-variable
/// substitution) into a flat argument list so listed HDL files also go through
/// escaped-identifier/inout preprocessing and black-box stub detection.
fn expand_sv_args<I, S>(args: I) -> Result<Vec<String>, FrontendError>
where
    I: IntoIterator<Item = S>,
    S: AsRef<str>,
{
    let raw: Vec<String> = args.into_iter().map(|s| s.as_ref().to_owned()).collect();
    let mut out = Vec::with_capacity(raw.len());
    let mut visiting = std::collections::BTreeSet::new();
    expand_arg_slice(&raw, None, &mut visiting, &mut out)?;
    Ok(out)
}

fn expand_arg_slice(
    tokens: &[String],
    base_dir: Option<&Path>,
    visiting: &mut std::collections::BTreeSet<PathBuf>,
    out: &mut Vec<String>,
) -> Result<(), FrontendError> {
    let mut i = 0;
    while i < tokens.len() {
        let tok = expand_env_vars(&tokens[i])?;
        if tok == "-f" || tok == "-F" {
            let rel_mode = tok == "-F";
            let Some(next) = tokens.get(i + 1) else {
                return Err(FrontendError::Driver(format!("missing path after `{tok}`")));
            };
            let list_path = resolve_maybe_relative(&expand_env_vars(next)?, base_dir);
            expand_filelist(&list_path, rel_mode, visiting, out)?;
            i += 2;
            continue;
        }
        if let Some(rest) = tok.strip_prefix("+incdir+") {
            let dirs: Vec<String> = rest
                .split('+')
                .filter(|d| !d.is_empty())
                .map(|d| {
                    resolve_maybe_relative(d, base_dir)
                        .to_string_lossy()
                        .into_owned()
                })
                .collect();
            if !dirs.is_empty() {
                out.push(format!("+incdir+{}", dirs.join("+")));
            }
            i += 1;
            continue;
        }
        if !tok.starts_with('-') && !tok.starts_with('+') && base_dir.is_some() {
            out.push(
                resolve_maybe_relative(&tok, base_dir)
                    .to_string_lossy()
                    .into_owned(),
            );
        } else {
            out.push(tok);
        }
        i += 1;
    }
    Ok(())
}

fn expand_filelist(
    path: &Path,
    rel_mode: bool,
    visiting: &mut std::collections::BTreeSet<PathBuf>,
    out: &mut Vec<String>,
) -> Result<(), FrontendError> {
    let canon = std::fs::canonicalize(path).unwrap_or_else(|_| path.to_path_buf());
    if !visiting.insert(canon.clone()) {
        return Err(FrontendError::Driver(format!(
            "cyclic filelist include `{}`",
            path.display()
        )));
    }
    let text = std::fs::read_to_string(path).map_err(|e| {
        FrontendError::Driver(format!("cannot read filelist `{}`: {e}", path.display()))
    })?;
    let mut tokens = Vec::new();
    for line in text.lines() {
        let trimmed = line.split("//").next().unwrap_or("").trim();
        if trimmed.is_empty() || trimmed.starts_with('#') {
            continue;
        }
        for tok in trimmed.split_whitespace() {
            tokens.push(tok.to_owned());
        }
    }
    let next_base = rel_mode.then(|| path.parent().unwrap_or_else(|| Path::new(".")));
    expand_arg_slice(&tokens, next_base, visiting, out)?;
    visiting.remove(&canon);
    Ok(())
}

fn resolve_maybe_relative(raw: &str, base_dir: Option<&Path>) -> PathBuf {
    let p = Path::new(raw);
    if p.is_absolute() {
        p.to_path_buf()
    } else if let Some(dir) = base_dir {
        dir.join(p)
    } else {
        p.to_path_buf()
    }
}

fn expand_env_vars(s: &str) -> Result<String, FrontendError> {
    expand_env_vars_with(s, |var| std::env::var(var).ok())
}

fn expand_env_vars_with(
    s: &str,
    lookup: impl Fn(&str) -> Option<String>,
) -> Result<String, FrontendError> {
    if !s.contains('$') {
        return Ok(s.to_owned());
    }
    let bytes = s.as_bytes();
    let mut out = String::with_capacity(s.len());
    let mut i = 0;
    while i < bytes.len() {
        if bytes[i] == b'$' {
            if i + 1 < bytes.len() && bytes[i + 1] == b'{' {
                if let Some(close) = s[i + 2..].find('}') {
                    let var = &s[i + 2..i + 2 + close];
                    let val = lookup(var).ok_or_else(|| {
                        FrontendError::Driver(format!(
                            "undefined environment variable `${{{var}}}` in `{s}`"
                        ))
                    })?;
                    out.push_str(&val);
                    i += 3 + close;
                    continue;
                }
            } else if i + 1 < bytes.len()
                && (bytes[i + 1].is_ascii_alphabetic() || bytes[i + 1] == b'_')
            {
                let start = i + 1;
                let mut end = start + 1;
                while end < bytes.len()
                    && (bytes[end].is_ascii_alphanumeric() || bytes[end] == b'_')
                {
                    end += 1;
                }
                let var = &s[start..end];
                let val = lookup(var).ok_or_else(|| {
                    FrontendError::Driver(format!(
                        "undefined environment variable `${var}` in `{s}`"
                    ))
                })?;
                out.push_str(&val);
                i = end;
                continue;
            }
        }
        let ch = s[i..].chars().next().unwrap();
        out.push(ch);
        i += ch.len_utf8();
    }
    Ok(out)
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
        .chain(opts.black_box_modules.iter().map(String::as_str))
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

#[cfg(test)]
mod env_expand_tests {
    use super::*;

    #[test]
    fn expands_braced_and_unbraced_env_vars_and_errors_on_missing() {
        let lookup = |k: &str| match k {
            "CALIPTRA_SS_ROOT" => Some("/opt/caliptra-ss".to_owned()),
            "CALIPTRA_ROOT" => Some("/opt/caliptra-rtl".to_owned()),
            _ => None,
        };
        assert_eq!(
            expand_env_vars_with("+incdir+${CALIPTRA_SS_ROOT}/src/uart/rtl", lookup).unwrap(),
            "+incdir+/opt/caliptra-ss/src/uart/rtl"
        );
        assert_eq!(
            expand_env_vars_with("$CALIPTRA_ROOT/src/libs/rtl/skidbuffer.v", lookup).unwrap(),
            "/opt/caliptra-rtl/src/libs/rtl/skidbuffer.v"
        );
        assert!(expand_env_vars_with("${MISSING_VAR}/foo.sv", lookup).is_err());
    }
}
