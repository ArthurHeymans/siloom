//! `siloom synth`: synthesize a design to a primitive netlist for another
//! tool to place and route.
//!
//! The only target so far is Xilinx: the result is structural Verilog of
//! UNISIM primitives that Vivado reads with `read_verilog` and `link_design`.

use crate::CliResult;
use crate::args::SourceArgs;
use clap::{Args, ValueEnum};
use siloom_arch_interchange::{
    XilinxCarryKind, emit_xilinx_verilog, lower_generic_to_xilinx_with_carry, xilinx_tech_library,
};
use siloom_frontend::{FrontendOptions, TargetCapabilities, elaborate_sv_args};
use siloom_ir::Netlist;
use siloom_synth::{
    AigLutMapper, ConeEquivOracle, EquivalenceOracle, EquivalenceResult, LogicPass,
};
use std::collections::BTreeMap;
use std::path::PathBuf;

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, ValueEnum)]
pub(crate) enum SynthTarget {
    /// Xilinx 7-Series / UltraScale+ / Versal UNISIM (`LUT1..6`, `FDRE/SE/CE/PE`).
    #[default]
    Xilinx,
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, ValueEnum)]
pub(crate) enum CarryArg {
    /// UltraScale / UltraScale+ / Versal `CARRY8` chains.
    #[default]
    Carry8,
    /// 7-Series `CARRY4` chains.
    Carry4,
    /// No carry chains: arithmetic is mapped to LUTs.
    None,
}

#[derive(Debug, Args)]
pub(crate) struct SynthArgs {
    #[command(flatten)]
    pub(crate) source: SourceArgs,
    /// Target primitive library.
    #[arg(long, value_enum, default_value_t = SynthTarget::Xilinx)]
    pub(crate) target: SynthTarget,
    /// Carry-chain primitive for arithmetic.
    #[arg(long, value_enum, default_value_t = CarryArg::Carry8)]
    pub(crate) carry: CarryArg,
    /// Preprocessor define (`NAME` or `NAME=VALUE`, repeatable).
    #[arg(short = 'D', long = "define")]
    pub(crate) defines: Vec<String>,
    /// Extra `` `include `` search directory (repeatable).
    #[arg(short = 'I', long = "include")]
    pub(crate) include_dirs: Vec<PathBuf>,
    /// Largest memory (in words) to turn into registers.
    #[arg(long, default_value_t = 256)]
    pub(crate) blast_memories_up_to: usize,
    /// Keep this module of the design as an opaque instance (repeatable), for
    /// example a memory wrapper the next tool maps to block RAM.
    #[arg(long = "blackbox")]
    pub(crate) blackbox: Vec<String>,
    /// Tie internal signals that nothing drives to 0 instead of failing.
    #[arg(long)]
    pub(crate) undriven_zero: bool,
    /// Re-map the logic with the LUT mapper.
    #[arg(long)]
    pub(crate) opt: bool,
    /// Re-map the logic and prove the result equivalent.
    #[arg(long)]
    pub(crate) verify_opt: bool,
    /// Write the structural Verilog netlist here.
    #[arg(short = 'o', long = "out-verilog")]
    pub(crate) out_verilog: Option<PathBuf>,
}

pub(crate) fn run(args: SynthArgs) -> CliResult<()> {
    args.source.validate()?;
    let generic = load_generic(&args)?;

    let SynthTarget::Xilinx = args.target;
    let carry = match args.carry {
        CarryArg::Carry4 => XilinxCarryKind::Carry4,
        // Without carry chains the frontend emits no `ALU` cells to lower.
        CarryArg::Carry8 | CarryArg::None => XilinxCarryKind::Carry8,
    };
    let lib = xilinx_tech_library();
    let mut nl = lower_generic_to_xilinx_with_carry(&generic, carry)?;

    if args.opt || args.verify_opt {
        let reference = args.verify_opt.then(|| nl.clone());
        AigLutMapper::with_library(lib.clone()).run(&mut nl)?;
        if let Some(reference) = reference {
            match ConeEquivOracle::default()
                .with_library(lib)
                .check_combinational(&reference, &nl)
            {
                EquivalenceResult::Verified => {
                    println!("siloom: LUT optimization equivalence verified");
                }
                EquivalenceResult::Counterexample(ce) => {
                    return Err(format!("--verify-opt failed (counterexample): {ce}").into());
                }
                EquivalenceResult::NotVerified(reason) => {
                    return Err(format!("--verify-opt not verified: {reason}").into());
                }
            }
        }
    }

    if let Some(path) = &args.out_verilog {
        std::fs::write(path, emit_xilinx_verilog(&nl)?)?;
        println!("siloom: wrote {}", path.display());
    }
    println!(
        "siloom: top `{}`: {} ports, {} nets, {} cells",
        nl.top_module,
        nl.top_ports.len(),
        nl.nets.len(),
        nl.cells.len()
    );
    let mut counts: BTreeMap<&str, usize> = BTreeMap::new();
    for cell in &nl.cells {
        *counts.entry(nl.interner.resolve(cell.kind)).or_default() += 1;
    }
    for (kind, count) in counts {
        println!("  {kind:<12} {count}");
    }
    Ok(())
}

/// The design as generic cells (see `siloom_synth::generic`).
fn load_generic(args: &SynthArgs) -> CliResult<Netlist> {
    if let Some(path) = &args.source.json {
        let json = std::fs::read_to_string(path)?;
        return Ok(Netlist::from_yosys_json(&json, args.source.top.as_deref())?);
    }
    let mut opts = FrontendOptions {
        // Like Vivado, let macros defined in one file be seen by the next.
        single_unit: true,
        top: args.source.top.clone(),
        include_dirs: args.include_dirs.clone(),
        blast_memories_up_to: args.blast_memories_up_to,
        black_box_modules: args.blackbox.clone(),
        undriven_as_zero: args.undriven_zero,
        target: TargetCapabilities {
            alu_carry_chains: args.carry != CarryArg::None,
            extended_dffs: true,
            ..TargetCapabilities::default()
        },
        ..FrontendOptions::default()
    };
    for define in &args.defines {
        opts.defines.push(match define.split_once('=') {
            Some((name, value)) => (name.to_owned(), Some(value.to_owned())),
            None => (define.clone(), None),
        });
    }
    Ok(elaborate_sv_args(args.source.sv_args(), &opts)?)
}
