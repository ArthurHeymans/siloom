//! Lowering elaborated `svlang` word-level RTL netlists to gate-level [`siloom_ir::Netlist`].
//!
//! [`lower`] first decides what becomes of every memory, register and value,
//! and then emits cells in a fixed order. The planning half never changes the
//! netlist, and the emitting half never looks for a better circuit.

mod black_boxes;
mod memories;
mod plan;
mod ports;
mod registers;
mod usage;
mod values;

pub(crate) use black_boxes::BlackBoxes;
pub(crate) use plan::MuxChain;

use crate::blaster::Blaster;
use crate::bsram::Memories;
use crate::pads::Pad;
use crate::{FrontendError, FrontendOptions, dff_opt};
use dff_opt::ExtractedDffCtrl;
use plan::ValuePlan;
use rustc_hash::FxHashMap;
use siloom_ir::{Netlist, PortRange, Signal};
use std::num::NonZeroUsize;
use std::ops::Index;
use svlang::netlist::{NetOp, Netlist as SvNetlist, StateId, ValueId, ValueKind};
use svlang::semantic::elab_ir::{ElaboratedDesign, RtlType, SymbolId};
use usage::Usage;

/// What to lower, and for which target.
#[derive(Clone, Copy)]
pub(crate) struct Source<'a> {
    pub(crate) sv: &'a SvNetlist,
    pub(crate) design: &'a ElaboratedDesign,
    /// Definitions whose instances stay cells.
    pub(crate) black_boxes: &'a [String],
    pub(crate) pads: &'a [Pad],
    pub(crate) opts: &'a FrontendOptions,
}

/// What becomes of every part of the word-level netlist.
struct Plan {
    memories: Memories,
    /// Controls of each register, by state.
    controls: Vec<ExtractedDffCtrl>,
    usage: Usage,
    values: Vec<ValuePlan>,
}

/// Signals of each lowered value; none for a value that is not emitted.
struct ValueBits(Vec<Vec<Signal>>);

impl Index<ValueId> for ValueBits {
    type Output = Vec<Signal>;

    fn index(&self, v: ValueId) -> &Vec<Signal> {
        &self.0[v.0 as usize]
    }
}

/// Signals of the values that cells drive rather than logic. Their nets exist
/// before the logic that reads them, and their cells come after it.
struct Leaves {
    /// Fabric side of each input port.
    inputs: Vec<Vec<Signal>>,
    /// Q of each live state.
    states: Vec<Vec<Signal>>,
    /// Outputs of memories and black boxes.
    cell_outputs: FxHashMap<ValueId, Vec<Signal>>,
}

pub(crate) fn lower(src: Source<'_>) -> Result<Netlist, FrontendError> {
    let Source { sv, opts, .. } = src;
    let boxes = BlackBoxes::find(sv, src.design, src.black_boxes);
    let box_inputs = boxes.input_values();
    let memories = Memories::infer(sv, opts.target, &box_inputs)?;
    let mut b = Blaster::new(
        &sv.top,
        &opts.lib,
        opts.target.alu_carry_chains.map(NonZeroUsize::get),
        opts.target.dsp,
    )?;
    let plan = plan(src, &box_inputs, memories, &b);

    let mut cell_outputs = memories::add_output_nets(&mut b, sv, &plan.memories);
    cell_outputs.extend(boxes.add_output_nets(&mut b, src)?);
    let leaves = Leaves {
        cell_outputs,
        inputs: ports::emit_inputs(&mut b, src)?,
        states: registers::add_output_nets(&mut b, src, &plan)?,
    };
    let bits = values::emit(&mut b, src, &plan, &leaves)?;
    registers::emit(&mut b, src, &plan, &leaves, &bits)?;
    boxes.emit(&mut b, &bits)?;
    memories::emit(&mut b, sv, &plan.memories, &leaves, &bits)?;
    ports::emit_outputs(&mut b, src, &leaves, &bits)?;
    Ok(dff_opt::sweep_dead_cells(&b.nl))
}

fn plan(
    src: Source<'_>,
    black_box_inputs: &[ValueId],
    memories: Memories,
    b: &Blaster<'_>,
) -> Plan {
    let Source { sv, opts, .. } = src;
    let extended_dffs = opts.target.extended_dffs;
    let controls: Vec<_> = (0..sv.states.len() as u32)
        .map(|si| match extended_dffs {
            true => dff_opt::extract_dff_ctrl(sv, StateId(si)),
            false => ExtractedDffCtrl::none(sv, StateId(si)),
        })
        .collect();
    let (usage, live) = usage::Roots {
        sv,
        black_box_inputs,
        memories: &memories,
        controls: &controls,
        extended_dffs,
    }
    .usage();
    let values = plan::Planner {
        sv,
        memories: &memories,
        uses: &usage.uses,
        blaster: b,
    }
    .plan(&live);
    Plan {
        memories,
        controls,
        usage,
        values,
    }
}

/// Operand of `v`, if `v` is an identity width-preserving wrapper:
/// `CastFourState`, same-width `ZeroExt`/`SignExt` or full-width `Slice { lo: 0 }`.
fn noop_cast_operand(sv: &SvNetlist, v: ValueId) -> Option<ValueId> {
    let value = &sv.values[v.0 as usize];
    let ValueKind::Op { op, args } = &value.kind else {
        return None;
    };
    let &[arg] = args.as_slice() else {
        return None;
    };
    let is_noop = match op {
        NetOp::CastFourState { .. } => true,
        NetOp::ZeroExt { .. } | NetOp::SignExt { .. } | NetOp::Slice { lo: 0, .. } => {
            sv.values[arg.0 as usize].width == value.width
        }
        _ => false,
    };
    is_noop.then_some(arg)
}

/// Strip every [`noop_cast_operand`] wrapper, so resource sharing matches
/// across `$signed(...)` and type-cast boundaries.
pub(crate) fn strip_noop_cast(sv: &SvNetlist, mut v: ValueId) -> ValueId {
    while let Some(arg) = noop_cast_operand(sv, v) {
        v = arg;
    }
    v
}

/// `[condition, true arm, false arm]` of `v`, if it is a mux.
pub(crate) fn mux_args(sv: &SvNetlist, v: ValueId) -> Option<[ValueId; 3]> {
    match &sv.values[v.0 as usize].kind {
        ValueKind::Op {
            op: NetOp::Mux,
            args,
        } => args.as_slice().try_into().ok(),
        _ => None,
    }
}

/// HDL range of top-level port `name` as the top module declares it.
fn top_port_range(d: &ElaboratedDesign, top: &str, name: &str) -> Result<PortRange, FrontendError> {
    let sym = d
        .instance_by_path(top)
        .and_then(|inst| d.instance(inst).symbol(name));
    symbol_range(d, sym)
}

/// HDL range of vector `sym` as declared: `[N-1:0]` unless it is a
/// one-dimensional vector, as Yosys `write_json` flattens a
/// multi-dimensional packed one. Its bits are named by it, as nextpnr names
/// a net's bits by its `offset` and `upto`.
fn symbol_range(d: &ElaboratedDesign, sym: Option<SymbolId>) -> Result<PortRange, FrontendError> {
    let Some(sym) = sym.map(|id| d.symbol(id)) else {
        return Ok(PortRange::default());
    };
    // svlang reports the outer range of `nib_t [0:1]` too, whose type is a
    // packed array of 4-bit elements.
    let bounds = matches!(sym.ty, RtlType::Integral { .. })
        .then_some(sym.packed_bounds)
        .flatten();
    let Some((left, right)) = bounds else {
        return Ok(PortRange::default());
    };
    let index = |i: i128| {
        i64::try_from(i).map_err(|_| {
            FrontendError::Unsupported(format!("`{}` index {i} is out of range", sym.full_path))
        })
    };
    Ok(PortRange::from_bounds(index(left)?, index(right)?))
}
