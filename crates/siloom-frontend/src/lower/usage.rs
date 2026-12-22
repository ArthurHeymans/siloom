//! Which values and registers anything reads, and how often.

use crate::affine::{effective_shift_affine, try_fold_affine_cmp};
use crate::bsram::Memories;
use crate::dff_opt::{ExtractedDffCtrl, unwrap_clock_spec};
use std::borrow::Cow;
use svlang::netlist::{NetOp, Netlist as SvNetlist, StateId, ValueId, ValueKind};

/// Everything that reads values besides the values themselves.
pub(super) struct Roots<'a> {
    pub(super) sv: &'a SvNetlist,
    pub(super) black_box_inputs: &'a [ValueId],
    pub(super) memories: &'a Memories,
    /// Controls of each register, by state.
    pub(super) controls: &'a [ExtractedDffCtrl],
    pub(super) extended_dffs: bool,
}

pub(super) struct Usage {
    /// Whether an output, a black box or a memory depends on each state.
    pub(super) live_states: Vec<bool>,
    /// The live states that become registers, not part of a block RAM.
    pub(super) registers: Vec<StateId>,
    /// Reads of each value by live logic. A read by a port or a cell counts
    /// twice, so that a value with one use is private to the logic using it.
    pub(super) uses: Vec<u32>,
}

impl Roots<'_> {
    /// The usage, and whether each value is live.
    pub(super) fn usage(&self) -> (Usage, Vec<bool>) {
        let (live, live_states) = self.liveness();
        let registers: Vec<StateId> = (0..live_states.len() as u32)
            .map(StateId)
            .filter(|s| live_states[s.0 as usize] && !self.memories.states.contains(s))
            .collect();
        let uses = self.count_uses(&live, &registers);
        let usage = Usage {
            live_states,
            registers,
            uses,
        };
        (usage, live)
    }

    /// Values that ports, black boxes and memories read.
    fn fixed(&self) -> Vec<ValueId> {
        let mut roots: Vec<ValueId> = self.sv.outputs.iter().map(|out| out.value).collect();
        roots.extend(self.black_box_inputs);
        for plan in &self.memories.block {
            if let Some(wp) = plan.write {
                roots.extend([wp.wr_clk, wp.wr_en, wp.wr_addr, wp.wr_data]);
            }
            for rp in &plan.reads {
                roots.extend([rp.rd_clk, rp.rd_addr]);
                roots.extend(rp.rd_en.map(|(enable, _)| enable));
            }
        }
        for plan in &self.memories.dist {
            let wp = &plan.write;
            roots.extend([wp.wr_clk, wp.wr_en, wp.wr_addr, wp.wr_data]);
            roots.extend(plan.reads.iter().map(|rp| rp.rd_addr));
        }
        roots
    }

    /// Values that the register of `state` reads.
    fn register_inputs(&self, state: StateId) -> Vec<ValueId> {
        let st = &self.sv.states[state.0 as usize];
        let ctrl = &self.controls[state.0 as usize];
        let mut inputs = vec![ctrl.data];
        inputs.extend(
            st.clock
                .map(|clk| unwrap_clock_spec(self.sv, clk, self.extended_dffs).0),
        );
        inputs.extend(st.async_reset.iter().flat_map(|ar| [ar.signal, ar.value]));
        inputs.extend(ctrl.ce_terms.iter().map(|&(enable, _)| enable));
        inputs.extend(ctrl.sync_rst.as_ref().map(|&(reset, _, _)| reset));
        inputs
    }

    /// Backward reachability, so that dead registers and the muxes that became
    /// register controls are never bit-blasted.
    fn liveness(&self) -> (Vec<bool>, Vec<bool>) {
        let (sv, memories) = (self.sv, self.memories);
        let mut live = vec![false; sv.values.len()];
        let mut live_states = vec![false; sv.states.len()];
        for state in &memories.states {
            live_states[state.0 as usize] = true;
        }
        let mut pending = self.fixed();
        let dist_reads = memories.dist.iter().flat_map(|plan| &plan.reads);
        pending.extend(dist_reads.map(|rp| rp.mem_read_vid));
        while let Some(v) = pending.pop() {
            if std::mem::replace(&mut live[v.0 as usize], true) {
                continue;
            }
            match &sv.values[v.0 as usize].kind {
                ValueKind::Op { op, args } => match memories.masked_read(sv, v) {
                    Some(read) => pending.push(read),
                    None => pending.extend(operands(sv, op, args).iter()),
                },
                ValueKind::MemRead { addr, .. } if !memories.block_reads.contains(&v) => {
                    pending.push(*addr);
                }
                ValueKind::StateOut(state)
                    if !std::mem::replace(&mut live_states[state.0 as usize], true) =>
                {
                    pending.extend(self.register_inputs(*state));
                }
                _ => {}
            }
        }
        (live, live_states)
    }

    fn count_uses(&self, live: &[bool], registers: &[StateId]) -> Vec<u32> {
        let sv = self.sv;
        let mut uses = vec![0u32; sv.values.len()];
        let mut add = |v: ValueId, n: u32| {
            let uses = &mut uses[v.0 as usize];
            *uses = uses.saturating_add(n);
        };
        let register_inputs = registers.iter().flat_map(|&s| self.register_inputs(s));
        for v in self.fixed().into_iter().chain(register_inputs) {
            add(v, 2);
        }
        for (v, _) in sv.values.iter().zip(live).filter(|&(_, &live)| live) {
            if let ValueKind::Op { op, args } = &v.kind {
                for &arg in operands(sv, op, args).iter() {
                    add(arg, 1);
                }
            }
        }
        uses
    }
}

/// Operands that the lowered form of an operation reads.
fn operands<'a>(sv: &SvNetlist, op: &NetOp, args: &'a [ValueId]) -> Cow<'a, [ValueId]> {
    if args.len() == 2 && try_fold_affine_cmp(sv, op, args[0], args[1]).is_some() {
        return Cow::Borrowed(&[]);
    }
    match effective_shift_affine(sv, op, args) {
        Some((index, _, _)) => Cow::Owned(vec![args[0], index]),
        None => Cow::Borrowed(args),
    }
}
