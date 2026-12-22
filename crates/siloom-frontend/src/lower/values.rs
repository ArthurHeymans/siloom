//! Logic of every value, as [`super::plan`] decided.

use super::plan::{AddSub, BidirShift, MuxChain, RightShift, SharedArith, SignFill, ValuePlan};
use super::{Leaves, Plan, Source, ValueBits, strip_noop_cast};
use crate::FrontendError;
use crate::affine::{effective_shift_affine, try_fold_affine_cmp};
use crate::blaster::{Blaster, ONE, ZERO};
use rustc_hash::FxHashMap;
use siloom_ir::Signal;
use svlang::BitState;
use svlang::netlist::{FreeKind, NetOp, Netlist as SvNetlist, ValueId, ValueKind};

/// Lower all live values, in the topological order that `svlang` has them in.
pub(super) fn emit(
    b: &mut Blaster<'_>,
    src: Source<'_>,
    plan: &Plan,
    leaves: &Leaves,
) -> Result<ValueBits, FrontendError> {
    let values = &src.sv.values;
    let mut emitter = Emitter {
        b,
        src,
        plan,
        leaves,
        bits: ValueBits(Vec::with_capacity(values.len())),
        less_than: FxHashMap::default(),
    };
    for (v, value) in (0..).map(ValueId).zip(values) {
        let bits = emitter.value(v)?;
        debug_assert!(
            !plan.values[v.0 as usize].is_emitted() || bits.len() == value.width as usize
        );
        emitter.bits.0.push(bits);
    }
    Ok(emitter.bits)
}

struct Emitter<'a, 'b> {
    b: &'a mut Blaster<'b>,
    src: Source<'a>,
    plan: &'a Plan,
    leaves: &'a Leaves,
    bits: ValueBits,
    /// `(a, b) -> (is_signed, a < b)`, so that signed and unsigned comparisons
    /// of the same operands share a carry chain.
    less_than: FxHashMap<(ValueId, ValueId), (bool, Signal)>,
}

impl Emitter<'_, '_> {
    fn value(&mut self, v: ValueId) -> Result<Vec<Signal>, FrontendError> {
        match self.plan.values[v.0 as usize] {
            ValuePlan::Dead | ValuePlan::ChainLink | ValuePlan::Absorbed => Ok(Vec::new()),
            ValuePlan::AddSub(plan) => self.add_sub(plan),
            ValuePlan::SharedArith(plan) => self.shared_arith(plan),
            ValuePlan::BidirShift(plan) => {
                self.bidir_shift(plan)?;
                self.operator(v)
            }
            ValuePlan::Operator => self.operator(v),
        }
    }

    fn add_sub(&mut self, plan: AddSub) -> Result<Vec<Signal>, FrontendError> {
        let is_add = self.active_high(plan.sel, plan.sel_is_add)?;
        self.b
            .alu_addsub_chain(&self.bits[plan.a], &self.bits[plan.b], is_add)
    }

    fn shared_arith(&mut self, plan: SharedArith) -> Result<Vec<Signal>, FrontendError> {
        match plan {
            SharedArith::Add {
                sel,
                common,
                b_t,
                b_f,
            } => {
                let rhs = self.mux(sel, b_t, b_f)?;
                Ok(self.b.ripple_add(&self.bits[common], &rhs, ZERO)?.0)
            }
            SharedArith::SubRhs {
                sel,
                common,
                b_t,
                b_f,
            } => {
                let rhs = self.mux(sel, b_t, b_f)?;
                Ok(self.b.ripple_sub(&self.bits[common], &rhs)?.0)
            }
            SharedArith::SubLhs {
                sel,
                a_t,
                a_f,
                common,
            } => {
                let lhs = self.mux(sel, a_t, a_f)?;
                Ok(self.b.ripple_sub(&lhs, &self.bits[common])?.0)
            }
            SharedArith::RightShift(RightShift {
                sel,
                sel_is_arith,
                data,
                sh,
            }) => {
                let is_arith = self.active_high(sel, sel_is_arith)?;
                let data = &self.bits[data];
                let fill = self.b.and2(is_arith, sign(data))?;
                self.b
                    .lower_right_shift_with_fill(data, &self.bits[sh], fill)
            }
        }
    }

    /// Give both shift arms of a mux chain the output of one barrel shifter.
    fn bidir_shift(&mut self, plan: BidirShift) -> Result<(), FrontendError> {
        let is_left = self.active_high(plan.sel_cond, plan.sel_is_left)?;
        let data = &self.bits[plan.data];
        let reversed: Vec<Signal> = data.iter().rev().copied().collect();
        let input = self.b.mux2_vec(is_left, &reversed, data)?;
        let is_arith = match plan.fill {
            SignFill::Never => ZERO,
            SignFill::Always => ONE,
            SignFill::When(sel, high) => self.active_high(sel, high)?,
        };
        let is_right = self.b.not1(is_left)?;
        let extends = self.b.and2(is_right, is_arith)?;
        let fill = self.b.and2(extends, sign(&self.bits[plan.data]))?;
        let shifted = self
            .b
            .lower_right_shift_with_fill(&input, &self.bits[plan.sh], fill)?;
        let arms = &mut self.bits.0;
        arms[plan.shl_arm.0 as usize] = shifted.iter().rev().copied().collect();
        arms[plan.shr_arm.0 as usize] = shifted;
        Ok(())
    }

    fn operator(&mut self, v: ValueId) -> Result<Vec<Signal>, FrontendError> {
        let Source { sv, opts, .. } = self.src;
        let value = &sv.values[v.0 as usize];
        let width = value.width as usize;
        let unsupported = |what: String| Err(FrontendError::Unsupported(what));
        match &value.kind {
            ValueKind::Input(index) => Ok(self.leaves.inputs[*index].clone()),
            ValueKind::StateOut(state) => Ok(self.leaves.states[state.0 as usize].clone()),
            ValueKind::Const(value) => {
                let bit = |i| match value.bit_state(i) {
                    BitState::One => ONE,
                    // 2-state FPGA synthesis lowers X/Z don't-care constants to 0.
                    BitState::Zero | BitState::X | BitState::Z => ZERO,
                };
                Ok((0..width as u32).map(bit).collect())
            }
            ValueKind::Op { op, args } => {
                if let Some(chain) = MuxChain::from_root(sv, &self.plan.values, v) {
                    return self.b.lower_mux_chain(sv, chain, &self.bits.0);
                }
                if let Some(read) = self.plan.memories.masked_read(sv, v) {
                    return Ok(self.bits[read].clone());
                }
                self.operation(op, args, width)
            }
            ValueKind::MemRead { .. } => {
                if let Some(bits) = self.leaves.cell_outputs.get(&v) {
                    Ok(bits.clone())
                } else if self.plan.memories.block_reads.contains(&v) {
                    // Only the register that the block RAM absorbed reads it.
                    Ok(vec![ZERO; width])
                } else {
                    unsupported("unblasted memory read is not supported".into())
                }
            }
            ValueKind::Sampled(_) => {
                unsupported("SVA sampled-value expression is not synthesizable".into())
            }
            ValueKind::Undriven(index) => {
                let signal = &sv.undriven[*index];
                if let Some(bits) = self.leaves.cell_outputs.get(&v) {
                    Ok(bits.clone())
                } else if opts.undriven_as_zero && signal.free == FreeKind::Undriven {
                    // Only what nothing drives: an output a black box
                    // failed to provide or a formal free variable is
                    // still an error.
                    Ok(vec![ZERO; width])
                } else {
                    unsupported(format!(
                        "undriven signal `{}`[{}:{}] ({:?})",
                        signal.signal, signal.hi, signal.lo, signal.free
                    ))
                }
            }
        }
    }

    fn operation(
        &mut self,
        op: &NetOp,
        args: &[ValueId],
        width: usize,
    ) -> Result<Vec<Signal>, FrontendError> {
        let sv = self.src.sv;
        if let &[lhs, rhs] = args {
            if let Some(result) = try_fold_affine_cmp(sv, op, lhs, rhs) {
                return Ok(vec![if result { ONE } else { ZERO }]);
            }
            let widths = [lhs, rhs].map(|v| sv.values[v.0 as usize].width);
            let comparison = match op {
                NetOp::ULt => Some((false, false)),
                NetOp::SLt => Some((true, false)),
                // `a <= b` iff `!(b < a)`
                NetOp::ULe => Some((false, true)),
                NetOp::SLe => Some((true, true)),
                _ => None,
            };
            if let Some((signed, inverted)) = comparison
                && widths[0] >= 2
                && widths[0] == widths[1]
            {
                return self.comparison(op, [lhs, rhs], signed, inverted);
            }
        }
        if let Some((index, stride, offset)) = effective_shift_affine(sv, op, args) {
            let data = &self.bits[args[0]];
            let index_bits = &self.bits[index];
            return self
                .b
                .lower_affine_shift(op, data, index, index_bits, stride, offset, width);
        }
        self.b.lower_op(op, args, width, &self.bits.0)
    }

    /// `lhs < rhs`, or the inverse of `rhs < lhs` for the `inverted` operators.
    fn comparison(
        &mut self,
        op: &NetOp,
        args: [ValueId; 2],
        signed: bool,
        inverted: bool,
    ) -> Result<Vec<Signal>, FrontendError> {
        let [lhs, rhs] = match inverted {
            true => [args[1], args[0]],
            false => args,
        };
        let (lhs, rhs) = strip_cmp_ext(self.src.sv, lhs, rhs, signed);
        let Some(&(known_signed, known)) = self.less_than.get(&(lhs, rhs)) else {
            let result = self.b.lower_op(op, &args, 1, &self.bits.0)?;
            let less = if inverted {
                self.b.not1(result[0])?
            } else {
                result[0]
            };
            self.less_than.insert((lhs, rhs), (signed, less));
            return Ok(result);
        };
        let mut less = known;
        if known_signed != signed {
            // The two orders differ exactly when the signs do.
            let (a, b) = (sign(&self.bits[lhs]), sign(&self.bits[rhs]));
            let differ = self.b.xor2(a, b)?;
            less = self.b.mux2(differ, if signed { a } else { b }, known)?;
        }
        Ok(vec![if inverted { self.b.not1(less)? } else { less }])
    }

    /// `sel ? t : f`
    fn mux(&mut self, sel: ValueId, t: ValueId, f: ValueId) -> Result<Vec<Signal>, FrontendError> {
        self.b
            .mux2_vec(self.bits[sel][0], &self.bits[t], &self.bits[f])
    }

    fn active_high(&mut self, v: ValueId, high: bool) -> Result<Signal, FrontendError> {
        let signal = self.bits[v][0];
        if high {
            Ok(signal)
        } else {
            self.b.not1(signal)
        }
    }
}

fn sign(bits: &[Signal]) -> Signal {
    bits.last().copied().unwrap_or(ZERO)
}

/// Unwrap matching `SignExt` (when `signed`) or `ZeroExt` (when `!signed`) on a
/// pair of comparison operands when both originate from the same narrower width.
fn strip_cmp_ext(sv: &SvNetlist, a: ValueId, b: ValueId, signed: bool) -> (ValueId, ValueId) {
    let a = strip_noop_cast(sv, a);
    let b = strip_noop_cast(sv, b);
    let peel = |v: ValueId| -> Option<ValueId> {
        match &sv.values[v.0 as usize].kind {
            ValueKind::Op {
                op: NetOp::SignExt { .. },
                args,
            } if signed && args.len() == 1 => Some(strip_noop_cast(sv, args[0])),
            ValueKind::Op {
                op: NetOp::ZeroExt { .. },
                args,
            } if !signed && args.len() == 1 => Some(strip_noop_cast(sv, args[0])),
            _ => None,
        }
    };
    if let (Some(na), Some(nb)) = (peel(a), peel(b))
        && sv.values[na.0 as usize].width >= 2
        && sv.values[na.0 as usize].width == sv.values[nb.0 as usize].width
    {
        return (na, nb);
    }
    (a, b)
}
