//! Decide how each word-level value becomes gates before any gate is emitted.
//!
//! Most values are lowered by their own operator. The recognizers here find
//! groups of values that one shared circuit computes: mux chains, add/subtract
//! pairs, arithmetic on a selected operand, and shifts in both directions. They
//! run in that order, and a value belongs to at most one group.

use super::{mux_args, noop_cast_operand, strip_noop_cast};
use crate::affine::effective_shift_affine;
use crate::blaster::Blaster;
use crate::bsram::Memories;
use svlang::netlist::{NetOp, Netlist as SvNetlist, ValueId, ValueKind};

/// `sel ? a + b : a - b`, or the other way round, on one carry chain.
#[derive(Debug, Clone, Copy)]
pub(super) struct AddSub {
    pub(super) sel: ValueId,
    pub(super) a: ValueId,
    pub(super) b: ValueId,
    /// Whether `sel` selects the sum.
    pub(super) sel_is_add: bool,
}

/// Two arms of a mux that differ in one operand, or in how they fill a shift.
#[derive(Debug, Clone, Copy)]
pub(super) enum SharedArith {
    /// `common + (sel ? b_t : b_f)`
    Add {
        sel: ValueId,
        common: ValueId,
        b_t: ValueId,
        b_f: ValueId,
    },
    /// `common - (sel ? b_t : b_f)`
    SubRhs {
        sel: ValueId,
        common: ValueId,
        b_t: ValueId,
        b_f: ValueId,
    },
    /// `(sel ? a_t : a_f) - common`
    SubLhs {
        sel: ValueId,
        a_t: ValueId,
        a_f: ValueId,
        common: ValueId,
    },
    RightShift(RightShift),
}

/// `sel ? data >>> sh : data >> sh` (or reversed): one right barrel shifter
/// with `fill = (sel_is_arith ? sel : !sel) & data[MSB]`.
#[derive(Debug, Clone, Copy)]
pub(super) struct RightShift {
    pub(super) sel: ValueId,
    pub(super) sel_is_arith: bool,
    pub(super) data: ValueId,
    pub(super) sh: ValueId,
}

/// When a right shift fills with the sign bit.
#[derive(Debug, Clone, Copy)]
pub(super) enum SignFill {
    Never,
    Always,
    /// While this value is high (`true`) or low (`false`).
    When(ValueId, bool),
}

/// A left and a right shift of the same data by the same amount in two arms of
/// a mux chain (e.g. a RISC-V ALU `case (funct3)`): reverse `data` on left
/// shift, run one right barrel shifter, and wire-reverse the output for the
/// left-shift arm.
#[derive(Debug, Clone, Copy)]
pub(super) struct BidirShift {
    pub(super) shl_arm: ValueId,
    pub(super) shr_arm: ValueId,
    pub(super) sel_cond: ValueId,
    pub(super) sel_is_left: bool,
    pub(super) fill: SignFill,
    pub(super) data: ValueId,
    pub(super) sh: ValueId,
}

#[derive(Debug, Clone, Copy)]
pub(super) enum ValuePlan {
    /// Nothing reads it.
    Dead,
    /// Lowered by its operator. A mux whose false arm is a [`Self::ChainLink`]
    /// is the root of a chain.
    Operator,
    /// False arm of the mux that is its only user; lowered with the chain's root.
    ChainLink,
    /// Computed inside the group that its only user belongs to.
    Absorbed,
    AddSub(AddSub),
    SharedArith(SharedArith),
    /// Root of a mux chain with a bidirectional shifter.
    BidirShift(BidirShift),
}

impl ValuePlan {
    /// Whether the value gets signals of its own.
    pub(super) fn is_emitted(self) -> bool {
        !matches!(self, Self::Dead | Self::ChainLink | Self::Absorbed)
    }
}

/// What the recognizers know about the netlist.
pub(super) struct Planner<'a> {
    pub(super) sv: &'a SvNetlist,
    pub(super) memories: &'a Memories,
    /// See [`super::usage::Usage::uses`].
    pub(super) uses: &'a [u32],
    /// Knows which operations the target has a circuit for.
    pub(super) blaster: &'a Blaster<'a>,
}

type Plans = [ValuePlan];

/// Muxes that select the first arm whose condition holds.
pub(crate) struct MuxChain {
    /// `(condition, value)` by priority.
    pub(crate) arms: Vec<(ValueId, ValueId)>,
    pub(crate) default: ValueId,
}

impl MuxChain {
    /// The chain that `root` is the root of, or `None` if it is not a mux or
    /// has no [`ValuePlan::ChainLink`].
    pub(super) fn from_root(sv: &SvNetlist, plans: &[ValuePlan], root: ValueId) -> Option<Self> {
        let is_link = |v: ValueId| matches!(plans[v.0 as usize], ValuePlan::ChainLink);
        let [cond, value, mut default] = mux_args(sv, root)?;
        if !is_link(default) {
            return None;
        }
        let mut arms = vec![(cond, value)];
        while is_link(default)
            && let Some([cond, value, next]) = mux_args(sv, default)
        {
            arms.push((cond, value));
            default = next;
        }
        Some(Self { arms, default })
    }
}

/// Operator and operands of a two-operand value.
fn binary(sv: &SvNetlist, v: ValueId) -> Option<(&NetOp, [ValueId; 2])> {
    match &sv.values[v.0 as usize].kind {
        ValueKind::Op { op, args } => Some((op, args.as_slice().try_into().ok()?)),
        _ => None,
    }
}

/// An arm of a mux without its width-preserving wrappers.
struct Arm {
    producer: ValueId,
    /// The producer and its wrappers, none of which anything else reads.
    chain: Vec<ValueId>,
}

impl Planner<'_> {
    pub(super) fn plan(&self, live: &[bool]) -> Vec<ValuePlan> {
        let initial = |&live: &bool| match live {
            true => ValuePlan::Operator,
            false => ValuePlan::Dead,
        };
        let mut plans: Vec<ValuePlan> = live.iter().map(initial).collect();
        self.link_mux_chains(&mut plans);
        self.find_add_sub(&mut plans);
        self.find_shared_arith(&mut plans);
        self.find_bidir_shifts(&mut plans);
        plans
    }

    fn ids(&self) -> impl Iterator<Item = ValueId> + use<> {
        (0..self.sv.values.len() as u32).map(ValueId)
    }

    fn width(&self, v: ValueId) -> u32 {
        self.sv.values[v.0 as usize].width
    }

    /// Whether only one live operation reads `v`.
    fn is_private(&self, plans: &Plans, v: ValueId) -> bool {
        is_live(plans, v) && self.uses[v.0 as usize] == 1
    }

    fn strip(&self, v: ValueId) -> ValueId {
        strip_noop_cast(self.sv, v)
    }

    /// Unwrap `v`, if it and everything on the way is live and used only once,
    /// so that absorbing the arm cannot leave a live wrapper without signals.
    fn single_use_arm(&self, plans: &Plans, v: ValueId) -> Option<Arm> {
        let mut chain = Vec::new();
        let mut producer = v;
        loop {
            if !self.is_private(plans, producer) {
                return None;
            }
            chain.push(producer);
            match noop_cast_operand(self.sv, producer) {
                Some(arg) => producer = arg,
                None => return Some(Arm { producer, chain }),
            }
        }
    }

    /// Link single-use `Mux(c, t, Mux(...))` so the root lowers as a decoded
    /// binary mux tree or balanced O(log N) priority-mux tree instead of an
    /// O(N)-deep linear chain.
    fn link_mux_chains(&self, plans: &mut Plans) {
        for v in self.ids() {
            if is_live(plans, v)
                && let Some([_, _, next]) = mux_args(self.sv, v)
                && self.is_private(plans, next)
                && self.memories.masked_read(self.sv, next).is_none()
                && mux_args(self.sv, next).is_some()
            {
                plans[next.0 as usize] = ValuePlan::ChainLink;
            }
        }
    }

    /// Merge single-use `Mux(sel, Add(a, b), Sub(a, b))` (or reversed) into one
    /// `ALU_MODE = "2"` (`ADDSUB`) chain.
    fn find_add_sub(&self, plans: &mut Plans) {
        for v in self.ids() {
            let supported = self.blaster.supports_addsub(self.width(v) as usize);
            if !supported || !matches!(plans[v.0 as usize], ValuePlan::Operator) {
                continue;
            }
            let Some([sel, t, f]) = mux_args(self.sv, v) else {
                continue;
            };
            if !self.is_private(plans, t) || !self.is_private(plans, f) {
                continue;
            }
            let (sub, sel_is_add) = match (binary(self.sv, t), binary(self.sv, f)) {
                (Some((NetOp::Add, add)), Some((NetOp::Sub, sub))) if same_operands(add, sub) => {
                    (sub, true)
                }
                (Some((NetOp::Sub, sub)), Some((NetOp::Add, add))) if same_operands(add, sub) => {
                    (sub, false)
                }
                _ => continue,
            };
            absorb(plans, &[t, f]);
            plans[v.0 as usize] = ValuePlan::AddSub(AddSub {
                sel,
                a: sub[0],
                b: sub[1],
                sel_is_add,
            });
        }
    }

    /// Merge single-use arms that differ in one operand, such as
    /// `Mux(sel, Add(a, b), Add(a, c))`, into `a + mux(sel, b, c)`.
    fn find_shared_arith(&self, plans: &mut Plans) {
        for v in self.ids() {
            if !matches!(
                plans[v.0 as usize],
                ValuePlan::Operator | ValuePlan::ChainLink
            ) {
                continue;
            }
            let Some([sel, t, f]) = mux_args(self.sv, v) else {
                continue;
            };
            let Some(t) = self.single_use_arm(plans, t) else {
                continue;
            };
            let Some(f) = self.single_use_arm(plans, f) else {
                continue;
            };
            if is_absorbed(plans, t.producer) || is_absorbed(plans, f.producer) {
                continue;
            }
            if let Some(shared) = self.shared_arith(plans, v, sel, t.producer, f.producer) {
                absorb(plans, &t.chain);
                absorb(plans, &f.chain);
                plans[v.0 as usize] = ValuePlan::SharedArith(shared);
            }
        }
    }

    fn shared_arith(
        &self,
        plans: &Plans,
        v: ValueId,
        sel: ValueId,
        t: ValueId,
        f: ValueId,
    ) -> Option<SharedArith> {
        let width = self.width(v);
        let carry = self.blaster.prefers_carry(width as usize);
        let (t_op, t_args) = binary(self.sv, t)?;
        let (f_op, f_args) = binary(self.sv, f)?;
        let ([t0, t1], [f0, f1]) = (t_args.map(|a| self.strip(a)), f_args.map(|a| self.strip(a)));
        match (t_op, f_op) {
            (NetOp::Add, NetOp::Add) if carry => {
                let (common, b_t, b_f) = if t0 == f0 {
                    (t0, t1, f1)
                } else if t0 == f1 {
                    (t0, t1, f0)
                } else if t1 == f0 {
                    (t1, t0, f1)
                } else if t1 == f1 {
                    (t1, t0, f0)
                } else {
                    return None;
                };
                Some(SharedArith::Add {
                    sel,
                    common,
                    b_t,
                    b_f,
                })
            }
            (NetOp::Sub, NetOp::Sub) if carry && t0 == f0 => Some(SharedArith::SubRhs {
                sel,
                common: t0,
                b_t: t1,
                b_f: f1,
            }),
            (NetOp::Sub, NetOp::Sub) if carry && t1 == f1 => Some(SharedArith::SubLhs {
                sel,
                a_t: t0,
                a_f: f0,
                common: t1,
            }),
            (NetOp::AShr, NetOp::LShr) | (NetOp::LShr, NetOp::AShr)
                if width >= 4
                    && effective_shift_affine(self.sv, t_op, &t_args).is_none()
                    && effective_shift_affine(self.sv, f_op, &f_args).is_none()
                    && (t0, t1) == (f0, f1)
                    && is_live(plans, t0)
                    && plans[t1.0 as usize].is_emitted()
                    && self.width(t0) == width =>
            {
                Some(SharedArith::RightShift(RightShift {
                    sel,
                    sel_is_arith: matches!(t_op, NetOp::AShr),
                    data: t0,
                    sh: t1,
                }))
            }
            _ => None,
        }
    }

    fn find_bidir_shifts(&self, plans: &mut Plans) {
        for v in self.ids() {
            let width = self.width(v);
            if width < 8 || !matches!(plans[v.0 as usize], ValuePlan::Operator) {
                continue;
            }
            let Some(MuxChain { arms, default }) = MuxChain::from_root(self.sv, plans, v) else {
                continue;
            };
            // Arms that no other group has claimed.
            let values = arms.iter().map(|&(_, value)| value).chain([default]);
            let candidates: Vec<(usize, Arm)> = values
                .enumerate()
                .filter_map(|(i, arm)| Some((i, self.single_use_arm(plans, arm)?)))
                .filter(|(_, arm)| !arm.chain.iter().any(|&c| is_absorbed(plans, c)))
                .collect();
            let left = candidates.iter().find_map(|(i, arm)| {
                let (op @ NetOp::Shl, args) = binary(self.sv, arm.producer)? else {
                    return None;
                };
                let [data, sh] = args.map(|a| self.strip(a));
                let dynamic =
                    !matches!(self.sv.values[args[1].0 as usize].kind, ValueKind::Const(_))
                        && effective_shift_affine(self.sv, op, &args).is_none();
                let usable = is_live(plans, data)
                    && plans[sh.0 as usize].is_emitted()
                    && self.width(data) == width;
                (dynamic && usable).then_some((*i, arm, data, sh))
            });
            let Some((left_index, left, data, sh)) = left else {
                continue;
            };
            let right = candidates.iter().find_map(|(i, arm)| {
                let fill = self.right_shift_fill(plans, arm.producer, data, sh)?;
                (*i != left_index).then_some((*i, arm, fill))
            });
            let Some((right_index, right, fill)) = right else {
                continue;
            };
            absorb(plans, &left.chain);
            absorb(plans, &right.chain);
            plans[v.0 as usize] = ValuePlan::BidirShift(BidirShift {
                shl_arm: left.chain[0],
                shr_arm: right.chain[0],
                // The default arm is last, so the earlier arm has a condition.
                sel_cond: arms[left_index.min(right_index)].0,
                sel_is_left: left_index < right_index,
                fill,
                data,
                sh,
            });
        }
    }

    /// How `v` fills, if it shifts `data` right by the variable amount `sh`.
    fn right_shift_fill(
        &self,
        plans: &Plans,
        v: ValueId,
        data: ValueId,
        sh: ValueId,
    ) -> Option<SignFill> {
        if let ValuePlan::SharedArith(SharedArith::RightShift(shift)) = plans[v.0 as usize] {
            return ((shift.data, shift.sh) == (data, sh))
                .then_some(SignFill::When(shift.sel, shift.sel_is_arith));
        }
        let (op, args) = binary(self.sv, v)?;
        let fill = match op {
            NetOp::LShr => SignFill::Never,
            NetOp::AShr => SignFill::Always,
            _ => return None,
        };
        let same = args.map(|a| self.strip(a)) == [data, sh];
        (same && effective_shift_affine(self.sv, op, &args).is_none()).then_some(fill)
    }
}

fn is_live(plans: &Plans, v: ValueId) -> bool {
    !matches!(plans[v.0 as usize], ValuePlan::Dead)
}

fn is_absorbed(plans: &Plans, v: ValueId) -> bool {
    matches!(plans[v.0 as usize], ValuePlan::Absorbed)
}

fn absorb(plans: &mut Plans, values: &[ValueId]) {
    for v in values {
        plans[v.0 as usize] = ValuePlan::Absorbed;
    }
}

fn same_operands([a0, a1]: [ValueId; 2], [b0, b1]: [ValueId; 2]) -> bool {
    (a0 == b0 && a1 == b1) || (a0 == b1 && a1 == b0)
}
