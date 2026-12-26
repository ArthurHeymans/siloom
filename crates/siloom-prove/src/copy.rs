//! Copies of a design inside a larger model.

use std::collections::BTreeMap;

use svlang::aiger::{self, Aig, FALSE, Init, Lit, Node, TRUE};

use crate::known::determined;

/// Something that does not work.
#[derive(Debug, Clone)]
pub(crate) enum Fault {
    /// These latches keep their start value.
    Frozen(Vec<Lit>),
    /// This literal has one value for ever.
    Stuck(Lit, bool),
}

impl Fault {
    /// `design` with this fault. Every variable keeps its meaning.
    pub(crate) fn applied_to(&self, design: &Aig) -> Aig {
        let mut faulty = design.clone();
        match *self {
            Self::Frozen(ref bits) => {
                for latch in &mut faulty.latches {
                    if bits.contains(&latch.lit) {
                        latch.next = latch.lit;
                    }
                }
            }
            Self::Stuck(lit, value) => {
                // `lit` may be the inverse of its node.
                let value = value ^ aiger::is_neg(lit);
                let node = lit & !1;
                match faulty.latches.iter_mut().find(|l| l.lit == node) {
                    Some(latch) => {
                        latch.init = if value { Init::One } else { Init::Zero };
                        latch.next = node;
                    }
                    None => {
                        let constant = if value { TRUE } else { FALSE };
                        faulty.nodes[aiger::var(node) as usize] = Node::And(constant, constant);
                    }
                }
            }
        }
        faulty
    }
}

/// Where the nodes of a design went, by variable.
pub(crate) struct Copy(Vec<Lit>);

impl Copy {
    /// Add `from` to `aig`. `inputs` maps inputs to literals that exist
    /// already; the others become new inputs.
    pub(crate) fn new(aig: &mut Aig, from: &Aig, inputs: &BTreeMap<Lit, Lit>) -> Self {
        let mut copy = Self(vec![FALSE; from.nodes.len()]);
        for latch in &from.latches {
            copy.0[aiger::var(latch.lit) as usize] = aig.latch(latch.init);
        }
        for (var, node) in from.nodes.iter().enumerate() {
            match *node {
                Node::And(a, b) => copy.0[var] = aig.and(copy.lit(a), copy.lit(b)),
                Node::Input => {
                    let shared = inputs.get(&((var as Lit) << 1)).copied();
                    copy.0[var] = shared.unwrap_or_else(|| aig.input());
                }
                Node::Const | Node::Latch => {}
            }
        }
        for latch in &from.latches {
            aig.set_next(copy.lit(latch.lit), copy.lit(latch.next));
        }
        copy
    }

    pub(crate) fn lit(&self, lit: Lit) -> Lit {
        self.0[aiger::var(lit) as usize] ^ (lit & 1)
    }
}

/// A design next to a variant of it.
pub(crate) struct Comparison {
    pub(crate) old: Copy,
    pub(crate) new: Copy,
    /// By variable of the old design, see [`determined`].
    known: Vec<Lit>,
}

impl Comparison {
    /// `chosen` tells the inputs that somebody drives from the ones that
    /// stand for unknown values.
    pub(crate) fn new(
        aig: &mut Aig,
        from: &Aig,
        old: Copy,
        new: Copy,
        chosen: impl Fn(Lit) -> bool,
    ) -> Self {
        let known = determined(aig, from, |lit| old.lit(lit), chosen);
        Self { old, new, known }
    }

    /// Whether the inputs so far determine `old` in the old design.
    pub(crate) fn is_known(&self, old: Lit) -> Lit {
        self.known[aiger::var(old) as usize]
    }

    /// Whether `old` is determined and `new` is something else.
    pub(crate) fn differs(&self, aig: &mut Aig, old: Lit, new: Lit) -> Lit {
        let differs = aig.xor(self.old.lit(old), self.new.lit(new));
        aig.and(self.is_known(old), differs)
    }
}
