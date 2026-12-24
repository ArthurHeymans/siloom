//! Which values follow from the inputs, and which are power-up garbage.

use svlang::aiger::{self, Aig, FALSE, Init, Lit, Node, TRUE};

/// For each node of `from`, a literal in `aig` that is true when the node's
/// value is determined, as an X-propagating simulator would find it.
///
/// `copy` maps a literal of `from` to its place in `aig`. `chosen` tells the
/// inputs that somebody drives from the ones that stand for unknown values.
pub(crate) fn determined(
    aig: &mut Aig,
    from: &Aig,
    copy: impl Fn(Lit) -> Lit,
    chosen: impl Fn(Lit) -> bool,
) -> Vec<Lit> {
    let mut known = vec![FALSE; from.nodes.len()];
    for latch in &from.latches {
        let settled = matches!(latch.init, Init::Zero | Init::One);
        known[aiger::var(latch.lit) as usize] =
            aig.latch(if settled { Init::One } else { Init::Zero });
    }
    for (var, node) in from.nodes.iter().enumerate() {
        match *node {
            Node::Const => known[var] = TRUE,
            Node::Input if chosen((var as Lit) << 1) => known[var] = TRUE,
            Node::And(a, b) => {
                let ka = known[aiger::var(a) as usize];
                let kb = known[aiger::var(b) as usize];
                // One known 0 decides the gate.
                let both = aig.and(ka, kb);
                let a_zero = aig.and(ka, aiger::neg(copy(a)));
                let b_zero = aig.and(kb, aiger::neg(copy(b)));
                known[var] = aig.or_all(&[both, a_zero, b_zero]);
            }
            Node::Input | Node::Latch => {}
        }
    }
    for latch in &from.latches {
        aig.set_next(
            known[aiger::var(latch.lit) as usize],
            known[aiger::var(latch.next) as usize],
        );
    }
    known
}
