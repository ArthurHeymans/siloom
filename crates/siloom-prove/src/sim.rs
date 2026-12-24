//! Random simulation, to find claims that are plainly false.

use svlang::aiger::{self, Init, Lit, Node};

use crate::model::Model;

const STEPS: usize = 192;
/// Steps after which every input changes how often it is 1.
const PHASE: usize = 24;
const ROUNDS: u64 = 4;

/// Which targets happen in some random run that respects the assumptions.
/// Deterministic; a target that does not show up may still happen.
pub(crate) fn seen(model: &Model) -> Vec<bool> {
    let aig = &model.aig;
    let mut random = Random(0x9E37_79B9_7F4A_7C15);
    let mut seen = vec![false; model.targets.len()];
    // Bit `i` of every word belongs to run `i` of 64.
    let mut values = vec![0u64; aig.nodes.len()];
    let mut next = vec![0u64; aig.latches.len()];
    for _ in 0..ROUNDS {
        for (latch, next) in aig.latches.iter().zip(&mut next) {
            *next = match latch.init {
                Init::Zero => 0,
                Init::One => !0,
                _ => random.word(),
            };
        }
        let mut legal = !0u64;
        let mut density = vec![0u64; aig.inputs.len()];
        for step in 0..STEPS {
            for (latch, &value) in aig.latches.iter().zip(&next) {
                values[aiger::var(latch.lit) as usize] = value;
            }
            for (&input, density) in aig.inputs.iter().zip(&mut density) {
                if step % PHASE == 0 {
                    *density = random.word() % 4;
                }
                let rare = |r: &mut Random| r.word() & r.word() & r.word() & r.word();
                values[aiger::var(input) as usize] = match *density {
                    0 => rare(&mut random),
                    1 => !rare(&mut random),
                    _ => random.word(),
                };
            }
            for (var, node) in aig.nodes.iter().enumerate() {
                if let Node::And(a, b) = *node {
                    values[var] = value(&values, a) & value(&values, b);
                }
            }
            for &constraint in &aig.constraints {
                legal &= value(&values, constraint);
            }
            if legal == 0 {
                break;
            }
            for (seen, target) in seen.iter_mut().zip(&model.targets) {
                *seen |= value(&values, target.bad) & legal != 0;
            }
            for (latch, next) in aig.latches.iter().zip(&mut next) {
                *next = value(&values, latch.next);
            }
        }
    }
    seen
}

fn value(values: &[u64], lit: Lit) -> u64 {
    let value = values[aiger::var(lit) as usize];
    if aiger::is_neg(lit) { !value } else { value }
}

/// xorshift64
struct Random(u64);

impl Random {
    fn word(&mut self) -> u64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        self.0
    }
}
