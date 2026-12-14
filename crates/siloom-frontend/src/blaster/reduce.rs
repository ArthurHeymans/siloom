use super::boolean::{ONE, ZERO};
use super::{Blaster, FrontendError};
use siloom_ir::Signal;

struct Population {
    any: Signal,
    multiple: Signal,
}

impl Blaster<'_> {
    /// Pair adjacent inputs without changing their order. The operation must
    /// be associative but need not commute (e.g. low/high comparisons).
    pub(super) fn reduce_tree<T>(
        &mut self,
        mut layer: Vec<T>,
        identity: T,
        mut combine: impl FnMut(&mut Self, T, T) -> Result<T, FrontendError>,
    ) -> Result<T, FrontendError> {
        while layer.len() > 1 {
            let mut next = Vec::with_capacity(layer.len().div_ceil(2));
            let mut it = layer.into_iter();
            while let Some(a) = it.next() {
                next.push(match it.next() {
                    Some(b) => combine(self, a, b)?,
                    None => a,
                });
            }
            layer = next;
        }
        Ok(layer.pop().unwrap_or(identity))
    }

    pub(crate) fn red_or(&mut self, bits: &[Signal]) -> Result<Signal, FrontendError> {
        self.reduce_tree(bits.to_vec(), ZERO, Self::or2)
    }
    pub(crate) fn red_and(&mut self, bits: &[Signal]) -> Result<Signal, FrontendError> {
        self.reduce_tree(bits.to_vec(), ONE, Self::and2)
    }
    pub(crate) fn red_xor(&mut self, bits: &[Signal]) -> Result<Signal, FrontendError> {
        self.reduce_tree(bits.to_vec(), ZERO, Self::xor2)
    }

    pub(super) fn count_ones(
        &mut self,
        bits: &[Signal],
        width: usize,
    ) -> Result<Vec<Signal>, FrontendError> {
        // A subtree covering k bits can never count higher than k. Retain the
        // carry only when that bound needs another bit, even for uneven trees.
        let leaves = bits
            .iter()
            .filter(|&&b| b != ZERO)
            .map(|&b| (1usize, vec![b]))
            .collect();
        let (_, mut result) =
            self.reduce_tree(leaves, (0, vec![]), |s, (l, mut a), (r, mut b)| {
                let n = a.len().max(b.len());
                a.resize(n, ZERO);
                b.resize(n, ZERO);
                let (mut sum, carry) = s.ripple_add(&a, &b, ZERO)?;
                if (l + r).ilog2() as usize >= n {
                    sum.push(carry);
                }
                Ok((l + r, sum))
            })?;
        result.resize(width, ZERO);
        Ok(result)
    }

    pub(super) fn one_hot(
        &mut self,
        bits: &[Signal],
        allow_zero: bool,
    ) -> Result<Signal, FrontendError> {
        let leaves = bits
            .iter()
            .map(|&any| Population {
                any,
                multiple: ZERO,
            })
            .collect();
        let p = self.reduce_tree(
            leaves,
            Population {
                any: ZERO,
                multiple: ZERO,
            },
            |s, a, b| {
                let both = s.and2(a.any, b.any)?;
                let either = s.or2(a.multiple, b.multiple)?;
                Ok(Population {
                    any: s.or2(a.any, b.any)?,
                    multiple: s.or2(either, both)?,
                })
            },
        )?;
        let few = self.not1(p.multiple)?;
        if allow_zero {
            Ok(few)
        } else {
            self.and2(p.any, few)
        }
    }
}
