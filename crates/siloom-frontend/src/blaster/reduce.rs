use super::{Blaster, FrontendError};
use siloom_ir::{ConstBit, Signal};

impl Blaster<'_> {
    /// Balanced binary-tree reduction for associative 2-input operators (`O(log W)` depth).
    pub(crate) fn reduce_tree(
        &mut self,
        mut layer: Vec<Signal>,
        identity: ConstBit,
        mut combine: impl FnMut(&mut Self, Signal, Signal) -> Result<Signal, FrontendError>,
    ) -> Result<Signal, FrontendError> {
        if layer.is_empty() {
            return Ok(Signal::Const(identity));
        }
        while layer.len() > 1 {
            let mut next = Vec::with_capacity(layer.len().div_ceil(2));
            let mut it = layer.into_iter();
            while let Some(a) = it.next() {
                if let Some(b) = it.next() {
                    next.push(combine(self, a, b)?);
                } else {
                    next.push(a);
                }
            }
            layer = next;
        }
        Ok(layer[0])
    }

    pub(crate) fn red_or(&mut self, bits: &[Signal]) -> Result<Signal, FrontendError> {
        self.reduce_tree(bits.to_vec(), ConstBit::Zero, Self::or2)
    }

    pub(crate) fn red_and(&mut self, bits: &[Signal]) -> Result<Signal, FrontendError> {
        self.reduce_tree(bits.to_vec(), ConstBit::One, Self::and2)
    }

    pub(crate) fn red_xor(&mut self, bits: &[Signal]) -> Result<Signal, FrontendError> {
        self.reduce_tree(bits.to_vec(), ConstBit::Zero, Self::xor2)
    }
}
