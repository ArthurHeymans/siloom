use super::{Blaster, FrontendError};
use siloom_ir::{ConstBit, Signal};

pub(super) const ZERO: Signal = Signal::Const(ConstBit::Zero);
pub(super) const ONE: Signal = Signal::Const(ConstBit::One);

#[derive(Clone, Copy)]
enum Binary {
    And,
    Or,
    Xor,
    Xnor,
}

impl Binary {
    fn table(self) -> u16 {
        match self {
            Self::And => 0b1000,
            Self::Or => 0b1110,
            Self::Xor => 0b0110,
            Self::Xnor => 0b1001,
        }
    }
}

impl Blaster<'_> {
    pub(crate) fn not1(&mut self, a: Signal) -> Result<Signal, FrontendError> {
        if let Some((original, _)) = self.unwrap_not_signal(a) {
            return Ok(original);
        }
        let n = self.emit_lut(&[a], 0b01)?;
        if let Signal::Net(input) = a {
            self.inverted_from.insert(n, input);
        }
        Ok(Signal::Net(n))
    }

    // Keep direction: peeling an inverter must not introduce one on its input.
    pub(super) fn unwrap_not_signal(&self, a: Signal) -> Option<(Signal, bool)> {
        match a {
            ZERO => Some((ONE, false)),
            ONE => Some((ZERO, false)),
            Signal::Net(n) => self
                .inverted_from
                .get(&n)
                .map(|&input| (Signal::Net(input), true)),
            _ => None,
        }
    }

    fn binary(&mut self, op: Binary, a: Signal, b: Signal) -> Result<Signal, FrontendError> {
        use Binary::*;
        let (a, b) = match (a, b) {
            (Signal::Net(x), Signal::Net(y)) if x == y => {
                return Ok(match op {
                    And | Or => a,
                    Xor => ZERO,
                    Xnor => ONE,
                });
            }
            (Signal::Net(x), Signal::Net(y))
                if self.inverted_from.get(&x) == Some(&y)
                    || self.inverted_from.get(&y) == Some(&x) =>
            {
                return Ok(match op {
                    And | Xnor => ZERO,
                    Or | Xor => ONE,
                });
            }
            (_, ZERO | ONE) => (b, a),
            _ => (a, b),
        };
        match (op, a) {
            (And, ZERO) => Ok(ZERO),
            (Or, ONE) => Ok(ONE),
            (And | Xnor, ONE) | (Or | Xor, ZERO) => Ok(b),
            (Xor, ONE) | (Xnor, ZERO) => self.not1(b),
            _ => Ok(Signal::Net(self.emit_lut(&[a, b], op.table())?)),
        }
    }

    pub(crate) fn and2(&mut self, a: Signal, b: Signal) -> Result<Signal, FrontendError> {
        self.binary(Binary::And, a, b)
    }
    pub(crate) fn or2(&mut self, a: Signal, b: Signal) -> Result<Signal, FrontendError> {
        self.binary(Binary::Or, a, b)
    }
    pub(crate) fn xor2(&mut self, a: Signal, b: Signal) -> Result<Signal, FrontendError> {
        self.binary(Binary::Xor, a, b)
    }
    pub(crate) fn xnor2(&mut self, a: Signal, b: Signal) -> Result<Signal, FrontendError> {
        self.binary(Binary::Xnor, a, b)
    }

    pub(crate) fn mux2(
        &mut self,
        sel: Signal,
        t: Signal,
        f: Signal,
    ) -> Result<Signal, FrontendError> {
        match (sel, t, f) {
            (ONE, _, _) => Ok(t),
            (ZERO, _, _) => Ok(f),
            _ if t == f => Ok(t),
            (Signal::Net(_), ONE, ZERO) => Ok(sel),
            (Signal::Net(_), ZERO, ONE) => self.not1(sel),
            _ => Ok(Signal::Net(self.emit_lut(&[f, t, sel], 0xca)?)),
        }
    }
}
