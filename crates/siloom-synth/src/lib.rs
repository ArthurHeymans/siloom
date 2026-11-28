//! Dense And-Inverter Graph (AIG), synthesis pass traits, and formal
//! equivalence oracle contract.

use siloom_ir::Netlist;
use thiserror::Error;

/// Compact AIG literal: `(node_id << 1) | inverted_bit`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[repr(transparent)]
pub struct AigLit(pub u32);

impl AigLit {
    pub const FALSE: Self = Self(0);
    pub const TRUE: Self = Self(1);

    pub const fn inv(self) -> Self {
        Self(self.0 ^ 1)
    }

    pub const fn node_index(self) -> usize {
        (self.0 >> 1) as usize
    }

    pub const fn is_inverted(self) -> bool {
        (self.0 & 1) != 0
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AigNode {
    Const0,
    Pi(u32),
    And(AigLit, AigLit),
}

/// Dense And-Inverter Graph for fast logic optimization and K-LUT mapping.
#[derive(Debug, Clone)]
pub struct Aig {
    pub nodes: Vec<AigNode>,
    pub pos: Vec<AigLit>,
}

impl Default for Aig {
    fn default() -> Self {
        Self {
            nodes: vec![AigNode::Const0],
            pos: Vec::new(),
        }
    }
}

impl Aig {
    pub fn add_pi(&mut self, idx: u32) -> AigLit {
        let id = self.nodes.len() as u32;
        self.nodes.push(AigNode::Pi(idx));
        AigLit(id << 1)
    }

    pub fn add_and(&mut self, a: AigLit, b: AigLit) -> AigLit {
        if a == AigLit::FALSE || b == AigLit::FALSE || a == b.inv() {
            return AigLit::FALSE;
        }
        if a == AigLit::TRUE {
            return b;
        }
        if b == AigLit::TRUE || a == b {
            return a;
        }
        let (l, r) = if a.0 <= b.0 { (a, b) } else { (b, a) };
        let id = self.nodes.len() as u32;
        self.nodes.push(AigNode::And(l, r));
        AigLit(id << 1)
    }
}

#[derive(Debug, Error)]
pub enum SynthError {
    #[error("synthesis pass failed: {0}")]
    Failed(String),
}

pub trait LogicPass: Send + Sync {
    fn name(&self) -> &str;
    fn run(&self, netlist: &mut Netlist) -> Result<(), SynthError>;
}

/// Explicit formal verification outcome—timeouts and unsupported constructs
/// must return `NotVerified`, never silently pass.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum EquivalenceResult {
    Verified,
    Counterexample(String),
    NotVerified(String),
}

pub trait EquivalenceOracle: Send + Sync {
    fn check_combinational(&self, reference: &Netlist, candidate: &Netlist) -> EquivalenceResult;
}
