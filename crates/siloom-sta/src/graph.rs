//! The timing graph of a netlist: which nets feed which through cells, with
//! the delay of every cell arc.
//!
//! Post-route analysis, placement and pre-route pin assignment all walk this
//! graph. Wire delays, clocks and constraints are not part of it: each user
//! brings its own.

use rustc_hash::FxHashMap;
use siloom_ir::{IdVec, NetId, Netlist, PinKey, PortDir, Signal, SymId};
use siloom_physdb::{Arc, ArcStart, Arch, CellRole};
use std::collections::VecDeque;

/// Combinational arc from a cell's input pin to the net that the cell drives.
#[derive(Debug, Clone, Copy)]
pub struct FaninArc {
    pub pin: PinKey,
    /// Net at `pin`.
    pub net: NetId,
    pub arc: Arc,
}

/// Clock-to-output arc of a net's driver.
#[derive(Debug, Clone, Copy)]
pub struct Launch {
    pub role: CellRole,
    pub arc: Arc,
}

#[derive(Debug, Default)]
struct Node {
    launch: Option<Launch>,
    fanin: Vec<FaninArc>,
    successors: Vec<NetId>,
}

/// An arc of a cell kind. Two speed grades can share an architecture name and
/// netlist, so users that keep a graph compare its distinct arcs before reuse.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
struct KindArc {
    kind: SymId,
    /// `None` starts at the clock.
    input: Option<SymId>,
    output: SymId,
}

impl KindArc {
    fn resolve(self, arch: &dyn Arch, nl: &Netlist) -> Arc {
        arch.arc(
            nl.interner.resolve(self.kind),
            arc_start(nl, self.input),
            nl.interner.resolve(self.output),
        )
    }
}

/// Start of an arc from input port `input`, or from the clock.
pub(crate) fn arc_start(nl: &Netlist, input: Option<SymId>) -> ArcStart<'_> {
    input.map_or(ArcStart::Clock, |p| ArcStart::Pin(nl.interner.resolve(p)))
}

#[derive(Debug)]
pub struct TimingGraph {
    nodes: IdVec<NetId, Node>,
    arcs: FxHashMap<KindArc, Arc>,
}

impl TimingGraph {
    pub fn build(arch: &dyn Arch, nl: &Netlist) -> Self {
        let mut arcs: FxHashMap<KindArc, Arc> = FxHashMap::default();
        let mut nodes: IdVec<NetId, Node> = IdVec::default();
        nodes.resize_with(nl.nets.len(), Node::default);
        for net in &nl.nets {
            let Some(driver) = &net.driver else {
                continue;
            };
            let cell = &nl.cells[driver.cell];
            let kind = nl.interner.resolve(cell.kind);
            let output = nl.interner.resolve(driver.port);
            let role = arch.cell_role(nl, cell);
            let mut arc = |input: Option<SymId>| {
                let arc = KindArc {
                    kind: cell.kind,
                    input,
                    output: driver.port,
                };
                *arcs.entry(arc).or_insert_with(|| arc.resolve(arch, nl))
            };
            if role.is_endpoint() && !arch.is_comb_output_on_endpoint(kind, output) {
                let arc = arc(None);
                nodes[net.id].launch = Some(Launch { role, arc });
            }
            for p in &cell.ports {
                if p.dir == PortDir::Input
                    && let Signal::Net(input) = p.signal
                    && (!role.is_endpoint()
                        || arch.is_comb_arc_on_endpoint(kind, nl.interner.resolve(p.port), output))
                {
                    nodes[net.id].fanin.push(FaninArc {
                        pin: (cell.id, p.port),
                        net: input,
                        arc: arc(Some(p.port)),
                    });
                }
            }
        }
        // In the order of each net's users, which reports follow.
        for net in &nl.nets {
            for user in &net.users {
                for port in &nl.cells[user.cell].ports {
                    if port.dir == PortDir::Output
                        && let Signal::Net(output) = port.signal
                        && let pin = (user.cell, user.port)
                        && nodes[output].fanin.iter().any(|arc| arc.pin == pin)
                    {
                        nodes[net.id].successors.push(output);
                    }
                }
            }
        }
        Self { nodes, arcs }
    }

    /// Every net after the nets in its fanin, or `Err` with a net on or behind
    /// a combinational loop.
    pub fn order(&self) -> Result<Vec<NetId>, NetId> {
        let ids = || (0..self.nodes.len() as u32).map(NetId);
        let mut missing: Vec<usize> = ids().map(|n| self.fanin(n).len()).collect();
        let mut ready: VecDeque<NetId> = ids().filter(|&n| self.fanin(n).is_empty()).collect();
        let mut order = Vec::with_capacity(self.nodes.len());
        while let Some(net) = ready.pop_front() {
            order.push(net);
            for &next in self.successors(net) {
                let missing = &mut missing[next.0 as usize];
                *missing -= 1;
                if *missing == 0 {
                    ready.push_back(next);
                }
            }
        }
        match ids().find(|n| missing[n.0 as usize] > 0) {
            Some(looped) => Err(looped),
            None => Ok(order),
        }
    }

    /// How the driver of `net` launches it from a clock or a pad, if it does.
    /// Such a net can have combinational fanin as well.
    pub fn launch(&self, net: NetId) -> Option<Launch> {
        self.nodes[net].launch
    }

    /// Combinational arcs into `net`, in the port order of its driver.
    pub fn fanin(&self, net: NetId) -> &[FaninArc] {
        &self.nodes[net].fanin
    }

    /// Nets with `net` in their fanin, once per arc.
    pub(crate) fn successors(&self, net: NetId) -> &[NetId] {
        &self.nodes[net].successors
    }

    /// Whether `arch` still gives every arc the delay recorded here.
    pub(crate) fn has_delays_of(&self, arch: &dyn Arch, nl: &Netlist) -> bool {
        self.arcs
            .iter()
            .all(|(arc, known)| arc.resolve(arch, nl) == *known)
    }
}
