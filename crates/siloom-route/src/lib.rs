//! Deterministic negotiated-congestion A* router (fixed-point integer costs,
//! explicit tie-breaking, per-sink timing criticality, flat CSR device graph,
//! per-net bounding boxes, persistent [`RouterCtx`], and atomic publication).

use siloom_ir::{NetId, PinKey};
use siloom_physdb::{Arch, DeviceView, PackedDesign, PipId, PlacedRouted, WireId};
use std::collections::BTreeMap;
use thiserror::Error;

mod context;
mod graph;
mod heap;
mod hold;
mod net;
mod search;
mod state;
mod tile_la;
mod tree;

pub use context::RouterCtx;
pub use graph::PreparedGraph;
pub use hold::reroute_sink_for_hold;

const COST_SCALE: i64 = 1024;

/// Fixed-point criticality scale: `0` = slack-rich, `1000` = fully critical.
pub const CRITICALITY_SCALE: u32 = 1000;
/// Effective criticality cap so congestion is never ignored completely and
/// PathFinder negotiation still converges for fully critical nets.
const CRITICALITY_CAP: i64 = 980;

/// Maximum tree wires seeded per sink when a net's Steiner tree grows large,
/// avoiding quadratic per-sink reseeding on high-fanout nets.
const MAX_ZERO_CRIT_SEEDS: usize = 128;

#[derive(Debug, Error)]
pub enum RouteError {
    #[error("failed to route net {0:?} after {1} iterations")]
    Unroutable(NetId, usize),
    #[error("missing pin `{pin}` on BEL for net {net:?}")]
    MissingPin { net: NetId, pin: String },
}

/// A packed, placed design to route on a device.
///
/// When used with a [`RouterCtx`], `db` and `arch` must be the device and
/// architecture the context was created for: the context caches a routing
/// graph and per-wire state indexed by that device's wire IDs.
#[derive(Clone, Copy)]
pub struct RouteTarget<'a> {
    pub db: &'a dyn DeviceView,
    pub arch: &'a dyn Arch,
    pub packed: &'a PackedDesign,
}

impl std::fmt::Debug for RouteTarget<'_> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("RouteTarget")
            .field("arch", &self.arch.name())
            .field("cells", &self.packed.netlist.cells.len())
            .field("nets", &self.packed.netlist.nets.len())
            .finish_non_exhaustive()
    }
}

impl<'a> RouteTarget<'a> {
    pub fn new(db: &'a dyn DeviceView, arch: &'a dyn Arch, packed: &'a PackedDesign) -> Self {
        Self { db, arch, packed }
    }
}

static NO_NET_CRIT: BTreeMap<NetId, u32> = BTreeMap::new();
static NO_SINK_CRIT: BTreeMap<SinkCritKey, u32> = BTreeMap::new();
static NO_FREE_PINS: FreePinAlts = BTreeMap::new();

/// Timing guidance for a routing call: fixed-point criticality
/// `0..=CRITICALITY_SCALE` per net and per sink pin. Empty maps mean no
/// guidance; with no sink map, each sink inherits its net's criticality.
#[derive(Debug, Clone, Copy)]
pub struct Criticality<'a> {
    pub nets: &'a BTreeMap<NetId, u32>,
    pub sinks: &'a BTreeMap<SinkCritKey, u32>,
}

impl Criticality<'static> {
    /// Congestion-only routing.
    pub const NONE: Self = Self {
        nets: &NO_NET_CRIT,
        sinks: &NO_SINK_CRIT,
    };
}

impl<'a> Criticality<'a> {
    pub fn new(nets: &'a BTreeMap<NetId, u32>, sinks: &'a BTreeMap<SinkCritKey, u32>) -> Self {
        Self { nets, sinks }
    }

    /// Per-net criticality only.
    pub fn nets(nets: &'a BTreeMap<NetId, u32>) -> Self {
        Self {
            nets,
            sinks: &NO_SINK_CRIT,
        }
    }

    /// Per-sink criticality only.
    pub fn sinks(sinks: &'a BTreeMap<SinkCritKey, u32>) -> Self {
        Self {
            nets: &NO_NET_CRIT,
            sinks,
        }
    }
}

/// Options for a full routing pass ([`RouterCtx::route`]).
#[derive(Debug, Clone, Copy)]
pub struct RouteOptions<'a> {
    /// PathFinder negotiation iterations before giving up.
    pub max_iters: usize,
    /// Equivalent LUT input pins A* may target instead of a sink's nominal
    /// pin; see [`RouterCtx::take_pin_moves`].
    pub free_pins: &'a FreePinAlts,
}

impl RouteOptions<'static> {
    /// Up to `max_iters` iterations and no free-pin alternatives.
    pub fn new(max_iters: usize) -> Self {
        Self {
            max_iters,
            free_pins: &NO_FREE_PINS,
        }
    }
}

impl<'a> RouteOptions<'a> {
    #[must_use]
    pub fn free_pins<'b>(self, free_pins: &'b FreePinAlts) -> RouteOptions<'b> {
        RouteOptions {
            max_iters: self.max_iters,
            free_pins,
        }
    }
}

/// Per-sink criticality key: `(sink cell, interned logical port)` (matches the
/// STA's `SinkPinKey`).
pub type SinkCritKey = PinKey;

/// Alternative equivalent free LUT input pin `(port_name, wire_id, extra_cell_delay_ps)`
/// that the router may target instead of a sink's nominal pin when switchbox
/// congestion makes the nominal pin slower.
pub type AltSinkPin = (String, WireId, i32);

/// Map from a sink's `(cell, logical_port)` to disjoint unused equivalent input pins
/// on the same BEL.
pub type FreePinAlts = BTreeMap<SinkCritKey, Vec<AltSinkPin>>;

/// Summary statistics from the most recent routing call on a [`RouterCtx`].
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct RouteStats {
    pub iterations: usize,
    pub heap_pops: u64,
    pub edges_relaxed: u64,
    pub nets_routed: usize,
}

/// A routing trial can touch a net without changing its PIPs. Keep the full
/// invalidation set for STA, but save only changed routes for rollback.
#[derive(Debug, Default, Clone)]
pub struct RouteDiff {
    touched: Vec<NetId>,
    previous: Vec<(NetId, Option<Vec<PipId>>)>,
}

impl RouteDiff {
    /// Every net touched by the incremental reroute (suitable for incremental STA).
    pub fn touched(&self) -> &[NetId] {
        &self.touched
    }

    /// True if no route edits are outstanding. Even then, callers that changed
    /// placement or pins must invalidate the nets returned by [`Self::touched`].
    pub fn is_empty(&self) -> bool {
        self.previous.is_empty()
    }

    /// Restore the previous routes once. The touched list remains available for STA.
    pub fn rollback(&mut self, pr: &mut PlacedRouted) {
        for (net, old) in self.previous.drain(..) {
            if let Some(pips) = old {
                pr.net_pips.insert(net, pips);
            } else {
                pr.net_pips.remove(&net);
            }
        }
    }
}

/// Absolute per-user directory for disposable Siloom caches.
pub fn cache_dir() -> Option<std::path::PathBuf> {
    use std::path::PathBuf;
    let absolute = |name| {
        std::env::var_os(name)
            .map(PathBuf::from)
            .filter(|p| p.is_absolute())
    };
    let base = absolute("XDG_CACHE_HOME").or_else(|| absolute("HOME").map(|p| p.join(".cache")))?;
    Some(base.join("siloom"))
}

/// Route a whole design once with a fresh [`RouterCtx`] and default options.
pub fn route_once(
    target: RouteTarget<'_>,
    pr: &mut PlacedRouted,
    crit: Criticality<'_>,
    num_threads: usize,
) -> Result<(), RouteError> {
    let mut ctx = RouterCtx::new(target.db, target.arch, num_threads);
    ctx.route(target, pr, crit, RouteOptions::new(32))
}

#[cfg(test)]
mod tests;
