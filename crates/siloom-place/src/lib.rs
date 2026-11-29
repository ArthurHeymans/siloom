//! Dense placement state, transactional moves, and deterministic FPGA placers.

mod global;
mod legalize;
mod refine;
mod rng;
mod state;
mod timing;

#[cfg(test)]
mod tests;

pub use state::{PhysState, PlaceError, UndoJournal};

use legalize::PlacementCtx;
use siloom_ir::NetId;
use siloom_physdb::{Arch, DeviceView, PackedDesign};
use std::collections::BTreeMap;

/// Placer interface.
pub trait Placer: Send + Sync {
    fn place(
        &self,
        db: &dyn DeviceView,
        arch: &dyn Arch,
        packed: &PackedDesign,
        seed: u64,
    ) -> Result<PhysState, PlaceError>;
}

/// Deterministic first-fit baseline honoring fixed BELs and relative clusters.
#[derive(Debug, Default)]
pub struct BaselinePlacer;

impl Placer for BaselinePlacer {
    fn place(
        &self,
        db: &dyn DeviceView,
        arch: &dyn Arch,
        packed: &PackedDesign,
        _seed: u64,
    ) -> Result<PhysState, PlaceError> {
        PlacementCtx::new(db, arch, packed).legalize(None)
    }
}

/// Analytical placement with capacity spreading, nearest-BEL legalization, and
/// transactional annealing and greedy refinement of rigid units.
#[derive(Debug, Clone)]
pub struct AnalyticalPlacer {
    pub iterations: usize,
    pub refine_passes: usize,
    /// Simulated-annealing budget multiplier (`0` disables annealing). Large
    /// designs scale the budget up with unit count, subject to a total cap.
    pub anneal_moves_per_unit: usize,
}

impl Default for AnalyticalPlacer {
    fn default() -> Self {
        Self {
            iterations: 30,
            refine_passes: 4,
            anneal_moves_per_unit: 64,
        }
    }
}

impl AnalyticalPlacer {
    /// Place with per-net criticalities in thousandths. Critical nets receive
    /// quadratic weighting `1 + (crit/1000)^2 * 10` (attenuated by `1/sqrt(fanout)`
    /// for high-fanout nets). Clocks, constant nets, and nets with more than 64
    /// pins are excluded from steering.
    pub fn place_with_net_weights(
        &self,
        db: &dyn DeviceView,
        arch: &dyn Arch,
        packed: &PackedDesign,
        seed: u64,
        net_weights: &BTreeMap<NetId, u32>,
    ) -> Result<PhysState, PlaceError> {
        self.place_with_options(db, arch, packed, seed, net_weights, &BTreeMap::new())
    }

    /// Place with optional per-net criticalities (`0..=1000`) and per-clock-net
    /// periods (ps) so multi-clock designs focus in-placer timing and targeted
    /// critical-path tightening on the tightest/failing clock domain.
    pub fn place_with_options(
        &self,
        db: &dyn DeviceView,
        arch: &dyn Arch,
        packed: &PackedDesign,
        seed: u64,
        net_weights: &BTreeMap<NetId, u32>,
        clock_periods: &BTreeMap<NetId, i32>,
    ) -> Result<PhysState, PlaceError> {
        let ctx = PlacementCtx::new(db, arch, packed);
        let pt = timing::PlacementTiming::with_clock_periods(arch, &packed.netlist, clock_periods);
        let nets = global::SteeringNets::new(arch, &packed.netlist, net_weights);
        let positions = global::relax(
            &ctx,
            &nets,
            self.iterations,
            net_weights.is_empty().then_some(&pt),
        );
        let mut state = ctx.legalize(Some(&positions))?;
        refine::RelocCtx::new(&ctx, &nets).run(
            &mut state,
            self.anneal_moves_per_unit,
            self.refine_passes,
            seed,
            Some(&pt),
            net_weights,
        )?;
        Ok(state)
    }
}

/// Estimate per-net timing criticalities (`0..=1000`) directly from a placed
/// design using `(dx, dy)` Manhattan wire delays (O(V + E), sub-millisecond).
///
/// Used to seed the initial routing pass with timing priorities even when no
/// SDC file is provided.
pub fn placement_net_criticality(
    db: &dyn DeviceView,
    arch: &dyn Arch,
    packed: &PackedDesign,
    state: &PhysState,
) -> BTreeMap<NetId, u32> {
    placement_net_criticality_with_clocks(db, arch, packed, state, &BTreeMap::new())
}

/// Multi-clock-aware variant of [`placement_net_criticality`].
pub fn placement_net_criticality_with_clocks(
    db: &dyn DeviceView,
    arch: &dyn Arch,
    packed: &PackedDesign,
    state: &PhysState,
    clock_periods: &BTreeMap<NetId, i32>,
) -> BTreeMap<NetId, u32> {
    let coords: Vec<Option<siloom_physdb::TileCoord>> = (0..db.num_bels())
        .map(|i| db.bel_coord(siloom_physdb::BelId(i as u32)))
        .collect();
    timing::PlacementTiming::with_clock_periods(arch, &packed.netlist, clock_periods)
        .placement_criticality(state, &coords)
}

/// Multi-clock-aware per-net and per-sink criticalities (`0..=1000`) directly
/// from a placed design, used to seed initial routing with sink-specific
/// Steiner tree branching.
#[allow(clippy::type_complexity)]
pub fn placement_sink_criticality_with_clocks(
    db: &dyn DeviceView,
    arch: &dyn Arch,
    packed: &PackedDesign,
    state: &PhysState,
    clock_periods: &BTreeMap<NetId, i32>,
) -> (
    BTreeMap<NetId, u32>,
    BTreeMap<(siloom_ir::CellId, String), u32>,
) {
    let coords: Vec<Option<siloom_physdb::TileCoord>> = (0..db.num_bels())
        .map(|i| db.bel_coord(siloom_physdb::BelId(i as u32)))
        .collect();
    timing::PlacementTiming::with_clock_periods(arch, &packed.netlist, clock_periods)
        .placement_criticality_with_sinks(state, &coords)
}

impl Placer for AnalyticalPlacer {
    fn place(
        &self,
        db: &dyn DeviceView,
        arch: &dyn Arch,
        packed: &PackedDesign,
        seed: u64,
    ) -> Result<PhysState, PlaceError> {
        self.place_with_net_weights(db, arch, packed, seed, &BTreeMap::new())
    }
}
