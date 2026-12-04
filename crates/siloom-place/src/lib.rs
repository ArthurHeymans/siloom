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
use siloom_ir::{CellId, NetId};
use siloom_physdb::{Arch, DelayTable, DeviceView, PackedDesign};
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
        let delay_table = DelayTable::build(db, arch);
        self.place_with_options_and_delay(
            db,
            arch,
            packed,
            seed,
            net_weights,
            clock_periods,
            &delay_table,
        )
    }

    /// Like [`Self::place_with_options`], reusing a prebuilt [`DelayTable`] so
    /// multi-seed runs and flow passes avoid repeating the device delay BFS.
    #[allow(clippy::too_many_arguments)]
    pub fn place_with_options_and_delay(
        &self,
        db: &dyn DeviceView,
        arch: &dyn Arch,
        packed: &PackedDesign,
        seed: u64,
        net_weights: &BTreeMap<NetId, u32>,
        clock_periods: &BTreeMap<NetId, i32>,
        delay_table: &DelayTable,
    ) -> Result<PhysState, PlaceError> {
        let ctx = PlacementCtx::new(db, arch, packed);
        let pt = timing::PlacementTiming::with_clock_periods_and_delay(
            arch,
            &packed.netlist,
            clock_periods,
            delay_table.clone(),
        );
        let nets = global::SteeringNets::new(arch, &packed.netlist, net_weights);
        let timing_opt = net_weights.is_empty().then_some(&pt);
        let positions = global::relax(&ctx, &nets, self.iterations, timing_opt, seed, None, None);
        let mut state = if self.iterations > 0
            && let Some(mut macro_state) = ctx.legalize_macros(&positions)?
        {
            let stage2_pos = global::relax(
                &ctx,
                &nets,
                (self.iterations / 2).max(10),
                timing_opt,
                seed,
                Some(&macro_state),
                Some(&positions),
            );
            match ctx.legalize_remaining(&mut macro_state, &stage2_pos) {
                Ok(()) => macro_state,
                Err(_) => ctx.legalize(Some(&stage2_pos))?,
            }
        } else {
            ctx.legalize(Some(&positions))?
        };
        refine::RelocCtx::new(&ctx, &nets, delay_table.clone()).run(
            &mut state,
            self.anneal_moves_per_unit,
            self.refine_passes,
            seed,
            Some(&pt),
            net_weights,
        )?;
        Ok(state)
    }

    /// Low-temperature incremental timing-driven placement refinement starting
    /// from an existing legal placement `state`, guided by real routed STA
    /// per-net and per-sink criticalities (`0..=1000`).
    #[allow(clippy::too_many_arguments)]
    pub fn refine_timing(
        &self,
        db: &dyn DeviceView,
        arch: &dyn Arch,
        packed: &PackedDesign,
        state: &PhysState,
        seed: u64,
        net_crits: &BTreeMap<NetId, u32>,
        sink_crits: &BTreeMap<(CellId, String), u32>,
        clock_periods: &BTreeMap<NetId, i32>,
    ) -> Result<PhysState, PlaceError> {
        let delay_table = DelayTable::build(db, arch);
        self.refine_timing_with_delay(
            db,
            arch,
            packed,
            state,
            seed,
            net_crits,
            sink_crits,
            clock_periods,
            &delay_table,
        )
    }

    /// Like [`Self::refine_timing`], reusing a prebuilt [`DelayTable`].
    #[allow(clippy::too_many_arguments)]
    pub fn refine_timing_with_delay(
        &self,
        db: &dyn DeviceView,
        arch: &dyn Arch,
        packed: &PackedDesign,
        state: &PhysState,
        seed: u64,
        net_crits: &BTreeMap<NetId, u32>,
        sink_crits: &BTreeMap<(CellId, String), u32>,
        clock_periods: &BTreeMap<NetId, i32>,
        delay_table: &DelayTable,
    ) -> Result<PhysState, PlaceError> {
        let ctx = PlacementCtx::new(db, arch, packed);
        let pt = timing::PlacementTiming::with_clock_periods_and_delay(
            arch,
            &packed.netlist,
            clock_periods,
            delay_table.clone(),
        );
        let nets = global::SteeringNets::new(arch, &packed.netlist, net_crits);
        // Extract per-edge critical pairs `(drv_cell, sink_cell, crit)` directly
        // from routed STA `sink_crits` (including >64-pin high-fanout nets).
        let mut ext_edges: Vec<(CellId, CellId, u32)> = Vec::new();
        for net in &packed.netlist.nets {
            let Some(drv) = &net.driver else {
                continue;
            };
            for u in &net.users {
                if u.cell == drv.cell {
                    continue;
                }
                let port = packed.netlist.interner.resolve(u.port);
                if let Some(&c) = sink_crits.get(&(u.cell, port.to_owned()))
                    && c >= 850
                {
                    ext_edges.push((drv.cell, u.cell, c));
                }
            }
        }
        let mut refined = state.clone();
        refine::RelocCtx::new(&ctx, &nets, delay_table.clone()).run_incremental_timing(
            &mut refined,
            seed,
            &pt,
            net_crits,
            &ext_edges,
        )?;
        Ok(refined)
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
    let delay_table = DelayTable::build(db, arch);
    timing::PlacementTiming::with_clock_periods_and_delay(
        arch,
        &packed.netlist,
        clock_periods,
        delay_table,
    )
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
    let delay_table = DelayTable::build(db, arch);
    placement_sink_criticality_with_clocks_and_delay(
        db,
        arch,
        packed,
        state,
        clock_periods,
        &delay_table,
    )
}

/// Like [`placement_sink_criticality_with_clocks`], reusing a prebuilt [`DelayTable`].
#[allow(clippy::type_complexity)]
pub fn placement_sink_criticality_with_clocks_and_delay(
    db: &dyn DeviceView,
    arch: &dyn Arch,
    packed: &PackedDesign,
    state: &PhysState,
    clock_periods: &BTreeMap<NetId, i32>,
    delay_table: &DelayTable,
) -> (
    BTreeMap<NetId, u32>,
    BTreeMap<(siloom_ir::CellId, String), u32>,
) {
    let coords: Vec<Option<siloom_physdb::TileCoord>> = (0..db.num_bels())
        .map(|i| db.bel_coord(siloom_physdb::BelId(i as u32)))
        .collect();
    timing::PlacementTiming::with_clock_periods_and_delay(
        arch,
        &packed.netlist,
        clock_periods,
        delay_table.clone(),
    )
    .placement_criticality_with_sinks(state, &coords)
}

/// Fast O(V + E) placement-estimated worst register-to-register path delay (ps)
/// for ranking multi-seed placements before routing.
/// Estimate `(wns_ps, worst_reg_period_ps)` directly from a placed design using
/// per-clock required times and `(dx, dy)` wire delays.
pub fn placement_wns_and_period_with_delay(
    db: &dyn DeviceView,
    arch: &dyn Arch,
    packed: &PackedDesign,
    state: &PhysState,
    clock_periods: &BTreeMap<NetId, i32>,
    delay_table: &DelayTable,
) -> (i32, i32) {
    let coords: Vec<Option<siloom_physdb::TileCoord>> = (0..db.num_bels())
        .map(|i| db.bel_coord(siloom_physdb::BelId(i as u32)))
        .collect();
    let pt = timing::PlacementTiming::with_clock_periods_and_delay(
        arch,
        &packed.netlist,
        clock_periods,
        delay_table.clone(),
    );
    let (_, _, snap) = pt.placement_critical_edges_with_snapshot(state, &coords, 1000);
    let wns = snap
        .arr
        .iter()
        .zip(&snap.req)
        .filter_map(|(&a, &r)| (r < i32::MAX / 2).then_some(a.map(|av| r - av)).flatten())
        .min()
        .unwrap_or(i32::MAX);
    (wns, snap.worst_reg)
}

pub fn placement_worst_reg_period_with_delay(
    db: &dyn DeviceView,
    arch: &dyn Arch,
    packed: &PackedDesign,
    state: &PhysState,
    clock_periods: &BTreeMap<NetId, i32>,
    delay_table: &DelayTable,
) -> i32 {
    let coords: Vec<Option<siloom_physdb::TileCoord>> = (0..db.num_bels())
        .map(|i| db.bel_coord(siloom_physdb::BelId(i as u32)))
        .collect();
    let pt = timing::PlacementTiming::with_clock_periods_and_delay(
        arch,
        &packed.netlist,
        clock_periods,
        delay_table.clone(),
    );
    let (_, _, snap) = pt.placement_critical_edges_with_snapshot(state, &coords, 1000);
    snap.worst_reg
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
