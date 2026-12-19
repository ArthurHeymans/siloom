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

/// Reusable immutable placement context, timing graph, steering nets, and
/// relocation index for a fixed `(DeviceView, Arch, PackedDesign, clock_periods, DelayTable)`.
///
/// Build once before multi-seed placement so every seed shares the device tile
/// index, BEL compatibility tables, timing DAG, and steering nets.
pub struct PreparedPlacement<'a> {
    ctx: PlacementCtx<'a>,
    pt: timing::PlacementTiming<'a>,
    nets: global::SteeringNets,
    reloc: refine::RelocData,
    delay_table: &'a DelayTable,
}

impl<'a> PreparedPlacement<'a> {
    pub fn new(
        db: &'a dyn DeviceView,
        arch: &'a dyn Arch,
        packed: &'a PackedDesign,
        clock_periods: &BTreeMap<NetId, i32>,
        delay_table: &'a DelayTable,
    ) -> Self {
        let ctx = PlacementCtx::new(db, arch, packed);
        let pt = timing::PlacementTiming::with_clock_periods_and_delay(
            arch,
            &packed.netlist,
            clock_periods,
            delay_table,
        );
        let nets = global::SteeringNets::new(arch, &packed.netlist, &BTreeMap::new());
        let reloc = refine::RelocData::new(&ctx, &nets, delay_table);
        Self {
            ctx,
            pt,
            nets,
            reloc,
            delay_table,
        }
    }

    /// Run `placer` with `seed`, reusing all prebuilt placement structures.
    pub fn place(&self, placer: &AnalyticalPlacer, seed: u64) -> Result<PhysState, PlaceError> {
        let empty = BTreeMap::new();
        placer.place_with_prepared(
            &self.ctx,
            &self.pt,
            &self.nets,
            &self.reloc,
            self.delay_table,
            seed,
            &empty,
        )
    }

    /// Estimate `(min_constrained_slack_ps, worst_reg_period_ps)` directly from
    /// a placed design, reusing the prebuilt timing graph and BEL coordinates.
    pub fn wns_and_period(&self, state: &PhysState) -> (Option<i32>, i32) {
        let (_, _, snap) =
            self.pt
                .placement_critical_edges_with_snapshot(state, &self.ctx.coords, 1000);
        (snap.min_constrained_slack, snap.worst_reg)
    }

    /// Estimate per-net and per-sink criticalities (`0..=1000`) for a potentially
    /// pin-swapped `packed` design, reusing the prebuilt BEL coordinates and delay table.
    pub fn sink_criticality_with_packed(
        &self,
        packed: &PackedDesign,
        state: &PhysState,
        clock_periods: &BTreeMap<NetId, i32>,
    ) -> (BTreeMap<NetId, u32>, BTreeMap<siloom_ir::PinKey, u32>) {
        timing::PlacementTiming::with_clock_periods_and_delay(
            self.ctx.arch,
            &packed.netlist,
            clock_periods,
            self.delay_table,
        )
        .placement_criticality_with_sinks(state, &self.ctx.coords)
    }
}

impl AnalyticalPlacer {
    /// Place with per-net criticalities in thousandths. Critical nets receive
    /// quadratic weighting `1 + (crit/1000)^2 * 10` (attenuated by `1/sqrt(fanout)`
    /// for high-fanout nets). Exclude clocks, constants and nets above 256
    /// pins, except register-bank broadcasts with up to 512 sinks.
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
    #[expect(
        clippy::too_many_arguments,
        reason = "existing signature; bundle into a struct if touched further"
    )]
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
            delay_table,
        );
        let nets = global::SteeringNets::new(arch, &packed.netlist, net_weights);
        let reloc = refine::RelocData::new(&ctx, &nets, delay_table);
        self.place_with_prepared(&ctx, &pt, &nets, &reloc, delay_table, seed, net_weights)
    }

    #[expect(
        clippy::too_many_arguments,
        reason = "existing signature; bundle into a struct if touched further"
    )]
    fn place_with_prepared(
        &self,
        ctx: &PlacementCtx<'_>,
        pt: &timing::PlacementTiming<'_>,
        nets: &global::SteeringNets,
        reloc: &refine::RelocData,
        delay_table: &DelayTable,
        seed: u64,
        net_weights: &BTreeMap<NetId, u32>,
    ) -> Result<PhysState, PlaceError> {
        let timing_opt = net_weights.is_empty().then_some(pt);
        let positions = global::relax(ctx, nets, self.iterations, timing_opt, seed, None, None);
        let mut state = if self.iterations > 0
            && let Some(mut macro_state) = ctx.legalize_macros(&positions)?
        {
            let stage2_pos = global::relax(
                ctx,
                nets,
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
        refine::RelocCtx::new(ctx, nets, reloc, delay_table).run(
            &mut state,
            self.anneal_moves_per_unit,
            self.refine_passes,
            seed,
            Some(pt),
            net_weights,
        )?;
        Ok(state)
    }

    /// Low-temperature incremental timing-driven placement refinement starting
    /// from an existing legal placement `state`, guided by real routed STA
    /// per-net and per-sink criticalities (`0..=1000`), reusing a prebuilt
    /// [`DelayTable`].
    #[expect(
        clippy::too_many_arguments,
        reason = "existing signature; bundle into a struct if touched further"
    )]
    pub fn refine_timing_with_delay(
        &self,
        db: &dyn DeviceView,
        arch: &dyn Arch,
        packed: &PackedDesign,
        state: &PhysState,
        seed: u64,
        net_crits: &BTreeMap<NetId, u32>,
        sink_crits: &BTreeMap<siloom_ir::PinKey, u32>,
        clock_periods: &BTreeMap<NetId, i32>,
        delay_table: &DelayTable,
    ) -> Result<PhysState, PlaceError> {
        let ctx = PlacementCtx::new(db, arch, packed);
        let pt = timing::PlacementTiming::with_clock_periods_and_delay(
            arch,
            &packed.netlist,
            clock_periods,
            delay_table,
        );
        let nets = global::SteeringNets::new(arch, &packed.netlist, net_crits);
        let reloc = refine::RelocData::new(&ctx, &nets, delay_table);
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
                if let Some(&c) = sink_crits.get(&(u.cell, u.port))
                    && c >= 850
                {
                    ext_edges.push((drv.cell, u.cell, c));
                }
            }
        }
        let mut refined = state.clone();
        refine::RelocCtx::new(&ctx, &nets, &reloc, delay_table).run_incremental_timing(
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
/// design using `(dx, dy)` Manhattan wire delays (O(V + E), sub-millisecond)
/// and per-clock-net periods (ps).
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
        &delay_table,
    )
    .placement_criticality(state, &coords)
}

/// Multi-clock-aware per-net and per-sink criticalities (`0..=1000`) directly
/// from a placed design, used to seed initial routing with sink-specific
/// Steiner tree branching. Reuses a prebuilt [`DelayTable`].
pub fn placement_sink_criticality_with_clocks_and_delay(
    db: &dyn DeviceView,
    arch: &dyn Arch,
    packed: &PackedDesign,
    state: &PhysState,
    clock_periods: &BTreeMap<NetId, i32>,
    delay_table: &DelayTable,
) -> (BTreeMap<NetId, u32>, BTreeMap<siloom_ir::PinKey, u32>) {
    let coords: Vec<Option<siloom_physdb::TileCoord>> = (0..db.num_bels())
        .map(|i| db.bel_coord(siloom_physdb::BelId(i as u32)))
        .collect();
    timing::PlacementTiming::with_clock_periods_and_delay(
        arch,
        &packed.netlist,
        clock_periods,
        delay_table,
    )
    .placement_criticality_with_sinks(state, &coords)
}

/// Estimate `(min_constrained_slack_ps, worst_reg_period_ps)` directly from a
/// placed design using per-clock required times and `(dx, dy)` wire delays.
/// Returns `None` for slack when no register endpoint has a clock period.
pub fn placement_wns_and_period_with_delay(
    db: &dyn DeviceView,
    arch: &dyn Arch,
    packed: &PackedDesign,
    state: &PhysState,
    clock_periods: &BTreeMap<NetId, i32>,
    delay_table: &DelayTable,
) -> (Option<i32>, i32) {
    let coords: Vec<Option<siloom_physdb::TileCoord>> = (0..db.num_bels())
        .map(|i| db.bel_coord(siloom_physdb::BelId(i as u32)))
        .collect();
    let pt = timing::PlacementTiming::with_clock_periods_and_delay(
        arch,
        &packed.netlist,
        clock_periods,
        delay_table,
    );
    let (_, _, snap) = pt.placement_critical_edges_with_snapshot(state, &coords, 1000);
    (snap.min_constrained_slack, snap.worst_reg)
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
