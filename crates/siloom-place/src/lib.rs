//! Dense placement state, transactional moves, and deterministic FPGA placers.

mod global;
mod legalize;
mod refine;
mod rng;
mod state;

#[cfg(test)]
mod tests;

pub use state::{PhysState, PlaceError, UndoJournal};

use legalize::PlacementCtx;
use siloom_ir::NetId;
use siloom_physdb::{Arch, DeviceView, PackedDesign};
use std::collections::BTreeMap;

/// Pluggable density-gradient solver seam (CPU SIMD reference or GPU `wgpu`/CUDA).
pub trait DensitySolver: Send + Sync {
    fn compute_density_grad(&self, xs: &[f32], ys: &[f32], grad_x: &mut [f32], grad_y: &mut [f32]);
}

/// Pluggable wirelength-gradient solver seam.
pub trait WirelengthGrad: Send + Sync {
    fn compute_wl_grad(&self, xs: &[f32], ys: &[f32], grad_x: &mut [f32], grad_y: &mut [f32]);
}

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
    /// Place with per-net criticalities in thousandths. Each steering net has
    /// weight `1 + 3 * criticality / 1000`, retaining fractional weights in
    /// fixed point. Unspecified nets use unit weight. Clocks, constant nets
    /// and nets with more than 32 pins are not steering nets.
    pub fn place_with_net_weights(
        &self,
        db: &dyn DeviceView,
        arch: &dyn Arch,
        packed: &PackedDesign,
        seed: u64,
        net_weights: &BTreeMap<NetId, u32>,
    ) -> Result<PhysState, PlaceError> {
        let ctx = PlacementCtx::new(db, arch, packed);
        let nets = global::SteeringNets::new(arch, &packed.netlist, net_weights);
        let positions = global::relax(&ctx, &nets, self.iterations);
        let mut state = ctx.legalize(Some(&positions))?;
        refine::RelocCtx::new(&ctx, &nets).run(
            &mut state,
            self.anneal_moves_per_unit,
            self.refine_passes,
            seed,
        )?;
        Ok(state)
    }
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
