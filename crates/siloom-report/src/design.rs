//! Immutable placed-and-routed design snapshot for reporting.

use siloom_physdb::{Arch, ArchCheckError, DeviceView, PackedDesign, PlacedRouted, archcheck};
use siloom_sta::{SdcConstraints, StaEngine, StaError, TimingEngine, TimingReport};
use std::sync::Arc;
use thiserror::Error;

/// Errors returned when constructing or validating a [`Design`].
#[derive(Debug, Error)]
pub enum DesignError {
    #[error("architecture legality check failed: {0}")]
    ArchCheck(#[from] ArchCheckError),
    #[error("STA error: {0}")]
    Sta(#[from] StaError),
}

/// Immutable, validated, placed-and-routed design snapshot.
///
/// Every query borrows `&Design`, so read-only analysis cannot mutate it.
pub struct Design {
    pub db: Arc<dyn DeviceView>,
    pub arch: Arc<dyn Arch>,
    pub packed: PackedDesign,
    pub pr: PlacedRouted,
    pub sdc: SdcConstraints,
    pub report: TimingReport,
}

impl Design {
    /// Validate a placed-and-routed design with [`archcheck`] and run full STA.
    pub fn new(
        db: Arc<dyn DeviceView>,
        arch: Arc<dyn Arch>,
        packed: PackedDesign,
        pr: PlacedRouted,
        sdc: SdcConstraints,
    ) -> Result<Self, DesignError> {
        archcheck(&*db, &*arch, &packed, &pr)?;
        let mut sta = StaEngine::default();
        let report = sta.full_analyze(&*db, &*arch, &packed, &pr, &sdc)?;
        Ok(Self {
            db,
            arch,
            packed,
            pr,
            sdc,
            report,
        })
    }
}
