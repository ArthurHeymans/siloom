//! Immutable placed-and-routed design snapshot for reporting.

use siloom_physdb::{Arch, ArchCheckError, DeviceView, PackedDesign, PlacedRouted, archcheck};
use siloom_sta::{SdcConstraints, StaEngine, StaError, TimingDetails, TimingReport};
use std::sync::Arc;
use thiserror::Error;

/// Default maximum number of setup/hold paths cached in [`Design::details`].
pub(crate) const DEFAULT_REPORT_PATHS: usize = 64;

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
    pub details: TimingDetails,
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
        let detailed =
            sta.full_analyze_detailed(&*db, &*arch, &packed, &pr, &sdc, DEFAULT_REPORT_PATHS)?;
        Ok(Self {
            db,
            arch,
            packed,
            pr,
            sdc,
            report: detailed.report,
            details: detailed.details,
        })
    }
}
