//! Serializable `.slm` design checkpoints with fail-closed re-validation.
//!
//! Checkpoints store the raw packed netlist, placement/routing state, SDC
//! constraints, device metadata, and timing summary without bypassing the
//! [`LegalDesign`] proof boundary: restoring a checkpoint always re-runs
//! [`archcheck_into`] and verifies [`DeviceMeta`] before minting a fresh
//! [`LegalDesign`].

use serde::{Deserialize, Serialize};
use serde_json::Value;
use siloom_physdb::{
    Arch, ArchCheckError, DeviceMeta, DeviceView, LegalDesign, PackedDesign, PlacedRouted,
    archcheck_into,
};
use siloom_sta::{SdcConstraints, StaEngine, StaError, TargetKind, TimingReport};
use std::collections::BTreeMap;
use std::path::Path;
use thiserror::Error;

/// Current `.slm` checkpoint schema version.
// A v1 reader would silently discard generated clock phase. New readers
// can still restore v1 constraints, whose generated clocks were unshifted.
// A v2 reader would silently discard the selector kind of clock targets.
pub const CHECKPOINT_VERSION: u32 = 3;

#[derive(Debug, Error)]
pub enum CheckpointError {
    #[error("checkpoint I/O error: {0}")]
    Io(#[from] std::io::Error),
    #[error("checkpoint JSON error: {0}")]
    Json(#[from] serde_json::Error),
    #[error("unsupported checkpoint version {found} (expected {expected})")]
    UnsupportedVersion { found: u32, expected: u32 },
    #[error(
        "checkpoint device mismatch: checkpoint is for `{found}`, loaded device is `{expected}`"
    )]
    DeviceMismatch { found: String, expected: String },
    #[error("checkpoint failed architecture legality check: {0}")]
    ArchCheck(#[from] ArchCheckError),
    #[error("checkpoint failed STA re-verification: {0}")]
    Sta(#[from] StaError),
}

/// Compact headline timing summary recorded in a [`DesignCheckpoint`].
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct CheckpointTimingSummary {
    pub wns_ps: i32,
    pub whs_ps: i32,
    pub fmax_mhz: u32,
    pub reg_to_reg_fmax_mhz: u32,
    pub unconstrained_endpoints: usize,
    #[serde(default)]
    pub estimated_timing_arcs: usize,
}

impl From<&TimingReport> for CheckpointTimingSummary {
    fn from(r: &TimingReport) -> Self {
        Self {
            wns_ps: r.wns_ps,
            whs_ps: r.whs_ps,
            fmax_mhz: r.fmax_mhz,
            reg_to_reg_fmax_mhz: r.reg_to_reg_fmax_mhz,
            unconstrained_endpoints: r.unconstrained_endpoints,
            estimated_timing_arcs: r.estimated_timing_arcs,
        }
    }
}

/// Serializable placed-and-routed design checkpoint (`.slm`).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DesignCheckpoint {
    pub version: u32,
    pub device_meta: DeviceMeta,
    pub revision: u64,
    pub packed: PackedDesign,
    pub pr: PlacedRouted,
    pub sdc: SdcConstraints,
    pub timing_summary: CheckpointTimingSummary,
}

impl DesignCheckpoint {
    /// Capture a checkpoint from a validated [`LegalDesign`], bumping the
    /// netlist's `revision` counter to mark the snapshot.
    pub fn capture(legal: &LegalDesign, sdc: &SdcConstraints, report: &TimingReport) -> Self {
        let mut packed = legal.packed().clone();
        packed.netlist.revision = packed.netlist.revision.saturating_add(1);
        let revision = packed.netlist.revision;
        Self {
            version: CHECKPOINT_VERSION,
            device_meta: legal.device_meta().clone(),
            revision,
            packed,
            pr: legal.pr().clone(),
            sdc: sdc.clone(),
            timing_summary: CheckpointTimingSummary::from(report),
        }
    }

    /// Write this checkpoint as pretty JSON to `path`.
    pub fn save(&self, path: impl AsRef<Path>) -> Result<(), CheckpointError> {
        let json = serde_json::to_string_pretty(self)?;
        std::fs::write(path, json)?;
        Ok(())
    }

    /// Load a checkpoint from `path` (does not mint a [`LegalDesign`] until
    /// [`Self::restore`] validates it against a live device).
    pub fn load(path: impl AsRef<Path>) -> Result<Self, CheckpointError> {
        Self::parse(&std::fs::read_to_string(path)?)
    }

    fn parse(text: &str) -> Result<Self, CheckpointError> {
        let mut json: Value = serde_json::from_str(text)?;
        if json["version"].as_u64().is_some_and(|v| v < 3) {
            move_clock_target_kinds(&mut json)?;
        }
        let cp: Self = serde_json::from_value(json)?;
        if !(1..=CHECKPOINT_VERSION).contains(&cp.version) {
            return Err(CheckpointError::UnsupportedVersion {
                found: cp.version,
                expected: CHECKPOINT_VERSION,
            });
        }
        Ok(cp)
    }

    /// Verify device metadata, re-run [`archcheck_into`] to mint a fresh
    /// [`LegalDesign`], and re-run STA so the returned [`TimingReport`] is
    /// guaranteed consistent with the restored design.
    pub fn restore(
        self,
        db: &dyn DeviceView,
        arch: &dyn Arch,
    ) -> Result<(LegalDesign, SdcConstraints, TimingReport), CheckpointError> {
        if !(1..=CHECKPOINT_VERSION).contains(&self.version) {
            return Err(CheckpointError::UnsupportedVersion {
                found: self.version,
                expected: CHECKPOINT_VERSION,
            });
        }
        if self.device_meta != *db.meta() {
            return Err(CheckpointError::DeviceMismatch {
                found: format!("{}/{}", self.device_meta.part, self.device_meta.package),
                expected: format!("{}/{}", db.meta().part, db.meta().package),
            });
        }
        let legal = archcheck_into(db, arch, self.packed, self.pr)?;
        let report =
            StaEngine::default().full_analyze(db, arch, legal.packed(), legal.pr(), &self.sdc)?;
        Ok((legal, self.sdc, report))
    }
}

/// Up to version 2, the target kinds of clocks were in a map beside the clocks.
fn move_clock_target_kinds(checkpoint: &mut Value) -> serde_json::Result<()> {
    let Some(kinds) = checkpoint.pointer_mut("/sdc/clock_target_kinds") else {
        return Ok(());
    };
    let kinds: BTreeMap<String, TargetKind> = serde_json::from_value(kinds.take())?;
    for (name, kind) in kinds {
        let clocks = checkpoint.pointer_mut("/sdc/clocks");
        if let Some(Value::Object(clock)) = clocks.and_then(|c| c.get_mut(&name)) {
            clock.insert("target_kind".into(), serde_json::to_value(kind)?);
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Effort, place_route_and_refine};
    use siloom_ir::{Netlist, PortDir, Signal, TopPort};
    use siloom_physdb::{ChipDb, MockArch};
    use siloom_synth::TechLibrary;

    #[test]
    fn checkpoint_roundtrips_and_fails_closed_on_wrong_device_or_tamper() {
        let db = ChipDb::mock_grid(4, 4);
        let arch = MockArch;
        let mut nl = Netlist::new("cp_smoke");
        let clk = nl.add_net("clk");
        nl.nets[clk].is_clock = true;
        nl.top_ports.push(TopPort {
            name: "clk".to_owned(),
            dir: PortDir::Input,
            bits: vec![Signal::Net(clk)],
            range: Default::default(),
        });
        let clk_iob = nl.add_cell("u_clk", "IOB");
        nl.connect(clk_iob, "O", PortDir::Output, clk).unwrap();
        let q0 = nl.add_net("q0");
        let d0 = nl.add_cell("d0", "DFF");
        let d1 = nl.add_cell("d1", "DFF");
        nl.connect(d0, "CLK", PortDir::Input, clk).unwrap();
        nl.connect(d0, "Q", PortDir::Output, q0).unwrap();
        nl.connect(d1, "CLK", PortDir::Input, clk).unwrap();
        nl.connect(d1, "D", PortDir::Input, q0).unwrap();

        let packed = PackedDesign::from_netlist(nl);
        let sdc =
            SdcConstraints::parse_subset("create_clock -period 10.0 [get_ports clk]").unwrap();
        let out = place_route_and_refine(
            &db,
            &arch,
            packed,
            TechLibrary::default(),
            &sdc,
            Effort::Fast,
            1,
        )
        .unwrap();

        let cp = DesignCheckpoint::capture(&out.legal, &sdc, &out.report);
        assert_eq!(cp.revision, 1);

        let serialized = serde_json::to_string(&cp).unwrap();
        let decoded: DesignCheckpoint = serde_json::from_str(&serialized).unwrap();
        // Version 2 kept the target kinds of clocks beside the clocks.
        let mut json: Value = serde_json::from_str(&serialized).unwrap();
        json["version"] = 2.into();
        let clock = json["sdc"]["clocks"]["clk"].as_object_mut().unwrap();
        let kind = clock.remove("target_kind").unwrap();
        json["sdc"]["clock_target_kinds"] = serde_json::json!({ "clk": kind });
        let legacy = DesignCheckpoint::parse(&json.to_string()).unwrap();
        json["sdc"]["clock_target_kinds"] = Value::Null;
        assert!(DesignCheckpoint::parse(&json.to_string()).is_err());
        let (restored, restored_sdc, restored_rep) = legacy.restore(&db, &arch).unwrap();
        assert_eq!(restored.packed().netlist.revision, 1);
        assert_eq!(restored_sdc, sdc);
        assert_eq!(restored_rep.wns_ps, out.report.wns_ps);

        // Wrong device dimensions must fail closed.
        let other_db = ChipDb::mock_grid(6, 6);
        assert!(matches!(
            decoded.clone().restore(&other_db, &arch),
            Err(CheckpointError::DeviceMismatch { .. })
        ));

        // Tampering with routing must fail closed via archcheck.
        let mut tampered = decoded;
        tampered.pr.net_pips.clear();
        assert!(matches!(
            tampered.restore(&db, &arch),
            Err(CheckpointError::ArchCheck(_))
        ));
    }
}
