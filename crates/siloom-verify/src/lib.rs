//! Independent post-emit functional equivalence verifier for `siloom`.
//!
//! `siloom-verify` is a core crate with **no dependency on any `siloom-arch-*`
//! crate**. It independently decodes emitted configuration artifacts—Lattice
//! iCE40 `.asc` bitstreams and Gowin `gowin_pack`-compatible PNR JSON—into a
//! canonical [`siloom_ir::Netlist`] (`LUT1..4` + `CANON_DFF`, plus `CANON_BOX`
//! for Gowin block RAM, whose configuration and pins are checked but whose
//! memory array is not modeled), aligns primary
//! I/O and sequential register boundaries under an explicit clock/reset/init
//! contract, and proves functional equivalence using
//! [`siloom_synth::ConeEquivOracle`].
//!
//! Every unsupported primitive, unexplained configuration bit, malformed
//! routing entry, or ambiguous register mapping fails closed with
//! [`EquivalenceResult::NotVerified`].

pub mod align;
pub mod canon;
pub mod gowin;
pub mod ice40;

pub use align::{BoundaryMap, TileSite, align_boundaries, site_flop_name};
pub use canon::{CANON_DFF_KIND, VerifyError, canonical_library};
pub use gowin::{
    DecodedGowin, GowinWireResolver, MapWireResolver, decode_gowin_pnr_json, lower_gowin_reference,
};
pub use ice40::{AscFile, DecodedIce40, Ice40BitDb, Ice40Pcf, decode_asc, lower_ice40_reference};

use siloom_ir::Netlist;
use siloom_synth::{ConeEquivOracle, EquivalenceOracle, EquivalenceResult};

/// Default SAT branching/inspection step budget per verification call.
pub const DEFAULT_SAT_BUDGET: u64 = 10_000_000;

/// How deeply physical routing was verified in the post-emit artifact.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RoutingCoverage {
    /// Physical routing switches / `ROUTING` trees were independently decoded
    /// to reconstruct cell-to-cell connectivity.
    Full,
    /// Logical cell connections were checked alongside `ROUTING` syntax,
    /// global single-driver wire uniqueness, and slice endpoint consistency
    /// (without a full device wire resolver).
    EndpointsOnly,
}

/// Explicit clock, reset, and initial-state contract under which equivalence
/// was evaluated.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct VerificationContract {
    /// Maximum SAT literal inspections / decisions allowed in `ConeEquivOracle`.
    pub sat_step_budget: u64,
    /// Human-readable description of the sequential boundary model.
    pub sequential_model: &'static str,
}

impl Default for VerificationContract {
    fn default() -> Self {
        Self {
            sat_step_budget: DEFAULT_SAT_BUDGET,
            sequential_model: "exact combinational cone equivalence across bijective primary I/O, canonical DFF (Q, D, CLK, ARST, ARVAL, INITVAL) boundaries, and opaque CANON_BOX hard blocks (configuration and every pin; contents not modeled)",
        }
    }
}

/// Structured outcome of a post-emit equivalence verification run.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Verdict {
    pub result: EquivalenceResult,
    pub coverage: RoutingCoverage,
    pub contract: VerificationContract,
}

impl Verdict {
    /// Returns `true` iff equivalence was formally proved **with full physical
    /// routing reconstruction**.
    pub fn is_fully_verified(&self) -> bool {
        self.result == EquivalenceResult::Verified && self.coverage == RoutingCoverage::Full
    }

    /// Returns `true` iff the formal equivalence oracle returned `Verified`
    /// (at either [`RoutingCoverage::Full`] or [`RoutingCoverage::EndpointsOnly`]).
    pub fn is_verified(&self) -> bool {
        self.result == EquivalenceResult::Verified
    }
}

/// Run [`ConeEquivOracle`] on two already-canonicalized netlists after
/// aligning primary I/O and sequential boundaries.
pub fn verify_canonical(
    reference: &Netlist,
    candidate: &mut Netlist,
    boundary_map: Option<&BoundaryMap>,
    coverage: RoutingCoverage,
    contract: VerificationContract,
) -> Verdict {
    if let Err(err) = align_boundaries(reference, candidate, boundary_map) {
        return Verdict {
            result: EquivalenceResult::NotVerified(err.to_string()),
            coverage,
            contract,
        };
    }
    let oracle = ConeEquivOracle::new(contract.sat_step_budget).with_library(canonical_library());
    let result = oracle.check_combinational(reference, candidate);
    Verdict {
        result,
        coverage,
        contract,
    }
}

/// Independently decode an iCE40 `.asc` bitstream and prove functional
/// equivalence against a pre-PnR iCE40 reference [`Netlist`].
pub fn verify_ice40_asc(
    reference: &Netlist,
    asc_text: &str,
    db: &Ice40BitDb,
    pcf_text: &str,
    package: &str,
    boundary_map: Option<&BoundaryMap>,
) -> Verdict {
    let contract = VerificationContract::default();
    let ref_canon = match lower_ice40_reference(reference) {
        Ok(nl) => nl,
        Err(err) => {
            return Verdict {
                result: EquivalenceResult::NotVerified(format!("reference: {err}")),
                coverage: RoutingCoverage::Full,
                contract,
            };
        }
    };
    let asc = match AscFile::parse(asc_text) {
        Ok(a) => a,
        Err(err) => {
            return Verdict {
                result: EquivalenceResult::NotVerified(format!("asc parse: {err}")),
                coverage: RoutingCoverage::Full,
                contract,
            };
        }
    };
    let pcf = match Ice40Pcf::parse(pcf_text) {
        Ok(p) => p,
        Err(err) => {
            return Verdict {
                result: EquivalenceResult::NotVerified(format!("pcf parse: {err}")),
                coverage: RoutingCoverage::Full,
                contract,
            };
        }
    };
    let mut decoded = match decode_asc(&asc, db, &pcf, package, &reference.top_module) {
        Ok(d) => d,
        Err(err) => {
            return Verdict {
                result: EquivalenceResult::NotVerified(format!("asc decode: {err}")),
                coverage: RoutingCoverage::Full,
                contract,
            };
        }
    };
    verify_canonical(
        &ref_canon,
        &mut decoded.netlist,
        boundary_map,
        RoutingCoverage::Full,
        contract,
    )
}

/// Independently decode a Gowin `gowin_pack`-compatible PNR JSON document and
/// prove functional equivalence against a pre-PnR Gowin reference [`Netlist`].
///
/// Pass `wires: Some(&dyn GowinWireResolver)` for [`RoutingCoverage::Full`]
/// (reconstructing connectivity directly from `ROUTING` triples); pass `None`
/// for [`RoutingCoverage::EndpointsOnly`].
pub fn verify_gowin_pnr_json(
    reference: &Netlist,
    pnr_json: &str,
    top: Option<&str>,
    wires: Option<&dyn GowinWireResolver>,
) -> Verdict {
    let contract = VerificationContract::default();
    let coverage = if wires.is_some() {
        RoutingCoverage::Full
    } else {
        RoutingCoverage::EndpointsOnly
    };
    let ref_canon = match lower_gowin_reference(reference) {
        Ok(nl) => nl,
        Err(err) => {
            return Verdict {
                result: EquivalenceResult::NotVerified(format!("reference: {err}")),
                coverage,
                contract,
            };
        }
    };
    let mut decoded = match decode_gowin_pnr_json(pnr_json, top, wires) {
        Ok(d) => d,
        Err(err) => {
            return Verdict {
                result: EquivalenceResult::NotVerified(format!("gowin pnr decode: {err}")),
                coverage,
                contract,
            };
        }
    };
    verify_canonical(
        &ref_canon,
        &mut decoded.netlist,
        None,
        decoded.coverage,
        contract,
    )
}
