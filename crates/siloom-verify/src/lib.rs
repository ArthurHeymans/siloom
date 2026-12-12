//! Independent post-emit functional equivalence verifier for `siloom`.
//!
//! `siloom-verify` is a core crate with **no dependency on any `siloom-arch-*`
//! crate**. It independently decodes emitted configuration artifacts—Lattice
//! iCE40 `.asc` and `.bin` bitstreams and Gowin `gowin_pack`-compatible PNR JSON—into a
//! canonical [`siloom_ir::Netlist`] (`LUT1..4` + `CANON_DFF`, plus `CANON_BOX`
//! for Gowin and iCE40 block RAM, whose configuration, initial contents, and
//! pins are checked but whose memory array is not modeled), aligns primary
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
mod signature;
pub mod verilog;

pub use align::{BoundaryMap, TileSite, align_boundaries, site_flop_name, site_ram_name};
pub use canon::{CANON_BOX_KIND, CANON_DFF_KIND, VerifyError, canonical_library};
pub use gowin::{
    DecodedGowin, GowinWireResolver, MapWireResolver, decode_gowin_pnr_json, lower_gowin_reference,
};
pub use ice40::{AscFile, DecodedIce40, Ice40BitDb, Ice40Pcf, decode_asc, lower_ice40_reference};
pub use verilog::{
    ExternalOracleStatus, cross_check_iverilog_combinational, emit_canonical_verilog,
};

use siloom_ir::Netlist;
use siloom_synth::{ConeEquivOracle, EquivalenceResult};

/// Default SAT branching/inspection step budget per verification call.
pub const DEFAULT_SAT_BUDGET: u64 = 10_000_000;

/// How deeply physical routing was verified in the post-emit artifact.
#[derive(Debug, Clone, Copy, PartialEq, Eq, serde::Serialize)]
#[serde(rename_all = "snake_case")]
pub enum RoutingCoverage {
    /// Physical routing switches / `ROUTING` trees were independently decoded
    /// to reconstruct cell-to-cell connectivity.
    Full,
    /// Logical cell connections were checked alongside `ROUTING` syntax,
    /// global single-driver wire uniqueness, and slice endpoint consistency
    /// (without a full device wire resolver).
    EndpointsOnly,
}

/// An opaque hard block whose pins and configuration were verified, but whose
/// internal memory array or DSP behavior is outside the combinational model.
#[derive(Debug, Clone, PartialEq, Eq, serde::Serialize)]
pub struct UnmodeledBlock {
    pub hier_name: String,
    pub box_kind: String,
    pub reason: &'static str,
}

/// Explicit clock, reset, and initial-state contract under which equivalence
/// was evaluated.
#[derive(Debug, Clone, Copy, PartialEq, Eq, serde::Serialize)]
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

/// Sum-type outcome of a post-emit equivalence verification run.
///
/// [`RoutingCoverage`] and [`UnmodeledBlock`] are attached only to [`Self::Proved`]
/// so parse or alignment failures never report a bogus routing coverage.
#[derive(Debug, Clone, PartialEq, Eq, serde::Serialize)]
#[serde(tag = "outcome", content = "details", rename_all = "snake_case")]
pub enum VerdictOutcome {
    Proved {
        coverage: RoutingCoverage,
        unmodeled: Vec<UnmodeledBlock>,
    },
    Refuted(String),
    Inconclusive(String),
}

/// Structured outcome of a post-emit equivalence verification run.
#[derive(Debug, Clone, PartialEq, Eq, serde::Serialize)]
pub struct Verdict {
    #[serde(flatten)]
    pub outcome: VerdictOutcome,
    pub contract: VerificationContract,
}

impl Verdict {
    fn inconclusive(reason: impl Into<String>, contract: VerificationContract) -> Self {
        Self {
            outcome: VerdictOutcome::Inconclusive(reason.into()),
            contract,
        }
    }

    /// Returns `true` iff equivalence was formally proved **with full physical
    /// routing reconstruction**.
    pub fn is_fully_verified(&self) -> bool {
        matches!(
            self.outcome,
            VerdictOutcome::Proved {
                coverage: RoutingCoverage::Full,
                ..
            }
        )
    }

    /// Returns `true` iff the formal equivalence oracle returned `Proved`
    /// (at either [`RoutingCoverage::Full`] or [`RoutingCoverage::EndpointsOnly`]).
    pub fn is_verified(&self) -> bool {
        matches!(self.outcome, VerdictOutcome::Proved { .. })
    }

    /// Routing coverage of a proved verdict, or `None` if not proved.
    pub fn coverage(&self) -> Option<RoutingCoverage> {
        match self.outcome {
            VerdictOutcome::Proved { coverage, .. } => Some(coverage),
            VerdictOutcome::Refuted(_) | VerdictOutcome::Inconclusive(_) => None,
        }
    }

    /// Opaque hard blocks whose internals were not modeled (empty unless proved).
    pub fn unmodeled(&self) -> &[UnmodeledBlock] {
        match &self.outcome {
            VerdictOutcome::Proved { unmodeled, .. } => unmodeled,
            VerdictOutcome::Refuted(_) | VerdictOutcome::Inconclusive(_) => &[],
        }
    }
}

fn collect_unmodeled_boxes(nl: &Netlist) -> Vec<UnmodeledBlock> {
    nl.cells
        .iter()
        .filter(|c| nl.interner.resolve(c.kind) == CANON_BOX_KIND)
        .map(|c| UnmodeledBlock {
            hier_name: c.hier_name.clone(),
            box_kind: c
                .params
                .get("PRIM")
                .cloned()
                .unwrap_or_else(|| CANON_BOX_KIND.to_owned()),
            reason: "opaque CANON_BOX: pins and configuration verified, internal state not modeled",
        })
        .collect()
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
        return Verdict::inconclusive(err.to_string(), contract);
    }
    let oracle = ConeEquivOracle::new(contract.sat_step_budget).with_library(canonical_library());
    let outcome = match oracle.check_combinational(reference, candidate) {
        EquivalenceResult::Verified => VerdictOutcome::Proved {
            coverage,
            unmodeled: collect_unmodeled_boxes(reference),
        },
        EquivalenceResult::Counterexample(ce) => VerdictOutcome::Refuted(ce),
        EquivalenceResult::NotVerified(reason) => VerdictOutcome::Inconclusive(reason),
    };
    Verdict { outcome, contract }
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
    let asc = match AscFile::parse(asc_text) {
        Ok(a) => a,
        Err(err) => {
            return Verdict::inconclusive(
                format!("asc parse: {err}"),
                VerificationContract::default(),
            );
        }
    };
    verify_ice40_config(reference, &asc, db, pcf_text, package, boundary_map)
}

/// Verify an independently unpacked SPI image or parsed ASC file.
pub fn verify_ice40_config(
    reference: &Netlist,
    asc: &AscFile,
    db: &Ice40BitDb,
    pcf_text: &str,
    package: &str,
    boundary_map: Option<&BoundaryMap>,
) -> Verdict {
    let contract = VerificationContract::default();
    let ref_canon = match lower_ice40_reference(reference) {
        Ok(nl) => nl,
        Err(err) => return Verdict::inconclusive(format!("reference: {err}"), contract),
    };
    let pcf = match Ice40Pcf::parse(pcf_text, &reference.top_ports) {
        Ok(p) => p,
        Err(err) => return Verdict::inconclusive(format!("pcf parse: {err}"), contract),
    };
    let mut decoded = match decode_asc(asc, db, &pcf, package, &reference.top_module) {
        Ok(d) => d,
        Err(err) => return Verdict::inconclusive(format!("asc decode: {err}"), contract),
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
    let ref_canon = match lower_gowin_reference(reference) {
        Ok(nl) => nl,
        Err(err) => return Verdict::inconclusive(format!("reference: {err}"), contract),
    };
    let mut decoded = match decode_gowin_pnr_json(pnr_json, top, wires) {
        Ok(d) => d,
        Err(err) => return Verdict::inconclusive(format!("gowin pnr decode: {err}"), contract),
    };
    verify_canonical(
        &ref_canon,
        &mut decoded.netlist,
        None,
        decoded.coverage,
        contract,
    )
}
