//! Reusable PnR + STA flow orchestration shared by CLI, benchmarks, and embedding callers.

pub mod checkpoint;
#[cfg(feature = "conformance")]
pub mod conformance;
mod physopt;
mod refine;
mod remap;
mod seeds;
mod trial;

pub use checkpoint::{CHECKPOINT_VERSION, CheckpointError, DesignCheckpoint};
pub use physopt::{PhysicalLutRemapper, PhysicalPinSwapper};
pub use refine::{FlowConfig, place_route_and_refine, place_route_and_refine_with_config};
pub use remap::maybe_phys_remap;

use siloom_ir::Netlist;
use siloom_physdb::{LegalDesign, PackedDesign, PlacedRouted};
use siloom_route::RouteStats;
use siloom_sta::TimingReport;
use siloom_synth::{
    AigLutMapper, ConeEquivOracle, EquivalenceResult, ProtectedCells, RegisterMap, TechLibrary,
    factor_dff_controls_with_protected, optimize_dffs_with_protected, optimize_mfs2_with_protected,
    pack_luts_with_protected, scorr_dffs_with_protected, simplify_dff_d_dont_cares_with_protected,
};

/// Failure of a flow stage.
///
/// Every stage error keeps its source type so embedding callers can match on
/// it instead of parsing a message.
#[derive(Debug, thiserror::Error)]
#[non_exhaustive]
pub enum FlowError {
    #[error(transparent)]
    Place(#[from] siloom_place::PlaceError),
    #[error(transparent)]
    Route(#[from] siloom_route::RouteError),
    #[error(transparent)]
    Sta(#[from] siloom_sta::StaError),
    #[error(transparent)]
    ArchCheck(#[from] siloom_physdb::ArchCheckError),
    #[error(transparent)]
    Synth(#[from] siloom_synth::SynthError),
    /// A logic transformation could not be proven equivalent, or was proven
    /// to change behavior.
    #[error("{stage} {verdict}")]
    Verification {
        stage: &'static str,
        verdict: VerificationFailure,
    },
    /// Every placement tried, including `fresh_seeds` extra placement seeds,
    /// failed; `last` is the final failure.
    #[error("{last} (no placement routed, including {fresh_seeds} extra placement seed(s))")]
    PlacementsExhausted {
        fresh_seeds: u64,
        last: Box<FlowError>,
    },
    /// A stage reported success but its result failed an independent check
    /// (`archcheck` or STA). Always a bug, never a QoR rejection.
    #[error("internal error: {0}")]
    Internal(String),
}

/// Why a verified logic transformation was rejected.
#[derive(Debug, Clone, PartialEq, Eq, thiserror::Error)]
#[non_exhaustive]
pub enum VerificationFailure {
    #[error("could not be verified: {0}")]
    NotVerified(String),
    #[error("changed behavior: {0}")]
    Counterexample(String),
}

pub type FlowResult<T> = Result<T, FlowError>;

/// Search budget for synthesis and physical refinement.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum Effort {
    /// Skip care-set refinement and run a single placement and route per candidate.
    Fast,
    /// Analytical placement + PathFinder route + 1 bounded incremental
    /// timing-driven repair of critical nets (default).
    #[default]
    Default,
    /// Full multi-pass timing-driven re-placement, full TD reroutes, and
    /// post-route arrival-aware LUT pin swapping.
    High,
}

/// Pre-packing AIG LUT optimization mode.
///
/// Encoding optimization and formal verification as a single sum type makes the
/// invalid `{ enabled: false, verify: true }` combination unrepresentable.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub enum LutOpt {
    #[default]
    Off,
    On,
    OnVerified,
}

impl LutOpt {
    pub const fn is_enabled(self) -> bool {
        !matches!(self, Self::Off)
    }

    pub const fn is_verified(self) -> bool {
        matches!(self, Self::OnVerified)
    }
}

/// Result of optional pre-packing LUT optimization.
pub struct OptOutcome {
    pub netlist: Netlist,
    pub before_luts: usize,
    pub after_luts: usize,
    pub mode: LutOpt,
}

/// Heuristically estimate structural arrival times (ps) for non-LUT boundary
/// drivers (architecture-supplied slow hard blocks and carry chains) in
/// topological order so pre-PnR AIG cut mapping absorbs late-arriving outputs
/// into the top of downstream LUT cones.
fn estimate_boundary_arrivals_ps(
    nl: &Netlist,
    lib: &TechLibrary,
) -> std::collections::BTreeMap<siloom_ir::NetId, i32> {
    use siloom_ir::{PortDir, Signal};
    let mut arrivals: std::collections::BTreeMap<siloom_ir::NetId, i32> =
        std::collections::BTreeMap::new();
    // Seed synchronous hard-block outputs using target-supplied arrival times.
    if !lib.boundary_output_arrivals_ps.is_empty() {
        for cell in &nl.cells {
            let kind = nl.interner.resolve(cell.kind);
            if let Some(&(_, arr_ps)) = lib
                .boundary_output_arrivals_ps
                .iter()
                .find(|&&(k, _)| k == kind)
            {
                for p in &cell.ports {
                    if p.dir == PortDir::Output
                        && let Signal::Net(nid) = p.signal
                    {
                        arrivals.insert(nid, arr_ps);
                    }
                }
            }
        }
    }
    let Some(carry) = lib.carry_chain_timing else {
        return arrivals;
    };
    // Collect carry cells and propagate in Kahn topological order so long chains
    // converge in a single pass regardless of cell numbering.
    let mut carry_idx_by_cell: Vec<Option<usize>> = vec![None; nl.cells.len()];
    let mut carry_cells: Vec<usize> = Vec::new();
    for (i, c) in nl.cells.iter().enumerate() {
        if nl.interner.resolve(c.kind) == carry.cell_kind {
            carry_idx_by_cell[i] = Some(carry_cells.len());
            carry_cells.push(i);
        }
    }
    if carry_cells.is_empty() {
        return arrivals;
    }
    let n_carry = carry_cells.len();
    let mut indeg = vec![0u32; n_carry];
    let mut succs: Vec<Vec<usize>> = vec![Vec::new(); n_carry];
    for (ai, &ci) in carry_cells.iter().enumerate() {
        for p in &nl.cells[ci].ports {
            if p.dir == PortDir::Input
                && let Signal::Net(nid) = p.signal
                && let Some(drv) = &nl.nets[nid].driver
                && let Some(drv_ai) = carry_idx_by_cell[drv.cell.0 as usize]
                && drv_ai != ai
            {
                indeg[ai] += 1;
                succs[drv_ai].push(ai);
            }
        }
    }
    let mut q: std::collections::VecDeque<usize> =
        (0..n_carry).filter(|&a| indeg[a] == 0).collect();
    while let Some(ai) = q.pop_front() {
        let cell = &nl.cells[carry_cells[ai]];
        let mut cin_arr: Option<i32> = None;
        let mut data_arr: i32 = 0;
        let mut sum_net = None;
        let mut cout_net = None;
        for p in &cell.ports {
            let pname = nl.interner.resolve(p.port);
            match (p.dir, p.signal) {
                (PortDir::Input, Signal::Net(nid)) => {
                    let a = arrivals.get(&nid).copied().unwrap_or(0);
                    if pname == carry.cin_port {
                        cin_arr = Some(a);
                    } else {
                        data_arr = data_arr.max(a);
                    }
                }
                (PortDir::Output, Signal::Net(nid)) => {
                    if pname == carry.sum_port {
                        sum_net = Some(nid);
                    } else if pname == carry.cout_port {
                        cout_net = Some(nid);
                    }
                }
                _ => {}
            }
        }
        let cout_val =
            (data_arr + carry.data_to_cout_ps).max(cin_arr.map_or(0, |c| c + carry.cin_to_cout_ps));
        let sum_val =
            (data_arr + carry.data_to_sum_ps).max(cin_arr.map_or(0, |c| c + carry.cin_to_sum_ps));
        if let Some(nid) = cout_net {
            arrivals
                .entry(nid)
                .and_modify(|v| *v = (*v).max(cout_val))
                .or_insert(cout_val);
        }
        if let Some(nid) = sum_net {
            arrivals
                .entry(nid)
                .and_modify(|v| *v = (*v).max(sum_val))
                .or_insert(sum_val);
        }
        for &s in &succs[ai] {
            indeg[s] -= 1;
            if indeg[s] == 0 {
                q.push_back(s);
            }
        }
    }
    arrivals
}

impl LutOpt {
    pub fn optimize(&self, netlist: Netlist, lib: &TechLibrary) -> FlowResult<OptOutcome> {
        self.optimize_with_protected(netlist, lib, &[], Effort::Default)
    }

    /// Optimize `netlist` while preserving any cell matching `protected_instances`
    /// (e.g. Gowin `INS_LOC` targets) from sequential FF removal or deduplication.
    ///
    /// [`LutOpt::OnVerified`] runs exactly the same passes as [`LutOpt::On`] and
    /// proves each stage, so verifying a build never changes it.
    pub fn optimize_with_protected(
        &self,
        mut netlist: Netlist,
        lib: &TechLibrary,
        protected_instances: &[String],
        effort: Effort,
    ) -> FlowResult<OptOutcome> {
        let lut_count = |nl: &Netlist| {
            nl.cells
                .iter()
                .filter(|c| lib.is_lut_kind(nl.interner.resolve(c.kind)))
                .count()
        };
        let before_luts = lut_count(&netlist);
        if !self.is_enabled() {
            return Ok(OptOutcome {
                netlist,
                before_luts,
                after_luts: before_luts,
                mode: LutOpt::Off,
            });
        }
        let protected = ProtectedCells::new(protected_instances);
        let mut proof = self.is_verified().then(|| StageProof::new(&netlist, lib));
        let run_map = |nl: &mut Netlist, map_lib: &TechLibrary| -> FlowResult<()> {
            let arrivals = estimate_boundary_arrivals_ps(nl, map_lib);
            let has_protected = nl
                .cells
                .iter()
                .any(|c| protected.is_protected_cell(nl, c.id));
            let mask: Option<Vec<bool>> = has_protected.then(|| {
                nl.cells
                    .iter()
                    .map(|c| !protected.is_protected_cell(nl, c.id))
                    .collect()
            });
            let mapper = AigLutMapper::with_library(map_lib.clone());
            let delay = if arrivals.is_empty() {
                1
            } else {
                map_lib.lut_delay_ps
            };
            if let Some(mapped) =
                mapper.map_with_arrivals_masked(nl, &arrivals, delay, mask.as_deref())?
            {
                *nl = mapped;
            }
            let _ = pack_luts_with_protected(nl, map_lib, &protected);
            Ok(())
        };
        let mut facts = RegisterMap::default();
        let _ = optimize_dffs_with_protected(&mut netlist, lib, &protected, &mut facts);
        let _ = scorr_dffs_with_protected(&mut netlist, lib, &protected, &mut facts);
        let _ = simplify_dff_d_dont_cares_with_protected(&mut netlist, lib, &protected);
        // Keep Pass 1 in pure K=4 LUTs so DFF control factoring, care-set
        // simplification, and Pass 2 AIG optimization see an unfragmented graph,
        // while still recognizing hard muxes so `pack_luts` protects pre-existing mux leaves.
        let mut k4_lib = lib.clone();
        k4_lib.wide_mux = lib.wide_mux.protect_only();
        run_map(&mut netlist, &k4_lib)?;
        if let Some(proof) = &mut proof {
            proof.stage("LUT optimization", &netlist, std::mem::take(&mut facts))?;
        }
        let factored = factor_dff_controls_with_protected(&mut netlist, lib, &protected);
        let (consts, dups) =
            optimize_dffs_with_protected(&mut netlist, lib, &protected, &mut facts);
        let simplified = simplify_dff_d_dont_cares_with_protected(&mut netlist, lib, &protected);
        let changed_dffs = factored + consts + dups + simplified > 0;
        if changed_dffs && let Some(proof) = &mut proof {
            proof.stage("DFF control factoring", &netlist, facts)?;
        }
        // Technology mapping is mandatory at every effort. Only the optional
        // care-set search gets a larger budget, and it stops at a fixed point.
        let rounds = match effort {
            Effort::Fast => 0,
            Effort::Default => 1,
            Effort::High => 2,
        };
        let mut changed = changed_dffs || lib.wide_mux.emitted_mux5().is_some();
        if changed {
            run_map(&mut netlist, lib)?;
        }
        for _ in 0..rounds {
            let mfs2 = optimize_mfs2_with_protected(&mut netlist, lib, &protected);
            if !mfs2.changed {
                break;
            }
            changed = true;
            if mfs2.removed > 0 {
                let _ = pack_luts_with_protected(&mut netlist, lib, &protected);
            }
        }
        if changed && let Some(proof) = &mut proof {
            proof.stage("final LUT mapping", &netlist, RegisterMap::default())?;
        }
        let after_luts = lut_count(&netlist);
        Ok(OptOutcome {
            netlist,
            before_luts,
            after_luts,
            mode: *self,
        })
    }
}

/// Proves each optimization stage against the last proven netlist.
struct StageProof {
    oracle: ConeEquivOracle,
    proven: Netlist,
}

impl StageProof {
    fn new(netlist: &Netlist, lib: &TechLibrary) -> Self {
        Self {
            oracle: ConeEquivOracle::default().with_library(lib.clone()),
            proven: netlist.clone(),
        }
    }

    fn stage(
        &mut self,
        stage: &'static str,
        netlist: &Netlist,
        facts: RegisterMap,
    ) -> FlowResult<()> {
        let verdict = match self.oracle.check_sequential(&self.proven, netlist, &facts) {
            EquivalenceResult::Verified => {
                self.proven = netlist.clone();
                return Ok(());
            }
            EquivalenceResult::NotVerified(reason) => VerificationFailure::NotVerified(reason),
            EquivalenceResult::Counterexample(details) => {
                VerificationFailure::Counterexample(details)
            }
        };
        Err(FlowError::Verification { stage, verdict })
    }
}

#[derive(Debug, Default, Clone, Copy)]
pub struct StageTimings {
    pub place_ms: u128,
    pub route_ms: u128,
    pub sta_ms: u128,
    pub refine_ms: u128,
}

pub struct PnrOutcome {
    /// Proof-carrying placed & routed design validated by [`siloom_physdb::archcheck_into`].
    pub legal: LegalDesign,
    pub hpwl: u64,
    /// Calibrated 1-hop diagonal interconnect delay estimate (`(0,0) -> (1,1)`) in ps,
    /// reused by post-placement physical remapping without rebuilding [`siloom_physdb::DelayTable`].
    pub one_hop_delay_ps: i32,
    pub report: TimingReport,
    pub initial_reg_fmax: u32,
    pub initial_wns: i32,
    pub pin_swaps: usize,
    pub td_place: bool,
    pub td_passes: usize,
    pub timings: StageTimings,
    pub route_stats: RouteStats,
    /// Informational messages about rejected or skipped refinement steps.
    pub diagnostics: Vec<String>,
    /// Bugs caught by an independent check during refinement: a stage
    /// reported success but its result failed `archcheck` or STA. The
    /// offending candidate was discarded, so the outcome is still legal, but
    /// any entry here is a defect in the router, placer, or timing engine and
    /// should be reported. Empty on a healthy run.
    pub internal_errors: Vec<String>,
}

impl PnrOutcome {
    /// A different netlist must not win by losing timing coverage or by
    /// introducing a setup or hold violation that strict mode would reject.
    pub fn improves_on(&self, base: &Self) -> bool {
        let a = &self.report;
        let b = &base.report;
        if a.unmatched_clocks != b.unmatched_clocks
            || a.unconstrained_endpoints > b.unconstrained_endpoints
        {
            return false;
        }
        // Never accept a worse hold violation.
        if a.whs_ps.min(0) < b.whs_ps.min(0) {
            return false;
        }
        // Never introduce a raw strict-mode setup failure when the incumbent
        // already passed raw `wns_ps`.
        if b.wns_ps >= 0 && a.wns_ps < 0 {
            return false;
        }
        if a.whs_ps.min(0) > b.whs_ps.min(0) {
            // Eliminating a hold violation (broken at every frequency) takes
            // priority over setup deltas; a partial hold reduction must not
            // regress setup timing.
            return a.whs_ps >= 0 || timing_not_worse(a, b);
        }
        primary_wns(a).min(0) >= primary_wns(b).min(0)
            && td_candidate_better(
                a,
                self.pr().total_pips(),
                self.hpwl,
                b,
                base.pr().total_pips(),
                base.hpwl,
            )
    }

    pub fn packed(&self) -> &PackedDesign {
        self.legal.packed()
    }

    pub fn pr(&self) -> &PlacedRouted {
        self.legal.pr()
    }
}

/// Whether an STA failure on an otherwise legal candidate is a property of
/// that candidate rather than a bug.
///
/// The incumbent design was analyzed with the same SDC, so a constraint that
/// no longer resolves was broken by the candidate itself. A move of a
/// connection to a different LUT pin can leave a `get_pins u_lut/I0` selector
/// matching nothing (`UnmatchedConstraint`), or make two clocks resolve to the
/// same net (`InvalidClock`). Such candidates are rejected, not reported.
pub(crate) fn sta_rejects_candidate(err: &siloom_sta::StaError) -> bool {
    matches!(
        err,
        siloom_sta::StaError::UnmatchedConstraint(_) | siloom_sta::StaError::InvalidClock(_)
    )
}

/// Router guidance from a timing report's per-net and per-sink criticality.
pub(crate) fn report_criticality(report: &TimingReport) -> siloom_route::Criticality<'_> {
    siloom_route::Criticality::new(&report.net_criticality, &report.sink_criticality)
}

/// Primary setup WNS for optimization: uses `fixable_wns_ps` when clock domains
/// exist (covering all same-clock and related commensurable cross-clock paths, while
/// excluding unfixable near-zero asynchronous LCM edge alignments).
pub(crate) fn primary_wns(report: &TimingReport) -> i32 {
    if report.clock_domains.is_empty() {
        report.wns_ps
    } else {
        report.fixable_wns_ps
    }
}

/// Whether `new` is at least as good as `old`.
///
/// When either report has negative setup slack on its primary domain objective,
/// `(same_clock_wns_ps, same_clock_tns_ps)` is the primary objective so an
/// improvement on a failing fast clock domain is never rejected by an unfixable
/// cross-clock CDC path or a small shift on a passing slower clock domain.
pub fn timing_not_worse(new: &TimingReport, old: &TimingReport) -> bool {
    let new_wns = primary_wns(new);
    let old_wns = primary_wns(old);
    if old_wns < 0 || new_wns < 0 {
        if new_wns != old_wns {
            return new_wns > old_wns;
        }
        if new.same_clock_tns_ps != old.same_clock_tns_ps {
            return new.same_clock_tns_ps > old.same_clock_tns_ps;
        }
        return new.worst_reg_period_ps <= old.worst_reg_period_ps;
    }
    // In multi-clock designs, `worst_reg_period_ps` is dominated by the slowest
    // clock domain, so once all clocks pass, optimize the tightest domain's
    // setup margin (`primary_wns`) while guarding each secondary clock domain
    // against slack regression beyond `SECONDARY_CLOCK_SLACK_GUARD_PS`.
    const SECONDARY_CLOCK_SLACK_GUARD_PS: i32 = 250;
    if !old.clock_domains.is_empty() {
        if new_wns < old_wns {
            return false;
        }
        for (clk, old_dom) in &old.clock_domains {
            let Some(new_dom) = new.clock_domains.get(clk) else {
                return false;
            };
            if new_dom.wns_ps
                < old_dom
                    .wns_ps
                    .saturating_sub(SECONDARY_CLOCK_SLACK_GUARD_PS)
            {
                return false;
            }
        }
        return true;
    }
    new.worst_reg_period_ps <= old.worst_reg_period_ps && new_wns >= old_wns
}

/// Whether a closed-loop candidate strictly beats the current best.
pub fn td_candidate_better(
    cand_report: &TimingReport,
    cand_pips: usize,
    cand_hpwl: u64,
    best_report: &TimingReport,
    best_pips: usize,
    best_hpwl: u64,
) -> bool {
    if !timing_not_worse(cand_report, best_report) {
        return false;
    }
    let cand_wns = primary_wns(cand_report);
    let best_wns = primary_wns(best_report);
    if best_wns < 0 || cand_wns < 0 {
        return (
            cand_wns,
            cand_report.same_clock_tns_ps,
            std::cmp::Reverse(cand_report.worst_reg_period_ps),
            std::cmp::Reverse(cand_pips),
            std::cmp::Reverse(cand_hpwl),
        ) > (
            best_wns,
            best_report.same_clock_tns_ps,
            std::cmp::Reverse(best_report.worst_reg_period_ps),
            std::cmp::Reverse(best_pips),
            std::cmp::Reverse(best_hpwl),
        );
    }
    if !best_report.clock_domains.is_empty() {
        return (
            cand_wns,
            std::cmp::Reverse(cand_report.worst_reg_period_ps),
            std::cmp::Reverse(cand_pips),
            std::cmp::Reverse(cand_hpwl),
        ) > (
            best_wns,
            std::cmp::Reverse(best_report.worst_reg_period_ps),
            std::cmp::Reverse(best_pips),
            std::cmp::Reverse(best_hpwl),
        );
    }
    (
        std::cmp::Reverse(cand_report.worst_reg_period_ps),
        cand_wns,
        std::cmp::Reverse(cand_pips),
        std::cmp::Reverse(cand_hpwl),
    ) > (
        std::cmp::Reverse(best_report.worst_reg_period_ps),
        best_wns,
        std::cmp::Reverse(best_pips),
        std::cmp::Reverse(best_hpwl),
    )
}
