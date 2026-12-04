//! Reusable PnR + STA flow orchestration shared by CLI, benchmarks, and embedding callers.

pub mod conformance;
mod physopt;
mod refine;
mod remap;

pub use physopt::{PhysicalLutRemapper, PhysicalPinSwapper};
pub use refine::place_route_and_refine;
pub use remap::maybe_phys_remap;

use siloom_ir::Netlist;
use siloom_physdb::{PackedDesign, PlacedRouted};
use siloom_route::RouteStats;
use siloom_sta::TimingReport;
use siloom_synth::{
    AigLutMapper, ConeEquivOracle, EquivalenceOracle, EquivalenceResult, LogicPass, TechLibrary,
};

pub type FlowResult<T> = Result<T, Box<dyn std::error::Error>>;

/// Optimization effort preset controlling how many PnR refinement passes run.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum Effort {
    /// Single analytical placement + single PathFinder route + STA.
    Fast,
    /// Analytical placement + PathFinder route + 1 bounded incremental
    /// timing-driven repair of critical nets (default).
    #[default]
    Default,
    /// Full multi-pass timing-driven re-placement, full TD reroutes, and
    /// post-route arrival-aware LUT pin swapping.
    High,
}

#[derive(Debug, Default, Clone, Copy)]
pub struct OptFlags {
    pub enabled: bool,
    pub verify: bool,
    pub phys_remap: bool,
}

/// Result of optional pre-packing LUT optimization.
pub struct OptOutcome {
    pub netlist: Netlist,
    pub before_luts: usize,
    pub after_luts: usize,
    pub verified: bool,
}

/// Estimate structural arrival times (ps) for non-LUT boundary drivers (such as
/// `ALU` carry chains and `BSRAM` outputs) so pre-PnR AIG cut mapping absorbs
/// late-arriving arithmetic outputs into the top of downstream LUT cones.
fn estimate_boundary_arrivals_ps(
    nl: &Netlist,
    lib: &TechLibrary,
) -> std::collections::BTreeMap<siloom_ir::NetId, i32> {
    use siloom_ir::{PortDir, Signal};
    let mut arrivals: std::collections::BTreeMap<siloom_ir::NetId, i32> =
        std::collections::BTreeMap::new();
    // Seed synchronous hard-block read outputs that are slower than DFF.Q.
    for cell in &nl.cells {
        let kind = nl.interner.resolve(cell.kind);
        if matches!(kind, "SDP" | "SDPB" | "SDPX9B" | "SP" | "DP" | "RAM16SDP4") {
            for p in &cell.ports {
                if p.dir == PortDir::Output
                    && let Signal::Net(nid) = p.signal
                {
                    arrivals.insert(nid, 800);
                }
            }
        }
    }
    // Propagate through ALU carry chains and non-LUT combinational cells.
    let alu_cells: Vec<usize> = nl
        .cells
        .iter()
        .enumerate()
        .filter_map(|(i, c)| {
            let k = nl.interner.resolve(c.kind);
            (k == "ALU" && !lib.is_lut_kind(k)).then_some(i)
        })
        .collect();
    if alu_cells.is_empty() {
        return arrivals;
    }
    for _ in 0..64 {
        let mut changed = false;
        for &ci in &alu_cells {
            let cell = &nl.cells[ci];
            let mut cin_arr: Option<i32> = None;
            let mut data_arr: i32 = 0;
            let mut sum_net = None;
            let mut cout_net = None;
            for p in &cell.ports {
                let pname = nl.interner.resolve(p.port);
                match (p.dir, p.signal) {
                    (PortDir::Input, Signal::Net(nid)) => {
                        let a = arrivals.get(&nid).copied().unwrap_or(0);
                        if pname == "CIN" {
                            cin_arr = Some(a);
                        } else {
                            data_arr = data_arr.max(a);
                        }
                    }
                    (PortDir::Output, Signal::Net(nid)) => {
                        if pname == "SUM" {
                            sum_net = Some(nid);
                        } else if pname == "COUT" {
                            cout_net = Some(nid);
                        }
                    }
                    _ => {}
                }
            }
            let cout_val = (data_arr + 550).max(cin_arr.map_or(0, |c| c + 35));
            let sum_val = (data_arr + 600).max(cin_arr.map_or(0, |c| c + 470));
            if let Some(nid) = cout_net
                && arrivals.get(&nid).copied().unwrap_or(0) < cout_val
            {
                arrivals.insert(nid, cout_val);
                changed = true;
            }
            if let Some(nid) = sum_net
                && arrivals.get(&nid).copied().unwrap_or(0) < sum_val
            {
                arrivals.insert(nid, sum_val);
                changed = true;
            }
        }
        if !changed {
            break;
        }
    }
    arrivals
}

impl OptFlags {
    pub fn optimize(&self, mut netlist: Netlist, lib: &TechLibrary) -> FlowResult<OptOutcome> {
        let lut_count = |nl: &Netlist| {
            nl.cells
                .iter()
                .filter(|c| lib.is_lut_kind(nl.interner.resolve(c.kind)))
                .count()
        };
        let before_luts = lut_count(&netlist);
        if !self.enabled {
            return Ok(OptOutcome {
                netlist,
                before_luts,
                after_luts: before_luts,
                verified: false,
            });
        }
        let original = self.verify.then(|| netlist.clone());
        let arrivals = estimate_boundary_arrivals_ps(&netlist, lib);
        if arrivals.is_empty() {
            AigLutMapper::with_library(lib.clone()).run(&mut netlist)?;
        } else {
            AigLutMapper::with_library(lib.clone()).map_with_arrivals(
                &mut netlist,
                &arrivals,
                600,
            )?;
        }
        let mut verified = false;
        if let Some(original) = original {
            match ConeEquivOracle::default()
                .with_library(lib.clone())
                .check_combinational(&original, &netlist)
            {
                EquivalenceResult::Verified => verified = true,
                EquivalenceResult::NotVerified(reason) => {
                    return Err(format!("LUT optimization could not be verified: {reason}").into());
                }
                EquivalenceResult::Counterexample(details) => {
                    return Err(format!("LUT optimization changed behavior: {details}").into());
                }
            }
        }
        let after_luts = lut_count(&netlist);
        Ok(OptOutcome {
            netlist,
            before_luts,
            after_luts,
            verified,
        })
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
    pub packed: PackedDesign,
    pub pr: PlacedRouted,
    pub hpwl: u64,
    pub report: TimingReport,
    pub initial_reg_fmax: u32,
    pub initial_wns: i32,
    pub pin_swaps: usize,
    pub td_place: bool,
    pub td_passes: usize,
    pub timings: StageTimings,
    pub route_stats: RouteStats,
    pub diagnostics: Vec<String>,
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
    // clock domain (e.g. 70 MHz `spi_clk` vs 120 MHz `clk`), so once all clocks
    // pass, optimize the tightest domain's setup margin (`primary_wns`) first.
    if !old.clock_domains.is_empty() {
        return new_wns >= old_wns;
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
