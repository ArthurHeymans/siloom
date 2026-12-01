//! Reusable PnR + STA flow orchestration shared by CLI, benchmarks, and embedding callers.

pub mod conformance;

use siloom_ir::{NetId, Netlist};
use siloom_pack::Packer;
use siloom_physdb::{Arch, DelayTable, DeviceView, PackedDesign, PlacedRouted, archcheck};
use siloom_place::{
    AnalyticalPlacer, placement_sink_criticality_with_clocks_and_delay,
    placement_worst_reg_period_with_delay,
};
use siloom_route::{RouteStats, RouterCtx};
use siloom_sta::{SdcConstraints, StaEngine, TimingEngine, TimingReport};
use siloom_synth::{
    AigLutMapper, ConeEquivOracle, EquivalenceOracle, EquivalenceResult, LogicPass,
    PhysicalLutRemapper, PhysicalPinSwapper, TechLibrary,
};
use std::collections::BTreeMap;
use std::time::Instant;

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
        AigLutMapper::with_library(lib.clone()).run(&mut netlist)?;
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

pub fn total_pips(pr: &PlacedRouted) -> usize {
    pr.net_pips.values().map(Vec::len).sum()
}

/// Primary setup WNS for optimization: uses `fixable_wns_ps` when clock domains
/// exist (covering all same-clock and related commensurable cross-clock paths, while
/// excluding unfixable near-zero asynchronous LCM edge alignments).
fn primary_wns(report: &TimingReport) -> i32 {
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

/// Incremental timing-driven repair: rip up and reroute only the most critical
/// nets (`crit >= 800`) using the persistent [`RouterCtx`], accepting only if
/// timing does not regress. If the full batch does not improve or hits
/// congestion, falls back to trying the top individual critical nets one by one.
#[allow(clippy::too_many_arguments)]
fn incremental_timing_repair(
    view: &dyn DeviceView,
    arch: &dyn Arch,
    packed: &PackedDesign,
    pr: &mut PlacedRouted,
    router_ctx: &mut RouterCtx,
    sta: &mut StaEngine,
    sdc: &SdcConstraints,
    mut report: TimingReport,
) -> FlowResult<(TimingReport, usize)> {
    const CRIT_THRESHOLD: u32 = 800;
    const MAX_REPAIR_NETS: usize = 32;
    const MAX_REPAIR_FANOUT: usize = 64;
    const MAX_FALLBACK_NETS: usize = 4;
    const MAX_PASSES: usize = 2;

    if report.reg_to_reg_fmax_mhz == 0 || report.net_criticality.is_empty() {
        return Ok((report, 0));
    }
    let stop_when_met = primary_wns(&report) < 0;
    let mut total_accepted = 0usize;
    for _pass in 0..MAX_PASSES {
        let mut crit_nets: Vec<(u32, NetId)> = report
            .net_criticality
            .iter()
            .filter_map(|(&nid, &c)| {
                let fanout = packed.netlist.nets[nid.0 as usize].users.len();
                (c >= CRIT_THRESHOLD && fanout <= MAX_REPAIR_FANOUT).then_some((c, nid))
            })
            .collect();
        if crit_nets.is_empty() {
            break;
        }
        crit_nets.sort_by_key(|&(c, nid)| (std::cmp::Reverse(c), nid));
        crit_nets.truncate(MAX_REPAIR_NETS);
        let dirty: Vec<NetId> = crit_nets.into_iter().map(|(_, nid)| nid).collect();

        // Tier 1: reroute all critical candidates as a single batch.
        let mut cand = pr.clone();
        if router_ctx
            .reroute_nets(
                view,
                arch,
                packed,
                &mut cand,
                &dirty,
                &report.net_criticality,
                &report.sink_criticality,
                10,
            )
            .is_ok()
            && archcheck(view, arch, packed, &cand).is_ok()
            && let Ok(cand_report) = sta.full_analyze(view, arch, packed, &cand, sdc)
            && td_candidate_better(
                &cand_report,
                total_pips(&cand),
                0,
                &report,
                total_pips(pr),
                0,
            )
        {
            *pr = cand;
            report = cand_report;
            total_accepted += 1;
            if stop_when_met && primary_wns(&report) >= 0 {
                break;
            }
            continue;
        }

        // Tier 2: batch did not strictly improve; try the most critical nets
        // individually so clean single-net wire wins are still captured.
        let mut pass_accepted = 0usize;
        for &nid in dirty.iter().take(MAX_FALLBACK_NETS) {
            let mut single = pr.clone();
            if router_ctx
                .reroute_nets(
                    view,
                    arch,
                    packed,
                    &mut single,
                    std::slice::from_ref(&nid),
                    &report.net_criticality,
                    &report.sink_criticality,
                    10,
                )
                .is_ok()
                && archcheck(view, arch, packed, &single).is_ok()
                && let Ok(cand_report) = sta.full_analyze(view, arch, packed, &single, sdc)
                && td_candidate_better(
                    &cand_report,
                    total_pips(&single),
                    0,
                    &report,
                    total_pips(pr),
                    0,
                )
            {
                *pr = single;
                report = cand_report;
                pass_accepted += 1;
                if stop_when_met && primary_wns(&report) >= 0 {
                    break;
                }
            }
        }
        total_accepted += pass_accepted;
        if pass_accepted == 0 || (stop_when_met && primary_wns(&report) >= 0) {
            break;
        }
    }

    // Single-branch ripup (`router2::ripup_arc` style) for the top critical
    // sinks on high-fanout nets (`fanout > MAX_REPAIR_FANOUT`, e.g. `SR`/`CE`)
    // that were skipped by whole-net repair.
    let mut hf_sinks: Vec<(u32, NetId, siloom_physdb::WireId)> = Vec::new();
    for net in &packed.netlist.nets {
        if net.is_clock || net.users.len() <= MAX_REPAIR_FANOUT {
            continue;
        }
        for u in &net.users {
            let port = packed.netlist.interner.resolve(u.port);
            if let Some(&c) = report.sink_criticality.get(&(u.cell, port.to_owned()))
                && c >= 900
                && let Some(&bel) = pr.cell_to_bel.get(&u.cell)
                && let Some(wire) = view.bel_pin_wire(bel, packed.physical_pin(u.cell, port))
            {
                hf_sinks.push((c, net.id, wire));
            }
        }
    }
    hf_sinks.sort_by_key(|&(c, nid, w)| (std::cmp::Reverse(c), nid, w));
    hf_sinks.dedup_by_key(|&mut (_, nid, w)| (nid, w));
    for (_, nid, sink_wire) in hf_sinks.into_iter().take(4) {
        let mut single = pr.clone();
        if router_ctx
            .reroute_sink_branch(
                view,
                arch,
                packed,
                &mut single,
                nid,
                sink_wire,
                &report.net_criticality,
                &report.sink_criticality,
                8,
            )
            .is_ok()
            && archcheck(view, arch, packed, &single).is_ok()
            && let Ok(cand_report) = sta.full_analyze(view, arch, packed, &single, sdc)
            && td_candidate_better(
                &cand_report,
                total_pips(&single),
                0,
                &report,
                total_pips(pr),
                0,
            )
        {
            *pr = single;
            report = cand_report;
            total_accepted += 1;
            if stop_when_met && primary_wns(&report) >= 0 {
                break;
            }
        }
    }
    Ok((report, total_accepted))
}

/// Full timing-driven reroute pass (used in `Effort::High`).
#[allow(clippy::too_many_arguments)]
fn full_timing_refine(
    view: &dyn DeviceView,
    arch: &dyn Arch,
    packed: &PackedDesign,
    pr: &mut PlacedRouted,
    router_ctx: &mut RouterCtx,
    sta: &mut StaEngine,
    sdc: &SdcConstraints,
    mut report: TimingReport,
    max_passes: usize,
    parallel: bool,
    diagnostics: &mut Vec<String>,
) -> FlowResult<(TimingReport, usize)> {
    let mut accepted = 0;
    for _ in 0..max_passes {
        if report.reg_to_reg_fmax_mhz == 0 || report.net_criticality.is_empty() {
            break;
        }
        let mut cand = pr.clone();
        if let Err(err) = router_ctx.route_with_sink_criticality(
            view,
            arch,
            packed,
            &mut cand,
            &report.net_criticality,
            &report.sink_criticality,
            32,
            parallel,
        ) {
            diagnostics.push(format!("full TD refine route failed ({err})"));
            break;
        }
        if let Err(err) = archcheck(view, arch, packed, &cand) {
            diagnostics.push(format!("full TD refine failed archcheck ({err})"));
            break;
        }
        let cand_report = sta.full_analyze(view, arch, packed, &cand, sdc)?;
        if !timing_not_worse(&cand_report, &report) {
            break;
        }
        let unchanged = cand.net_pips == pr.net_pips;
        *pr = cand;
        report = cand_report;
        accepted += 1;
        if unchanged {
            break;
        }
    }
    Ok((report, accepted))
}

/// Place, route, analyze, and refine using a single persistent [`RouterCtx`].
#[allow(clippy::too_many_arguments)]
pub fn place_route_and_refine(
    view: &dyn DeviceView,
    arch: &dyn Arch,
    packed_base: PackedDesign,
    lib: TechLibrary,
    sdc: &SdcConstraints,
    effort: Effort,
    threads: usize,
) -> FlowResult<PnrOutcome> {
    let placer = AnalyticalPlacer::default();
    let parallel = threads > 1;
    let delay_table = DelayTable::build_for_arch(view, arch);
    let mut router_ctx =
        RouterCtx::new_for_arch_with_delay(view, arch, delay_table.clone(), threads);
    let mut sta = StaEngine::default();
    let mut timings = StageTimings::default();

    let mut best_packed = packed_base;
    let clock_periods = siloom_sta::resolve_clock_periods(arch, &best_packed.netlist, sdc);

    let t_place = Instant::now();
    let num_seeds = if parallel && effort != Effort::Fast && best_packed.netlist.cells.len() >= 64 {
        threads.min(4)
    } else {
        1
    };
    let mut best_state = if num_seeds == 1 {
        placer.place_with_options_and_delay(
            view,
            arch,
            &best_packed,
            1,
            &BTreeMap::new(),
            &clock_periods,
            &delay_table,
        )?
    } else {
        let empty_weights = BTreeMap::new();
        let results: Vec<
            Result<(u64, siloom_place::PhysState, i32, u64), siloom_place::PlaceError>,
        > = std::thread::scope(|s| {
            let handles: Vec<_> = (1..=num_seeds as u64)
                .map(|seed| {
                    let placer = &placer;
                    let packed_ref = &best_packed;
                    let cp_ref = &clock_periods;
                    let dt_ref = &delay_table;
                    let ew_ref = &empty_weights;
                    s.spawn(move || {
                        let st = placer.place_with_options_and_delay(
                            view, arch, packed_ref, seed, ew_ref, cp_ref, dt_ref,
                        )?;
                        let worst_reg = placement_worst_reg_period_with_delay(
                            view, arch, packed_ref, &st, cp_ref, dt_ref,
                        );
                        let hpwl = st.hpwl(view, &packed_ref.netlist);
                        Ok((seed, st, worst_reg, hpwl))
                    })
                })
                .collect();
            handles
                .into_iter()
                .map(|h| h.join().expect("placement seed worker panicked"))
                .collect()
        });
        let mut ok_seeds: Vec<(u64, siloom_place::PhysState, i32, u64)> =
            Vec::with_capacity(results.len());
        for res in results {
            ok_seeds.push(res?);
        }
        let min_hpwl = ok_seeds.iter().map(|s| s.3).min().unwrap_or(0);
        let hpwl_cap = min_hpwl.saturating_add(min_hpwl / 20);
        let best_idx = ok_seeds
            .iter()
            .enumerate()
            .min_by_key(|&(_, &(seed, _, worst_reg, hpwl))| {
                let over_cap = hpwl > hpwl_cap;
                (
                    over_cap,
                    if worst_reg > 0 { worst_reg } else { i32::MAX },
                    hpwl,
                    seed,
                )
            })
            .map(|(i, _)| i)
            .expect("at least one seed");
        ok_seeds.swap_remove(best_idx).1
    };
    let mut best_pr = best_state.to_placed_routed();
    let pre_swapper = PhysicalPinSwapper::with_library(lib.clone());
    let mut preroute_swaps = pre_swapper.assign_pins_preroute_with_delay(
        view,
        arch,
        &mut best_packed,
        &best_pr,
        &delay_table,
    );
    let mut best_hpwl = best_state.hpwl(view, &best_packed.netlist);
    timings.place_ms = t_place.elapsed().as_millis();

    let t_route = Instant::now();
    let (raw_net_crit, raw_sink_crit) = placement_sink_criticality_with_clocks_and_delay(
        view,
        arch,
        &best_packed,
        &best_state,
        &clock_periods,
        &delay_table,
    );
    let init_net_crit: BTreeMap<NetId, u32> = raw_net_crit
        .into_iter()
        .filter(|&(_, c)| c >= 600)
        .collect();
    let init_free_pins =
        pre_swapper.collect_free_lut_pins(view, arch, &best_packed, &best_pr, &init_net_crit, 700);
    router_ctx.route_with_sink_criticality_and_free_pins(
        view,
        arch,
        &best_packed,
        &mut best_pr,
        &init_net_crit,
        &raw_sink_crit,
        &init_free_pins,
        32,
        parallel,
    )?;
    let init_pin_moves = router_ctx.take_pin_moves();
    preroute_swaps += pre_swapper.apply_chosen_pin_moves(&mut best_packed, &init_pin_moves);
    archcheck(view, arch, &best_packed, &best_pr)?;
    timings.route_ms = t_route.elapsed().as_millis();
    let mut route_stats = router_ctx.last_stats();

    let t_sta = Instant::now();
    let initial = sta.full_analyze(view, arch, &best_packed, &best_pr, sdc)?;
    timings.sta_ms = t_sta.elapsed().as_millis();
    let (initial_reg_fmax, initial_wns) = (initial.reg_to_reg_fmax_mhz, initial.wns_ps);

    if effort == Effort::Fast {
        return Ok(PnrOutcome {
            packed: best_packed,
            pr: best_pr,
            hpwl: best_hpwl,
            report: initial,
            initial_reg_fmax,
            initial_wns,
            pin_swaps: 0,
            td_place: false,
            td_passes: 0,
            timings,
            route_stats,
            diagnostics: Vec::new(),
        });
    }

    let t_ref = Instant::now();
    let mut best_pin_swaps = preroute_swaps;
    let mut td_place = false;
    let mut diagnostics = Vec::new();

    if effort == Effort::Default {
        let pin_swapper = PhysicalPinSwapper::with_library(lib);
        let (mut report, mut td_passes) = if primary_wns(&initial) < 0
            || (initial.worst_reg_period_ps > 0 && best_packed.netlist.cells.len() <= 4000)
        {
            incremental_timing_repair(
                view,
                arch,
                &best_packed,
                &mut best_pr,
                &mut router_ctx,
                &mut sta,
                sdc,
                initial,
            )?
        } else {
            (initial, 0)
        };
        let auto_tighten = report.worst_reg_period_ps > 0
            && !report.net_criticality.is_empty()
            && best_packed.netlist.cells.len() <= 4000;
        if primary_wns(&report) < 0 || auto_tighten {
            let mut post_packed = best_packed.clone();
            let mut post_pr = best_pr.clone();
            let mut post_sta = StaEngine::default();
            if let Ok(routed_swaps) = pin_swapper.run_routed_aware_with_ctx(
                view,
                arch,
                &mut post_packed,
                &mut post_pr,
                sdc,
                &mut post_sta,
                &mut router_ctx,
            ) && routed_swaps > 0
                && archcheck(view, arch, &post_packed, &post_pr).is_ok()
                && let Ok(post_report) =
                    post_sta.full_analyze(view, arch, &post_packed, &post_pr, sdc)
                && td_candidate_better(
                    &post_report,
                    total_pips(&post_pr),
                    best_hpwl,
                    &report,
                    total_pips(&best_pr),
                    best_hpwl,
                )
            {
                best_packed = post_packed;
                best_pr = post_pr;
                report = post_report;
                best_pin_swaps += routed_swaps;
                if primary_wns(&report) < 0 || auto_tighten {
                    let (rep, extra) = incremental_timing_repair(
                        view,
                        arch,
                        &best_packed,
                        &mut best_pr,
                        &mut router_ctx,
                        &mut sta,
                        sdc,
                        report,
                    )?;
                    report = rep;
                    td_passes += extra;
                }
            }
        }
        // Run up to 2 closed-loop routed-timing placement refinement + TD reroute
        // passes when failing timing or auto-tightening Fmax, accepting only on
        // strict gain and stopping as soon as a pass stops improving.
        for refine_round in 0..2u64 {
            if !((primary_wns(&report) < 0 || auto_tighten)
                && report.worst_reg_period_ps > 0
                && !report.net_criticality.is_empty())
            {
                break;
            }
            let Ok(cand_state) = placer.refine_timing_with_delay(
                view,
                arch,
                &best_packed,
                &best_state,
                10 + refine_round,
                &report.net_criticality,
                &report.sink_criticality,
                &clock_periods,
                &delay_table,
            ) else {
                break;
            };
            let mut cand_packed = best_packed.clone();
            let mut cand_pr = cand_state.to_placed_routed();
            let cand_pre_swaps = pin_swapper.assign_pins_preroute_with_delay(
                view,
                arch,
                &mut cand_packed,
                &cand_pr,
                &delay_table,
            );
            // `assign_pins_preroute` permutes `(cell, I0..I3)` pins, which would
            // invalidate `report.sink_criticality` keys; fall back to real routed
            // `report.net_criticality` when pins changed so no critical sink gets
            // a stale 0 or an optimistic ideal-placement estimate.
            let empty_sink_crit = BTreeMap::new();
            let route_sink_crit = if cand_pre_swaps > 0 {
                &empty_sink_crit
            } else {
                &report.sink_criticality
            };
            let cand_free_pins = pin_swapper.collect_free_lut_pins(
                view,
                arch,
                &cand_packed,
                &cand_pr,
                &report.net_criticality,
                700,
            );
            // Try incremental routing first when TD placement moved only a small subset of cells:
            // retain unaffected trees from `best_pr` and reroute only nets incident to moved cells
            // or remapped physical pins, falling back to a full route if needed.
            let mut dirty_cells: std::collections::BTreeSet<siloom_ir::CellId> =
                std::collections::BTreeSet::new();
            for (&cid, &bel) in &cand_pr.cell_to_bel {
                if best_pr.cell_to_bel.get(&cid) != Some(&bel) {
                    dirty_cells.insert(cid);
                }
            }
            for ((cid, port), phys) in &cand_packed.pin_map {
                if best_packed.pin_map.get(&(*cid, port.clone())) != Some(phys) {
                    dirty_cells.insert(*cid);
                }
            }
            for ((cid, port), phys) in &best_packed.pin_map {
                if cand_packed.pin_map.get(&(*cid, port.clone())) != Some(phys) {
                    dirty_cells.insert(*cid);
                }
            }
            let dirty_nets: Vec<NetId> = cand_packed
                .netlist
                .nets
                .iter()
                .filter(|net| {
                    net.driver
                        .as_ref()
                        .is_some_and(|d| dirty_cells.contains(&d.cell))
                        || net.users.iter().any(|u| dirty_cells.contains(&u.cell))
                })
                .map(|net| net.id)
                .collect();
            let mut routed_ok = false;
            if !dirty_nets.is_empty()
                && dirty_nets.len() <= 256
                && dirty_nets.len() * 4 < cand_packed.netlist.nets.len()
            {
                let dirty_set: std::collections::BTreeSet<NetId> =
                    dirty_nets.iter().copied().collect();
                let mut inc_pr = cand_pr.clone();
                for (&nid, pips) in &best_pr.net_pips {
                    if !dirty_set.contains(&nid) {
                        inc_pr.net_pips.insert(nid, pips.clone());
                    }
                }
                if router_ctx
                    .reroute_nets(
                        view,
                        arch,
                        &cand_packed,
                        &mut inc_pr,
                        &dirty_nets,
                        &report.net_criticality,
                        route_sink_crit,
                        12,
                    )
                    .is_ok()
                    && archcheck(view, arch, &cand_packed, &inc_pr).is_ok()
                {
                    cand_pr = inc_pr;
                    routed_ok = true;
                }
            }
            if !routed_ok {
                routed_ok = router_ctx
                    .route_with_sink_criticality_and_free_pins(
                        view,
                        arch,
                        &cand_packed,
                        &mut cand_pr,
                        &report.net_criticality,
                        route_sink_crit,
                        &cand_free_pins,
                        32,
                        parallel,
                    )
                    .is_ok()
                    && {
                        let chosen = router_ctx.take_pin_moves();
                        let _ = pin_swapper.apply_chosen_pin_moves(&mut cand_packed, &chosen);
                        archcheck(view, arch, &cand_packed, &cand_pr).is_ok()
                    };
            }
            let mut accepted_round = false;
            if routed_ok
                && let Ok(mut cand_report) =
                    sta.full_analyze(view, arch, &cand_packed, &cand_pr, sdc)
            {
                // Judge `cand` fairly against `best` (which already received
                // post-route LUT pin swaps) when `cand` is already competitive.
                let mut cand_swaps = cand_pre_swaps;
                let within_strike = report.worst_reg_period_ps > 0
                    && cand_report.worst_reg_period_ps
                        <= report.worst_reg_period_ps + (report.worst_reg_period_ps / 8).max(1_000);
                if best_pin_swaps > 0 && within_strike {
                    let mut cand_sta = StaEngine::default();
                    if let Ok(rs) = pin_swapper.run_routed_aware_with_ctx(
                        view,
                        arch,
                        &mut cand_packed,
                        &mut cand_pr,
                        sdc,
                        &mut cand_sta,
                        &mut router_ctx,
                    ) && rs > 0
                        && archcheck(view, arch, &cand_packed, &cand_pr).is_ok()
                        && let Ok(swapped_rep) =
                            cand_sta.full_analyze(view, arch, &cand_packed, &cand_pr, sdc)
                    {
                        cand_swaps += rs;
                        cand_report = swapped_rep;
                    }
                }
                let cand_hpwl = cand_state.hpwl(view, &cand_packed.netlist);
                if td_candidate_better(
                    &cand_report,
                    total_pips(&cand_pr),
                    cand_hpwl,
                    &report,
                    total_pips(&best_pr),
                    best_hpwl,
                ) {
                    best_state = cand_state;
                    best_packed = cand_packed;
                    best_pr = cand_pr;
                    best_hpwl = cand_hpwl;
                    report = cand_report;
                    best_pin_swaps += cand_swaps;
                    td_place = true;
                    accepted_round = true;
                }
            }
            if !accepted_round {
                break;
            }
        }
        if td_place && (primary_wns(&report) < 0 || auto_tighten) {
            let mut post_packed = best_packed.clone();
            let mut post_pr = best_pr.clone();
            let mut post_sta = StaEngine::default();
            if let Ok(routed_swaps) = pin_swapper.run_routed_aware_with_ctx(
                view,
                arch,
                &mut post_packed,
                &mut post_pr,
                sdc,
                &mut post_sta,
                &mut router_ctx,
            ) && routed_swaps > 0
                && archcheck(view, arch, &post_packed, &post_pr).is_ok()
                && let Ok(post_report) =
                    post_sta.full_analyze(view, arch, &post_packed, &post_pr, sdc)
                && td_candidate_better(
                    &post_report,
                    total_pips(&post_pr),
                    best_hpwl,
                    &report,
                    total_pips(&best_pr),
                    best_hpwl,
                )
            {
                best_packed = post_packed;
                best_pr = post_pr;
                report = post_report;
                best_pin_swaps += routed_swaps;
            }
            let (rep, extra) = incremental_timing_repair(
                view,
                arch,
                &best_packed,
                &mut best_pr,
                &mut router_ctx,
                &mut sta,
                sdc,
                report,
            )?;
            report = rep;
            td_passes += extra;
        }
        route_stats = router_ctx.last_stats();
        timings.refine_ms = t_ref.elapsed().as_millis();
        return Ok(PnrOutcome {
            packed: best_packed,
            pr: best_pr,
            hpwl: best_hpwl,
            report,
            initial_reg_fmax,
            initial_wns,
            pin_swaps: best_pin_swaps,
            td_place,
            td_passes,
            timings,
            route_stats,
            diagnostics,
        });
    }

    // Effort::High: fast incremental TD repair + closed-loop TD re-placement +
    // full TD reroute + routed-aware pin swap.
    let pin_swapper = PhysicalPinSwapper::with_library(lib);
    let (mut best_report, mut td_passes) = if primary_wns(&initial) < 0 {
        incremental_timing_repair(
            view,
            arch,
            &best_packed,
            &mut best_pr,
            &mut router_ctx,
            &mut sta,
            sdc,
            initial,
        )?
    } else {
        (initial, 0)
    };

    if best_report.worst_reg_period_ps > 0 && !best_report.net_criticality.is_empty() {
        for pass in 0..2usize {
            match placer.refine_timing_with_delay(
                view,
                arch,
                &best_packed,
                &best_state,
                10 + pass as u64,
                &best_report.net_criticality,
                &best_report.sink_criticality,
                &clock_periods,
                &delay_table,
            ) {
                Ok(cand_state) => {
                    let mut cand_packed = best_packed.clone();
                    let mut cand_pr = cand_state.to_placed_routed();
                    let cand_free_pins = pin_swapper.collect_free_lut_pins(
                        view,
                        arch,
                        &cand_packed,
                        &cand_pr,
                        &best_report.net_criticality,
                        700,
                    );
                    match router_ctx.route_with_sink_criticality_and_free_pins(
                        view,
                        arch,
                        &cand_packed,
                        &mut cand_pr,
                        &best_report.net_criticality,
                        &best_report.sink_criticality,
                        &cand_free_pins,
                        32,
                        parallel,
                    ) {
                        Ok(()) => {
                            let chosen = router_ctx.take_pin_moves();
                            let moved =
                                pin_swapper.apply_chosen_pin_moves(&mut cand_packed, &chosen);
                            match archcheck(view, arch, &cand_packed, &cand_pr) {
                                Ok(()) => {
                                    match sta.full_analyze(view, arch, &cand_packed, &cand_pr, sdc)
                                    {
                                        Ok(mut cand_report) => {
                                            if primary_wns(&cand_report) < 0
                                                && let Ok((rep, extra)) = incremental_timing_repair(
                                                    view,
                                                    arch,
                                                    &cand_packed,
                                                    &mut cand_pr,
                                                    &mut router_ctx,
                                                    &mut sta,
                                                    sdc,
                                                    cand_report.clone(),
                                                )
                                                && extra > 0
                                            {
                                                cand_report = rep;
                                                td_passes += extra;
                                            }
                                            let cand_pips = total_pips(&cand_pr);
                                            let best_pips = total_pips(&best_pr);
                                            let cand_hpwl =
                                                cand_state.hpwl(view, &cand_packed.netlist);
                                            if td_candidate_better(
                                                &cand_report,
                                                cand_pips,
                                                cand_hpwl,
                                                &best_report,
                                                best_pips,
                                                best_hpwl,
                                            ) {
                                                best_packed = cand_packed;
                                                best_state = cand_state;
                                                best_pr = cand_pr;
                                                best_report = cand_report;
                                                best_hpwl = cand_hpwl;
                                                best_pin_swaps += moved;
                                                td_place = true;
                                                if primary_wns(&best_report) >= 0 {
                                                    break;
                                                }
                                            } else {
                                                break;
                                            }
                                        }
                                        Err(err) => {
                                            diagnostics
                                                .push(format!("TD refine STA failed ({err})"));
                                            break;
                                        }
                                    }
                                }
                                Err(err) => {
                                    diagnostics.push(format!("TD refine archcheck failed ({err})"));
                                    break;
                                }
                            }
                        }
                        Err(err) => {
                            diagnostics.push(format!("TD refine route failed ({err})"));
                            break;
                        }
                    }
                }
                Err(err) => {
                    diagnostics.push(format!("TD refine failed ({err})"));
                    break;
                }
            }
        }
    }

    let (mut report, post_passes) = full_timing_refine(
        view,
        arch,
        &best_packed,
        &mut best_pr,
        &mut router_ctx,
        &mut sta,
        sdc,
        best_report,
        1,
        parallel,
        &mut diagnostics,
    )?;
    td_passes += post_passes;

    // Post-route arrival-aware LUT pin swapping reusing `router_ctx`.
    let mut post_packed = best_packed.clone();
    let mut post_pr = best_pr.clone();
    let mut post_sta = StaEngine::default();
    match pin_swapper.run_routed_aware_with_ctx(
        view,
        arch,
        &mut post_packed,
        &mut post_pr,
        sdc,
        &mut post_sta,
        &mut router_ctx,
    ) {
        Ok(routed_swaps) if routed_swaps > 0 => {
            if let Err(err) = archcheck(view, arch, &post_packed, &post_pr) {
                diagnostics.push(format!("post-route pin swap failed archcheck ({err})"));
            } else if let Ok(post_report) =
                post_sta.full_analyze(view, arch, &post_packed, &post_pr, sdc)
            {
                let post_pips = total_pips(&post_pr);
                let best_pips = total_pips(&best_pr);
                if td_candidate_better(
                    &post_report,
                    post_pips,
                    best_hpwl,
                    &report,
                    best_pips,
                    best_hpwl,
                ) {
                    best_packed = post_packed;
                    best_pr = post_pr;
                    report = post_report;
                    best_pin_swaps += routed_swaps;
                }
            }
        }
        Ok(_) => {}
        Err(err) => diagnostics.push(format!("post-route pin swap failed ({err})")),
    }

    route_stats = router_ctx.last_stats();
    timings.refine_ms = t_ref.elapsed().as_millis();

    Ok(PnrOutcome {
        packed: best_packed,
        pr: best_pr,
        hpwl: best_hpwl,
        report,
        initial_reg_fmax,
        initial_wns,
        pin_swaps: best_pin_swaps,
        td_place,
        td_passes,
        timings,
        route_stats,
        diagnostics,
    })
}

/// Estimate a device-calibrated LUT + local interconnect stage delay (ps) for
/// `--phys-remap` cut mapping from `arch` cell arcs and `DelayTable`.
fn estimate_lut_stage_delay_ps(view: &dyn DeviceView, arch: &dyn Arch, lib: &TechLibrary) -> i32 {
    const LUT_INPUTS: [&str; 4] = ["I0", "I1", "I2", "I3"];
    let Some(spec) = lib.luts.iter().max_by_key(|s| s.arity) else {
        return 800;
    };
    let n = spec.arity.min(LUT_INPUTS.len());
    if n == 0 {
        return 800;
    }
    let avg_lut_ps: i64 = LUT_INPUTS[..n]
        .iter()
        .map(|p| i64::from(arch.cell_delay(spec.kind, p, spec.output_port).max.0))
        .sum::<i64>()
        / (n as i64);
    let dt = siloom_physdb::DelayTable::build_for_arch(view, arch);
    let hop_ps = i64::from(dt.est_delay_ps(
        siloom_physdb::TileCoord { x: 0, y: 0 },
        siloom_physdb::TileCoord { x: 1, y: 1 },
    ));
    let total = avg_lut_ps + hop_ps;
    if total > 0 { total as i32 } else { 800 }
}

/// Optional post-PnR critical-cone physical LUT remapping (`--phys-remap`).
#[allow(clippy::too_many_arguments)]
pub fn maybe_phys_remap(
    view: &dyn DeviceView,
    arch: &dyn Arch,
    packer: &dyn Packer,
    orig_nl: &Netlist,
    lib: &TechLibrary,
    sdc: &SdcConstraints,
    opt: &OptFlags,
    effort: Effort,
    threads: usize,
    outcome: &mut PnrOutcome,
) -> FlowResult<bool> {
    if !opt.phys_remap {
        return Ok(false);
    }
    let stage_delay_ps = estimate_lut_stage_delay_ps(view, arch, lib);
    let mut remapped_nl = orig_nl.clone();
    let changed = PhysicalLutRemapper::default()
        .with_library(lib.clone())
        .with_threshold(850)
        .with_lut_delay_ps(stage_delay_ps)
        .remap_critical_cones(&mut remapped_nl, &outcome.report)?;
    if !changed {
        return Ok(false);
    }
    if opt.verify {
        match ConeEquivOracle::default()
            .with_library(lib.clone())
            .check_combinational(orig_nl, &remapped_nl)
        {
            EquivalenceResult::Verified => {
                outcome
                    .diagnostics
                    .push("physical LUT remapping equivalence verified".to_owned());
            }
            EquivalenceResult::NotVerified(reason) => {
                outcome.diagnostics.push(format!(
                    "physical LUT remapping not verified ({reason}); keeping baseline"
                ));
                return Ok(false);
            }
            EquivalenceResult::Counterexample(details) => {
                return Err(format!("physical LUT remapping changed behavior: {details}").into());
            }
        }
    }
    let cand_packed = match packer.pack(&remapped_nl, view) {
        Ok(p) => p,
        Err(err) => {
            outcome
                .diagnostics
                .push(format!("phys-remap pack failed ({err}); keeping baseline"));
            return Ok(false);
        }
    };
    let mut cand_outcome =
        match place_route_and_refine(view, arch, cand_packed, lib.clone(), sdc, effort, threads) {
            Ok(o) => o,
            Err(err) => {
                outcome
                    .diagnostics
                    .push(format!("phys-remap PnR failed ({err}); keeping baseline"));
                return Ok(false);
            }
        };
    if let Err(err) = archcheck(view, arch, &cand_outcome.packed, &cand_outcome.pr) {
        outcome.diagnostics.push(format!(
            "phys-remap archcheck failed ({err}); keeping baseline"
        ));
        return Ok(false);
    }
    if td_candidate_better(
        &cand_outcome.report,
        total_pips(&cand_outcome.pr),
        cand_outcome.hpwl,
        &outcome.report,
        total_pips(&outcome.pr),
        outcome.hpwl,
    ) {
        let mut prior_diag = std::mem::take(&mut outcome.diagnostics);
        prior_diag.extend(cand_outcome.diagnostics);
        cand_outcome.diagnostics = prior_diag;
        cand_outcome.initial_reg_fmax = outcome.initial_reg_fmax;
        cand_outcome.initial_wns = outcome.initial_wns;
        *outcome = cand_outcome;
        Ok(true)
    } else {
        Ok(false)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use siloom_ir::PortDir;
    use siloom_pack::MockPacker;
    use siloom_physdb::{ChipDb, MockArch};

    fn dummy_report(wns_ps: i32, worst_reg_period_ps: i32) -> TimingReport {
        TimingReport {
            wns_ps,
            fixable_wns_ps: wns_ps,
            same_clock_wns_ps: wns_ps,
            same_clock_tns_ps: i64::from(wns_ps.min(0)),
            whs_ps: 0,
            fmax_mhz: 0,
            reg_to_reg_fmax_mhz: 0,
            worst_reg_period_ps,
            clock_domains: Default::default(),
            unconstrained_endpoints: 0,
            unmatched_clocks: Vec::new(),
            derived_clocks: Default::default(),
            driver_arrival_max: Default::default(),
            sink_arrival_max: Default::default(),
            sink_arrival_min: Default::default(),
            sink_slack_ps: Default::default(),
            sink_criticality: Default::default(),
            net_criticality: Default::default(),
        }
    }

    #[test]
    fn td_candidate_better_ranks_wns_then_period_then_pips_then_hpwl() {
        let base = dummy_report(-100, 5000);
        assert!(td_candidate_better(
            &dummy_report(-50, 5200),
            120,
            200,
            &base,
            100,
            100
        ));
        assert!(!td_candidate_better(
            &dummy_report(-150, 4800),
            80,
            80,
            &base,
            100,
            100
        ));
        assert!(td_candidate_better(
            &dummy_report(-100, 4900),
            120,
            200,
            &base,
            100,
            100
        ));
        assert!(td_candidate_better(&base, 99, 200, &base, 100, 100));
        assert!(td_candidate_better(&base, 100, 99, &base, 100, 100));
        assert!(!td_candidate_better(&base, 100, 100, &base, 100, 100));
    }

    #[test]
    fn td_candidate_better_uses_same_clock_wns_and_tns_when_domains_present() {
        let mut base = dummy_report(-10_000, 9000);
        base.fixable_wns_ps = -500;
        base.same_clock_wns_ps = -500;
        base.same_clock_tns_ps = -2000;
        base.clock_domains.insert(
            "clk".into(),
            siloom_sta::ClockDomainTiming {
                target_period_ps: 8333,
                worst_period_ps: 8833,
                fmax_mhz: 113,
                wns_ps: -500,
                tns_ps: -2000,
                endpoints: 10,
            },
        );
        let mut better_wns = base.clone();
        better_wns.fixable_wns_ps = -300;
        better_wns.same_clock_wns_ps = -300;
        better_wns.same_clock_tns_ps = -1500;
        assert!(td_candidate_better(&better_wns, 120, 200, &base, 100, 100));

        let mut better_tns = base.clone();
        better_tns.same_clock_tns_ps = -1200;
        assert!(td_candidate_better(&better_tns, 120, 200, &base, 100, 100));

        let mut worse_same = base.clone();
        worse_same.wns_ps = -5000;
        worse_same.fixable_wns_ps = -600;
        worse_same.same_clock_wns_ps = -600;
        assert!(!td_candidate_better(&worse_same, 80, 80, &base, 100, 100));
    }

    #[test]
    fn place_route_and_refine_runs_cleanly_on_mock_arch_and_is_deterministic() {
        let db = ChipDb::mock_grid(8, 8);
        let arch = MockArch;
        let sdc = SdcConstraints::parse_subset("create_clock -period 10.0 clk").unwrap();
        let mut nl = Netlist::new("flow_smoke");
        let src = nl.add_cell("u_src", "DFF");
        let lut = nl.add_cell("u_lut", "LUT4");
        let dst = nl.add_cell("u_dst", "DFF");
        let n0 = nl.add_net("n0");
        let n1 = nl.add_net("n1");
        nl.connect(src, "Q", PortDir::Output, n0).unwrap();
        nl.connect(lut, "I0", PortDir::Input, n0).unwrap();
        nl.connect(lut, "F", PortDir::Output, n1).unwrap();
        nl.connect(dst, "D", PortDir::Input, n1).unwrap();

        let packed = MockPacker.pack(&nl, &db).unwrap();
        let a = place_route_and_refine(
            &db,
            &arch,
            packed.clone(),
            TechLibrary::default(),
            &sdc,
            Effort::Fast,
            1,
        )
        .unwrap();
        let b = place_route_and_refine(
            &db,
            &arch,
            packed,
            TechLibrary::default(),
            &sdc,
            Effort::Fast,
            4,
        )
        .unwrap();
        assert_eq!(a.pr.cell_to_bel, b.pr.cell_to_bel);
        assert_eq!(a.pr.net_pips, b.pr.net_pips);
        archcheck(&db, &arch, &a.packed, &a.pr).unwrap();
    }
}
