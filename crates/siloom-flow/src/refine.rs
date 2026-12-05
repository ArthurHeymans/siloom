//! Placement, routing, and closed-loop timing-driven refinement orchestration.

use crate::physopt::PhysicalPinSwapper;
use crate::{
    Effort, FlowResult, PnrOutcome, StageTimings, primary_wns, td_candidate_better,
    timing_not_worse,
};
use siloom_ir::NetId;
use siloom_physdb::{Arch, DelayTable, DeviceView, PackedDesign, PlacedRouted, archcheck};
use siloom_place::{
    AnalyticalPlacer, PhysState, placement_sink_criticality_with_clocks_and_delay,
    placement_wns_and_period_with_delay,
};
use siloom_route::RouterCtx;
use siloom_sta::{SdcConstraints, StaEngine, TimingEngine, TimingReport};
use siloom_synth::TechLibrary;
use std::collections::BTreeMap;
use std::time::Instant;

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
                let fanout = packed.netlist.nets[nid].users.len();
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
                cand.total_pips(),
                0,
                &report,
                pr.total_pips(),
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
                    single.total_pips(),
                    0,
                    &report,
                    pr.total_pips(),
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
                single.total_pips(),
                0,
                &report,
                pr.total_pips(),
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
    let delay_table = DelayTable::build(view, arch);
    let mut router_ctx = RouterCtx::with_delay_table(view, arch, delay_table.clone(), threads);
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
    let mut ranked_seeds: Vec<siloom_place::PhysState> = if num_seeds == 1 {
        vec![placer.place_with_options_and_delay(
            view,
            arch,
            &best_packed,
            1,
            &BTreeMap::new(),
            &clock_periods,
            &delay_table,
        )?]
    } else {
        type SeedPlacement = (u64, siloom_place::PhysState, Option<i32>, i32, u64);
        let empty_weights = BTreeMap::new();
        let results: Vec<Result<SeedPlacement, siloom_place::PlaceError>> =
            std::thread::scope(|s| {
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
                            let (wns, worst_reg) = placement_wns_and_period_with_delay(
                                view, arch, packed_ref, &st, cp_ref, dt_ref,
                            );
                            let hpwl = st.hpwl(view, &packed_ref.netlist);
                            Ok((seed, st, wns, worst_reg, hpwl))
                        })
                    })
                    .collect();
                handles
                    .into_iter()
                    .map(|h| h.join().expect("placement seed worker panicked"))
                    .collect()
            });
        let mut ok_seeds: Vec<SeedPlacement> = Vec::with_capacity(results.len());
        let mut first_place_err = None;
        for res in results {
            match res {
                Ok(s) => ok_seeds.push(s),
                Err(e) => {
                    if first_place_err.is_none() {
                        first_place_err = Some(e);
                    }
                }
            }
        }
        if ok_seeds.is_empty() {
            return Err(first_place_err.unwrap().into());
        }
        let min_hpwl = ok_seeds.iter().map(|s| s.4).min().unwrap_or(0);
        let hpwl_cap = min_hpwl.saturating_add(min_hpwl / 20);
        let all_have_wns = ok_seeds.iter().all(|s| s.2.is_some());
        ok_seeds.sort_by_key(|&(seed, _, wns, worst_reg, hpwl)| {
            let over_cap = hpwl > hpwl_cap;
            let primary = match (all_have_wns, wns) {
                (true, Some(w)) => (0u8, std::cmp::Reverse(w), 0i32),
                _ => (
                    1u8,
                    std::cmp::Reverse(0i32),
                    if worst_reg > 0 { worst_reg } else { i32::MAX },
                ),
            };
            (over_cap, primary, hpwl, seed)
        });
        ok_seeds.into_iter().map(|(_, st, _, _, _)| st).collect()
    };
    timings.place_ms = t_place.elapsed().as_millis();

    let t_route = Instant::now();
    let pre_swapper = PhysicalPinSwapper::with_library(lib.clone());
    let mut best_state = ranked_seeds.remove(0);
    let best_pr;
    let preroute_swaps;
    let best_hpwl;
    loop {
        let mut cand_packed = best_packed.clone();
        let mut cand_pr = best_state.to_placed_routed();
        let mut swaps = pre_swapper.assign_pins_preroute_with_delay(
            view,
            arch,
            &mut cand_packed,
            &cand_pr,
            &delay_table,
        );
        let (raw_net_crit, raw_sink_crit) = placement_sink_criticality_with_clocks_and_delay(
            view,
            arch,
            &cand_packed,
            &best_state,
            &clock_periods,
            &delay_table,
        );
        let init_net_crit: BTreeMap<NetId, u32> = raw_net_crit
            .into_iter()
            .filter(|&(_, c)| c >= 600)
            .collect();
        let init_free_pins = pre_swapper.collect_free_lut_pins(
            view,
            arch,
            &cand_packed,
            &cand_pr,
            &init_net_crit,
            700,
        );
        match router_ctx.route_with_sink_criticality_and_free_pins(
            view,
            arch,
            &cand_packed,
            &mut cand_pr,
            &init_net_crit,
            &raw_sink_crit,
            &init_free_pins,
            32,
            parallel,
        ) {
            Ok(()) => {
                let init_pin_moves = router_ctx.take_pin_moves();
                swaps += pre_swapper.apply_chosen_pin_moves(&mut cand_packed, &init_pin_moves);
                match archcheck(view, arch, &cand_packed, &cand_pr) {
                    Ok(()) => {
                        best_hpwl = best_state.hpwl(view, &cand_packed.netlist);
                        best_packed = cand_packed;
                        best_pr = cand_pr;
                        preroute_swaps = swaps;
                        break;
                    }
                    Err(err) => {
                        if ranked_seeds.is_empty() {
                            return Err(err.into());
                        }
                        best_state = ranked_seeds.remove(0);
                    }
                }
            }
            Err(err) => {
                if ranked_seeds.is_empty() {
                    return Err(err.into());
                }
                best_state = ranked_seeds.remove(0);
            }
        }
    }
    timings.route_ms = t_route.elapsed().as_millis();
    let route_stats = router_ctx.last_stats();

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
    let best_pin_swaps = preroute_swaps;
    let diagnostics = Vec::new();

    if effort == Effort::Default {
        return refine_default_effort(
            view,
            arch,
            &placer,
            &delay_table,
            &clock_periods,
            sdc,
            lib,
            parallel,
            &mut router_ctx,
            &mut sta,
            best_packed,
            best_state,
            best_pr,
            best_hpwl,
            initial,
            initial_reg_fmax,
            initial_wns,
            best_pin_swaps,
            t_ref,
            timings,
            diagnostics,
        );
    }

    refine_high_effort(
        view,
        arch,
        &placer,
        &delay_table,
        &clock_periods,
        sdc,
        lib,
        parallel,
        &mut router_ctx,
        &mut sta,
        best_packed,
        best_state,
        best_pr,
        best_hpwl,
        initial,
        initial_reg_fmax,
        initial_wns,
        best_pin_swaps,
        t_ref,
        timings,
        diagnostics,
    )
}

#[allow(clippy::too_many_arguments)]
fn refine_default_effort(
    view: &dyn DeviceView,
    arch: &dyn Arch,
    placer: &AnalyticalPlacer,
    delay_table: &DelayTable,
    clock_periods: &BTreeMap<NetId, i32>,
    sdc: &SdcConstraints,
    lib: TechLibrary,
    parallel: bool,
    router_ctx: &mut RouterCtx,
    sta: &mut StaEngine,
    mut best_packed: PackedDesign,
    mut best_state: PhysState,
    mut best_pr: PlacedRouted,
    mut best_hpwl: u64,
    initial: TimingReport,
    initial_reg_fmax: u32,
    initial_wns: i32,
    mut best_pin_swaps: usize,
    t_ref: Instant,
    mut timings: StageTimings,
    diagnostics: Vec<String>,
) -> FlowResult<PnrOutcome> {
    let mut td_place = false;
    let pin_swapper = PhysicalPinSwapper::with_library(lib);
    let (mut report, mut td_passes) = if primary_wns(&initial) < 0
        || (initial.worst_reg_period_ps > 0 && best_packed.netlist.cells.len() <= 4000)
    {
        incremental_timing_repair(
            view,
            arch,
            &best_packed,
            &mut best_pr,
            router_ctx,
            sta,
            sdc,
            initial,
        )?
    } else {
        (initial, 0)
    };
    const TIGHT_MARGIN_PIN_SWAP_PS: i32 = 600;
    const TIGHT_MARGIN_TD_REFINE_PS: i32 = 250;
    const MAX_INCREMENTAL_DIRTY_NETS: usize = 2048;

    let auto_tighten = report.worst_reg_period_ps > 0
        && !report.net_criticality.is_empty()
        && best_packed.netlist.cells.len() <= 4000;
    // Also run fast post-route LUT pin swapping when setup slack is tight
    // (`< TIGHT_MARGIN_PIN_SWAP_PS`), capturing free LUT input-pin margin
    // without incurring a full re-placement pass.
    let tight_margin = report.worst_reg_period_ps > 0
        && !report.net_criticality.is_empty()
        && primary_wns(&report) < TIGHT_MARGIN_PIN_SWAP_PS;
    if primary_wns(&report) < 0 || auto_tighten || tight_margin {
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
            router_ctx,
        ) && routed_swaps > 0
            && archcheck(view, arch, &post_packed, &post_pr).is_ok()
            && let Ok(post_report) = post_sta.full_analyze(view, arch, &post_packed, &post_pr, sdc)
            && td_candidate_better(
                &post_report,
                post_pr.total_pips(),
                best_hpwl,
                &report,
                best_pr.total_pips(),
                best_hpwl,
            )
        {
            best_packed = post_packed;
            best_pr = post_pr;
            report = post_report;
            best_pin_swaps += routed_swaps;
            if primary_wns(&report) < TIGHT_MARGIN_PIN_SWAP_PS || auto_tighten {
                let (rep, extra) = incremental_timing_repair(
                    view,
                    arch,
                    &best_packed,
                    &mut best_pr,
                    router_ctx,
                    sta,
                    sdc,
                    report,
                )?;
                report = rep;
                td_passes += extra;
            }
        }
    }
    // Run up to 2 closed-loop routed-timing placement refinement + TD reroute
    // passes when failing timing, auto-tightening, or tight-margin, accepting
    // only on strict gain and stopping as soon as a pass stops improving.
    let max_td_rounds: u64 = if primary_wns(&report) < TIGHT_MARGIN_TD_REFINE_PS || auto_tighten {
        2
    } else {
        0
    };
    for refine_round in 0..max_td_rounds {
        if !(report.worst_reg_period_ps > 0
            && !report.net_criticality.is_empty()
            && (primary_wns(&report) < TIGHT_MARGIN_TD_REFINE_PS || auto_tighten))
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
            clock_periods,
            delay_table,
        ) else {
            break;
        };
        let mut cand_packed = best_packed.clone();
        let mut cand_pr = cand_state.to_placed_routed();
        // Preserve existing pin assignments during incremental TD placement
        // refinement so `dirty_cells` stays restricted to cells that actually
        // moved (keeping incremental `reroute_nets` fast and preserving routed
        // `report.sink_criticality` keys).
        let route_sink_crit = &report.sink_criticality;
        let cand_free_pins = pin_swapper.collect_free_lut_pins(
            view,
            arch,
            &cand_packed,
            &cand_pr,
            &report.net_criticality,
            700,
        );
        // Try incremental routing first when TD placement moved only a small subset of cells:
        // retain unaffected trees from `best_pr` and reroute only nets incident to moved cells,
        // falling back to a full route if needed.
        let mut dirty_cells: std::collections::BTreeSet<siloom_ir::CellId> =
            std::collections::BTreeSet::new();
        for (&cid, &bel) in &cand_pr.cell_to_bel {
            if best_pr.cell_to_bel.get(&cid) != Some(&bel) {
                dirty_cells.insert(cid);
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
            && dirty_nets.len() <= MAX_INCREMENTAL_DIRTY_NETS
            && dirty_nets.len() * 4 < cand_packed.netlist.nets.len()
        {
            let dirty_set: std::collections::BTreeSet<NetId> = dirty_nets.iter().copied().collect();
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
            && let Ok(mut cand_report) = sta.full_analyze(view, arch, &cand_packed, &cand_pr, sdc)
        {
            // Judge `cand` fairly against `best` (which already received
            // post-route LUT pin swaps) when `cand` is already competitive.
            let mut cand_swaps = 0usize;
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
                    router_ctx,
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
                cand_pr.total_pips(),
                cand_hpwl,
                &report,
                best_pr.total_pips(),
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
    if td_place && (primary_wns(&report) < TIGHT_MARGIN_PIN_SWAP_PS || auto_tighten) {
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
            router_ctx,
        ) && routed_swaps > 0
            && archcheck(view, arch, &post_packed, &post_pr).is_ok()
            && let Ok(post_report) = post_sta.full_analyze(view, arch, &post_packed, &post_pr, sdc)
            && td_candidate_better(
                &post_report,
                post_pr.total_pips(),
                best_hpwl,
                &report,
                best_pr.total_pips(),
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
            router_ctx,
            sta,
            sdc,
            report,
        )?;
        report = rep;
        td_passes += extra;
    }
    let route_stats = router_ctx.last_stats();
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

#[allow(clippy::too_many_arguments)]
fn refine_high_effort(
    view: &dyn DeviceView,
    arch: &dyn Arch,
    placer: &AnalyticalPlacer,
    delay_table: &DelayTable,
    clock_periods: &BTreeMap<NetId, i32>,
    sdc: &SdcConstraints,
    lib: TechLibrary,
    parallel: bool,
    router_ctx: &mut RouterCtx,
    sta: &mut StaEngine,
    mut best_packed: PackedDesign,
    mut best_state: PhysState,
    mut best_pr: PlacedRouted,
    mut best_hpwl: u64,
    initial: TimingReport,
    initial_reg_fmax: u32,
    initial_wns: i32,
    mut best_pin_swaps: usize,
    t_ref: Instant,
    mut timings: StageTimings,
    mut diagnostics: Vec<String>,
) -> FlowResult<PnrOutcome> {
    let mut td_place = false;
    // Effort::High: fast incremental TD repair + closed-loop TD re-placement +
    // full TD reroute + routed-aware pin swap.
    let pin_swapper = PhysicalPinSwapper::with_library(lib);
    let (mut best_report, mut td_passes) = if primary_wns(&initial) < 0 {
        incremental_timing_repair(
            view,
            arch,
            &best_packed,
            &mut best_pr,
            router_ctx,
            sta,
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
                clock_periods,
                delay_table,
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
                                                    router_ctx,
                                                    sta,
                                                    sdc,
                                                    cand_report.clone(),
                                                )
                                                && extra > 0
                                            {
                                                cand_report = rep;
                                                td_passes += extra;
                                            }
                                            let cand_pips = cand_pr.total_pips();
                                            let best_pips = best_pr.total_pips();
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
        router_ctx,
        sta,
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
        router_ctx,
    ) {
        Ok(routed_swaps) if routed_swaps > 0 => {
            if let Err(err) = archcheck(view, arch, &post_packed, &post_pr) {
                diagnostics.push(format!("post-route pin swap failed archcheck ({err})"));
            } else if let Ok(post_report) =
                post_sta.full_analyze(view, arch, &post_packed, &post_pr, sdc)
            {
                let post_pips = post_pr.total_pips();
                let best_pips = best_pr.total_pips();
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

    let route_stats = router_ctx.last_stats();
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
