//! Post-placement physical remapping.

use crate::physopt::PhysicalLutRemapper;
use crate::sta_rejects_candidate;
use crate::{
    Effort, FlowConfig, FlowError, FlowResult, LutOpt, PnrOutcome, VerificationFailure,
    place_route_and_refine_with_config,
};
use siloom_ir::Netlist;
use siloom_pack::Packer;
use siloom_physdb::{ArcStart, Arch, DeviceView, archcheck};
use siloom_sta::SdcConstraints;
use siloom_synth::{ConeEquivOracle, EquivalenceResult, LUT_INPUTS, TechLibrary};

/// Estimate a device-calibrated LUT + local interconnect stage delay (ps) for
/// critical-cone cut mapping from `arch` cell arcs and the precomputed 1-hop delay.
fn estimate_lut_stage_delay_ps(arch: &dyn Arch, lib: &TechLibrary, one_hop_delay_ps: i32) -> i32 {
    let Some(spec) = lib.luts.iter().max_by_key(|s| s.arity) else {
        return 800;
    };
    let n = spec.arity.min(LUT_INPUTS.len());
    if n == 0 {
        return 800;
    }
    let avg_lut_ps: i64 = LUT_INPUTS[..n]
        .iter()
        .map(|p| {
            i64::from(
                arch.arc(spec.kind, ArcStart::Pin(p), spec.output_port)
                    .delay()
                    .max
                    .0,
            )
        })
        .sum::<i64>()
        / (n as i64);
    let total = avg_lut_ps + i64::from(one_hop_delay_ps);
    if total > 0 { total as i32 } else { 800 }
}

/// Whether a failed candidate PnR hit a bug (a route that failed archcheck,
/// or STA failing on a legal design for a reason other than its constraints)
/// rather than an ordinary rejection.
fn is_independent_check_failure(err: &FlowError) -> bool {
    match err {
        FlowError::ArchCheck(_) | FlowError::Internal(_) => true,
        FlowError::Sta(sta) => !sta_rejects_candidate(sta),
        FlowError::PlacementsExhausted { last, .. } => is_independent_check_failure(last),
        _ => false,
    }
}

/// Try critical-cone remapping only for synthesized designs with a refinement budget.
#[expect(
    clippy::too_many_arguments,
    reason = "existing signature; bundle into a struct if touched further"
)]
pub fn maybe_phys_remap(
    view: &dyn DeviceView,
    arch: &dyn Arch,
    packer: &dyn Packer,
    orig_nl: &Netlist,
    lib: &TechLibrary,
    sdc: &SdcConstraints,
    opt: LutOpt,
    config: FlowConfig,
    outcome: &mut PnrOutcome,
) -> FlowResult<bool> {
    if !opt.is_enabled() || config.effort == Effort::Fast {
        return Ok(false);
    }
    const THRESHOLD: u32 = 900;
    if !outcome
        .report
        .net_criticality
        .values()
        .any(|&crit| crit >= THRESHOLD)
    {
        return Ok(false);
    }
    let stage_delay_ps = estimate_lut_stage_delay_ps(arch, lib, outcome.one_hop_delay_ps);
    let mut remapped_nl = orig_nl.clone();
    // Packing may renumber cells. Carry fixed placements back by instance
    // name so a remap cannot remove a constrained LUT.
    let packed = outcome.packed();
    let fixed = packed
        .fixed_bels
        .keys()
        .map(|&id| packed.netlist.cells[id].hier_name.clone())
        .collect::<Vec<_>>();
    let protected = siloom_synth::ProtectedCells::new(&fixed);
    for cell in &orig_nl.cells {
        if protected.is_protected_cell(orig_nl, cell.id) {
            remapped_nl.cells[cell.id]
                .attrs
                .insert("keep".into(), "1".into());
        }
    }
    let changed = PhysicalLutRemapper::default()
        .with_library(lib.clone())
        .with_threshold(THRESHOLD)
        .with_lut_delay_ps(stage_delay_ps)
        .remap_critical_cones(&mut remapped_nl, &outcome.report)?;
    if !changed {
        return Ok(false);
    }
    if opt.is_verified() {
        match ConeEquivOracle::default()
            .with_library(lib.clone())
            .check_combinational(orig_nl, &remapped_nl)
        {
            EquivalenceResult::Verified => {
                outcome
                    .diagnostics
                    .push("physical LUT remapping equivalence verified".to_owned());
            }
            // Falling back to the baseline would verify a different design
            // from the one an unverified build emits.
            EquivalenceResult::NotVerified(reason) => {
                return Err(FlowError::Verification {
                    stage: "physical LUT remapping",
                    verdict: VerificationFailure::NotVerified(reason),
                });
            }
            EquivalenceResult::Counterexample(details) => {
                return Err(FlowError::Verification {
                    stage: "physical LUT remapping",
                    verdict: VerificationFailure::Counterexample(details),
                });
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
    // Same seed and limits as the baseline, one effort level lower.
    let remap_config = FlowConfig {
        effort: match config.effort {
            Effort::High => Effort::Default,
            _ => Effort::Fast,
        },
        ..config
    };
    let mut cand_outcome = match place_route_and_refine_with_config(
        view,
        arch,
        cand_packed,
        lib.clone(),
        sdc,
        remap_config,
    ) {
        Ok(o) => o,
        // A route that failed archcheck, or STA failing on a legal remapped
        // design for a reason other than its constraints, is a bug.
        Err(err) if is_independent_check_failure(&err) => {
            outcome.internal_errors.push(format!(
                "phys-remap PnR failed an independent check ({err}); keeping baseline"
            ));
            return Ok(false);
        }
        Err(err) => {
            outcome
                .diagnostics
                .push(format!("phys-remap PnR failed ({err}); keeping baseline"));
            return Ok(false);
        }
    };
    // Bugs found while implementing the candidate are bugs whether or not it wins.
    outcome
        .internal_errors
        .extend(std::mem::take(&mut cand_outcome.internal_errors));
    if let Err(err) = archcheck(view, arch, cand_outcome.packed(), cand_outcome.pr()) {
        outcome.internal_errors.push(format!(
            "phys-remap PnR reported success but failed archcheck ({err}); keeping baseline"
        ));
        return Ok(false);
    }
    if cand_outcome.improves_on(outcome) {
        let mut prior_diag = std::mem::take(&mut outcome.diagnostics);
        prior_diag.extend(cand_outcome.diagnostics);
        cand_outcome.diagnostics = prior_diag;
        cand_outcome.internal_errors = std::mem::take(&mut outcome.internal_errors);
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
    use crate::{place_route_and_refine, td_candidate_better};
    use siloom_ir::PortDir;
    use siloom_pack::MockPacker;
    use siloom_physdb::{ChipDb, MockArch};
    use siloom_sta::TimingReport;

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
            estimated_timing_arcs: 0,
            bus_skew: Default::default(),
            driver_arrival_max: Default::default(),
            sink_arrival_max: Default::default(),
            sink_arrival_min: Default::default(),
            sink_slack_ps: Default::default(),
            sink_criticality: Default::default(),
            net_criticality: Default::default(),
        }
    }

    #[test]
    fn timing_not_worse_guards_secondary_clock_domain_regression() {
        use siloom_sta::ClockDomainTiming;
        let mut base = dummy_report(400, 12000);
        base.clock_domains.insert(
            "clk".into(),
            ClockDomainTiming {
                target_period_ps: 8333,
                worst_period_ps: 7933,
                fmax_mhz: 126,
                wns_ps: 400,
                tns_ps: 0,
                endpoints: 10,
            },
        );
        base.clock_domains.insert(
            "spi_clk".into(),
            ClockDomainTiming {
                target_period_ps: 14285,
                worst_period_ps: 12285,
                fmax_mhz: 81,
                wns_ps: 2000,
                tns_ps: 0,
                endpoints: 10,
            },
        );

        // Candidate improves `clk` slightly but drops `spi_clk` by 500 ps (> 250 ps).
        let mut regressed = base.clone();
        regressed.wns_ps = 450;
        regressed.same_clock_wns_ps = 450;
        regressed.fixable_wns_ps = 450;
        regressed.clock_domains.get_mut("clk").unwrap().wns_ps = 450;
        regressed.clock_domains.get_mut("spi_clk").unwrap().wns_ps = 1500;
        assert!(!crate::timing_not_worse(&regressed, &base));

        // Small secondary jitter (<= 250 ps) while improving `clk` is allowed.
        let mut ok = regressed;
        ok.clock_domains.get_mut("spi_clk").unwrap().wns_ps = 1800;
        assert!(crate::timing_not_worse(&ok, &base));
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
    fn improves_on_prioritizes_hold_fix_preserves_strict_pass_and_ignores_async_jitter() {
        use siloom_physdb::{PackedDesign, PlacedRouted, archcheck_into};
        use siloom_sta::ClockDomainTiming;

        let make_outcome = |report: TimingReport, hpwl: u64| -> PnrOutcome {
            let db = ChipDb::mock_grid(2, 2);
            let legal = archcheck_into(
                &db,
                &MockArch,
                PackedDesign::from_netlist(Netlist::new("empty")),
                PlacedRouted::default(),
            )
            .expect("empty design is legal");
            PnrOutcome {
                legal,
                hpwl,
                one_hop_delay_ps: 100,
                report,
                initial_reg_fmax: 0,
                initial_wns: 0,
                pin_swaps: 0,
                td_place: false,
                td_passes: 0,
                timings: Default::default(),
                route_stats: Default::default(),
                diagnostics: Vec::new(),
                internal_errors: Vec::new(),
            }
        };

        // Direct clock routing has a fatal hold violation (-2561 ps) while
        // buffered clocks are hold-clean (+307 ps) with slightly worse setup.
        let mut direct_rep = dummy_report(-4452, 17850);
        direct_rep.whs_ps = -2561;
        let mut buffered_rep = dummy_report(-4721, 15150);
        buffered_rep.whs_ps = 307;
        let direct = make_outcome(direct_rep.clone(), 4000);
        let buffered = make_outcome(buffered_rep.clone(), 5000);
        assert!(buffered.improves_on(&direct));
        assert!(!direct.improves_on(&buffered));

        // Partial hold reduction (-100 -> -99) must not win if it destroys setup
        // or regresses TNS/period when setup is already negative.
        let mut partial_base = dummy_report(100, 8000);
        partial_base.whs_ps = -100;
        let mut partial_bad_setup = dummy_report(-5000, 13000);
        partial_bad_setup.whs_ps = -99;
        assert!(
            !make_outcome(partial_bad_setup, 4000)
                .improves_on(&make_outcome(partial_base.clone(), 4000))
        );

        // Even eliminating hold must not introduce a new strict raw-WNS failure
        // when the incumbent already passed raw setup (`wns_ps >= 0`).
        let mut hold_fix_breaks_strict = dummy_report(-10, 8010);
        hold_fix_breaks_strict.whs_ps = 200;
        assert!(
            !make_outcome(hold_fix_breaks_strict, 4000)
                .improves_on(&make_outcome(partial_base, 4000))
        );

        let mut partial_neg_base = dummy_report(-500, 9000);
        partial_neg_base.whs_ps = -100;
        partial_neg_base.same_clock_tns_ps = -1000;
        let mut partial_neg_worse_tns = partial_neg_base.clone();
        partial_neg_worse_tns.whs_ps = -99;
        partial_neg_worse_tns.same_clock_tns_ps = -2500;
        assert!(
            !make_outcome(partial_neg_worse_tns, 4000)
                .improves_on(&make_outcome(partial_neg_base, 4000))
        );

        // Losing timing coverage must never win even when eliminating hold.
        let mut dropped_cov = buffered_rep;
        dropped_cov.unconstrained_endpoints = 1;
        assert!(!make_outcome(dropped_cov, 5000).improves_on(&direct));

        // When the base is strict-clean (whs >= 0, raw wns >= 0), a candidate
        // that breaks raw `wns_ps` (< 0) must not win even if `primary_wns` rises.
        let mut strict_base = dummy_report(10, 8000);
        strict_base.fixable_wns_ps = 100;
        strict_base.same_clock_wns_ps = 100;
        strict_base.same_clock_tns_ps = 0;
        strict_base.whs_ps = 200;
        strict_base.clock_domains.insert(
            "clk".into(),
            ClockDomainTiming {
                target_period_ps: 8333,
                worst_period_ps: 8233,
                fmax_mhz: 121,
                wns_ps: 100,
                tns_ps: 0,
                endpoints: 10,
            },
        );
        let mut strict_broken = strict_base.clone();
        strict_broken.wns_ps = -10;
        strict_broken.fixable_wns_ps = 200;
        strict_broken.same_clock_wns_ps = 200;
        strict_broken.clock_domains.get_mut("clk").unwrap().wns_ps = 200;
        assert!(!make_outcome(strict_broken, 4000).improves_on(&make_outcome(strict_base, 4000)));

        // When both candidates are hold-clean and already have negative raw
        // `wns_ps` from an unfixable async crossing, raw jitter must not veto
        // a genuine `primary_wns` improvement.
        let mut base = dummy_report(-7850, 12288);
        base.fixable_wns_ps = -500;
        base.same_clock_wns_ps = -500;
        base.same_clock_tns_ps = -2000;
        base.whs_ps = 300;
        base.clock_domains.insert(
            "clk".into(),
            ClockDomainTiming {
                target_period_ps: 8333,
                worst_period_ps: 8833,
                fmax_mhz: 113,
                wns_ps: -500,
                tns_ps: -2000,
                endpoints: 10,
            },
        );
        let mut improved = base.clone();
        improved.wns_ps = -7860;
        improved.fixable_wns_ps = -250;
        improved.same_clock_wns_ps = -250;
        improved.same_clock_tns_ps = -1000;
        improved.clock_domains.get_mut("clk").unwrap().wns_ps = -250;
        assert!(make_outcome(improved, 5100).improves_on(&make_outcome(base, 5000)));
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
        assert_eq!(a.pr().cell_to_bel, b.pr().cell_to_bel);
        assert_eq!(a.pr().net_pips, b.pr().net_pips);
        archcheck(&db, &arch, a.packed(), a.pr()).unwrap();
    }

    #[test]
    fn incremental_sta_rejects_unprimed_engine() {
        use siloom_ir::PortDir;
        use siloom_pack::{MockPacker, Packer};
        use siloom_physdb::{ChipDb, MockArch};
        use siloom_sta::{StaEngine, StaError};

        let db = ChipDb::mock_grid(4, 4);
        let arch = MockArch;
        let sdc = SdcConstraints::default();
        let mut nl = Netlist::new("unprimed");
        let a = nl.add_cell("a", "DFF");
        let b = nl.add_cell("b", "DFF");
        let n = nl.add_net("n");
        nl.connect(a, "Q", PortDir::Output, n).unwrap();
        nl.connect(b, "D", PortDir::Input, n).unwrap();
        let packed = MockPacker.pack(&nl, &db).unwrap();
        let pr = siloom_physdb::PlacedRouted::default();
        let mut sta = StaEngine::default();
        let err = sta
            .incremental_update(&db, &arch, &packed, &pr, &sdc, &[n])
            .unwrap_err();
        assert!(matches!(err, StaError::NotInitialized));
    }

    proptest::proptest! {
        #![proptest_config(proptest::prelude::ProptestConfig::with_cases(16))]
        #[test]
        fn route_diff_keeps_incremental_sta_identical_to_full_sta(
            batches in proptest::collection::vec(
                proptest::collection::vec(0usize..12, 1..=4),
                1..=4,
            )
        ) {
            use siloom_ir::{NetId, PortDir};
            use siloom_pack::{MockPacker, Packer};
            use siloom_physdb::{ChipDb, MockArch};
            use siloom_route::{Criticality, RouteTarget, RouterCtx};
            use siloom_sta::StaEngine;

            let db = ChipDb::mock_grid(8, 8);
            let arch = MockArch;
            let sdc = SdcConstraints::parse_subset("create_clock -period 20.0 clk").unwrap();
            let mut nl = Netlist::new("prop_inc_sta");
            let clk = nl.add_net("clk");
            let clk_iob = nl.add_cell("u_clk", "IOB");
            nl.connect(clk_iob, "O", PortDir::Output, clk).unwrap();
            let mut prev_nets = Vec::new();
            for i in 0..4 {
                let ff = nl.add_cell(format!("s{i}"), "DFF");
                let n = nl.add_net(format!("n_s{i}"));
                nl.connect(ff, "CLK", PortDir::Input, clk).unwrap();
                nl.connect(ff, "Q", PortDir::Output, n).unwrap();
                prev_nets.push(n);
            }
            for layer in 0..2 {
                let mut next_nets = Vec::new();
                for i in 0..4 {
                    let lut = nl.add_cell(format!("l_{layer}_{i}"), "LUT4");
                    let n = nl.add_net(format!("n_{layer}_{i}"));
                    nl.connect(lut, "I0", PortDir::Input, prev_nets[i]).unwrap();
                    nl.connect(lut, "I1", PortDir::Input, prev_nets[(i + 1) % 4]).unwrap();
                    nl.connect(lut, "F", PortDir::Output, n).unwrap();
                    next_nets.push(n);
                }
                prev_nets = next_nets;
            }
            for (i, &n) in prev_nets.iter().enumerate() {
                let ff = nl.add_cell(format!("d{i}"), "DFF");
                nl.connect(ff, "CLK", PortDir::Input, clk).unwrap();
                nl.connect(ff, "D", PortDir::Input, n).unwrap();
            }

            let packed = MockPacker.pack(&nl, &db).unwrap();
            let outcome = place_route_and_refine(
                &db,
                &arch,
                packed,
                TechLibrary::default(),
                &sdc,
                Effort::Fast,
                1,
            )
            .unwrap();
            let (packed, mut pr) = outcome.legal.into_parts();
            let mut router = RouterCtx::new(&db, &arch, 1);
            let mut inc_sta = StaEngine::default();
            let mut report = inc_sta.full_analyze(&db, &arch, &packed, &pr, &sdc).unwrap();

            let routable: Vec<NetId> = packed
                .netlist
                .nets
                .iter()
                .filter(|n| n.driver.is_some() && !n.users.is_empty())
                .map(|n| n.id)
                .collect();

            for (round, batch) in batches.into_iter().enumerate() {
                let dirty: Vec<NetId> = batch
                    .into_iter()
                    .map(|idx| routable[idx % routable.len()])
                    .collect();
                // A failed search or a rolled-back trial must not leak occupancy
                // into the next batch. Compare against a router with no history.
                let before = pr.net_pips.clone();
                let mut cold = pr.clone();
                let target = RouteTarget::new(&db, &arch, &packed);
                let crit = Criticality::new(&report.net_criticality, &report.sink_criticality);
                if round == 1 {
                    let failed = router.reroute_nets(target, &mut pr, &dirty, crit, 0);
                    proptest::prop_assert!(failed.is_err());
                    proptest::prop_assert_eq!(&pr.net_pips, &before);
                }
                let reference = RouterCtx::new(&db, &arch, 1)
                    .reroute_nets(target, &mut cold, &dirty, crit, 12);
                let result = router.reroute_nets(target, &mut pr, &dirty, crit, 12);
                proptest::prop_assert_eq!(result.is_ok(), reference.is_ok());
                proptest::prop_assert_eq!(&pr.net_pips, &cold.net_pips);
                let Ok(mut diff) = result else { continue };
                proptest::prop_assert_eq!(diff.is_empty(), pr.net_pips == before);
                report = inc_sta
                    .incremental_update(&db, &arch, &packed, &pr, &sdc, diff.touched())
                    .unwrap();
                let mut full_sta = StaEngine::default();
                let full_report = full_sta.full_analyze(&db, &arch, &packed, &pr, &sdc).unwrap();
                proptest::prop_assert_eq!(&report, &full_report);
                if round % 2 == 0 {
                    diff.rollback(&mut pr);
                    proptest::prop_assert_eq!(&pr.net_pips, &before);
                    report = inc_sta
                        .incremental_update(&db, &arch, &packed, &pr, &sdc, diff.touched())
                        .unwrap();
                }
            }
        }
    }
}
