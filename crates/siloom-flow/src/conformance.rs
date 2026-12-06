//! Reusable architecture conformance checks for any `(DeviceView, Arch, Packer, BitstreamEmitter)`.
//!
//! Every `siloom-arch-*` crate can invoke [`assert_arch_conformance`] in its test
//! suite to verify that its implementation satisfies Siloom's core contracts:
//! 1. Independent packing + `Effort::Default` PnR passes independent [`archcheck`].
//! 2. End-to-end packing, placement, routing, and config emission are bit-exact deterministic.
//! 3. Equal-budget parallel routing (`1` worker vs `4` workers, same quadrant algorithm) is
//!    bit-exact deterministic.
//! 4. At least one net is routed and incremental STA matches fresh full STA to `0 ps`
//!    after removing and restoring that routed net.

use crate::{Effort, place_route_and_refine};
use siloom_ir::Netlist;
use siloom_pack::{BitstreamEmitter, Packer};
use siloom_physdb::{Arch, DeviceView, PlacedRouted, archcheck};
use siloom_route::RouterCtx;
use siloom_sta::{SdcConstraints, StaEngine, TimingEngine};
use siloom_synth::TechLibrary;

/// Run Siloom's end-to-end architecture conformance contract on a smoke design.
pub fn assert_arch_conformance(
    db: &dyn DeviceView,
    arch: &dyn Arch,
    packer: &dyn Packer,
    emitter: &dyn BitstreamEmitter,
    netlist: &Netlist,
    lib: TechLibrary,
    sdc: &SdcConstraints,
) {
    // 1. Pack independently twice to verify packer determinism directly as well as PnR.
    let packed_a = packer
        .pack(netlist, db)
        .expect("conformance: packer failed (run A)");
    let packed_b = packer
        .pack(netlist, db)
        .expect("conformance: packer failed (run B)");
    assert_eq!(
        packed_a.fixed_bels, packed_b.fixed_bels,
        "conformance: packer fixed_bels diverged across independent runs"
    );
    assert_eq!(
        packed_a.clusters, packed_b.clusters,
        "conformance: packer clusters diverged across independent runs"
    );
    assert_eq!(
        packed_a.netlist.cells, packed_b.netlist.cells,
        "conformance: packer cells diverged across independent runs"
    );
    assert_eq!(
        packed_a.netlist.nets.len(),
        packed_b.netlist.nets.len(),
        "conformance: packer net count diverged across independent runs"
    );

    let run_a = place_route_and_refine(db, arch, packed_a, lib.clone(), sdc, Effort::Default, 1)
        .expect("conformance: PnR failed (run A)");
    let run_b = place_route_and_refine(db, arch, packed_b, lib, sdc, Effort::Default, 1)
        .expect("conformance: PnR failed (run B)");

    // 2. Independent physical legality oracle, and no router/STA bug caught
    //    (and silently discarded) during refinement.
    archcheck(db, arch, &run_a.packed, &run_a.pr).expect("conformance: archcheck failed");
    assert!(
        run_a.internal_errors.is_empty(),
        "conformance: refinement caught internal errors: {:?}",
        run_a.internal_errors
    );

    // 3. End-to-end replay determinism across independent runs.
    assert_eq!(
        run_a.pr.cell_to_bel, run_b.pr.cell_to_bel,
        "conformance: placement diverged across independent runs"
    );
    assert_eq!(
        run_a.pr.net_pips, run_b.pr.net_pips,
        "conformance: routing diverged across independent runs"
    );

    // 4. Equal-budget worker-count determinism (same parallel quadrant algorithm, 1T vs 4T).
    let base_pr = PlacedRouted {
        cell_to_bel: run_a.pr.cell_to_bel.clone(),
        net_pips: Default::default(),
    };
    let mut pr_1t = base_pr.clone();
    let mut pr_4t = base_pr;
    let mut ctx_1t = RouterCtx::new(db, arch, 1);
    let mut ctx_4t = RouterCtx::new(db, arch, 4);
    ctx_1t
        .route_with_sink_criticality(
            db,
            arch,
            &run_a.packed,
            &mut pr_1t,
            &Default::default(),
            &Default::default(),
            64,
            true,
        )
        .expect("conformance: 1-thread quadrant router failed");
    ctx_4t
        .route_with_sink_criticality(
            db,
            arch,
            &run_a.packed,
            &mut pr_4t,
            &Default::default(),
            &Default::default(),
            64,
            true,
        )
        .expect("conformance: 4-thread quadrant router failed");
    assert_eq!(
        pr_1t.net_pips, pr_4t.net_pips,
        "conformance: parallel quadrant router diverged between 1 and 4 worker threads"
    );
    archcheck(db, arch, &run_a.packed, &pr_4t)
        .expect("conformance: archcheck failed on 4-thread parallel route");

    // 5. Incremental STA matches fresh full STA after mutating a real routed net.
    let target_net = *run_a
        .pr
        .net_pips
        .iter()
        .find(|(_, pips)| !pips.is_empty())
        .map(|(nid, _)| nid)
        .expect("conformance: expected at least one routed net with PIPs");
    let mut sta = StaEngine::default();
    let full = sta
        .full_analyze(db, arch, &run_a.packed, &run_a.pr, sdc)
        .expect("conformance: full STA failed");

    let mut pr_mut = run_a.pr.clone();
    pr_mut.net_pips.remove(&target_net);
    let inc_mut = sta
        .incremental_update(db, arch, &run_a.packed, &pr_mut, sdc, &[target_net])
        .expect("conformance: incremental STA (remove) failed");
    let mut fresh = StaEngine::default();
    let full_mut = fresh
        .full_analyze(db, arch, &run_a.packed, &pr_mut, sdc)
        .expect("conformance: fresh STA (remove) failed");
    assert_eq!(
        inc_mut, full_mut,
        "conformance: incremental STA diverged from full STA after route removal"
    );

    let inc_restored = sta
        .incremental_update(db, arch, &run_a.packed, &run_a.pr, sdc, &[target_net])
        .expect("conformance: incremental STA (restore) failed");
    assert_eq!(
        inc_restored, full,
        "conformance: incremental STA diverged from full STA after route restore"
    );

    // 6. Deterministic bitstream/config emission.
    let cfg_a = emitter
        .emit_config(db, &run_a.packed, &run_a.pr)
        .expect("conformance: emitter failed on run A");
    let cfg_b = emitter
        .emit_config(db, &run_b.packed, &run_b.pr)
        .expect("conformance: emitter failed on run B");
    assert_eq!(
        cfg_a, cfg_b,
        "conformance: emitted config diverged across independent runs"
    );
}
