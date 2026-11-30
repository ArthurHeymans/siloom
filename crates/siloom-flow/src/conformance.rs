//! Reusable architecture conformance checks for any `(DeviceView, Arch, Packer, BitstreamEmitter)`.
//!
//! Every `siloom-arch-*` crate can invoke [`assert_arch_conformance`] in its test
//! suite to verify that its implementation satisfies Siloom's core contracts:
//! 1. Packing succeeds and placement + routing passes independent [`archcheck`].
//! 2. Output is bit-exact deterministic across thread counts (`1` vs `4`).
//! 3. Incremental STA matches fresh full STA to `0 ps` after a real route mutation.
//! 4. Bitstream/config emission succeeds and is deterministic across runs.

use crate::{Effort, place_route_and_refine};
use siloom_ir::Netlist;
use siloom_pack::{BitstreamEmitter, Packer};
use siloom_physdb::{Arch, DeviceView, archcheck};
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
    let packed = packer
        .pack(netlist, db)
        .expect("conformance: packer failed");

    let run_1t =
        place_route_and_refine(db, arch, packed.clone(), lib.clone(), sdc, Effort::Fast, 1)
            .expect("conformance: 1-thread PnR failed");
    let run_4t = place_route_and_refine(db, arch, packed, lib, sdc, Effort::Fast, 4)
        .expect("conformance: 4-thread PnR failed");

    // 1. Independent physical legality oracle.
    archcheck(db, arch, &run_1t.packed, &run_1t.pr).expect("conformance: archcheck failed");

    // 2. Thread-count-independent determinism.
    assert_eq!(
        run_1t.pr.cell_to_bel, run_4t.pr.cell_to_bel,
        "conformance: placement diverged between 1 and 4 threads"
    );
    assert_eq!(
        run_1t.pr.net_pips, run_4t.pr.net_pips,
        "conformance: routing diverged between 1 and 4 threads"
    );

    // 3. Incremental STA matches fresh full STA after mutating a routed net.
    if let Some(&target_net) = run_1t.pr.net_pips.keys().next() {
        let mut sta = StaEngine::default();
        let full = sta
            .full_analyze(db, arch, &run_1t.packed, &run_1t.pr, sdc)
            .expect("conformance: full STA failed");

        let mut pr_mut = run_1t.pr.clone();
        pr_mut.net_pips.remove(&target_net);
        let inc_mut = sta
            .incremental_update(db, arch, &run_1t.packed, &pr_mut, sdc, &[target_net])
            .expect("conformance: incremental STA (remove) failed");
        let mut fresh = StaEngine::default();
        let full_mut = fresh
            .full_analyze(db, arch, &run_1t.packed, &pr_mut, sdc)
            .expect("conformance: fresh STA (remove) failed");
        assert_eq!(
            inc_mut, full_mut,
            "conformance: incremental STA diverged from full STA after route removal"
        );

        let inc_restored = sta
            .incremental_update(db, arch, &run_1t.packed, &run_1t.pr, sdc, &[target_net])
            .expect("conformance: incremental STA (restore) failed");
        assert_eq!(
            inc_restored, full,
            "conformance: incremental STA diverged from full STA after route restore"
        );
    }

    // 4. Deterministic bitstream/config emission.
    let cfg_a = emitter
        .emit_config(db, &run_1t.packed, &run_1t.pr)
        .expect("conformance: emitter failed on run 1");
    let cfg_b = emitter
        .emit_config(db, &run_4t.packed, &run_4t.pr)
        .expect("conformance: emitter failed on run 4");
    assert_eq!(
        cfg_a, cfg_b,
        "conformance: emitted config diverged between 1-thread and 4-thread runs"
    );
}
