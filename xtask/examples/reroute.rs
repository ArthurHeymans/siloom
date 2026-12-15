//! Replay incremental routing and STA against a fixed Gowin checkpoint.
//! `cargo run --release -p xtask --example reroute -- design.slm device.slmar DB.msgpack.xz`
use siloom_arch_gowin::{GowinArch, GowinArchivedDevice, apycula_archive_digest};
use siloom_flow::DesignCheckpoint;
use siloom_physdb::archcheck;
use siloom_route::{Criticality, RouteTarget, RouterCtx};
use siloom_sta::StaEngine;
use std::cmp::Reverse;
use std::io::{self, Write};
use std::time::Instant;

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mut args = std::env::args().skip(1);
    let checkpoint = DesignCheckpoint::load(args.next().ok_or("missing design.slm")?)?;
    let archive = args.next().ok_or("missing device.slmar")?;
    let raw = std::fs::read(args.next().ok_or("missing Apycula database")?)?;
    let meta = &checkpoint.device_meta;
    let family = meta
        .source_version
        .strip_prefix("apycula-")
        .ok_or("expected an Apycula checkpoint")?;
    let db = GowinArchivedDevice::open(&archive, apycula_archive_digest(&raw, family, &meta.part))?;
    let arch = GowinArch::from_device(&db);
    let (legal, sdc, report) = checkpoint.restore(&db, &arch)?;
    let packed = legal.packed();
    let mut pr = legal.pr().clone();
    let mut router = RouterCtx::new(&db, &arch, 1);
    let mut sta = StaEngine::default();
    sta.full_analyze(&db, &arch, packed, &pr, &sdc)?;
    let crit = Criticality::new(&report.net_criticality, &report.sink_criticality);
    let mut nets: Vec<_> = report
        .net_criticality
        .keys()
        .copied()
        .filter(|&id| {
            let net = &packed.netlist.nets[id];
            !net.is_clock && net.users.len() <= 64 && pr.net_pips.contains_key(&id)
        })
        .collect();
    nets.sort_unstable_by_key(|id| (Reverse(report.net_criticality[id]), *id));
    nets.truncate(32);
    if nets.is_empty() {
        return Err("checkpoint has no routed critical data nets".into());
    }

    let mut output = io::stdout().lock();
    writeln!(
        output,
        "trial,requested,touched,changed,route_us,sta_us,undo_us,full_sta_us"
    )?;
    // Warm up on the batch, then alternate single nets and the whole batch.
    for i in 0..=20 {
        let dirty = if i % 5 == 0 {
            &nets[..]
        } else {
            std::slice::from_ref(&nets[i % nets.len()])
        };
        let t = Instant::now();
        let mut diff = router.reroute_nets(
            RouteTarget::new(&db, &arch, packed),
            &mut pr,
            dirty,
            crit,
            10,
        )?;
        let route = t.elapsed().as_micros();
        archcheck(&db, &arch, packed, &pr)?;
        let changed = diff
            .touched()
            .iter()
            .filter(|id| pr.net_pips.get(id) != legal.pr().net_pips.get(id))
            .count();
        let t = Instant::now();
        let candidate = sta.incremental_update(&db, &arch, packed, &pr, &sdc, diff.touched())?;
        let incremental = t.elapsed().as_micros();
        let t = Instant::now();
        let fresh = StaEngine::default().full_analyze(&db, &arch, packed, &pr, &sdc)?;
        let full = t.elapsed().as_micros();
        assert!(candidate == fresh, "trial {i}: incremental STA differs");
        let t = Instant::now();
        diff.rollback(&mut pr);
        let undo = t.elapsed().as_micros();
        assert!(
            pr.net_pips == legal.pr().net_pips,
            "trial {i}: rollback differs"
        );
        let restored = sta.incremental_update(&db, &arch, packed, &pr, &sdc, diff.touched())?;
        assert!(restored == report, "trial {i}: timing was not restored");
        if i > 0 {
            writeln!(
                output,
                "{i},{},{},{changed},{route},{incremental},{undo},{full}",
                dirty.len(),
                diff.touched().len()
            )?;
        }
    }
    Ok(())
}
