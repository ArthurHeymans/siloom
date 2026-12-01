//! Microbenchmark for `RouterCtx` A* negotiated-congestion routing (1T and 4T).
#![allow(clippy::print_stdout)]

use siloom_ir::{Netlist, PortDir};
use siloom_physdb::{BelId, ChipDb, MockArch, PackedDesign, PlacedRouted};
use siloom_route::RouterCtx;
use std::hint::black_box;
use std::time::Instant;

fn build_placed_mesh(db: &ChipDb, width: usize, depth: usize) -> (PackedDesign, PlacedRouted) {
    let mut nl = Netlist::new("route_bench");
    let find_bel = |kind: &str, x: u16, y: u16| -> BelId {
        db.bels
            .iter()
            .find(|b| b.kind == kind && b.coord.x == x && b.coord.y == y)
            .map(|b| b.id)
            .expect("bel at coord")
    };

    let mut pr = PlacedRouted::default();
    let mut prev = Vec::with_capacity(width);
    for i in 0..width {
        let ff = nl.add_cell(format!("src_{i}"), "DFF");
        let n = nl.add_net(format!("n_src_{i}"));
        nl.connect(ff, "Q", PortDir::Output, n).unwrap();
        pr.cell_to_bel
            .insert(ff, find_bel("DFF", 0, (i * 2) as u16));
        prev.push(n);
    }

    for d in 0..depth {
        let mut next = Vec::with_capacity(width);
        for i in 0..width {
            let lut = nl.add_cell(format!("l_{d}_{i}"), "LUT4");
            let o = nl.add_net(format!("n_{d}_{i}"));
            nl.connect(lut, "I0", PortDir::Input, prev[i]).unwrap();
            let other = prev[(i + 1) % width];
            if other != prev[i] {
                nl.connect(lut, "I1", PortDir::Input, other).unwrap();
            }
            nl.connect(lut, "F", PortDir::Output, o).unwrap();
            pr.cell_to_bel
                .insert(lut, find_bel("LUT4", (d + 1) as u16, (i * 2) as u16));
            next.push(o);
        }
        prev = next;
    }

    for (i, &n) in prev.iter().enumerate() {
        let ff = nl.add_cell(format!("dst_{i}"), "DFF");
        nl.connect(ff, "D", PortDir::Input, n).unwrap();
        pr.cell_to_bel
            .insert(ff, find_bel("DFF", (depth + 1) as u16, (i * 2) as u16));
    }

    (PackedDesign::from_netlist(nl), pr)
}

fn measure(label: &str, iters: usize, mut f: impl FnMut()) {
    // Warmup
    f();
    let mut samples = Vec::with_capacity(iters);
    for _ in 0..iters {
        let t0 = Instant::now();
        f();
        samples.push(t0.elapsed().as_micros());
    }
    samples.sort_unstable();
    let median = samples[samples.len() / 2];
    let p95 = samples[(samples.len() * 95 / 100).min(samples.len() - 1)];
    println!("{label}: median={median}us p95={p95}us (n={iters})");
}

fn main() {
    let db = ChipDb::mock_grid(16, 16);
    let arch = MockArch;
    let (packed, base_pr) = build_placed_mesh(&db, 8, 8);

    let mut ctx_1t = RouterCtx::new(&db, 1);
    measure("router_astar/mesh_8x8_1t", 15, || {
        let mut pr = base_pr.clone();
        ctx_1t
            .route_with_sink_criticality(
                &db,
                &arch,
                &packed,
                &mut pr,
                &Default::default(),
                &Default::default(),
                64,
                true,
            )
            .expect("1T route");
        black_box(pr.net_pips.len());
    });

    let mut ctx_4t = RouterCtx::new(&db, 4);
    measure("router_astar/mesh_8x8_4t", 15, || {
        let mut pr = base_pr.clone();
        ctx_4t
            .route_with_sink_criticality(
                &db,
                &arch,
                &packed,
                &mut pr,
                &Default::default(),
                &Default::default(),
                64,
                true,
            )
            .expect("4T route");
        black_box(pr.net_pips.len());
    });
}
