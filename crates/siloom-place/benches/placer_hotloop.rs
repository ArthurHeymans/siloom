//! Microbenchmark for `AnalyticalPlacer` on a 16x16 mock grid mesh.
#![allow(clippy::print_stdout)]

use siloom_ir::{Netlist, PortDir};
use siloom_physdb::{ChipDb, MockArch, PackedDesign};
use siloom_place::{AnalyticalPlacer, Placer};
use std::hint::black_box;
use std::time::Instant;

fn build_mesh(width: usize, depth: usize) -> PackedDesign {
    let mut nl = Netlist::new("place_bench");
    let mut prev = Vec::with_capacity(width);
    for i in 0..width {
        let ff = nl.add_cell(format!("src_{i}"), "DFF");
        let n = nl.add_net(format!("n_src_{i}"));
        nl.connect(ff, "Q", PortDir::Output, n).unwrap();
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
            next.push(o);
        }
        prev = next;
    }
    for (i, &n) in prev.iter().enumerate() {
        let ff = nl.add_cell(format!("dst_{i}"), "DFF");
        nl.connect(ff, "D", PortDir::Input, n).unwrap();
    }
    PackedDesign::from_netlist(nl)
}

fn measure(label: &str, iters: usize, mut f: impl FnMut()) {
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
    let packed = build_mesh(8, 8);
    let placer = AnalyticalPlacer::default();

    measure("placer_hotloop/analytical_mesh_8x8", 15, || {
        let st = placer.place(&db, &arch, &packed, 42).expect("place");
        black_box(st.hpwl(&db, &packed.netlist));
    });
}
