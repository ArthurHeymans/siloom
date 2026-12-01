//! Microbenchmark comparing full vs incremental STA on a deep combinational mesh.
#![allow(clippy::print_stdout)]

use siloom_ir::{Netlist, PortDir};
use siloom_physdb::{ChipDb, MockArch, PackedDesign, PipId, PlacedRouted};
use siloom_sta::{SdcConstraints, StaEngine, TimingEngine};
use std::hint::black_box;
use std::time::Instant;

fn build_deep_mesh(width: usize, depth: usize) -> (PackedDesign, PlacedRouted) {
    let mut nl = Netlist::new("sta_bench");
    let clk = nl.add_net("clk");
    let mut prev = Vec::with_capacity(width);
    for i in 0..width {
        let ff = nl.add_cell(format!("src_{i}"), "DFF");
        let q = nl.add_net(format!("q_{i}"));
        nl.connect(ff, "CLK", PortDir::Input, clk).unwrap();
        nl.connect(ff, "Q", PortDir::Output, q).unwrap();
        prev.push(q);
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
        nl.connect(ff, "CLK", PortDir::Input, clk).unwrap();
        nl.connect(ff, "D", PortDir::Input, n).unwrap();
    }

    let packed = PackedDesign::from_netlist(nl);
    let mut pr = PlacedRouted::default();
    for net in &packed.netlist.nets {
        if net.id != clk {
            pr.net_pips.insert(net.id, vec![PipId(0), PipId(1)]);
        }
    }
    (packed, pr)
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
    let db = ChipDb::mock_grid(8, 8);
    let arch = MockArch;
    let sdc = SdcConstraints::parse_subset("create_clock -period 10.0 clk").unwrap();
    let (packed, mut pr) = build_deep_mesh(16, 16);

    let mut sta = StaEngine::default();
    measure("sta_incremental/full_analyze_256_luts", 50, || {
        let rep = sta.full_analyze(&db, &arch, &packed, &pr, &sdc).unwrap();
        black_box(rep.wns_ps);
    });

    let target_net = packed.netlist.nets[packed.netlist.nets.len() / 2].id;
    let mut toggle = false;
    measure("sta_incremental/incremental_1net_256_luts", 200, || {
        toggle = !toggle;
        if toggle {
            pr.net_pips.remove(&target_net);
        } else {
            pr.net_pips.insert(target_net, vec![PipId(0), PipId(1)]);
        }
        let rep = sta
            .incremental_update(&db, &arch, &packed, &pr, &sdc, &[target_net])
            .unwrap();
        black_box(rep.wns_ps);
    });
}
