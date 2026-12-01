//! Microbenchmark for `AigLutMapper` rewriting and cut mapping on a 200-LUT network.
#![allow(clippy::print_stdout)]

use siloom_ir::{Netlist, PortDir, Signal, TopPort};
use siloom_synth::{AigLutMapper, LogicPass};
use std::hint::black_box;
use std::time::Instant;

fn build_lut_network(layers: usize, width: usize) -> Netlist {
    let mut nl = Netlist::new("aig_bench");
    let mut prev = Vec::with_capacity(width);
    for i in 0..width {
        let n = nl.add_net(format!("in_{i}"));
        nl.top_ports.push(TopPort {
            name: format!("in_{i}"),
            dir: PortDir::Input,
            bits: vec![Signal::Net(n)],
        });
        prev.push(n);
    }

    let inits = [
        "1000011011101001",
        "0110100110010110",
        "1110100010000000",
        "1010110011001010",
    ];
    for l in 0..layers {
        let mut next = Vec::with_capacity(width);
        for i in 0..width {
            let c = nl.add_cell(format!("u_{l}_{i}"), "LUT4");
            nl.cells[c.0 as usize]
                .params
                .insert("INIT".into(), inits[(l + i) % inits.len()].into());
            let o = nl.add_net(format!("n_{l}_{i}"));
            for p in 0..4usize {
                let src = prev[(i + p) % width];
                nl.connect(c, &format!("I{p}"), PortDir::Input, src)
                    .unwrap();
            }
            nl.connect(c, "F", PortDir::Output, o).unwrap();
            next.push(o);
        }
        prev = next;
    }

    for (i, &n) in prev.iter().enumerate() {
        nl.top_ports.push(TopPort {
            name: format!("out_{i}"),
            dir: PortDir::Output,
            bits: vec![Signal::Net(n)],
        });
    }
    nl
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
    let base = build_lut_network(20, 10);
    let mapper = AigLutMapper::default();
    measure("aig_mapper/map_200_luts", 15, || {
        let mut nl = base.clone();
        mapper.run(&mut nl).expect("aig map");
        black_box(nl.cells.len());
    });
}
