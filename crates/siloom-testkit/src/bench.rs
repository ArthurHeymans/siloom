//! Minimal wall-clock harness for `harness = false` micro-benchmarks.

use std::time::Instant;

/// Run `f` once to warm up, then `iters` times, and print the median and p95
/// latency in microseconds.
#[expect(clippy::print_stdout, reason = "bench output is the point")]
pub fn measure(label: &str, iters: usize, mut f: impl FnMut()) {
    let iters = iters.max(1);
    f();
    let mut samples: Vec<u128> = (0..iters)
        .map(|_| {
            let t0 = Instant::now();
            f();
            t0.elapsed().as_micros()
        })
        .collect();
    samples.sort_unstable();
    let median = samples[samples.len() / 2];
    let p95 = samples[(samples.len() * 95 / 100).min(samples.len() - 1)];
    println!("{label}: median={median}us p95={p95}us (n={iters})");
}
