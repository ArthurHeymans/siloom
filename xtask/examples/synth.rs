//! Native synthesis only. `cargo run --release -p xtask --example synth -- 32 5`.
use siloom_arch_gowin::gowin_tech_library;
use siloom_flow::LutOpt;
use siloom_frontend::{FrontendOptions, TargetCapabilities, elaborate_sv_source};
use siloom_testkit::netlist::max_lut_depth;
use std::io::{self, Write};
use std::time::Instant;

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mut args = std::env::args().skip(1);
    let n: usize = args.next().as_deref().unwrap_or("32").parse()?;
    let repeats: usize = args.next().as_deref().unwrap_or("5").parse()?;
    let filter = args.next().unwrap_or_default();
    assert!((2..=64).contains(&n) && repeats > 0);
    let opts = FrontendOptions {
        lib: gowin_tech_library(),
        target: TargetCapabilities {
            alu_carry_chains: std::num::NonZeroUsize::new(7),
            ..Default::default()
        },
        ..Default::default()
    };
    let parity = (0..n)
        .map(|i| format!("a[{i}]"))
        .collect::<Vec<_>>()
        .join(" ^ ");
    let mut output = io::stdout().lock();
    writeln!(
        output,
        "design,width,lower_us,total_us,raw_luts,luts,alus,muxes,depth"
    )?;
    for (design, width, expr) in [
        ("identity", n, "(a & a) ^ (b | b)"),
        ("self_sub", n, "a-a"),
        ("self_lt", 1, "a<a"),
        ("add_pair", 2 * n, "{a+b,b+a}"),
        ("popcount", 32, "$countones(a)"),
        ("onehot", 1, "$onehot(a)"),
        ("onehot0", 1, "$onehot0(a)"),
        ("dense_mul", n, "a*255"),
        ("sparse_mul", n, "a*17"),
        ("parity", 1, &parity),
        ("compare", 1, "$signed(a) < $signed(b)"),
        ("shift", n, "a >> b"),
        ("priority", n, "a[0]?a:b[0]?b:a[1]?~a:~b"),
        ("soft_mul", n, "a*b"),
    ] {
        if !design.contains(&filter) {
            continue;
        }
        let source = format!(
            "module top(input logic [{}:0] a,b,output logic [{}:0] y); assign y={expr}; endmodule",
            n - 1,
            width - 1
        );
        let mut lower = vec![];
        let mut total = vec![];
        for run in 0..=repeats {
            let start = Instant::now();
            let raw = elaborate_sv_source("top.sv", &source, &opts)?;
            let elapsed = start.elapsed();
            let result = LutOpt::On.optimize(raw, &opts.lib)?;
            if run == 0 {
                continue;
            }
            total.push(start.elapsed().as_micros());
            lower.push(elapsed.as_micros());
            if run == repeats {
                lower.sort_unstable();
                total.sort_unstable();
                let nl = &result.netlist;
                let count = |prefix| {
                    nl.cells
                        .iter()
                        .filter(|c| nl.interner.resolve(c.kind).starts_with(prefix))
                        .count()
                };
                writeln!(
                    output,
                    "{design},{n},{},{},{},{},{},{},{}",
                    lower[repeats / 2],
                    total[repeats / 2],
                    result.before_luts,
                    result.after_luts,
                    count("ALU"),
                    count("MUX"),
                    // Count every cell, including each carry bit.
                    max_lut_depth(nl, |_| true)
                )?;
            }
        }
    }
    Ok(())
}
