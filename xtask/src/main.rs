//! `cargo xtask bench [--fast]` — Oracle & QoR scoreboard harness.
#![allow(clippy::print_stdout, clippy::print_stderr)]

use serde::Serialize;
use siloom_ir::{Netlist, PortDir};
use siloom_pack::{MockPacker, Packer};
use siloom_physdb::{ChipDb, MockArch, PlacedRouted, archcheck};
use siloom_place::{BaselinePlacer, Placer};
use siloom_route::{PathFinderRouter, Router};
use siloom_sta::{SdcConstraints, StaEngine, TimingEngine};
use std::time::Instant;

#[derive(Debug, Serialize)]
struct BenchRow {
    design: String,
    cells: usize,
    nets: usize,
    hpwl: u64,
    wns_ps: i32,
    fmax_mhz: u32,
    archcheck_ok: bool,
    inc_sta_mutated_ok: bool,
    canonical_fnv1a_hash: String,
    hardware_oracle: &'static str,
    elapsed_us: u128,
}

/// Canonical, version-stable FNV-1a 64-bit hash of placement & routing state.
fn fnv1a_placed_routed(pr: &PlacedRouted) -> u64 {
    const OFFSET: u64 = 0xcbf29ce484222325;
    const PRIME: u64 = 0x100000001b3;
    let mut h = OFFSET;
    let mut mix_u32 = |v: u32| {
        for b in v.to_le_bytes() {
            h ^= b as u64;
            h = h.wrapping_mul(PRIME);
        }
    };
    mix_u32(1); // schema version tag
    mix_u32(pr.cell_to_bel.len() as u32);
    for (&c, &b) in &pr.cell_to_bel {
        mix_u32(c.0);
        mix_u32(b.0);
    }
    mix_u32(pr.net_pips.len() as u32);
    for (&n, pips) in &pr.net_pips {
        mix_u32(n.0);
        mix_u32(pips.len() as u32);
        for &p in pips {
            mix_u32(p.0);
        }
    }
    h
}

fn synthetic_chain(name: &str, depth: usize) -> Result<Netlist, Box<dyn std::error::Error>> {
    let mut nl = Netlist::new(name);
    let src = nl.add_cell("u_src_dff", "DFF");
    let mut prev_net = nl.add_net("n_0");
    nl.connect(src, "Q", PortDir::Output, prev_net)?;

    for i in 0..depth {
        let lut = nl.add_cell(format!("u_lut_{i}"), "LUT4");
        let next_net = nl.add_net(format!("n_{}", i + 1));
        nl.connect(lut, "I0", PortDir::Input, prev_net)?;
        nl.connect(lut, "F", PortDir::Output, next_net)?;
        prev_net = next_net;
    }

    let dst = nl.add_cell("u_dst_dff", "DFF");
    nl.connect(dst, "D", PortDir::Input, prev_net)?;
    Ok(nl)
}

fn run_case(name: &str, depth: usize, db: &ChipDb) -> Result<BenchRow, Box<dyn std::error::Error>> {
    let arch = MockArch;
    let sdc = SdcConstraints::parse_subset("create_clock -period 10.0 clk")?;
    let raw = synthetic_chain(name, depth)?;

    let t0 = Instant::now();
    let packed = MockPacker.pack(&raw, db)?;
    let state = BaselinePlacer.place(db, &arch, &packed, 42)?;
    let mut pr = state.to_placed_routed();
    PathFinderRouter::default().route(db, &arch, &packed, &mut pr)?;
    let elapsed_us = t0.elapsed().as_micros();

    // Oracle 1: independent archcheck.
    let archcheck_ok = archcheck(db, &arch, &packed, &pr).is_ok();

    // Oracle 2: canonical determinism across an independent second run.
    let state2 = BaselinePlacer.place(db, &arch, &packed, 42)?;
    let mut pr2 = state2.to_placed_routed();
    PathFinderRouter::default().route(db, &arch, &packed, &mut pr2)?;
    let h1 = fnv1a_placed_routed(&pr);
    let h2 = fnv1a_placed_routed(&pr2);
    assert_eq!(h1, h2, "non-deterministic PnR output on {name}");

    // Oracle 3: incremental STA matches fresh full STA after a REAL route mutation (decrease + restore).
    let mut sta = StaEngine::default();
    let full = sta.full_analyze(db, &arch, &packed, &pr, &sdc)?;
    let mut pr_mut = pr.clone();
    let target_net = packed.netlist.nets[0].id;
    pr_mut.net_pips.remove(&target_net);
    let inc_dec = sta.incremental_update(db, &arch, &packed, &pr_mut, &sdc, &[target_net])?;
    let mut fresh_dec = StaEngine::default();
    let full_dec = fresh_dec.full_analyze(db, &arch, &packed, &pr_mut, &sdc)?;
    let inc_restored = sta.incremental_update(db, &arch, &packed, &pr, &sdc, &[target_net])?;
    let inc_sta_mutated_ok = inc_dec == full_dec && inc_restored == full;

    Ok(BenchRow {
        design: name.to_owned(),
        cells: packed.netlist.cells.len(),
        nets: packed.netlist.nets.len(),
        hpwl: state.hpwl(db, &packed.netlist),
        wns_ps: full.wns_ps,
        fmax_mhz: full.fmax_mhz,
        archcheck_ok,
        inc_sta_mutated_ok,
        canonical_fnv1a_hash: format!("{h1:016x}"),
        hardware_oracle: "not_verified",
        elapsed_us,
    })
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mut args = std::env::args().skip(1);
    let cmd = args.next().unwrap_or_else(|| "bench".into());
    if cmd != "bench" {
        eprintln!("Usage: cargo xtask bench [--fast]");
        std::process::exit(2);
    }
    let mut fast = false;
    for arg in args {
        match arg.as_str() {
            "--fast" => fast = true,
            other => {
                eprintln!("unknown flag `{other}` (expected `--fast`)");
                std::process::exit(2);
            }
        }
    }

    let db = ChipDb::mock_grid(8, 8);
    let mut rows = vec![run_case("chain_2", 2, &db)?];
    if !fast {
        rows.push(run_case("chain_6", 6, &db)?);
        rows.push(run_case("chain_12", 12, &db)?);
    }

    println!("{}", serde_json::to_string_pretty(&rows)?);
    for r in &rows {
        assert!(r.archcheck_ok, "archcheck failed on {}", r.design);
        assert!(
            r.inc_sta_mutated_ok,
            "incremental STA diverged on {}",
            r.design
        );
    }
    Ok(())
}
