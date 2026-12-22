//! Synthetic stress and real-architecture QoR & determinism benchmark harness.
//!
//! Invoked via:
//! - `cargo xtask bench [--fast]` — synthetic stress grids with `archcheck`,
//!   1T vs 4T bit-exact determinism, and incremental-vs-full STA oracles.
//! - `cargo xtask bench --real [--compare-nextpnr]` — real iCE40 UP5K and
//!   Gowin GW1N-9C end-to-end QoR & stage-timing suite.
//!
//! Both compare the measured QoR with `benchmarks/qor_baseline.json` and fail
//! on a difference; `--update-baseline` rewrites the measured rows instead
//! (see [`crate::qor`]).

use crate::qor::{self, QorRow};
use serde::Serialize;
use siloom_arch_gowin::{GowinArch, GowinCst, GowinDb, GowinDevice, GowinEmitter};
use siloom_arch_ice40::{Ice40Arch, Ice40Device, Ice40Emitter, Ice40Pcf, Ice40SpeedGrade};
use siloom_cli::compile::{self, GowinLinks, GowinTarget, Ice40Target, Implementation, Input};
use siloom_cli::targets::{gowin_frontend_options, gowin_wire_resolver, ice40_frontend_options};
use siloom_flow::{Effort, FlowConfig, OptOutcome};
use siloom_frontend::{FrontendOptions, elaborate_sv_args};
use siloom_ir::{Netlist, PortDir};
use siloom_pack::{BitstreamEmitter, MockPacker, Packer};
use siloom_physdb::{Arch, ChipDb, DeviceView, MockArch, PlacedRouted, archcheck};
use siloom_place::{AnalyticalPlacer, BaselinePlacer, Placer};
use siloom_route::{Criticality, RouteOptions, RouteTarget, RouterCtx};
use siloom_sta::{SdcConstraints, StaEngine};
use siloom_testkit::devices::{
    find_apycula_db, find_attosoc_dir, find_ice40_chipdb, require_real_db, tool_in_path,
};
use siloom_testkit::netlist::count_cells;
use siloom_verify::{
    Ice40BitDb, RoutingCoverage, Verdict, VerdictOutcome, verify_gowin_pnr_json, verify_ice40_asc,
};
use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::Arc;
use std::time::Instant;

/// Which `cargo xtask bench` suite to run.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BenchMode {
    /// Every synthetic stress case (no flags).
    Synthetic { update_baseline: bool },
    /// The two smallest synthetic cases, used by CI (`--fast`).
    SyntheticFast,
    /// Real iCE40 and Gowin designs (`--real`).
    Real {
        compare_nextpnr: bool,
        update_baseline: bool,
    },
}

impl BenchMode {
    /// Parse the `bench` flags, rejecting unknown flags and mixed modes.
    pub fn from_args(args: impl Iterator<Item = String>) -> Result<Self, String> {
        let mut flags: Vec<String> = args.collect();
        flags.sort();
        flags.dedup();
        let flags: Vec<&str> = flags.iter().map(String::as_str).collect();
        match flags.as_slice() {
            [] => Ok(Self::Synthetic {
                update_baseline: false,
            }),
            ["--update-baseline"] => Ok(Self::Synthetic {
                update_baseline: true,
            }),
            ["--fast"] => Ok(Self::SyntheticFast),
            ["--real"] => Ok(Self::Real {
                compare_nextpnr: false,
                update_baseline: false,
            }),
            ["--real", "--update-baseline"] => Ok(Self::Real {
                compare_nextpnr: false,
                update_baseline: true,
            }),
            ["--compare-nextpnr", "--real"] => Ok(Self::Real {
                compare_nextpnr: true,
                update_baseline: false,
            }),
            ["--compare-nextpnr", "--real", "--update-baseline"] => Ok(Self::Real {
                compare_nextpnr: true,
                update_baseline: true,
            }),
            _ => Err(format!(
                "invalid bench flags {flags:?} (expected none, `--fast`, `--real [--compare-nextpnr]`, optionally with `--update-baseline` unless `--fast`)"
            )),
        }
    }
}

pub fn run_bench(mode: BenchMode, root: &Path) -> Result<(), Box<dyn std::error::Error>> {
    match mode {
        BenchMode::Synthetic { update_baseline } => {
            run_synthetic_bench(root, false, update_baseline)
        }
        BenchMode::SyntheticFast => run_synthetic_bench(root, true, false),
        BenchMode::Real {
            compare_nextpnr,
            update_baseline,
        } => run_real_bench(root, compare_nextpnr, update_baseline),
    }
}

#[derive(Debug, Serialize)]
struct BenchRow {
    design: String,
    grid: String,
    cells: usize,
    nets: usize,
    hpwl: u64,
    total_pips: usize,
    wns_ps: i32,
    fmax_mhz: u32,
    archcheck_ok: bool,
    thread_deterministic_ok: bool,
    inc_sta_mutated_ok: bool,
    canonical_fnv1a_hash: String,
    hardware_oracle: &'static str,
    pack_us: u128,
    place_us: u128,
    route_us: u128,
    sta_us: u128,
    elapsed_us: u128,
}

#[derive(Debug, Serialize)]
struct RealBenchRow {
    target: &'static str,
    design: String,
    part: String,
    cells: usize,
    luts: usize,
    dffs: usize,
    nets: usize,
    hpwl: u64,
    total_pips: usize,
    wns_ps: i32,
    fmax_mhz: u32,
    archcheck_ok: bool,
    verification: Verdict,
    db_ms: u128,
    frontend_opt_ms: u128,
    place_ms: u128,
    route_ms: u128,
    sta_ms: u128,
    refine_ms: u128,
    emit_ms: u128,
    pnr_ms: u128,
    total_ms: u128,
    #[serde(skip_serializing_if = "Option::is_none")]
    siloom_icetime_mhz: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    nextpnr_ms: Option<u128>,
    #[serde(skip_serializing_if = "Option::is_none")]
    nextpnr_fmax_mhz: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    nextpnr_icetime_mhz: Option<f64>,
}

/// Canonical, version-stable FNV-1a 64-bit hash of placement & routing state.
fn fnv1a_placed_routed(pr: &PlacedRouted) -> u64 {
    let mut words: Vec<u32> = vec![1, pr.cell_to_bel.len() as u32]; // schema version tag, count
    for (&c, &b) in &pr.cell_to_bel {
        words.extend([c.0, b.0]);
    }
    words.push(pr.net_pips.len() as u32);
    for (&n, pips) in &pr.net_pips {
        words.extend([n.0, pips.len() as u32]);
        words.extend(pips.iter().map(|p| p.0));
    }
    let bytes: Vec<u8> = words.iter().flat_map(|w| w.to_le_bytes()).collect();
    siloom_archive::fnv1a_bytes(&bytes)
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

/// Multi-layer reconvergent LUT mesh between launch and capture DFF ranks.
fn synthetic_mesh(
    name: &str,
    width: usize,
    depth: usize,
) -> Result<Netlist, Box<dyn std::error::Error>> {
    let mut nl = Netlist::new(name);
    let mut prev_rank = Vec::with_capacity(width);
    for i in 0..width {
        let ff = nl.add_cell(format!("u_src_{i}"), "DFF");
        let n = nl.add_net(format!("n_src_{i}"));
        nl.connect(ff, "Q", PortDir::Output, n)?;
        prev_rank.push(n);
    }

    for d in 0..depth {
        let mut next_rank = Vec::with_capacity(width);
        for i in 0..width {
            let lut = nl.add_cell(format!("u_l_{d}_{i}"), "LUT4");
            let out = nl.add_net(format!("n_{d}_{i}"));
            let n0 = prev_rank[i];
            let n1 = prev_rank[(i + 1) % width];
            nl.connect(lut, "I0", PortDir::Input, n0)?;
            if n1 != n0 {
                nl.connect(lut, "I1", PortDir::Input, n1)?;
            }
            nl.connect(lut, "F", PortDir::Output, out)?;
            next_rank.push(out);
        }
        prev_rank = next_rank;
    }

    for (i, &net) in prev_rank.iter().enumerate() {
        let dst = nl.add_cell(format!("u_dst_{i}"), "DFF");
        nl.connect(dst, "D", PortDir::Input, net)?;
    }
    Ok(nl)
}

/// High-fanout broadcast + reconvergent reduction tree.
fn synthetic_fanout_tree(name: &str, leaves: usize) -> Result<Netlist, Box<dyn std::error::Error>> {
    let mut nl = Netlist::new(name);
    let src_ctrl = nl.add_cell("u_ctrl_dff", "DFF");
    let ctrl_net = nl.add_net("n_ctrl");
    nl.connect(src_ctrl, "Q", PortDir::Output, ctrl_net)?;

    let mut stage = Vec::with_capacity(leaves);
    for i in 0..leaves {
        let ff = nl.add_cell(format!("u_in_{i}"), "DFF");
        let q = nl.add_net(format!("n_in_{i}"));
        nl.connect(ff, "Q", PortDir::Output, q)?;

        let lut = nl.add_cell(format!("u_leaf_{i}"), "LUT4");
        let o = nl.add_net(format!("n_leaf_{i}"));
        nl.connect(lut, "I0", PortDir::Input, q)?;
        nl.connect(lut, "I1", PortDir::Input, ctrl_net)?;
        nl.connect(lut, "F", PortDir::Output, o)?;
        stage.push(o);
    }

    let mut lvl = 0usize;
    while stage.len() > 1 {
        let mut next = Vec::new();
        for (idx, chunk) in stage.chunks(2).enumerate() {
            let lut = nl.add_cell(format!("u_red_{lvl}_{idx}"), "LUT4");
            let o = nl.add_net(format!("n_red_{lvl}_{idx}"));
            nl.connect(lut, "I0", PortDir::Input, chunk[0])?;
            if let Some(&b) = chunk.get(1) {
                nl.connect(lut, "I1", PortDir::Input, b)?;
            }
            nl.connect(lut, "F", PortDir::Output, o)?;
            next.push(o);
        }
        stage = next;
        lvl += 1;
    }

    let dst = nl.add_cell("u_out_dff", "DFF");
    nl.connect(dst, "D", PortDir::Input, stage[0])?;
    Ok(nl)
}

/// Crossing-traffic crossbar stressing placement spreading and congestion resolution.
fn synthetic_crossbar(name: &str, lanes: usize) -> Result<Netlist, Box<dyn std::error::Error>> {
    let mut nl = Netlist::new(name);
    let mut in_nets = Vec::with_capacity(lanes);
    for i in 0..lanes {
        let ff = nl.add_cell(format!("u_in_{i}"), "DFF");
        let q = nl.add_net(format!("n_in_{i}"));
        nl.connect(ff, "Q", PortDir::Output, q)?;
        in_nets.push(q);
    }

    let mut mid_nets = Vec::with_capacity(lanes);
    for i in 0..lanes {
        let lut = nl.add_cell(format!("u_xbar_{i}"), "LUT4");
        let o = nl.add_net(format!("n_mid_{i}"));
        let a = in_nets[i];
        let b = in_nets[(lanes - 1 - i) % lanes];
        nl.connect(lut, "I0", PortDir::Input, a)?;
        if b != a {
            nl.connect(lut, "I1", PortDir::Input, b)?;
        }
        nl.connect(lut, "F", PortDir::Output, o)?;
        mid_nets.push(o);
    }

    for (i, &m) in mid_nets.iter().enumerate() {
        let dst = nl.add_cell(format!("u_out_{i}"), "DFF");
        nl.connect(dst, "D", PortDir::Input, m)?;
    }
    Ok(nl)
}

fn run_synthetic_case(
    name: &str,
    raw: Netlist,
    db: &ChipDb,
    grid_label: &str,
    use_analytical: bool,
) -> Result<BenchRow, Box<dyn std::error::Error>> {
    const ROUTE_ITERS: usize = 64;
    let arch = MockArch;
    let sdc = SdcConstraints::parse_subset("create_clock -period 10.0 clk")?;

    let t_total = Instant::now();
    let t_pack = Instant::now();
    let packed = MockPacker.pack(&raw, db)?;
    let pack_us = t_pack.elapsed().as_micros();

    let t_place = Instant::now();
    let state = if use_analytical {
        AnalyticalPlacer::default().place(db, &arch, &packed, 42)?
    } else {
        BaselinePlacer.place(db, &arch, &packed, 42)?
    };
    let place_us = t_place.elapsed().as_micros();

    let t_route = Instant::now();
    let mut pr_1t = state.to_placed_routed();
    let mut router_1t = RouterCtx::new(db, &arch, 1);
    router_1t.route(
        RouteTarget::new(db, &arch, &packed),
        &mut pr_1t,
        Criticality::NONE,
        RouteOptions::new(ROUTE_ITERS).parallel(true),
    )?;
    let route_us = t_route.elapsed().as_micros();

    let t_sta = Instant::now();
    let mut sta = StaEngine::default();
    let full = sta.full_analyze(db, &arch, &packed, &pr_1t, &sdc)?;
    let sta_us = t_sta.elapsed().as_micros();
    let elapsed_us = t_total.elapsed().as_micros();

    // Oracle 1: independent archcheck.
    let archcheck_ok = archcheck(db, &arch, &packed, &pr_1t).is_ok();

    // Oracle 2: equal-budget worker-count determinism (same parallel quadrant algorithm, 1T vs 4T).
    let state2 = if use_analytical {
        AnalyticalPlacer::default().place(db, &arch, &packed, 42)?
    } else {
        BaselinePlacer.place(db, &arch, &packed, 42)?
    };
    let mut pr_4t = state2.to_placed_routed();
    let mut router_4t = RouterCtx::new(db, &arch, 4);
    router_4t.route(
        RouteTarget::new(db, &arch, &packed),
        &mut pr_4t,
        Criticality::NONE,
        RouteOptions::new(ROUTE_ITERS).parallel(true),
    )?;
    let h1 = fnv1a_placed_routed(&pr_1t);
    let h2 = fnv1a_placed_routed(&pr_4t);
    let thread_deterministic_ok = h1 == h2;

    // Oracle 3: incremental STA matches fresh full STA after a REAL route mutation (decrease + restore).
    let mut pr_mut = pr_1t.clone();
    let target_net = packed.netlist.nets[0].id;
    pr_mut.net_pips.remove(&target_net);
    let inc_dec = sta.incremental_update(db, &arch, &packed, &pr_mut, &sdc, &[target_net])?;
    let mut fresh_dec = StaEngine::default();
    let full_dec = fresh_dec.full_analyze(db, &arch, &packed, &pr_mut, &sdc)?;
    let inc_restored = sta.incremental_update(db, &arch, &packed, &pr_1t, &sdc, &[target_net])?;
    let inc_sta_mutated_ok = inc_dec == full_dec && inc_restored == full;

    Ok(BenchRow {
        design: name.to_owned(),
        grid: grid_label.to_owned(),
        cells: packed.netlist.cells.len(),
        nets: packed.netlist.nets.len(),
        hpwl: state.hpwl(db, &packed.netlist),
        total_pips: pr_1t.total_pips(),
        wns_ps: full.wns_ps,
        fmax_mhz: full.fmax_mhz,
        archcheck_ok,
        thread_deterministic_ok,
        inc_sta_mutated_ok,
        canonical_fnv1a_hash: format!("{h1:016x}"),
        hardware_oracle: "not_verified",
        pack_us,
        place_us,
        route_us,
        sta_us,
        elapsed_us,
    })
}

impl BenchRow {
    fn qor(&self) -> QorRow {
        QorRow {
            suite: "synthetic".into(),
            target: "mock".into(),
            design: self.design.clone(),
            cells: self.cells as u64,
            luts: None,
            dffs: None,
            nets: self.nets as u64,
            hpwl: self.hpwl,
            total_pips: self.total_pips as u64,
            wns_ps: i64::from(self.wns_ps),
            fmax_mhz: u64::from(self.fmax_mhz),
            external_synthesis: false,
        }
    }
}

impl RealBenchRow {
    fn meets_verification_floor(&self) -> bool {
        match &self.verification.outcome {
            VerdictOutcome::Proved {
                coverage: RoutingCoverage::Full,
                unmodeled,
            } => match (self.target, self.design.as_str()) {
                ("ice40", "picorv32_attosoc") => {
                    unmodeled.len() <= 4 && unmodeled.iter().all(|b| b.box_kind == "SB_RAM40_4K")
                }
                ("gowin", "tangnano9k_selftest") => {
                    unmodeled.len() <= 1 && unmodeled.iter().all(|b| b.box_kind == "SDP")
                }
                ("gowin", "picorv32_attosoc") => {
                    unmodeled.len() <= 32 && unmodeled.iter().all(|b| b.box_kind == "RAM16SDP4")
                }
                _ => unmodeled.is_empty(),
            },
            VerdictOutcome::Inconclusive(_)
            | VerdictOutcome::Proved { .. }
            | VerdictOutcome::Refuted(_) => false,
        }
    }

    /// `external_synthesis`: the netlist was synthesized by Yosys during the
    /// run, so it depends on the installed Yosys version.
    fn qor(&self, external_synthesis: bool) -> QorRow {
        QorRow {
            suite: "real".into(),
            target: self.target.into(),
            design: self.design.clone(),
            cells: self.cells as u64,
            luts: Some(self.luts as u64),
            dffs: Some(self.dffs as u64),
            nets: self.nets as u64,
            hpwl: self.hpwl,
            total_pips: self.total_pips as u64,
            wns_ps: i64::from(self.wns_ps),
            fmax_mhz: u64::from(self.fmax_mhz),
            external_synthesis,
        }
    }
}

/// Run the synthetic mock-grid suite (`fast`: the CI subset) and compare its
/// QoR with the baseline file, or rewrite those rows when `update_baseline`.
fn run_synthetic_bench(
    root: &Path,
    fast: bool,
    update_baseline: bool,
) -> Result<(), Box<dyn std::error::Error>> {
    let db8 = ChipDb::mock_grid(8, 8);
    let db12 = ChipDb::mock_grid(12, 12);

    let mut rows = vec![
        run_synthetic_case(
            "chain_2",
            synthetic_chain("chain_2", 2)?,
            &db8,
            "8x8",
            false,
        )?,
        run_synthetic_case(
            "mesh_4x4",
            synthetic_mesh("mesh_4x4", 4, 4)?,
            &db12,
            "12x12",
            true,
        )?,
    ];
    if !fast {
        let db16 = ChipDb::mock_grid(16, 16);
        rows.push(run_synthetic_case(
            "chain_12",
            synthetic_chain("chain_12", 12)?,
            &db8,
            "8x8",
            false,
        )?);
        rows.push(run_synthetic_case(
            "mesh_8x8",
            synthetic_mesh("mesh_8x8", 8, 8)?,
            &db16,
            "16x16",
            true,
        )?);
        rows.push(run_synthetic_case(
            "fanout_tree_16",
            synthetic_fanout_tree("fanout_tree_16", 16)?,
            &db16,
            "16x16",
            true,
        )?);
        rows.push(run_synthetic_case(
            "crossbar_16",
            synthetic_crossbar("crossbar_16", 16)?,
            &db16,
            "16x16",
            true,
        )?);
    }

    println!("{}", serde_json::to_string_pretty(&rows)?);
    for r in &rows {
        assert!(r.archcheck_ok, "archcheck failed on {}", r.design);
        assert!(
            r.thread_deterministic_ok,
            "non-deterministic 1T vs 4T output on {}",
            r.design
        );
        assert!(
            r.inc_sta_mutated_ok,
            "incremental STA diverged on {}",
            r.design
        );
    }
    let measured: Vec<QorRow> = rows.iter().map(BenchRow::qor).collect();
    qor::gate(
        root,
        &measured,
        &qor::Gate {
            suite: "synthetic",
            update: update_baseline,
            // The fast subset leaves the larger designs unmeasured.
            complete: !fast,
            update_command: "cargo xtask bench --update-baseline",
        },
    )
}

fn parse_icetime_mhz(stdout: &str) -> Option<f64> {
    for line in stdout.lines().rev() {
        if let Some(open) = line.rfind('(')
            && let Some(mhz_pos) = line[open..].find(" MHz)")
        {
            let num = line[open + 1..open + mhz_pos].trim();
            if let Ok(v) = num.parse::<f64>() {
                return Some((v * 10.0).round() / 10.0);
            }
        }
    }
    None
}

fn run_icetime_mhz(device: &str, asc_path: &Path) -> Option<f64> {
    let out = Command::new("icetime")
        .args(["-tmd", device, &asc_path.to_string_lossy()])
        .output()
        .ok()?;
    if !out.status.success() {
        return None;
    }
    parse_icetime_mhz(&String::from_utf8_lossy(&out.stdout))
}

fn parse_nextpnr_fmax_mhz(log: &str) -> Option<f64> {
    let mut best: Option<f64> = None;
    for line in log.lines() {
        if let Some(pos) = line.find("Max frequency for clock")
            && let Some(colon) = line[pos..].find(": ")
        {
            let rest = &line[pos + colon + 2..];
            if let Some(mhz_pos) = rest.find(" MHz")
                && let Ok(v) = rest[..mhz_pos].trim().parse::<f64>()
            {
                best = Some((v * 10.0).round() / 10.0);
            }
        }
    }
    best
}

struct NextpnrCmp {
    wall_ms: u128,
    fmax_mhz: Option<f64>,
    icetime_mhz: Option<f64>,
}

fn run_nextpnr_ice40_cmp(
    dev_flag: &str,
    icetime_dev: &str,
    pkg: &str,
    json: &Path,
    pcf: &Path,
) -> Option<NextpnrCmp> {
    let tmp_asc = std::env::temp_dir().join(format!("siloom_npnr_cmp_{}.asc", std::process::id()));
    let t0 = Instant::now();
    let out = Command::new("nextpnr-ice40")
        .args([
            dev_flag,
            "--package",
            pkg,
            "--json",
            &json.to_string_lossy(),
            "--pcf",
            &pcf.to_string_lossy(),
            "--asc",
            &tmp_asc.to_string_lossy(),
        ])
        .output()
        .ok()?;
    let wall_ms = t0.elapsed().as_millis();
    if !out.status.success() {
        let _ = fs::remove_file(&tmp_asc);
        return None;
    }
    let log = format!(
        "{}\n{}",
        String::from_utf8_lossy(&out.stdout),
        String::from_utf8_lossy(&out.stderr)
    );
    let fmax_mhz = parse_nextpnr_fmax_mhz(&log);
    let icetime_mhz = run_icetime_mhz(icetime_dev, &tmp_asc);
    let _ = fs::remove_file(&tmp_asc);
    Some(NextpnrCmp {
        wall_ms,
        fmax_mhz,
        icetime_mhz,
    })
}

fn run_nextpnr_himbaechel_gowin_cmp(
    sv_path: &Path,
    cst_path: &Path,
    sdc_path: Option<&Path>,
) -> Option<NextpnrCmp> {
    if !tool_in_path("yosys") || !tool_in_path("nextpnr-himbaechel") {
        return None;
    }
    let tmp_dir = std::env::temp_dir().join(format!("siloom_npnr_gw_{}", std::process::id()));
    let _ = fs::create_dir_all(&tmp_dir);
    let json_path = tmp_dir.join("design.json");
    let pnr_path = tmp_dir.join("pnr.json");

    let yosys_out = Command::new("yosys")
        .args([
            "-q",
            "-p",
            &format!(
                "read_verilog -sv {}; synth_gowin -json {}",
                sv_path.display(),
                json_path.display()
            ),
        ])
        .output()
        .ok()?;
    if !yosys_out.status.success() {
        let _ = fs::remove_dir_all(&tmp_dir);
        return None;
    }

    let mut args = vec![
        "--device".to_owned(),
        "GW1NR-LV9QN88PC6/I5".to_owned(),
        "--vopt".to_owned(),
        "family=GW1N-9C".to_owned(),
        "--vopt".to_owned(),
        format!("cst={}", cst_path.display()),
        "--json".to_owned(),
        json_path.to_string_lossy().into_owned(),
        "--freq".to_owned(),
        "27".to_owned(),
        "--write".to_owned(),
        pnr_path.to_string_lossy().into_owned(),
    ];
    if let Some(sdc) = sdc_path {
        args.push("--sdc".to_owned());
        args.push(sdc.to_string_lossy().into_owned());
    }

    let t0 = Instant::now();
    let out = Command::new("nextpnr-himbaechel")
        .args(&args)
        .output()
        .ok()?;
    let wall_ms = t0.elapsed().as_millis();
    let _ = fs::remove_dir_all(&tmp_dir);
    if !out.status.success() {
        return None;
    }
    let log = format!(
        "{}\n{}",
        String::from_utf8_lossy(&out.stdout),
        String::from_utf8_lossy(&out.stderr)
    );
    Some(NextpnrCmp {
        wall_ms,
        fmax_mhz: parse_nextpnr_fmax_mhz(&log),
        icetime_mhz: None,
    })
}

fn print_scorecard(rows: &[RealBenchRow]) {
    eprintln!("\n=== Siloom Real-Device Speed & Routing-QoR Scorecard ===");
    eprintln!(
        "{:<7} {:<20} {:>6} {:>6} {:>6} {:>7} {:>7} {:>8} {:>9} {:>9}",
        "Target",
        "Design",
        "Cells",
        "HPWL",
        "PIPs",
        "PnR(ms)",
        "Fmax",
        "icetime",
        "npnr(ms)",
        "npnrFmax"
    );
    for r in rows {
        let ice_s = r
            .siloom_icetime_mhz
            .map(|v| format!("{v:.1}"))
            .unwrap_or_else(|| "-".into());
        let np_ms = r
            .nextpnr_ms
            .map(|v| v.to_string())
            .unwrap_or_else(|| "-".into());
        let np_fm = r
            .nextpnr_icetime_mhz
            .or(r.nextpnr_fmax_mhz)
            .map(|v| format!("{v:.1}"))
            .unwrap_or_else(|| "-".into());
        eprintln!(
            "{:<7} {:<20} {:>6} {:>6} {:>6} {:>7} {:>7} {:>8} {:>9} {:>9}",
            r.target,
            r.design,
            r.cells,
            r.hpwl,
            r.total_pips,
            r.pnr_ms,
            r.fmax_mhz,
            ice_s,
            np_ms,
            np_fm
        );
    }
}

/// Packed iCE40 logic cells with their flip-flop enabled.
fn ice40_dff_count(nl: &Netlist) -> usize {
    nl.cells_of_kind("ICESTORM_LC")
        .filter(|c| siloom_ir::param::get_flag(&c.params, "DFF_ENABLE"))
        .count()
}

/// `(target, design)` of the real-device suite that Yosys synthesizes during
/// the run.
const EXTERNALLY_SYNTHESIZED: &[(&str, &str)] =
    &[("ice40", "picorv32_attosoc"), ("gowin", "picorv32_attosoc")];

/// A benchmark design: SystemVerilog for siloom's own frontend, or a netlist
/// in Yosys JSON.
enum Source {
    Sv(PathBuf),
    Yosys(PathBuf),
}

struct Case {
    name: &'static str,
    source: Source,
    /// `.pcf` or `.cst` file.
    pins: PathBuf,
    sdc: Option<PathBuf>,
}

/// A mapped case and how long mapping it took.
struct Prepared {
    design: OptOutcome,
    sdc: SdcConstraints,
    pins: String,
    started: Instant,
    frontend_opt_ms: u128,
}

impl Case {
    /// The flow configuration `siloom` uses when no flag is given.
    const CONFIG: FlowConfig = FlowConfig::from_effort(Effort::Default, 4);

    fn prepare(&self, opts: &FrontendOptions) -> Result<Prepared, Box<dyn std::error::Error>> {
        let started = Instant::now();
        let input = match &self.source {
            Source::Sv(path) => Input::Rtl(elaborate_sv_args(
                &[path.to_string_lossy().into_owned()],
                opts,
            )?),
            Source::Yosys(path) => {
                Input::Mapped(Netlist::from_yosys_json(&fs::read_to_string(path)?, None)?)
            }
        };
        let design = compile::map(input, &opts.lib, &[], Self::CONFIG.effort, false)?;
        Ok(Prepared {
            design,
            sdc: match &self.sdc {
                Some(p) => SdcConstraints::parse_subset(&fs::read_to_string(p)?)?,
                None => SdcConstraints::default(),
            },
            pins: fs::read_to_string(&self.pins)?,
            started,
            frontend_opt_ms: started.elapsed().as_millis(),
        })
    }
}

/// What a target adds to the measurements every target shares.
struct Emitted {
    target: &'static str,
    luts: usize,
    dffs: usize,
    verification: Verdict,
    emit_ms: u128,
    /// From reading the design through emission, without checks and other tools.
    flow_ms: u128,
    siloom_icetime_mhz: Option<f64>,
    nextpnr: Option<NextpnrCmp>,
}

fn real_row(
    case: &Case,
    prepared: &Prepared,
    done: &Implementation,
    view: &dyn DeviceView,
    arch: &dyn Arch,
    db_ms: u128,
    emitted: Emitted,
) -> Result<RealBenchRow, Box<dyn std::error::Error>> {
    let outcome = &done.outcome;
    ensure_no_internal_errors(outcome)?;
    let nl = &outcome.packed().netlist;
    let Emitted {
        target,
        luts,
        dffs,
        verification,
        emit_ms,
        flow_ms,
        siloom_icetime_mhz,
        nextpnr,
    } = emitted;
    Ok(RealBenchRow {
        target,
        design: case.name.into(),
        part: view.meta().part.clone(),
        cells: nl.cells.len(),
        luts,
        dffs,
        nets: nl.nets.len(),
        hpwl: outcome.hpwl,
        total_pips: outcome.pr().total_pips(),
        wns_ps: outcome.report.wns_ps,
        fmax_mhz: outcome.report.fmax_mhz,
        archcheck_ok: archcheck(view, arch, outcome.packed(), outcome.pr()).is_ok(),
        verification,
        db_ms,
        frontend_opt_ms: prepared.frontend_opt_ms,
        place_ms: outcome.timings.place_ms,
        route_ms: outcome.timings.route_ms,
        sta_ms: outcome.timings.sta_ms,
        refine_ms: outcome.timings.refine_ms,
        emit_ms,
        pnr_ms: done.elapsed.as_millis() + emit_ms,
        total_ms: db_ms + flow_ms,
        siloom_icetime_mhz,
        nextpnr_ms: nextpnr.as_ref().map(|c| c.wall_ms),
        nextpnr_fmax_mhz: nextpnr.as_ref().and_then(|c| c.fmax_mhz),
        nextpnr_icetime_mhz: nextpnr.as_ref().and_then(|c| c.icetime_mhz),
    })
}

struct Ice40Bench<'a> {
    chipdb: &'a Path,
    package: &'static str,
    speed: Ice40SpeedGrade,
    /// Device name as `icetime -d` and, with `--`, `nextpnr-ice40` spell it.
    tool_device: &'static str,
    tmp_dir: &'a Path,
    compare_nextpnr: bool,
}

impl Ice40Bench<'_> {
    fn run(&self, cases: &[Case]) -> Result<Vec<RealBenchRow>, Box<dyn std::error::Error>> {
        let t_db = Instant::now();
        let chipdb_txt = fs::read_to_string(self.chipdb)?;
        let device =
            Ice40Device::from_icestorm_chipdb_with_speed(&chipdb_txt, self.package, self.speed)?;
        let db_ms = t_db.elapsed().as_millis();
        let bit_db = Ice40BitDb::parse(&chipdb_txt)?;
        let arch = Ice40Arch::for_device(&device);
        let opts = ice40_frontend_options();
        let run_case = |case: &Case| {
            let prepared = case.prepare(&opts)?;
            let pcf = Ice40Pcf::parse(&prepared.pins)?;
            let target = Ice40Target {
                device: &device,
                view: &device,
                lib: &opts.lib,
                pcf: &pcf,
            };
            let done = target.implement(&prepared.design, &prepared.sdc, Case::CONFIG)?;
            let t_emit = Instant::now();
            let asc = Ice40Emitter { device: &device }.emit_config(&device, &done.outcome.legal)?;
            let emit_ms = t_emit.elapsed().as_millis();
            let flow_ms = prepared.started.elapsed().as_millis();
            let asc_path = self.tmp_dir.join(format!("{}.asc", case.name));
            fs::write(&asc_path, &asc)?;
            let nl = &done.outcome.packed().netlist;
            let emitted = Emitted {
                target: "ice40",
                luts: count_cells(nl, |k| k == "ICESTORM_LC"),
                dffs: ice40_dff_count(nl),
                verification: verify_ice40_asc(
                    &prepared.design.netlist,
                    &asc,
                    &bit_db,
                    &prepared.pins,
                    self.package,
                    None,
                ),
                emit_ms,
                flow_ms,
                siloom_icetime_mhz: run_icetime_mhz(self.tool_device, &asc_path),
                nextpnr: self.nextpnr(case),
            };
            real_row(case, &prepared, &done, &device, &arch, db_ms, emitted)
        };
        cases.iter().map(run_case).collect()
    }

    fn nextpnr(&self, case: &Case) -> Option<NextpnrCmp> {
        if !self.compare_nextpnr {
            return None;
        }
        let json = match &case.source {
            Source::Yosys(json) => json.clone(),
            Source::Sv(sv) => {
                let json = self.tmp_dir.join(format!("{}_cmp.json", case.name));
                let synth = format!("synth_ice40 -json {}", json.display());
                let out = Command::new("yosys")
                    .args(["-q", "-p", &synth, &sv.to_string_lossy()])
                    .output()
                    .ok()?;
                out.status.success().then_some(json)?
            }
        };
        let flag = format!("--{}", self.tool_device);
        run_nextpnr_ice40_cmp(&flag, self.tool_device, self.package, &json, &case.pins)
    }
}

fn run_gowin_cases(
    db: &Path,
    cases: &[Case],
    compare_nextpnr: bool,
) -> Result<Vec<RealBenchRow>, Box<dyn std::error::Error>> {
    let t_db = Instant::now();
    let raw = fs::read(db)?;
    let device: Arc<dyn GowinDb> = Arc::new(GowinDevice::from_apycula_msgpack_xz(
        &raw,
        "GW1N-9C",
        "GW1NR-LV9QN88PC6/I5",
        None,
    )?);
    let db_ms = t_db.elapsed().as_millis();
    let opts = gowin_frontend_options(Some(device.as_ref()));
    let run_case = |case: &Case| {
        let prepared = case.prepare(&opts)?;
        let cst = GowinCst::parse(&prepared.pins)?;
        let target = GowinTarget {
            device: device.clone(),
            lib: &opts.lib,
            cst: &cst,
            links: GowinLinks::Fabric,
        };
        let (done, device) = target.implement(&prepared.design, &prepared.sdc, Case::CONFIG)?;
        let device = device.as_ref();
        let t_emit = Instant::now();
        let pnr_json = GowinEmitter { device }.emit_config(device, &done.outcome.legal)?;
        let emit_ms = t_emit.elapsed().as_millis();
        let flow_ms = prepared.started.elapsed().as_millis();
        let nl = &done.outcome.packed().netlist;
        let emitted = Emitted {
            target: "gowin",
            luts: count_cells(nl, |k| k.starts_with("LUT")),
            dffs: count_cells(nl, |k| k.starts_with("DFF")),
            verification: verify_gowin_pnr_json(
                &prepared.design.netlist,
                &pnr_json,
                None,
                Some(&gowin_wire_resolver(device, done.outcome.pr())),
            ),
            emit_ms,
            flow_ms,
            siloom_icetime_mhz: None,
            nextpnr: match &case.source {
                Source::Sv(sv) if compare_nextpnr => {
                    run_nextpnr_himbaechel_gowin_cmp(sv, &case.pins, case.sdc.as_deref())
                }
                _ => None,
            },
        };
        let arch = GowinArch::from_device(device);
        real_row(case, &prepared, &done, device, &arch, db_ms, emitted)
    };
    cases.iter().map(run_case).collect()
}

/// Synthesize the PicoRV32 attosoc in `att_dir` with the Yosys command `synth`.
fn synth_attosoc(
    att_dir: &Path,
    work: &Path,
    synth: &str,
) -> Result<PathBuf, Box<dyn std::error::Error>> {
    fs::create_dir_all(work)?;
    // The ROM is initialized from `firmware.hex` in the working directory.
    fs::copy(att_dir.join("firmware.hex"), work.join("firmware.hex"))?;
    let yosys = Command::new("yosys")
        .current_dir(work)
        .args([
            "-q",
            "-p",
            &format!("{synth} -json attosoc.json -top attosoc"),
            &att_dir.join("attosoc.v").to_string_lossy(),
            &att_dir.join("picorv32.v").to_string_lossy(),
        ])
        .output()?;
    if !yosys.status.success() {
        return Err(format!(
            "yosys failed to synthesize the PicoRV32 attosoc with {synth}: {}",
            String::from_utf8_lossy(&yosys.stderr)
        )
        .into());
    }
    Ok(work.join("attosoc.json"))
}

/// Run the real-device suite and compare its QoR with the baseline file, or
/// rewrite those rows when `update_baseline`.
fn run_real_bench(
    root: &Path,
    compare_nextpnr: bool,
    update_baseline: bool,
) -> Result<(), Box<dyn std::error::Error>> {
    // Require both families, so a missing DB fails the bench instead of
    // skipping that family.
    let ice40_chipdb = find_ice40_chipdb("5k", "SILOOM_ICE40_CHIPDB").ok_or(
        "iCE40 chipdb-5k.txt not found (set SILOOM_ICE40_CHIPDB or ICESTORM_INSTALL_PREFIX)",
    )?;
    let gowin_db = find_apycula_db("GW1N-9C", "SILOOM_GOWIN_DB")
        .ok_or("Gowin GW1N-9C.msgpack.xz not found (set SILOOM_GOWIN_DB or APYCULA_DIR)")?;
    let tmp_dir = std::env::temp_dir().join(format!("siloom_bench_real_{}", std::process::id()));
    fs::create_dir_all(&tmp_dir)?;
    // PicoRV32 attosoc (about 2,000 cells with block RAM), synthesized by
    // Yosys, when the sources and Yosys are there.
    let attosoc = find_attosoc_dir().filter(|_| tool_in_path("yosys"));
    let bench = |path: &str| root.join("benchmarks").join(path);

    let mut rows = Ice40Bench {
        chipdb: &ice40_chipdb,
        package: "sg48",
        speed: Ice40SpeedGrade::Up5k,
        tool_device: "up5k",
        tmp_dir: &tmp_dir,
        compare_nextpnr,
    }
    .run(&[
        Case {
            name: "inv_and",
            source: Source::Yosys(bench("ice40_smoke/inv_and.json")),
            pins: bench("ice40_smoke/mch2022.pcf"),
            sdc: None,
        },
        Case {
            name: "counter12_sv",
            source: Source::Sv(bench("ice40_smoke/counter12.v")),
            pins: bench("ice40_smoke/counter12.pcf"),
            sdc: Some(bench("ice40_smoke/counter12.sdc")),
        },
    ])?;
    if let Some(att_dir) = &attosoc
        && let Some(chipdb) = find_ice40_chipdb("8k", "SILOOM_ICE40_CHIPDB_8K")
    {
        let json = synth_attosoc(att_dir, &tmp_dir.join("attosoc_ice40"), "synth_ice40")?;
        let bench = Ice40Bench {
            chipdb: &chipdb,
            package: "ct256",
            speed: Ice40SpeedGrade::Hx,
            tool_device: "hx8k",
            tmp_dir: &tmp_dir,
            compare_nextpnr,
        };
        rows.extend(bench.run(&[Case {
            name: "picorv32_attosoc",
            source: Source::Yosys(json),
            pins: att_dir.join("attosoc.pcf"),
            sdc: None,
        }])?);
    }

    let mut gowin = vec![
        Case {
            name: "inv_and",
            source: Source::Sv(bench("gowin_smoke/inv_and.v")),
            pins: bench("gowin_smoke/tangnano9k.cst"),
            sdc: None,
        },
        Case {
            name: "tangnano9k_selftest",
            source: Source::Sv(bench("hw_selftest/tangnano9k_selftest.sv")),
            pins: bench("hw_selftest/tangnano9k_selftest.cst"),
            sdc: Some(bench("hw_selftest/tangnano9k_selftest.sdc")),
        },
    ];
    if let Some(att_dir) = &attosoc {
        let json = synth_attosoc(att_dir, &tmp_dir.join("attosoc_gowin"), "synth_gowin")?;
        gowin.push(Case {
            name: "picorv32_attosoc",
            source: Source::Yosys(json),
            pins: bench("gowin_attosoc/tangnano9k.cst"),
            sdc: Some(bench("gowin_attosoc/attosoc.sdc")),
        });
    }
    rows.extend(run_gowin_cases(&gowin_db, &gowin, compare_nextpnr)?);

    let _ = fs::remove_dir_all(&tmp_dir);

    println!("{}", serde_json::to_string_pretty(&rows)?);
    if compare_nextpnr {
        print_scorecard(&rows);
    }
    for r in &rows {
        assert!(
            r.archcheck_ok,
            "archcheck failed on {} {}",
            r.target, r.design
        );
        if !r.meets_verification_floor() {
            return Err(format!(
                "verification failed on {} {}: {:?}",
                r.target, r.design, r.verification.outcome
            )
            .into());
        }
    }
    let measured: Vec<QorRow> = rows
        .iter()
        .map(|r| r.qor(EXTERNALLY_SYNTHESIZED.contains(&(r.target, r.design.as_str()))))
        .collect();
    qor::gate(
        root,
        &measured,
        &qor::Gate {
            suite: "real",
            update: update_baseline,
            // Designs are skipped when a database or tool is missing, unless
            // the environment says they must all be there (as in CI).
            complete: require_real_db(),
            update_command: "cargo xtask bench --real --update-baseline",
        },
    )
}

/// Fail the real-device bench if refinement caught (and discarded) a router,
/// placer, or STA bug, even though the final result is legal.
fn ensure_no_internal_errors(
    outcome: &siloom_flow::PnrOutcome,
) -> Result<(), Box<dyn std::error::Error>> {
    if outcome.internal_errors.is_empty() {
        return Ok(());
    }
    Err(format!(
        "refinement caught internal errors: {:?}",
        outcome.internal_errors
    )
    .into())
}
