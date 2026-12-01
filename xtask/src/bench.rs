//! Synthetic stress and real-architecture QoR & determinism benchmark harness.
//!
//! Invoked via:
//! - `cargo xtask bench [--fast]` — synthetic stress grids with `archcheck`,
//!   1T vs 4T bit-exact determinism, and incremental-vs-full STA oracles.
//! - `cargo xtask bench --real [--compare-nextpnr]` — real iCE40 UP5K and
//!   Gowin GW1N-9C end-to-end QoR & stage-timing suite.

use serde::Serialize;
use siloom_arch_gowin::{
    GowinArch, GowinCst, GowinDevice, GowinEmitter, GowinPacker, gowin_primitive_stub_list,
    gowin_tech_library, promote_global_clocks,
};
use siloom_arch_ice40::{
    Ice40Arch, Ice40Device, Ice40Emitter, Ice40Packer, Ice40Pcf, Ice40SpeedGrade,
    ice40_tech_library,
};
use siloom_flow::{Effort, OptFlags, place_route_and_refine, total_pips};
use siloom_frontend::{FrontendOptions, TargetCapabilities, elaborate_sv_args};
use siloom_ir::{Netlist, PortDir};
use siloom_pack::{BitstreamEmitter, MockPacker, Packer};
use siloom_physdb::{BelId, ChipDb, DeviceView, MockArch, PlacedRouted, archcheck};
use siloom_place::{AnalyticalPlacer, BaselinePlacer, Placer};
use siloom_route::RouterCtx;
use siloom_sta::{SdcConstraints, StaEngine, TimingEngine};
use siloom_verify::{Ice40BitDb, verify_ice40_asc};
use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;
use std::time::Instant;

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
    verify_ok: Option<bool>,
    db_ms: u128,
    frontend_opt_ms: u128,
    pack_ms: u128,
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
    let mut router_1t = RouterCtx::new(db, 1);
    router_1t.route_with_sink_criticality(
        db,
        &arch,
        &packed,
        &mut pr_1t,
        &Default::default(),
        &Default::default(),
        ROUTE_ITERS,
        true,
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
    let mut router_4t = RouterCtx::new(db, 4);
    router_4t.route_with_sink_criticality(
        db,
        &arch,
        &packed,
        &mut pr_4t,
        &Default::default(),
        &Default::default(),
        ROUTE_ITERS,
        true,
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
        total_pips: total_pips(&pr_1t),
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

pub fn run_synthetic_bench(fast: bool) -> Result<(), Box<dyn std::error::Error>> {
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
    Ok(())
}

fn find_ice40_chipdb(code: &str, env_var: &str) -> Option<PathBuf> {
    if let Ok(p) = std::env::var(env_var) {
        let pb = PathBuf::from(p);
        if pb.is_file() {
            return Some(pb);
        }
    }
    let file = format!("chipdb-{code}.txt");
    if let Ok(prefix) = std::env::var("ICESTORM_INSTALL_PREFIX") {
        let base = PathBuf::from(prefix);
        for rel in ["share/icebox", "share/fpga-icestorm/chipdb"] {
            let pb = base.join(rel).join(&file);
            if pb.is_file() {
                return Some(pb);
            }
        }
    }
    for dir in ["/usr/share/icebox", "/usr/share/fpga-icestorm/chipdb"] {
        let pb = PathBuf::from(dir).join(&file);
        if pb.is_file() {
            return Some(pb);
        }
    }
    None
}

fn find_attosoc_dir(root: &Path) -> Option<PathBuf> {
    if let Ok(p) = std::env::var("SILOOM_ATTOSOC_DIR") {
        let pb = PathBuf::from(p);
        if pb.join("attosoc.v").is_file() {
            return Some(pb);
        }
    }
    for candidate in [
        root.parent()
            .map(|p| p.join("nextpnr/ice40/smoketest/attosoc")),
        root.parent()
            .and_then(Path::parent)
            .and_then(Path::parent)
            .map(|p| p.join("nextpnr/ice40/smoketest/attosoc")),
    ] {
        if let Some(dir) = candidate
            && dir.join("attosoc.v").is_file()
        {
            return Some(dir);
        }
    }
    None
}

fn tool_in_path(name: &str) -> bool {
    Command::new("which")
        .arg(name)
        .output()
        .map(|o| o.status.success())
        .unwrap_or(false)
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

fn find_gowin_db_9c() -> Option<PathBuf> {
    if let Ok(p) = std::env::var("SILOOM_GOWIN_DB") {
        let pb = PathBuf::from(p);
        if pb.is_file() {
            return Some(pb);
        }
    }
    if let Ok(dir) = std::env::var("APYCULA_DIR") {
        let pb = PathBuf::from(dir).join("GW1N-9C.msgpack.xz");
        if pb.is_file() {
            return Some(pb);
        }
    }
    if let Ok(out) = Command::new("python3")
        .args([
            "-c",
            "import apycula, os; print(os.path.dirname(apycula.__file__))",
        ])
        .output()
        && out.status.success()
    {
        let dir = String::from_utf8_lossy(&out.stdout).trim().to_owned();
        let pb = PathBuf::from(dir).join("GW1N-9C.msgpack.xz");
        if pb.is_file() {
            return Some(pb);
        }
    }
    None
}

fn count_cells_by(nl: &Netlist, pred: impl Fn(&str) -> bool) -> usize {
    nl.cells
        .iter()
        .filter(|c| pred(nl.interner.resolve(c.kind)))
        .count()
}

pub fn run_real_bench(
    root: &Path,
    compare_nextpnr: bool,
) -> Result<(), Box<dyn std::error::Error>> {
    let mut rows = Vec::new();
    let tmp_dir = std::env::temp_dir().join(format!("siloom_bench_real_{}", std::process::id()));
    let _ = fs::create_dir_all(&tmp_dir);

    // 1. iCE40 UP5K real-DB benchmarks (`inv_and`, `counter12_sv`, and optional `counter12_yosys`).
    if let Some(chipdb_path) = find_ice40_chipdb("5k", "SILOOM_ICE40_CHIPDB") {
        let t_db = Instant::now();
        let chipdb_txt = fs::read_to_string(&chipdb_path)?;
        let device = Ice40Device::from_icestorm_chipdb(&chipdb_txt, "sg48")?;
        let db_ms = t_db.elapsed().as_millis();
        let bit_db = Ice40BitDb::parse(&chipdb_txt)?;
        let arch = Ice40Arch::for_device(&device);
        let lib = ice40_tech_library();
        let smoke_dir = root.join("benchmarks/ice40_smoke");

        // 1a. inv_and (Yosys JSON)
        {
            let json_path = smoke_dir.join("inv_and.json");
            let pcf_path = smoke_dir.join("mch2022.pcf");
            let t_all = Instant::now();
            let t_fe = Instant::now();
            let nl = Netlist::from_yosys_json(&fs::read_to_string(&json_path)?, None)?;
            let pcf_txt = fs::read_to_string(&pcf_path)?;
            let pcf = Ice40Pcf::parse(&pcf_txt)?;
            let frontend_opt_ms = t_fe.elapsed().as_millis();

            let t_pack = Instant::now();
            let packed = Ice40Packer {
                device: &device,
                pcf: &pcf,
            }
            .pack(&nl, &device)?;
            let pack_ms = t_pack.elapsed().as_millis();

            let outcome = place_route_and_refine(
                &device,
                &arch,
                packed,
                lib.clone(),
                &SdcConstraints::default(),
                Effort::Default,
                4,
            )?;
            let archcheck_ok = archcheck(&device, &arch, &outcome.packed, &outcome.pr).is_ok();
            let t_emit = Instant::now();
            let asc = Ice40Emitter { device: &device }.emit_config(
                &device,
                &outcome.packed,
                &outcome.pr,
            )?;
            let emit_ms = t_emit.elapsed().as_millis();
            let pnr_ms = pack_ms
                + outcome.timings.place_ms
                + outcome.timings.route_ms
                + outcome.timings.sta_ms
                + outcome.timings.refine_ms
                + emit_ms;
            let verify_ok =
                verify_ice40_asc(&nl, &asc, &bit_db, &pcf_txt, "sg48", None).is_fully_verified();
            let asc_path = tmp_dir.join("inv_and.asc");
            fs::write(&asc_path, &asc)?;
            let siloom_icetime_mhz = run_icetime_mhz("up5k", &asc_path);
            let total_ms = db_ms + t_all.elapsed().as_millis();
            let npnr = if compare_nextpnr {
                run_nextpnr_ice40_cmp("--up5k", "up5k", "sg48", &json_path, &pcf_path)
            } else {
                None
            };

            rows.push(RealBenchRow {
                target: "ice40",
                design: "inv_and".into(),
                part: device.meta.part.clone(),
                cells: outcome.packed.netlist.cells.len(),
                luts: count_cells_by(&outcome.packed.netlist, |k| {
                    k == "SB_LUT4" || k == "ICESTORM_LC"
                }),
                dffs: count_cells_by(&outcome.packed.netlist, |k| k.starts_with("SB_DFF")),
                nets: outcome.packed.netlist.nets.len(),
                hpwl: outcome.hpwl,
                total_pips: total_pips(&outcome.pr),
                wns_ps: outcome.report.wns_ps,
                fmax_mhz: outcome.report.fmax_mhz,
                archcheck_ok,
                verify_ok: Some(verify_ok),
                db_ms,
                frontend_opt_ms,
                pack_ms,
                place_ms: outcome.timings.place_ms,
                route_ms: outcome.timings.route_ms,
                sta_ms: outcome.timings.sta_ms,
                refine_ms: outcome.timings.refine_ms,
                emit_ms,
                pnr_ms,
                total_ms,
                siloom_icetime_mhz,
                nextpnr_ms: npnr.as_ref().map(|c| c.wall_ms),
                nextpnr_fmax_mhz: npnr.as_ref().and_then(|c| c.fmax_mhz),
                nextpnr_icetime_mhz: npnr.as_ref().and_then(|c| c.icetime_mhz),
            });
        }

        // 1b. counter12 (pure-Rust --sv frontend + Full ASC verification)
        {
            let sv_path = smoke_dir.join("counter12.v");
            let pcf_path = smoke_dir.join("counter12.pcf");
            let sdc_path = smoke_dir.join("counter12.sdc");
            let t_all = Instant::now();
            let t_fe = Instant::now();
            let fe_opts = FrontendOptions {
                lib: lib.clone(),
                target: TargetCapabilities {
                    alu_carry_chains: true,
                    ..TargetCapabilities::default()
                },
                single_unit: true,
                ..FrontendOptions::default()
            };
            let raw_nl = elaborate_sv_args(&[sv_path.to_string_lossy().into_owned()], &fe_opts)?;
            let nl = OptFlags {
                enabled: true,
                verify: false,
                phys_remap: false,
            }
            .optimize(raw_nl, &lib)?
            .netlist;
            let frontend_opt_ms = t_fe.elapsed().as_millis();
            let pcf_txt = fs::read_to_string(&pcf_path)?;
            let pcf = Ice40Pcf::parse(&pcf_txt)?;
            let sdc = SdcConstraints::parse_subset(&fs::read_to_string(&sdc_path)?)?;

            let t_pack = Instant::now();
            let packed = Ice40Packer {
                device: &device,
                pcf: &pcf,
            }
            .pack(&nl, &device)?;
            let pack_ms = t_pack.elapsed().as_millis();

            let outcome = place_route_and_refine(
                &device,
                &arch,
                packed,
                lib.clone(),
                &sdc,
                Effort::Default,
                4,
            )?;
            let archcheck_ok = archcheck(&device, &arch, &outcome.packed, &outcome.pr).is_ok();
            let t_emit = Instant::now();
            let asc = Ice40Emitter { device: &device }.emit_config(
                &device,
                &outcome.packed,
                &outcome.pr,
            )?;
            let emit_ms = t_emit.elapsed().as_millis();
            let pnr_ms = pack_ms
                + outcome.timings.place_ms
                + outcome.timings.route_ms
                + outcome.timings.sta_ms
                + outcome.timings.refine_ms
                + emit_ms;
            let verify_ok =
                verify_ice40_asc(&nl, &asc, &bit_db, &pcf_txt, "sg48", None).is_fully_verified();
            let asc_path = tmp_dir.join("counter12_sv.asc");
            fs::write(&asc_path, &asc)?;
            let siloom_icetime_mhz = run_icetime_mhz("up5k", &asc_path);
            let total_ms = db_ms + t_all.elapsed().as_millis();

            // Optional nextpnr comparison via Yosys synth_ice40.
            let npnr = if compare_nextpnr && tool_in_path("yosys") {
                let c12_json = tmp_dir.join("counter12_cmp.json");
                let ok = Command::new("yosys")
                    .args([
                        "-q",
                        "-p",
                        &format!("synth_ice40 -json {}", c12_json.display()),
                        &sv_path.to_string_lossy(),
                    ])
                    .output()
                    .map(|o| o.status.success())
                    .unwrap_or(false);
                if ok {
                    run_nextpnr_ice40_cmp("--up5k", "up5k", "sg48", &c12_json, &pcf_path)
                } else {
                    None
                }
            } else {
                None
            };

            rows.push(RealBenchRow {
                target: "ice40",
                design: "counter12_sv".into(),
                part: device.meta.part.clone(),
                cells: outcome.packed.netlist.cells.len(),
                luts: count_cells_by(&outcome.packed.netlist, |k| k == "ICESTORM_LC"),
                dffs: count_cells_by(&outcome.packed.netlist, |k| k == "ICESTORM_LC"),
                nets: outcome.packed.netlist.nets.len(),
                hpwl: outcome.hpwl,
                total_pips: total_pips(&outcome.pr),
                wns_ps: outcome.report.wns_ps,
                fmax_mhz: outcome.report.fmax_mhz,
                archcheck_ok,
                verify_ok: Some(verify_ok),
                db_ms,
                frontend_opt_ms,
                pack_ms,
                place_ms: outcome.timings.place_ms,
                route_ms: outcome.timings.route_ms,
                sta_ms: outcome.timings.sta_ms,
                refine_ms: outcome.timings.refine_ms,
                emit_ms,
                pnr_ms,
                total_ms,
                siloom_icetime_mhz,
                nextpnr_ms: npnr.as_ref().map(|c| c.wall_ms),
                nextpnr_fmax_mhz: npnr.as_ref().and_then(|c| c.fmax_mhz),
                nextpnr_icetime_mhz: npnr.as_ref().and_then(|c| c.icetime_mhz),
            });
        }
    } else {
        eprintln!("xtask bench --real: skipping iCE40 UP5K (chipdb-5k.txt not found)");
    }

    // 1c. iCE40 HX8K PicoRV32 attosoc (~1726 cells, 4 BRAMs) when chipdb-8k + attosoc + yosys exist.
    if let (Some(chipdb_8k), Some(att_dir)) = (
        find_ice40_chipdb("8k", "SILOOM_ICE40_CHIPDB_8K"),
        find_attosoc_dir(root),
    ) && tool_in_path("yosys")
    {
        let att_tmp = tmp_dir.join("attosoc");
        let _ = fs::create_dir_all(&att_tmp);
        fs::copy(att_dir.join("firmware.hex"), att_tmp.join("firmware.hex"))?;
        let yosys_ok = Command::new("yosys")
            .current_dir(&att_tmp)
            .args([
                "-q",
                "-p",
                "synth_ice40 -json attosoc.json -top attosoc",
                &att_dir.join("attosoc.v").to_string_lossy(),
                &att_dir.join("picorv32.v").to_string_lossy(),
            ])
            .output()
            .map(|o| o.status.success())
            .unwrap_or(false);
        if yosys_ok {
            let t_db = Instant::now();
            let chipdb_txt = fs::read_to_string(&chipdb_8k)?;
            let device = Ice40Device::from_icestorm_chipdb_with_speed(
                &chipdb_txt,
                "ct256",
                Ice40SpeedGrade::Hx,
            )?;
            let db_ms = t_db.elapsed().as_millis();
            let arch = Ice40Arch::for_device(&device);
            let lib = ice40_tech_library();

            let json_path = att_tmp.join("attosoc.json");
            let pcf_path = att_dir.join("attosoc.pcf");
            let t_all = Instant::now();
            let t_fe = Instant::now();
            let nl = Netlist::from_yosys_json(&fs::read_to_string(&json_path)?, None)?;
            let pcf = Ice40Pcf::parse(&fs::read_to_string(&pcf_path)?)?;
            let frontend_opt_ms = t_fe.elapsed().as_millis();

            let t_pack = Instant::now();
            let packed = Ice40Packer {
                device: &device,
                pcf: &pcf,
            }
            .pack(&nl, &device)?;
            let pack_ms = t_pack.elapsed().as_millis();

            let outcome = place_route_and_refine(
                &device,
                &arch,
                packed,
                lib,
                &SdcConstraints::default(),
                Effort::Default,
                4,
            )?;
            let archcheck_ok = archcheck(&device, &arch, &outcome.packed, &outcome.pr).is_ok();
            let t_emit = Instant::now();
            let asc = Ice40Emitter { device: &device }.emit_config(
                &device,
                &outcome.packed,
                &outcome.pr,
            )?;
            let emit_ms = t_emit.elapsed().as_millis();
            let pnr_ms = pack_ms
                + outcome.timings.place_ms
                + outcome.timings.route_ms
                + outcome.timings.sta_ms
                + outcome.timings.refine_ms
                + emit_ms;
            let asc_path = att_tmp.join("attosoc.asc");
            fs::write(&asc_path, &asc)?;
            let siloom_icetime_mhz = run_icetime_mhz("hx8k", &asc_path);
            let total_ms = db_ms + t_all.elapsed().as_millis();
            let npnr = if compare_nextpnr {
                run_nextpnr_ice40_cmp("--hx8k", "hx8k", "ct256", &json_path, &pcf_path)
            } else {
                None
            };

            rows.push(RealBenchRow {
                target: "ice40",
                design: "picorv32_attosoc".into(),
                part: device.meta.part.clone(),
                cells: outcome.packed.netlist.cells.len(),
                luts: count_cells_by(&outcome.packed.netlist, |k| k == "ICESTORM_LC"),
                dffs: count_cells_by(&outcome.packed.netlist, |k| k == "ICESTORM_LC"),
                nets: outcome.packed.netlist.nets.len(),
                hpwl: outcome.hpwl,
                total_pips: total_pips(&outcome.pr),
                wns_ps: outcome.report.wns_ps,
                fmax_mhz: outcome.report.fmax_mhz,
                archcheck_ok,
                verify_ok: None,
                db_ms,
                frontend_opt_ms,
                pack_ms,
                place_ms: outcome.timings.place_ms,
                route_ms: outcome.timings.route_ms,
                sta_ms: outcome.timings.sta_ms,
                refine_ms: outcome.timings.refine_ms,
                emit_ms,
                pnr_ms,
                total_ms,
                siloom_icetime_mhz,
                nextpnr_ms: npnr.as_ref().map(|c| c.wall_ms),
                nextpnr_fmax_mhz: npnr.as_ref().and_then(|c| c.fmax_mhz),
                nextpnr_icetime_mhz: npnr.as_ref().and_then(|c| c.icetime_mhz),
            });
        }
    }

    // 2. Gowin GW1N-9C real-DB benchmarks
    if let Some(db_path) = find_gowin_db_9c() {
        let t_db = Instant::now();
        let raw = fs::read(&db_path)?;
        let device =
            GowinDevice::from_apycula_msgpack_xz(&raw, "GW1N-9C", "GW1NR-LV9QN88PC6/I5", None)?;
        let db_ms = t_db.elapsed().as_millis();
        let arch = GowinArch::from_device(&device);
        let lib = gowin_tech_library();
        let view: &dyn DeviceView = &device;
        let count_bel = |kind: &str| {
            (0..view.num_bels())
                .filter(|&i| view.bel_kind(BelId(i as u32)) == Some(kind))
                .count()
        };
        let fe_opts = FrontendOptions {
            lib: lib.clone(),
            io_buffers: Some(("IBUF".into(), "OBUF".into())),
            iobuf_kind: Some("IOBUF".into()),
            blast_memories_up_to: 256,
            target: TargetCapabilities {
                max_dsp_mult9x9: count_bel("MULT9X9"),
                max_dsp_mult18x18: count_bel("MULT18X18"),
                infer_ram16: count_bel("RAM16SDP4") > 0,
                ..TargetCapabilities::all()
            },
            black_box_stubs: gowin_primitive_stub_list()
                .iter()
                .map(|&(n, s)| (n.to_owned(), s.to_owned()))
                .collect(),
            single_unit: true,
            ..FrontendOptions::default()
        };

        let cases: [(&str, PathBuf, PathBuf, Option<PathBuf>); 2] = [
            (
                "inv_and",
                root.join("benchmarks/gowin_smoke/inv_and.v"),
                root.join("benchmarks/gowin_smoke/tangnano9k.cst"),
                None,
            ),
            (
                "tangnano9k_selftest",
                root.join("benchmarks/hw_selftest/tangnano9k_selftest.sv"),
                root.join("benchmarks/hw_selftest/tangnano9k_selftest.cst"),
                Some(root.join("benchmarks/hw_selftest/tangnano9k_selftest.sdc")),
            ),
        ];

        for (name, sv_path, cst_path, sdc_path) in cases {
            let t_all = Instant::now();
            let t_fe = Instant::now();
            let raw_nl = elaborate_sv_args(&[sv_path.to_string_lossy().into_owned()], &fe_opts)?;
            let mut nl = OptFlags {
                enabled: true,
                verify: false,
                phys_remap: false,
            }
            .optimize(raw_nl, &lib)?
            .netlist;
            promote_global_clocks(&device, &mut nl)?;
            let frontend_opt_ms = t_fe.elapsed().as_millis();

            let cst = GowinCst::parse(&fs::read_to_string(&cst_path)?)?;
            let sdc = match &sdc_path {
                Some(p) => SdcConstraints::parse_subset(&fs::read_to_string(p)?)?,
                None => SdcConstraints::default(),
            };

            let t_pack = Instant::now();
            let packed = GowinPacker {
                device: &device,
                cst: &cst,
            }
            .pack(&nl, &device)?;
            let pack_ms = t_pack.elapsed().as_millis();

            let outcome = place_route_and_refine(
                &device,
                &arch,
                packed,
                lib.clone(),
                &sdc,
                Effort::Default,
                4,
            )?;
            let archcheck_ok = archcheck(&device, &arch, &outcome.packed, &outcome.pr).is_ok();
            let t_emit = Instant::now();
            let _pnr_json = GowinEmitter { device: &device }.emit_config(
                &device,
                &outcome.packed,
                &outcome.pr,
            )?;
            let emit_ms = t_emit.elapsed().as_millis();
            let pnr_ms = pack_ms
                + outcome.timings.place_ms
                + outcome.timings.route_ms
                + outcome.timings.sta_ms
                + outcome.timings.refine_ms
                + emit_ms;
            let total_ms = db_ms + t_all.elapsed().as_millis();
            let npnr = if compare_nextpnr && name == "tangnano9k_selftest" {
                run_nextpnr_himbaechel_gowin_cmp(&sv_path, &cst_path, sdc_path.as_deref())
            } else {
                None
            };

            rows.push(RealBenchRow {
                target: "gowin",
                design: name.into(),
                part: device.meta().part.clone(),
                cells: outcome.packed.netlist.cells.len(),
                luts: count_cells_by(&outcome.packed.netlist, |k| k.starts_with("LUT")),
                dffs: count_cells_by(&outcome.packed.netlist, |k| k.starts_with("DFF")),
                nets: outcome.packed.netlist.nets.len(),
                hpwl: outcome.hpwl,
                total_pips: total_pips(&outcome.pr),
                wns_ps: outcome.report.wns_ps,
                fmax_mhz: outcome.report.fmax_mhz,
                archcheck_ok,
                verify_ok: None,
                db_ms,
                frontend_opt_ms,
                pack_ms,
                place_ms: outcome.timings.place_ms,
                route_ms: outcome.timings.route_ms,
                sta_ms: outcome.timings.sta_ms,
                refine_ms: outcome.timings.refine_ms,
                emit_ms,
                pnr_ms,
                total_ms,
                siloom_icetime_mhz: None,
                nextpnr_ms: npnr.as_ref().map(|c| c.wall_ms),
                nextpnr_fmax_mhz: npnr.as_ref().and_then(|c| c.fmax_mhz),
                nextpnr_icetime_mhz: None,
            });
        }
    } else {
        eprintln!("xtask bench --real: skipping Gowin (GW1N-9C.msgpack.xz not found)");
    }

    let _ = fs::remove_dir_all(&tmp_dir);

    if rows.is_empty() {
        return Err("no real device databases found for `cargo xtask bench --real`".into());
    }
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
        if let Some(ok) = r.verify_ok {
            assert!(ok, "verification failed on {} {}", r.target, r.design);
        }
    }
    Ok(())
}
