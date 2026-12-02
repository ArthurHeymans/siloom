#![allow(clippy::print_stdout, clippy::print_stderr)]

mod commands;

use clap::{Args, Parser, Subcommand, ValueEnum};
use siloom_arch_gowin::{
    GowinArch, GowinArchivedDevice, GowinCst, GowinDb, GowinDevice, GowinEmitter,
    GowinNamesArchive, GowinPacker, LoadedGowinNames, gowin_tech_library,
};
use siloom_arch_ice40::{
    Ice40Arch, Ice40Device, Ice40Emitter, Ice40Packer, Ice40Pcf, Ice40SpeedGrade,
    ice40_primitive_stub_list, ice40_tech_library,
};
use siloom_archive::{ChipArchive, LoadedArchive, fnv1a_bytes};
use siloom_flow::{
    Effort, FlowResult, OptFlags, OptOutcome, maybe_phys_remap, place_route_and_refine, total_pips,
};
use siloom_ir::{Netlist, PortDir};
use siloom_pack::{BitstreamEmitter, MockPacker, Packer};
use siloom_physdb::{ChipDb, DeviceView, MockArch, archcheck};
use siloom_place::{BaselinePlacer, Placer};
use siloom_route::{PathFinderRouter, Router};
use siloom_sta::{SdcConstraints, StaEngine, TimingEngine};
use siloom_verify::{GowinWireResolver, Ice40BitDb, verify_gowin_pnr_json, verify_ice40_asc};
use std::fs;
use std::path::Path;
use std::sync::Arc;
use std::time::Instant;

#[derive(Debug, Parser)]
#[command(
    name = "siloom",
    about = "Pure-Rust FPGA synthesis, placement, routing, STA, and verification"
)]
struct Cli {
    #[command(subcommand)]
    command: Option<Command>,
}

#[derive(Debug, Subcommand)]
enum Command {
    /// Run a small synthetic mock-grid smoke flow.
    Mock,
    /// Synthesize (optional `--sv`), place, route, and emit `.asc` for Lattice iCE40.
    Ice40(Ice40Args),
    /// Synthesize (optional `--sv`), place, route, and emit PNR JSON for Gowin.
    Gowin(GowinArgs),
    /// Run board-aware electrical & PCB preflight checks on `.cst` or `.pcf` constraints.
    Preflight(commands::PreflightArgs),
    /// Independently decode emitted `.asc` or Gowin PNR JSON and prove functional equivalence.
    Verify(commands::VerifyArgs),
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, ValueEnum)]
pub(crate) enum EffortArg {
    Fast,
    #[default]
    Default,
    High,
}

impl From<EffortArg> for Effort {
    fn from(value: EffortArg) -> Self {
        match value {
            EffortArg::Fast => Effort::Fast,
            EffortArg::Default => Effort::Default,
            EffortArg::High => Effort::High,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, ValueEnum)]
enum Ice40SpeedArg {
    Hx,
    Lp,
    Up5k,
}

impl From<Ice40SpeedArg> for Ice40SpeedGrade {
    fn from(value: Ice40SpeedArg) -> Self {
        match value {
            Ice40SpeedArg::Hx => Ice40SpeedGrade::Hx,
            Ice40SpeedArg::Lp => Ice40SpeedGrade::Lp,
            Ice40SpeedArg::Up5k => Ice40SpeedGrade::Up5k,
        }
    }
}

#[derive(Debug, Args)]
pub(crate) struct CommonOptArgs {
    /// Enable AIG LUT optimization before packing.
    #[arg(long)]
    pub(crate) opt: bool,
    /// Enable AIG LUT optimization and formally verify equivalence.
    #[arg(long)]
    pub(crate) verify_opt: bool,
    /// Run post-PnR critical-cone physical LUT remapping.
    #[arg(long)]
    pub(crate) phys_remap: bool,
    /// PnR optimization effort preset.
    #[arg(long, value_enum, default_value_t = EffortArg::Default)]
    pub(crate) effort: EffortArg,
    /// Number of router worker threads.
    #[arg(long, default_value_t = 4)]
    pub(crate) threads: usize,
}

pub(crate) fn log_opt_outcome(opt: &OptFlags, out: &OptOutcome) {
    if opt.enabled {
        if out.verified {
            println!("siloom: LUT optimization equivalence verified");
        }
        println!("siloom: LUT count {} → {}", out.before_luts, out.after_luts);
    }
}

pub(crate) fn print_diagnostics(diagnostics: &[String]) {
    for msg in diagnostics {
        eprintln!("siloom: {msg}");
    }
}

impl CommonOptArgs {
    pub(crate) fn opt_flags(&self) -> OptFlags {
        OptFlags {
            enabled: self.opt || self.verify_opt,
            verify: self.verify_opt,
            phys_remap: self.phys_remap,
        }
    }
}

#[derive(Debug, Args)]
struct Ice40Args {
    /// Path to IceStorm text chipdb (`chipdb-*.txt`).
    #[arg(long)]
    chipdb: String,
    /// Path to Yosys JSON netlist (mutually exclusive with `--sv` / `-f` / `-F`).
    #[arg(long)]
    json: Option<String>,
    /// SystemVerilog / Verilog source file(s) (pure-Rust `svlang` frontend).
    #[arg(long = "sv", alias = "verilog")]
    sv: Vec<String>,
    /// SystemVerilog filelist (`-f`, repeatable).
    #[arg(short = 'f')]
    filelist: Vec<String>,
    /// SystemVerilog relative filelist (`-F`, repeatable).
    #[arg(short = 'F')]
    rel_filelist: Vec<String>,
    /// Explicit top-level module name for `--sv`.
    #[arg(long)]
    top: Option<String>,
    /// Path to `.pcf` pin constraint file.
    #[arg(long)]
    pcf: String,
    /// Optional path to `.sdc` timing constraint file.
    #[arg(long)]
    sdc: Option<String>,
    /// Output `.asc` file path.
    #[arg(long)]
    asc: String,
    /// Optional `.slmar` binary chip archive cache path.
    #[arg(long)]
    archive: Option<String>,
    /// Package name (default: `sg48`).
    #[arg(long, default_value = "sg48")]
    package: String,
    /// Optional speed grade override (`hx`, `lp`, `up5k`).
    #[arg(long, value_enum)]
    speed: Option<Ice40SpeedArg>,
    /// Optional board profile (`mch2022` or `.toml` path) for electrical preflight checks.
    #[arg(long)]
    board: Option<String>,
    /// Print the N worst setup/hold timing paths with HDL provenance (0 = off).
    #[arg(long, default_value_t = 0)]
    report_timing: usize,
    /// Optional path to write a self-contained HTML floorplan/timing report.
    #[arg(long)]
    html_report: Option<String>,
    /// Run independent post-emit functional equivalence verification on the emitted `.asc`.
    #[arg(long)]
    verify: bool,
    #[command(flatten)]
    common: CommonOptArgs,
}

#[derive(Debug, Args)]
struct GowinArgs {
    /// Path to Gowin device DB (`.msgpack.xz` Apycula DB or `.gwdb`).
    #[arg(long)]
    db: String,
    /// Exact Gowin part number.
    #[arg(long, default_value = "GW1NR-LV9QN88PC6/I5")]
    part: String,
    /// Optional family code override (inferred from `.msgpack.xz` filename when omitted).
    #[arg(long)]
    family: Option<String>,
    /// Path to Yosys JSON netlist (mutually exclusive with `--sv` / `-f` / `-F`).
    #[arg(long)]
    json: Option<String>,
    /// SystemVerilog / Verilog source file(s) (pure-Rust `svlang` frontend).
    #[arg(long = "sv", alias = "verilog")]
    sv: Vec<String>,
    /// SystemVerilog filelist (`-f`, repeatable).
    #[arg(short = 'f')]
    filelist: Vec<String>,
    /// SystemVerilog relative filelist (`-F`, repeatable).
    #[arg(short = 'F')]
    rel_filelist: Vec<String>,
    /// Explicit top-level module name for `--sv`.
    #[arg(long)]
    top: Option<String>,
    /// Path to `.cst` pin constraint file.
    #[arg(long)]
    cst: String,
    /// Optional path to `.sdc` timing constraint file.
    #[arg(long)]
    sdc: Option<String>,
    /// Output `gowin_pack`-compatible PNR JSON path.
    #[arg(long)]
    pnr_json: String,
    /// Optional `.slmar` binary chip archive cache path.
    #[arg(long)]
    archive: Option<String>,
    /// Auto-promote high-fanout clock nets onto dedicated `BUFG` global spines.
    #[arg(long)]
    auto_bufg: bool,
    /// Release GW5A dual-purpose I2C pins as GPIO (`PINCFG.I2C`).
    #[arg(long)]
    i2c_as_gpio: bool,
    /// Release GW5A dual-purpose SSPI pins as GPIO (`PINCFG.SSPI`).
    #[arg(long)]
    sspi_as_gpio: bool,
    /// Route unpaired DFF `D` inputs via `SEL{i} -> XD{i}` instead of passthrough `LUT1`s.
    #[arg(long)]
    ff_d_from_sel: bool,
    /// Optional board profile (`tangnano9k` or `.toml` path) for electrical preflight checks.
    #[arg(long)]
    board: Option<String>,
    /// Print the N worst setup/hold timing paths with HDL provenance (0 = off).
    #[arg(long, default_value_t = 0)]
    report_timing: usize,
    /// Optional path to write a self-contained HTML floorplan/timing report.
    #[arg(long)]
    html_report: Option<String>,
    /// Run independent post-emit functional equivalence verification on the emitted PNR JSON.
    #[arg(long)]
    verify: bool,
    #[command(flatten)]
    common: CommonOptArgs,
}

fn build_demo_netlist() -> FlowResult<Netlist> {
    let mut nl = Netlist::new("demo_pipe");
    let n_in = nl.add_net("in_q");
    let n_mid = nl.add_net("lut_mid");
    let n_out = nl.add_net("lut_out");

    let dff_in = nl.add_cell("u_dff_in", "DFF");
    let lut0 = nl.add_cell("u_lut0", "LUT4");
    let lut1 = nl.add_cell("u_lut1", "LUT4");
    let dff_out = nl.add_cell("u_dff_out", "DFF");

    nl.connect(dff_in, "Q", PortDir::Output, n_in)?;
    nl.connect(lut0, "I0", PortDir::Input, n_in)?;
    nl.connect(lut0, "F", PortDir::Output, n_mid)?;
    nl.connect(lut1, "I0", PortDir::Input, n_mid)?;
    nl.connect(lut1, "F", PortDir::Output, n_out)?;
    nl.connect(dff_out, "D", PortDir::Input, n_out)?;
    Ok(nl)
}

fn run_mock() -> FlowResult<()> {
    let db = ChipDb::mock_grid(6, 6);
    let arch = MockArch;
    let raw = build_demo_netlist()?;
    let packed = MockPacker.pack(&raw, &db)?;
    let state = BaselinePlacer.place(&db, &arch, &packed, 1)?;
    let mut pr = state.to_placed_routed();
    PathFinderRouter::default().route(&db, &arch, &packed, &mut pr)?;
    archcheck(&db, &arch, &packed, &pr)?;

    let sdc = SdcConstraints::parse_subset("create_clock -period 10.0 clk")?;
    let mut sta = StaEngine::default();
    let report = sta.full_analyze(&db, &arch, &packed, &pr, &sdc)?;

    println!(
        "siloom mock flow OK: cells={} nets={} hpwl={} wns={}ps fmax={}MHz",
        packed.netlist.cells.len(),
        packed.netlist.nets.len(),
        state.hpwl(&db, &packed.netlist),
        report.wns_ps,
        report.fmax_mhz
    );
    Ok(())
}

/// Outcome of resolving `--archive <path>` against the source DB.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum ArchiveUse {
    TextOnly,
    Hit,
    Rebuilt,
}

impl std::fmt::Display for ArchiveUse {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            Self::TextOnly => "text",
            Self::Hit => "archive-hit",
            Self::Rebuilt => "archive-rebuilt",
        })
    }
}

pub(crate) fn load_chip_archive(path: &str, digest: u64) -> Result<LoadedArchive, String> {
    let loaded = LoadedArchive::from_file(path).map_err(|e| e.to_string())?;
    if loaded.upstream_digest() != digest {
        return Err(format!(
            "stale archive: upstream_digest {:016x} != DB digest {digest:016x}",
            loaded.upstream_digest()
        ));
    }
    Ok(loaded)
}

pub(crate) fn write_file_atomic(path: impl AsRef<Path>, bytes: &[u8]) -> std::io::Result<()> {
    use std::io::Write as _;
    use std::sync::atomic::{AtomicU64, Ordering};

    static COUNTER: AtomicU64 = AtomicU64::new(0);
    let path = path.as_ref();
    let parent = path
        .parent()
        .filter(|p| !p.as_os_str().is_empty())
        .unwrap_or_else(|| Path::new("."));
    let base_name = path
        .file_name()
        .and_then(|s| s.to_str())
        .unwrap_or("archive");
    let pid = std::process::id();

    let (tmp_path, mut file) = loop {
        let seq = COUNTER.fetch_add(1, Ordering::Relaxed);
        let candidate = parent.join(format!(".{base_name}.tmp.{pid}.{seq}"));
        match fs::OpenOptions::new()
            .write(true)
            .create_new(true)
            .open(&candidate)
        {
            Ok(f) => break (candidate, f),
            Err(e) if e.kind() == std::io::ErrorKind::AlreadyExists => continue,
            Err(e) => return Err(e),
        }
    };

    let res = file
        .write_all(bytes)
        .and_then(|()| file.flush())
        .and_then(|()| {
            drop(file);
            fs::rename(&tmp_path, path)
        });
    if res.is_err() {
        let _ = fs::remove_file(&tmp_path);
    }
    res
}

pub(crate) fn write_chip_archive(
    view: &dyn DeviceView,
    digest: u64,
    path: &str,
) -> FlowResult<LoadedArchive> {
    let bytes = ChipArchive::from_device_view(view, digest).to_bytes()?;
    write_file_atomic(path, &bytes)?;
    Ok(LoadedArchive::from_bytes(&bytes)?)
}

fn run_ice40(args: Ice40Args) -> FlowResult<()> {
    let opt = args.common.opt_flags();
    let mut sv_args: Vec<String> = Vec::new();
    for f in &args.filelist {
        sv_args.push("-f".to_owned());
        sv_args.push(f.clone());
    }
    for f in &args.rel_filelist {
        sv_args.push("-F".to_owned());
        sv_args.push(f.clone());
    }
    sv_args.extend(args.sv.iter().cloned());

    if args.json.is_some() && !sv_args.is_empty() {
        return Err("cannot combine --json with --sv/--verilog/-f/-F".into());
    }
    if args.json.is_none() && sv_args.is_empty() {
        return Err("missing --json <path> or --sv <path>".into());
    }
    if let Some(ref board) = args.board {
        commands::check_board_preflight(board, &args.pcf, false, false)?;
    }

    let t0 = Instant::now();
    let chipdb_raw = fs::read(&args.chipdb)?;
    let chipdb_txt = std::str::from_utf8(&chipdb_raw)?;
    let device = match args.speed {
        Some(sp) => {
            Ice40Device::from_icestorm_chipdb_with_speed(chipdb_txt, &args.package, sp.into())?
        }
        None => Ice40Device::from_icestorm_chipdb(chipdb_txt, &args.package)?,
    };
    let t_text = t0.elapsed();

    let t_arch = Instant::now();
    let (archive, archive_use) = match &args.archive {
        None => (None, ArchiveUse::TextOnly),
        Some(ap) => {
            let digest = fnv1a_bytes(&chipdb_raw);
            let loaded = load_chip_archive(ap, digest).and_then(|a| {
                if a.meta().package != device.meta.package || a.meta().part != device.meta.part {
                    Err(format!(
                        "archive is for {}/{} but {}/{} was requested",
                        a.meta().part,
                        a.meta().package,
                        device.meta.part,
                        device.meta.package
                    ))
                } else {
                    Ok(a)
                }
            });
            match loaded {
                Ok(a) => (Some(a), ArchiveUse::Hit),
                Err(reason) => {
                    eprintln!("siloom ice40: rebuilding archive `{ap}` ({reason})");
                    (
                        Some(write_chip_archive(&device, digest, ap)?),
                        ArchiveUse::Rebuilt,
                    )
                }
            }
        }
    };
    let t_arch = t_arch.elapsed();
    let view: &dyn DeviceView = match &archive {
        Some(a) => a,
        None => &device,
    };

    let lib = ice40_tech_library();
    let raw_nl = if let Some(ref jp) = args.json {
        Netlist::from_yosys_json(&fs::read_to_string(jp)?, None)?
    } else {
        let mut fe_opts = siloom_frontend::FrontendOptions {
            lib: lib.clone(),
            top: args.top.clone(),
            target: siloom_frontend::TargetCapabilities {
                alu_carry_chains: true,
                ..siloom_frontend::TargetCapabilities::default()
            },
            black_box_stubs: ice40_primitive_stub_list()
                .iter()
                .map(|&(n, s)| (n.to_owned(), s.to_owned()))
                .collect(),
            ..siloom_frontend::FrontendOptions::default()
        };
        fe_opts.single_unit = true;
        siloom_frontend::elaborate_sv_args(&sv_args, &fe_opts)?
    };
    let effective_opt = OptFlags {
        enabled: opt.enabled || args.json.is_none(),
        ..opt
    };
    let opt_out = effective_opt.optimize(raw_nl, &lib)?;
    log_opt_outcome(&effective_opt, &opt_out);
    let netlist = opt_out.netlist;
    let pcf_txt = fs::read_to_string(&args.pcf)?;
    let pcf = Ice40Pcf::parse(&pcf_txt)?;
    let sdc = match &args.sdc {
        Some(p) => SdcConstraints::parse_subset(&fs::read_to_string(p)?)?,
        None => SdcConstraints::default(),
    };

    let t_pnr = Instant::now();
    let arch = Ice40Arch::for_device(&device);
    let packer = Ice40Packer {
        device: &device,
        pcf: &pcf,
    };
    let packed_base = packer.pack(&netlist, view)?;
    let effort: Effort = args.common.effort.into();
    let mut outcome = place_route_and_refine(
        view,
        &arch,
        packed_base,
        lib.clone(),
        &sdc,
        effort,
        args.common.threads,
    )?;
    let phys_remap_accepted = maybe_phys_remap(
        view,
        &arch,
        &packer,
        &netlist,
        &lib,
        &sdc,
        &opt,
        effort,
        args.common.threads,
        &mut outcome,
    )?;
    print_diagnostics(&outcome.diagnostics);

    let emitter = Ice40Emitter { device: &device };
    let asc = emitter.emit_config(view, &outcome.packed, &outcome.pr)?;
    fs::write(&args.asc, &asc)?;
    let t_pnr = t_pnr.elapsed();
    let phys_remap_str = if opt.phys_remap {
        if phys_remap_accepted {
            " phys_remap=yes"
        } else {
            " phys_remap=no"
        }
    } else {
        ""
    };
    let derived_clocks_str = if outcome.report.derived_clocks.is_empty() {
        String::new()
    } else {
        format!(" derived_clocks={}", outcome.report.derived_clocks.len())
    };

    let clock_domains_str = if outcome.report.clock_domains.is_empty() {
        String::new()
    } else {
        let items: Vec<String> = outcome
            .report
            .clock_domains
            .iter()
            .map(|(name, d)| format!("{name}:{}MHz(wns={}ps)", d.fmax_mhz, d.wns_ps))
            .collect();
        format!(" clocks=[{}]", items.join(", "))
    };

    println!(
        "siloom ice40 OK: part={} pkg={} cells={} nets={} pips={} hpwl={} pin_swaps={} td_place={}{} wns={}ps whs={}ps fmax={}MHz reg_fmax={}MHz (initial={}MHz/{}ps, td_passes={}){} unconstrained={} unmatched_clocks={:?}{} device={} text_db_load={}ms archive_load={}ms place={}ms route={}ms(iters={},pops={}) sta={}ms refine={}ms pnr={}ms total={}ms",
        view.meta().part,
        view.meta().package,
        outcome.packed.netlist.cells.len(),
        outcome.packed.netlist.nets.len(),
        total_pips(&outcome.pr),
        outcome.hpwl,
        outcome.pin_swaps,
        if outcome.td_place { "yes" } else { "no" },
        phys_remap_str,
        outcome.report.wns_ps,
        outcome.report.whs_ps,
        outcome.report.fmax_mhz,
        outcome.report.reg_to_reg_fmax_mhz,
        outcome.initial_reg_fmax,
        outcome.initial_wns,
        outcome.td_passes,
        clock_domains_str,
        outcome.report.unconstrained_endpoints,
        outcome.report.unmatched_clocks,
        derived_clocks_str,
        archive_use,
        t_text.as_millis(),
        t_arch.as_millis(),
        outcome.timings.place_ms,
        outcome.timings.route_ms,
        outcome.route_stats.iterations,
        outcome.route_stats.heap_pops,
        outcome.timings.sta_ms,
        outcome.timings.refine_ms,
        t_pnr.as_millis(),
        t0.elapsed().as_millis()
    );
    if args.report_timing > 0 {
        commands::print_detailed_timing_report(
            "ice40",
            view,
            &arch,
            &outcome.packed,
            &outcome.pr,
            &sdc,
            args.report_timing,
        )?;
    }
    if args.verify {
        let bit_db = Ice40BitDb::parse(chipdb_txt)?;
        let mut bmap = siloom_verify::BoundaryMap::new();
        for cell in &outcome.packed.netlist.cells {
            if outcome.packed.netlist.interner.resolve(cell.kind) == "ICESTORM_LC"
                && cell.params.get("DFF_ENABLE").is_some_and(|v| v == "1")
                && let Some(&bel) = outcome.pr.cell_to_bel.get(&cell.id)
                && let (Some(coord), Some(z)) = (view.bel_coord(bel), view.bel_z(bel))
            {
                bmap.insert(cell.hier_name.clone(), (coord.x, coord.y, z as u8));
            }
        }
        let bmap_opt = (!bmap.ref_flop_to_site.is_empty()).then_some(&bmap);
        let verdict = verify_ice40_asc(&netlist, &asc, &bit_db, &pcf_txt, &args.package, bmap_opt);
        commands::report_verdict("ice40", &verdict)?;
    }
    if let Some(ref html_path) = args.html_report {
        let html_db: Arc<dyn DeviceView> = match archive {
            Some(a) => Arc::new(a),
            None => Arc::new(device),
        };
        commands::maybe_write_html_report(
            Some(html_path.as_str()),
            html_db,
            Arc::new(arch),
            &outcome.packed,
            &outcome.pr,
            &sdc,
        )?;
    }
    Ok(())
}

fn gowin_names_path(archive: &str) -> String {
    format!("{archive}.gwnames")
}

fn load_gowin_archive(path: &str, digest: u64) -> Result<GowinArchivedDevice, String> {
    let view = load_chip_archive(path, digest)?;
    let names_path = gowin_names_path(path);
    let names = LoadedGowinNames::from_file(&names_path).map_err(|e| e.to_string())?;
    GowinArchivedDevice::new(view, names).map_err(|e| e.to_string())
}

fn run_gowin(args: GowinArgs) -> FlowResult<()> {
    let opt = args.common.opt_flags();
    let mut sv_args: Vec<String> = Vec::new();
    for f in &args.filelist {
        sv_args.push("-f".to_owned());
        sv_args.push(f.clone());
    }
    for f in &args.rel_filelist {
        sv_args.push("-F".to_owned());
        sv_args.push(f.clone());
    }
    sv_args.extend(args.sv.iter().cloned());

    if args.json.is_some() && !sv_args.is_empty() {
        return Err("cannot combine --json with --sv/--verilog/-f/-F".into());
    }
    if args.json.is_none() && sv_args.is_empty() {
        return Err("missing --json <path> or --sv <path>".into());
    }
    if let Some(ref board) = args.board {
        commands::check_board_preflight(board, &args.cst, true, false)?;
    }

    let is_apycula = args.db.ends_with(".msgpack.xz");
    let file_family = Path::new(&args.db)
        .file_name()
        .and_then(|s| s.to_str())
        .and_then(|s| s.strip_suffix(".msgpack.xz"))
        .map(str::to_owned);
    let family_code = match (&args.family, file_family) {
        (Some(explicit), Some(inferred)) if is_apycula && explicit != &inferred => {
            return Err(format!(
                "--family `{explicit}` conflicts with Apycula DB filename family `{inferred}`"
            )
            .into());
        }
        (Some(explicit), _) => explicit.clone(),
        (None, Some(inferred)) => inferred,
        (None, None) => "GW1N-9C".to_owned(),
    };

    let load_gowin_source = |raw: &[u8]| -> FlowResult<GowinDevice> {
        if is_apycula {
            Ok(GowinDevice::from_apycula_msgpack_xz(
                raw,
                &family_code,
                &args.part,
                None,
            )?)
        } else {
            Ok(GowinDevice::from_gwdb(std::str::from_utf8(raw)?)?)
        }
    };

    let t0 = Instant::now();
    let mut text_device: Option<GowinDevice> = None;
    let mut archived_device: Option<GowinArchivedDevice> = None;
    let archive_use = match &args.archive {
        None => {
            let raw = fs::read(&args.db)?;
            text_device = Some(load_gowin_source(&raw)?);
            ArchiveUse::TextOnly
        }
        Some(ap) => {
            let raw = fs::read(&args.db)?;
            const GOWIN_IMPORTER_REV: &[u8] = b"gowin-apycula-v12-ram16sdp4";
            let digest = if is_apycula {
                let mut key = Vec::with_capacity(
                    raw.len() + GOWIN_IMPORTER_REV.len() + family_code.len() + args.part.len() + 3,
                );
                key.extend_from_slice(GOWIN_IMPORTER_REV);
                key.push(0);
                key.extend_from_slice(&raw);
                key.push(0);
                key.extend_from_slice(family_code.as_bytes());
                key.push(0);
                key.extend_from_slice(args.part.as_bytes());
                fnv1a_bytes(&key)
            } else {
                fnv1a_bytes(&raw)
            };
            match load_gowin_archive(ap, digest) {
                Ok(dev) => {
                    archived_device = Some(dev);
                    ArchiveUse::Hit
                }
                Err(reason) => {
                    eprintln!("siloom gowin: rebuilding archive `{ap}` ({reason})");
                    let dev = load_gowin_source(&raw)?;
                    let view = write_chip_archive(&dev, digest, ap)?;
                    let names_bytes = GowinNamesArchive::from_device(&dev, digest)?.to_bytes()?;
                    write_file_atomic(gowin_names_path(ap), &names_bytes)?;
                    let names = LoadedGowinNames::from_bytes(&names_bytes)?;
                    archived_device = Some(GowinArchivedDevice::new(view, names)?);
                    ArchiveUse::Rebuilt
                }
            }
        }
    };
    let device: &dyn GowinDb = match (&text_device, &archived_device) {
        (Some(d), _) => d,
        (_, Some(d)) => d,
        (None, None) => unreachable!("gowin device always initialized"),
    };
    let view: &dyn DeviceView = device;
    let t_db = t0.elapsed();

    let gowin_lib = gowin_tech_library();
    let raw_nl = if let Some(ref jp) = args.json {
        Netlist::from_yosys_json(&fs::read_to_string(jp)?, None)?
    } else {
        let count_bel_kind = |kind: &str| {
            (0..view.num_bels())
                .filter(|&i| view.bel_kind(siloom_physdb::BelId(i as u32)) == Some(kind))
                .count()
        };
        let mut fe_opts = siloom_frontend::FrontendOptions {
            lib: gowin_lib.clone(),
            top: args.top.clone(),
            io_buffers: Some(("IBUF".into(), "OBUF".into())),
            iobuf_kind: Some("IOBUF".into()),
            blast_memories_up_to: 256,
            target: siloom_frontend::TargetCapabilities {
                max_dsp_mult9x9: count_bel_kind("MULT9X9"),
                max_dsp_mult18x18: count_bel_kind("MULT18X18"),
                infer_ram16: count_bel_kind("RAM16SDP4") > 0,
                ..siloom_frontend::TargetCapabilities::all()
            },
            black_box_stubs: siloom_arch_gowin::gowin_primitive_stub_list()
                .iter()
                .map(|&(n, s)| (n.to_owned(), s.to_owned()))
                .collect(),
            explicit_io_pad_ports: siloom_arch_gowin::gowin_explicit_io_pad_ports(),
            ..siloom_frontend::FrontendOptions::default()
        };
        fe_opts.single_unit = true;
        siloom_frontend::elaborate_sv_args(&sv_args, &fe_opts)?
    };
    let effective_opt = OptFlags {
        enabled: opt.enabled || args.json.is_none(),
        ..opt
    };
    let opt_out = effective_opt.optimize(raw_nl, &gowin_lib)?;
    log_opt_outcome(&effective_opt, &opt_out);
    let mut netlist = opt_out.netlist;
    if args.auto_bufg {
        siloom_arch_gowin::promote_global_clocks(device, &mut netlist)?;
    }
    let mut cst = GowinCst::parse(&fs::read_to_string(&args.cst)?)?;
    cst.i2c_as_gpio = args.i2c_as_gpio;
    cst.sspi_as_gpio = args.sspi_as_gpio;
    cst.ff_d_from_sel = args.ff_d_from_sel;
    let sdc = match &args.sdc {
        Some(p) => SdcConstraints::parse_subset(&fs::read_to_string(p)?)?,
        None => SdcConstraints::default(),
    };

    let t_pnr = Instant::now();
    let arch = GowinArch::from_device(device);
    let lib = gowin_tech_library();
    let packer = GowinPacker { device, cst: &cst };
    let packed_base = packer.pack(&netlist, view)?;
    let effort: Effort = args.common.effort.into();
    let mut outcome = place_route_and_refine(
        view,
        &arch,
        packed_base,
        lib.clone(),
        &sdc,
        effort,
        args.common.threads,
    )?;
    let phys_remap_accepted = maybe_phys_remap(
        view,
        &arch,
        &packer,
        &netlist,
        &lib,
        &sdc,
        &opt,
        effort,
        args.common.threads,
        &mut outcome,
    )?;
    print_diagnostics(&outcome.diagnostics);

    let emitter = GowinEmitter { device };
    let pnr_json = emitter.emit_config(view, &outcome.packed, &outcome.pr)?;
    fs::write(&args.pnr_json, &pnr_json)?;
    let t_pnr = t_pnr.elapsed();
    let phys_remap_str = if opt.phys_remap {
        if phys_remap_accepted {
            " phys_remap=yes"
        } else {
            " phys_remap=no"
        }
    } else {
        ""
    };
    let derived_clocks_str = if outcome.report.derived_clocks.is_empty() {
        String::new()
    } else {
        format!(" derived_clocks={}", outcome.report.derived_clocks.len())
    };

    let clock_domains_str = if outcome.report.clock_domains.is_empty() {
        String::new()
    } else {
        let items: Vec<String> = outcome
            .report
            .clock_domains
            .iter()
            .map(|(name, d)| format!("{name}:{}MHz(wns={}ps)", d.fmax_mhz, d.wns_ps))
            .collect();
        format!(" clocks=[{}]", items.join(", "))
    };

    println!(
        "siloom gowin OK: part={} pkg={} speed={} cells={} nets={} pips={} hpwl={} pin_swaps={} td_place={}{} wns={}ps whs={}ps fmax={}MHz reg_fmax={}MHz (initial={}MHz/{}ps, td_passes={}){} unconstrained={} unmatched_clocks={:?}{} device={} db_load={}ms place={}ms route={}ms(iters={},pops={}) sta={}ms refine={}ms pnr={}ms total={}ms",
        view.meta().part,
        view.meta().package,
        view.meta().speed_grade,
        outcome.packed.netlist.cells.len(),
        outcome.packed.netlist.nets.len(),
        total_pips(&outcome.pr),
        outcome.hpwl,
        outcome.pin_swaps,
        if outcome.td_place { "yes" } else { "no" },
        phys_remap_str,
        outcome.report.wns_ps,
        outcome.report.whs_ps,
        outcome.report.fmax_mhz,
        outcome.report.reg_to_reg_fmax_mhz,
        outcome.initial_reg_fmax,
        outcome.initial_wns,
        outcome.td_passes,
        clock_domains_str,
        outcome.report.unconstrained_endpoints,
        outcome.report.unmatched_clocks,
        derived_clocks_str,
        archive_use,
        t_db.as_millis(),
        outcome.timings.place_ms,
        outcome.timings.route_ms,
        outcome.route_stats.iterations,
        outcome.route_stats.heap_pops,
        outcome.timings.sta_ms,
        outcome.timings.refine_ms,
        t_pnr.as_millis(),
        t0.elapsed().as_millis()
    );
    if args.report_timing > 0 {
        commands::print_detailed_timing_report(
            "gowin",
            view,
            &arch,
            &outcome.packed,
            &outcome.pr,
            &sdc,
            args.report_timing,
        )?;
    }
    if args.verify {
        struct GowinDeviceWireResolver {
            bel_pins: std::collections::BTreeMap<(String, String), String>,
            pips: std::collections::BTreeMap<String, (String, String)>,
        }
        impl GowinWireResolver for GowinDeviceWireResolver {
            fn bel_pin_wire(&self, bel: &str, port: &str) -> Option<String> {
                self.bel_pins
                    .get(&(bel.to_owned(), port.to_owned()))
                    .cloned()
            }
            fn pip_endpoints(&self, pip_name: &str) -> Option<(String, String)> {
                self.pips.get(pip_name).cloned()
            }
            fn const_wire(&self, wire_name: &str) -> Option<bool> {
                if wire_name.ends_with("/VSS") {
                    Some(false)
                } else if wire_name.ends_with("/VCC") {
                    Some(true)
                } else {
                    None
                }
            }
        }
        let mut bel_pins = std::collections::BTreeMap::new();
        for &bel in outcome.pr.cell_to_bel.values() {
            let Some(t) = device.bel_coord(bel) else {
                continue;
            };
            let bel_full = format!("X{}Y{}/{}", t.x, t.y, device.bel_name(bel));
            for (pin_name, wire) in device.bel_pins(bel) {
                bel_pins.insert(
                    (bel_full.clone(), pin_name.to_owned()),
                    device.wire_name(wire),
                );
            }
        }
        let mut pips = std::collections::BTreeMap::new();
        for pip_list in outcome.pr.net_pips.values() {
            for &pip in pip_list {
                if let (Some(src), Some(dst)) = (device.pip_src(pip), device.pip_dst(pip)) {
                    pips.insert(
                        device.pip_name(pip),
                        (device.wire_name(src), device.wire_name(dst)),
                    );
                }
            }
        }
        let resolver = GowinDeviceWireResolver { bel_pins, pips };
        let verdict = verify_gowin_pnr_json(&netlist, &pnr_json, None, Some(&resolver));
        commands::report_verdict("gowin", &verdict)?;
    }
    if let Some(ref html_path) = args.html_report {
        let html_db: Arc<dyn DeviceView> = match (text_device, archived_device) {
            (Some(d), _) => Arc::new(d),
            (_, Some(d)) => Arc::new(d),
            (None, None) => unreachable!("gowin device always initialized"),
        };
        commands::maybe_write_html_report(
            Some(html_path.as_str()),
            html_db,
            Arc::new(arch),
            &outcome.packed,
            &outcome.pr,
            &sdc,
        )?;
    }
    Ok(())
}

fn main() -> FlowResult<()> {
    let cli = Cli::parse();
    match cli.command.unwrap_or(Command::Mock) {
        Command::Mock => run_mock(),
        Command::Ice40(args) => run_ice40(args),
        Command::Gowin(args) => run_gowin(args),
        Command::Preflight(args) => commands::run_preflight(args),
        Command::Verify(args) => commands::run_verify(args),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use siloom_physdb::DelayPs;
    use siloom_sta::TimingReport;

    fn report(worst_reg_period_ps: i32, wns_ps: i32) -> TimingReport {
        TimingReport {
            wns_ps,
            fixable_wns_ps: wns_ps,
            same_clock_wns_ps: wns_ps,
            same_clock_tns_ps: i64::from(wns_ps.min(0)),
            whs_ps: 0,
            fmax_mhz: 0,
            reg_to_reg_fmax_mhz: 0,
            worst_reg_period_ps,
            clock_domains: Default::default(),
            unconstrained_endpoints: 0,
            unmatched_clocks: Vec::new(),
            derived_clocks: Default::default(),
            driver_arrival_max: Default::default(),
            sink_arrival_max: Default::default(),
            sink_arrival_min: Default::default(),
            sink_slack_ps: Default::default(),
            sink_criticality: Default::default(),
            net_criticality: Default::default(),
        }
    }

    #[test]
    fn td_candidate_better_respects_timing_then_pips_then_hpwl() {
        let base = report(4000, 1000);
        assert!(siloom_flow::td_candidate_better(
            &report(3900, 1000),
            500,
            500,
            &base,
            100,
            100
        ));
        assert!(!siloom_flow::td_candidate_better(
            &report(4100, 1000),
            10,
            10,
            &base,
            100,
            100
        ));
        assert!(!siloom_flow::td_candidate_better(
            &report(4000, 999),
            10,
            10,
            &base,
            100,
            100
        ));
        assert!(siloom_flow::td_candidate_better(
            &base, 99, 200, &base, 100, 100
        ));
        assert!(siloom_flow::td_candidate_better(
            &base, 100, 99, &base, 100, 100
        ));
        assert!(!siloom_flow::td_candidate_better(
            &base, 100, 100, &base, 100, 100
        ));
    }

    #[test]
    fn clap_parses_gowin_and_ice40_subcommands() {
        let cli = Cli::try_parse_from([
            "siloom",
            "gowin",
            "--db",
            "GW2A-18C.msgpack.xz",
            "--sv",
            "blink.sv",
            "--cst",
            "blink.cst",
            "--pnr-json",
            "out.json",
            "--effort",
            "high",
            "--threads",
            "2",
        ])
        .unwrap();
        match cli.command {
            Some(Command::Gowin(g)) => {
                assert_eq!(g.sv, vec!["blink.sv"]);
                assert_eq!(Effort::from(g.common.effort), Effort::High);
                assert_eq!(g.common.threads, 2);
            }
            other => panic!("unexpected command: {other:?}"),
        }
        let _ = DelayPs(0);
    }

    #[test]
    fn clap_parses_all_integrated_subcommands() {
        assert!(matches!(
            Cli::try_parse_from([
                "siloom",
                "ice40",
                "--chipdb",
                "chipdb-5k.txt",
                "--sv",
                "top.sv",
                "--pcf",
                "mch2022.pcf",
                "--asc",
                "out.asc",
                "--speed",
                "up5k",
                "--board",
                "mch2022",
                "--verify",
            ])
            .unwrap()
            .command,
            Some(Command::Ice40(_))
        ));
        assert!(matches!(
            Cli::try_parse_from([
                "siloom",
                "preflight",
                "--board",
                "tangnano9k",
                "--cst",
                "board.cst",
            ])
            .unwrap()
            .command,
            Some(Command::Preflight(_))
        ));
        assert!(matches!(
            Cli::try_parse_from([
                "siloom",
                "verify",
                "gowin",
                "--json",
                "in.json",
                "--pnr-json",
                "out.json",
            ])
            .unwrap()
            .command,
            Some(Command::Verify(_))
        ));
    }

    #[test]
    fn cli_preflight_and_verify_work_on_checked_in_benchmarks() {
        let root = Path::new(env!("CARGO_MANIFEST_DIR"))
            .parent()
            .unwrap()
            .parent()
            .unwrap();
        let gowin_cst = root.join("benchmarks/gowin_smoke/tangnano9k.cst");
        commands::run_preflight(commands::PreflightArgs {
            board: "tangnano9k".into(),
            cst: Some(gowin_cst.to_string_lossy().into_owned()),
            pcf: None,
            strict: false,
        })
        .expect("tangnano9k smoke cst preflight should pass");

        let mch_pcf = root.join("benchmarks/ice40_smoke/mch2022.pcf");
        commands::run_preflight(commands::PreflightArgs {
            board: "mch2022".into(),
            cst: None,
            pcf: Some(mch_pcf.to_string_lossy().into_owned()),
            strict: false,
        })
        .expect("mch2022 smoke pcf preflight should pass");

        let tmp = std::env::temp_dir().join(format!("siloom_cli_verify_{}", std::process::id()));
        fs::create_dir_all(&tmp).expect("create temp dir");
        let gowin_json = r#"{
          "creator": "siloom",
          "modules": {
            "top": {
              "attributes": { "top": "00000000000000000000000000000001" },
              "ports": {
                "a": { "direction": "input", "bits": [2] },
                "b": { "direction": "input", "bits": [3] },
                "y": { "direction": "output", "bits": [4] }
              },
              "cells": {
                "a_ibuf": {
                  "type": "IBUF",
                  "parameters": { "NET_I": "NET", "NET_O": "NET" },
                  "attributes": { "NEXTPNR_BEL": "X0Y1/IOBA" },
                  "port_directions": { "I": "input", "O": "output" },
                  "connections": { "I": [2], "O": [5] }
                },
                "b_ibuf": {
                  "type": "IBUF",
                  "parameters": { "NET_I": "NET", "NET_O": "NET" },
                  "attributes": { "NEXTPNR_BEL": "X0Y2/IOBA" },
                  "port_directions": { "I": "input", "O": "output" },
                  "connections": { "I": [3], "O": [6] }
                },
                "u_nand": {
                  "type": "LUT4",
                  "parameters": { "INIT": "0000111111111111" },
                  "attributes": { "NEXTPNR_BEL": "X1Y1/LUT0" },
                  "port_directions": { "I2": "input", "I3": "input", "F": "output" },
                  "connections": { "I2": [5], "I3": [6], "F": [7] }
                },
                "y_obuf": {
                  "type": "OBUF",
                  "parameters": { "NET_I": "NET", "NET_O": "NET" },
                  "attributes": { "NEXTPNR_BEL": "X0Y3/IOBA" },
                  "port_directions": { "I": "input", "O": "output" },
                  "connections": { "I": [7], "O": [4] }
                }
              },
              "netnames": {
                "a_buf": { "bits": [5], "attributes": { "ROUTING": "X0Y1/O;;1;X1Y1/C0;P_A_TO_C0;1" } },
                "b_buf": { "bits": [6], "attributes": { "ROUTING": "X0Y2/O;;1;X1Y1/D0;P_B_TO_D0;1" } },
                "y_lut": { "bits": [7], "attributes": { "ROUTING": "X1Y1/F0;;1;X0Y3/I;P_F0_TO_Y;1" } },
                "$PACKER_GND": { "bits": [0], "attributes": { "ROUTING": "" } },
                "$PACKER_VCC": { "bits": [1], "attributes": { "ROUTING": "" } }
              }
            }
          }
        }"#;
        let gowin_in = tmp.join("inv_and.json");
        let gowin_pnr = tmp.join("inv_and_pnr.json");
        fs::write(&gowin_in, gowin_json).expect("write ref json");
        fs::write(&gowin_pnr, gowin_json).expect("write pnr json");
        commands::run_verify(commands::VerifyArgs {
            target: commands::VerifyTarget::Gowin {
                json: gowin_in.to_string_lossy().into_owned(),
                pnr_json: gowin_pnr.to_string_lossy().into_owned(),
                top: None,
            },
        })
        .expect("gowin inv_and post-emit verification should pass");
        let _ = fs::remove_dir_all(&tmp);
    }
}
