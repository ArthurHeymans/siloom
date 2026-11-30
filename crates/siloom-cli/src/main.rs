#![allow(clippy::print_stdout, clippy::print_stderr)]

use clap::{Args, Parser, Subcommand, ValueEnum};
use siloom_arch_gowin::{
    GowinArch, GowinArchivedDevice, GowinCst, GowinDb, GowinDevice, GowinEmitter,
    GowinNamesArchive, GowinPacker, LoadedGowinNames, gowin_tech_library,
};
use siloom_arch_ice40::{
    Ice40Arch, Ice40Device, Ice40Emitter, Ice40Packer, Ice40Pcf, ice40_tech_library,
};
use siloom_archive::{ChipArchive, LoadedArchive, fnv1a_bytes};
use siloom_flow::{
    Effort, FlowResult, OptFlags, OptOutcome, maybe_phys_remap, place_route_and_refine, total_pips,
};
use siloom_ir::{Netlist, PortDir};
use siloom_pack::{BitstreamEmitter, MockPacker, Packer};
use siloom_physdb::{Arch, ChipDb, DeviceView, MockArch, archcheck};
use siloom_place::{BaselinePlacer, Placer};
use siloom_route::{PathFinderRouter, Router};
use siloom_sta::{SdcConstraints, StaEngine, TimingEngine};
use siloom_synth::{AigLutMapper, LogicPass};
use std::fs;
use std::path::Path;
use std::time::Instant;

#[derive(Debug, Parser)]
#[command(
    name = "siloom",
    about = "Pure-Rust FPGA synthesis, placement, routing, and STA"
)]
struct Cli {
    #[command(subcommand)]
    command: Option<Command>,
}

#[derive(Debug, Subcommand)]
enum Command {
    /// Run a small synthetic mock-grid smoke flow.
    Mock,
    /// Place, route, and emit `.asc` for Lattice iCE40.
    Ice40(Ice40Args),
    /// Synthesize (optional `--sv`), place, route, and emit PNR JSON for Gowin.
    Gowin(GowinArgs),
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, ValueEnum)]
enum EffortArg {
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

#[derive(Debug, Args)]
struct CommonOptArgs {
    /// Enable AIG LUT optimization before packing.
    #[arg(long)]
    opt: bool,
    /// Enable AIG LUT optimization and formally verify equivalence.
    #[arg(long)]
    verify_opt: bool,
    /// Run post-PnR critical-cone physical LUT remapping.
    #[arg(long)]
    phys_remap: bool,
    /// PnR optimization effort preset.
    #[arg(long, value_enum, default_value_t = EffortArg::Default)]
    effort: EffortArg,
    /// Number of router worker threads.
    #[arg(long, default_value_t = 4)]
    threads: usize,
}

fn log_opt_outcome(opt: &OptFlags, out: &OptOutcome) {
    if opt.enabled {
        if out.verified {
            println!("siloom: LUT optimization equivalence verified");
        }
        println!("siloom: LUT count {} → {}", out.before_luts, out.after_luts);
    }
}

fn print_diagnostics(diagnostics: &[String]) {
    for msg in diagnostics {
        eprintln!("siloom: {msg}");
    }
}

impl CommonOptArgs {
    fn opt_flags(&self) -> OptFlags {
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
    /// Path to Yosys JSON netlist.
    #[arg(long)]
    json: String,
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
    /// Print the N worst timing endpoints after STA (0 = off).
    #[arg(long, default_value_t = 0)]
    report_timing: usize,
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
enum ArchiveUse {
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

fn load_chip_archive(path: &str, digest: u64) -> Result<LoadedArchive, String> {
    let loaded = LoadedArchive::from_file(path).map_err(|e| e.to_string())?;
    if loaded.upstream_digest() != digest {
        return Err(format!(
            "stale archive: upstream_digest {:016x} != DB digest {digest:016x}",
            loaded.upstream_digest()
        ));
    }
    Ok(loaded)
}

fn write_file_atomic(path: impl AsRef<Path>, bytes: &[u8]) -> std::io::Result<()> {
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

fn write_chip_archive(view: &dyn DeviceView, digest: u64, path: &str) -> FlowResult<LoadedArchive> {
    let bytes = ChipArchive::from_device_view(view, digest).to_bytes()?;
    write_file_atomic(path, &bytes)?;
    Ok(LoadedArchive::from_bytes(&bytes)?)
}

fn run_ice40(args: Ice40Args) -> FlowResult<()> {
    let opt = args.common.opt_flags();
    let t0 = Instant::now();
    let chipdb_raw = fs::read(&args.chipdb)?;
    let chipdb_txt = std::str::from_utf8(&chipdb_raw)?;
    let device = Ice40Device::from_icestorm_chipdb(chipdb_txt, &args.package)?;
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

    let json_txt = fs::read_to_string(&args.json)?;
    let opt_out = opt.optimize(
        Netlist::from_yosys_json(&json_txt, None)?,
        &ice40_tech_library(),
    )?;
    log_opt_outcome(&opt, &opt_out);
    let netlist = opt_out.netlist;
    let pcf = Ice40Pcf::parse(&fs::read_to_string(&args.pcf)?)?;
    let sdc = match &args.sdc {
        Some(p) => SdcConstraints::parse_subset(&fs::read_to_string(p)?)?,
        None => SdcConstraints::default(),
    };

    let t_pnr = Instant::now();
    let arch = Ice40Arch;
    let lib = ice40_tech_library();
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
    fs::write(&args.asc, asc)?;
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

    println!(
        "siloom ice40 OK: part={} pkg={} cells={} nets={} pips={} hpwl={} pin_swaps={} td_place={}{} wns={}ps fmax={}MHz reg_fmax={}MHz (initial={}MHz/{}ps, td_passes={}) unconstrained={} unmatched_clocks={:?}{} device={} text_db_load={}ms archive_load={}ms place={}ms route={}ms(iters={},pops={}) sta={}ms refine={}ms pnr={}ms total={}ms",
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
        outcome.report.fmax_mhz,
        outcome.report.reg_to_reg_fmax_mhz,
        outcome.initial_reg_fmax,
        outcome.initial_wns,
        outcome.td_passes,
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
    let text_device;
    let archived_device;
    let (device, archive_use): (&dyn GowinDb, ArchiveUse) = match &args.archive {
        None => {
            let raw = fs::read(&args.db)?;
            text_device = load_gowin_source(&raw)?;
            (&text_device, ArchiveUse::TextOnly)
        }
        Some(ap) => {
            let raw = fs::read(&args.db)?;
            const GOWIN_IMPORTER_REV: &[u8] = b"gowin-apycula-v11-gw5a-snew-nodes";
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
                    archived_device = dev;
                    (&archived_device, ArchiveUse::Hit)
                }
                Err(reason) => {
                    eprintln!("siloom gowin: rebuilding archive `{ap}` ({reason})");
                    let dev = load_gowin_source(&raw)?;
                    let view = write_chip_archive(&dev, digest, ap)?;
                    let names_bytes = GowinNamesArchive::from_device(&dev, digest)?.to_bytes()?;
                    write_file_atomic(gowin_names_path(ap), &names_bytes)?;
                    let names = LoadedGowinNames::from_bytes(&names_bytes)?;
                    archived_device = GowinArchivedDevice::new(view, names)?;
                    (&archived_device, ArchiveUse::Rebuilt)
                }
            }
        }
    };
    let view: &dyn DeviceView = device;
    let t_db = t0.elapsed();

    let gowin_lib = gowin_tech_library();
    let raw_nl = if let Some(ref jp) = args.json {
        Netlist::from_yosys_json(&fs::read_to_string(jp)?, None)?
    } else {
        let mut fe_opts = siloom_frontend::FrontendOptions {
            lib: gowin_lib.clone(),
            top: args.top.clone(),
            io_buffers: Some(("IBUF".into(), "OBUF".into())),
            iobuf_kind: Some("IOBUF".into()),
            blast_memories_up_to: 256,
            target: siloom_frontend::TargetCapabilities::all(),
            black_box_stubs: siloom_arch_gowin::gowin_primitive_stub_list()
                .iter()
                .map(|&(n, s)| (n.to_owned(), s.to_owned()))
                .collect(),
            ..siloom_frontend::FrontendOptions::default()
        };
        fe_opts.single_unit = true;
        let mut nl = siloom_frontend::elaborate_sv_args(&sv_args, &fe_opts)?;
        AigLutMapper::with_library(gowin_lib.clone()).run(&mut nl)?;
        nl
    };
    let opt_out = opt.optimize(raw_nl, &gowin_lib)?;
    log_opt_outcome(&opt, &opt_out);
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
    fs::write(&args.pnr_json, pnr_json)?;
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

    println!(
        "siloom gowin OK: part={} pkg={} speed={} cells={} nets={} pips={} hpwl={} pin_swaps={} td_place={}{} wns={}ps fmax={}MHz reg_fmax={}MHz (initial={}MHz/{}ps, td_passes={}) unconstrained={} unmatched_clocks={:?}{} device={} db_load={}ms place={}ms route={}ms(iters={},pops={}) sta={}ms refine={}ms pnr={}ms total={}ms",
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
        outcome.report.fmax_mhz,
        outcome.report.reg_to_reg_fmax_mhz,
        outcome.initial_reg_fmax,
        outcome.initial_wns,
        outcome.td_passes,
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
        let nl = &outcome.packed.netlist;
        let mut worst: Vec<(i32, i32, siloom_ir::CellId, &str)> = outcome
            .report
            .sink_slack_ps
            .iter()
            .filter_map(|((cid, port), &slack)| {
                let cell = &nl.cells[cid.0 as usize];
                let kind = nl.interner.resolve(cell.kind);
                let arr = outcome
                    .report
                    .sink_arrival_max
                    .get(&(*cid, port.clone()))
                    .map_or(0, |d| d.0);
                (arch.is_timing_endpoint(nl, cell)
                    && !arch.is_io_endpoint(nl, cell)
                    && !arch.is_clock_port(kind, port))
                .then_some((slack, arr, *cid, port.as_str()))
            })
            .collect();
        worst.sort_by_key(|&(slack, arr, cid, _)| (slack, std::cmp::Reverse(arr), cid));
        println!(
            "siloom gowin top {} worst-slack reg endpoints:",
            args.report_timing.min(worst.len())
        );
        for (idx, (slack, arr, cid, port)) in worst.into_iter().take(args.report_timing).enumerate()
        {
            let cell = &nl.cells[cid.0 as usize];
            let kind = nl.interner.resolve(cell.kind);
            let bel = outcome
                .pr
                .cell_to_bel
                .get(&cid)
                .and_then(|&b| {
                    view.bel_coord(b)
                        .map(|c| format!("X{}Y{}/{}", c.x, c.y, device.bel_name(b)))
                })
                .unwrap_or_else(|| "?".into());
            println!(
                "  slack={slack}ps  arrival={arr}ps  {} ({kind}) .{port} @ {bel}",
                cell.hier_name
            );
            if idx == 0 {
                // Backtrace the #1 worst-slack reg-to-reg path using STA's per-pin slack/arrivals.
                let mut cur_cid = cid;
                let mut cur_port = port.to_owned();
                for _ in 0..40 {
                    let cur_arr = outcome
                        .report
                        .sink_arrival_max
                        .get(&(cur_cid, cur_port.clone()))
                        .map_or(0, |d| d.0);
                    let cur_cell = &nl.cells[cur_cid.0 as usize];
                    let in_nid = cur_cell.ports.iter().find_map(|p| {
                        (nl.interner.resolve(p.port) == cur_port)
                            .then_some(p.signal)
                            .and_then(|s| match s {
                                siloom_ir::Signal::Net(n) => Some(n),
                                _ => None,
                            })
                    });
                    let Some(nid) = in_nid else { break };
                    let drv_arr = outcome
                        .report
                        .driver_arrival_max
                        .get(&nid)
                        .map_or(0, |d| d.0);
                    let wire_ps = cur_arr - drv_arr;
                    let fanout = nl.nets[nid.0 as usize].users.len();
                    let Some(drv) = &nl.nets[nid.0 as usize].driver else {
                        break;
                    };
                    let dcell = &nl.cells[drv.cell.0 as usize];
                    let dkind = nl.interner.resolve(dcell.kind);
                    let dport = nl.interner.resolve(drv.port);
                    let dbel = outcome
                        .pr
                        .cell_to_bel
                        .get(&drv.cell)
                        .and_then(|&b| {
                            view.bel_coord(b)
                                .map(|c| format!("X{}Y{}/{}", c.x, c.y, device.bel_name(b)))
                        })
                        .unwrap_or_else(|| "?".into());
                    let pips = outcome.pr.net_pips.get(&nid).map_or(0, Vec::len);
                    println!(
                        "    <- arr={drv_arr}ps (+{wire_ps}ps wire, {pips}pips, fo={fanout}) {} ({dkind}) .{dport} @ {dbel}",
                        dcell.hier_name
                    );
                    if arch.is_timing_endpoint(nl, dcell) {
                        break;
                    }
                    let next = dcell
                        .ports
                        .iter()
                        .filter(|p| p.dir == siloom_ir::PortDir::Input)
                        .filter_map(|p| {
                            let pname = nl.interner.resolve(p.port).to_owned();
                            let s = outcome
                                .report
                                .sink_slack_ps
                                .get(&(drv.cell, pname.clone()))
                                .copied()?;
                            Some((s, drv.cell, pname))
                        })
                        .min_by_key(|&(s, _, _)| s);
                    let Some((_, nc, np)) = next else { break };
                    cur_cid = nc;
                    cur_port = np;
                }
            }
        }
    }
    Ok(())
}

fn main() -> FlowResult<()> {
    let cli = Cli::parse();
    match cli.command.unwrap_or(Command::Mock) {
        Command::Mock => run_mock(),
        Command::Ice40(args) => run_ice40(args),
        Command::Gowin(args) => run_gowin(args),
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
            whs_ps: 0,
            fmax_mhz: 0,
            reg_to_reg_fmax_mhz: 0,
            worst_reg_period_ps,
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
}
