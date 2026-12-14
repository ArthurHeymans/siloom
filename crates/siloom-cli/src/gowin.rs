//! `siloom gowin`: Gowin flow emitting native FS and/or PNR JSON.

use crate::CliResult;
use crate::args::{OptArgs, RunArgs, SourceArgs};
use crate::preflight::{Constraints, check_board};
use crate::run::{self, ArchiveUse, Target};
use clap::Args;
use siloom_arch_gowin::{
    ConfigPin, GowinArch, GowinArchivedDevice, GowinCst, GowinDb, GowinDevice, GowinEmitter,
    GowinPacker, apycula_archive_digest, promote_global_clocks,
};
use siloom_archive::fnv1a_bytes;
use siloom_cli::targets::{gowin_frontend_options, gowin_wire_resolver};
use siloom_pack::BitstreamEmitter;
use siloom_physdb::DeviceView;
use siloom_verify::verify_gowin_pnr_json;
use std::fs;
use std::path::Path;
use std::sync::Arc;
use std::time::Instant;

const APYCULA_SUFFIX: &str = ".msgpack.xz";

fn config_pin(s: &str) -> Result<ConfigPin, String> {
    match s {
        "done" => Ok(ConfigPin::Done),
        "ready" => Ok(ConfigPin::Ready),
        "mspi" => Ok(ConfigPin::Mspi),
        "sspi" => Ok(ConfigPin::Sspi),
        _ => Err(format!(
            "unknown configuration pin `{s}`; expected mspi, sspi, done or ready"
        )),
    }
}

#[derive(Debug, Args)]
#[command(group(clap::ArgGroup::new("output").required(true).multiple(true).args(["pnr_json", "fs"])))]
pub(crate) struct GowinArgs {
    /// Path to Gowin device DB (`.msgpack.xz` Apycula DB or `.gwdb`).
    #[arg(long, required_unless_present = "board")]
    db: Option<String>,
    /// Exact Gowin part number. Defaults to the board part or GW1NR-LV9QN88PC6/I5.
    #[arg(long)]
    part: Option<String>,
    /// Optional family code override (inferred from `.msgpack.xz` filename when omitted).
    #[arg(long)]
    family: Option<String>,
    /// Path to `.cst` pin constraint file.
    #[arg(long)]
    cst: String,
    /// Output `gowin_pack`-compatible PNR JSON path.
    #[arg(long)]
    pnr_json: Option<String>,
    /// Native uncompressed Gowin configuration image (supported databases and cells only).
    #[arg(long)]
    fs: Option<String>,
    /// Release GW5A dual-purpose I2C pins as GPIO (`PINCFG.I2C`).
    #[arg(long)]
    i2c_as_gpio: bool,
    /// Release GW5A dual-purpose SSPI pins as GPIO (`PINCFG.SSPI`).
    #[arg(long)]
    sspi_as_gpio: bool,
    /// Release GW2A configuration pins after boot (comma-separated names).
    #[arg(long, requires = "fs", value_delimiter = ',', value_parser = config_pin)]
    config_gpio: Vec<ConfigPin>,
    /// Route unpaired DFF `D` inputs via `SEL{i} -> XD{i}` instead of passthrough `LUT1`s.
    #[arg(long)]
    ff_d_from_sel: bool,
    #[command(flatten)]
    pub(crate) source: SourceArgs,
    #[command(flatten)]
    pub(crate) run: RunArgs,
    #[command(flatten)]
    pub(crate) opt: OptArgs,
}

/// Compare both feeds against the same placed fabric solution. Keep the
/// winning graph alive for verification, bitstream encoding and reports.
fn refine_enables(
    base: Arc<dyn GowinDb>,
    routed: &mut run::Routed,
    arch: &GowinArch,
    sdc: &siloom_sta::SdcConstraints,
    threads: usize,
) -> Arc<dyn GowinDb> {
    use siloom_arch_gowin::longwire::{EnableBank, LongWireView};
    let Some(bank) = EnableBank::placed(base.as_ref(), &routed.outcome.legal) else {
        return base;
    };
    let started = Instant::now();
    let mut best = None;
    for &channel in bank.channels() {
        let trial = || -> CliResult<_> {
            let view = LongWireView::new(base.clone(), &bank, channel)?;
            let candidate = routed
                .outcome
                .reroute_on(&view, arch, bank.net(), sdc, threads)?;
            if !view.used_by(&candidate.legal, &bank) {
                return Err("incomplete long-wire route".into());
            }
            Ok((view, candidate))
        };
        match trial() {
            Ok((view, candidate)) => {
                let incumbent = best
                    .as_ref()
                    .map(|(_, _, out)| out)
                    .unwrap_or(&routed.outcome);
                if candidate.improves_on(incumbent) {
                    best = Some((channel, view, candidate));
                }
            }
            Err(err) => eprintln!("siloom: {} candidate rejected: {err}", channel.name()),
        }
    }
    let (name, device): (_, Arc<dyn GowinDb>) = match best {
        Some((channel, view, out)) => {
            routed.outcome = out;
            (channel.name(), Arc::new(view))
        }
        None => ("fabric", base),
    };
    routed.outcome.timings.refine_ms += started.elapsed().as_millis();
    routed
        .outcome
        .diagnostics
        .push(format!("selected {name} for {} enable sinks", bank.sinks()));
    device
}

impl GowinArgs {
    /// Family code: `--family`, else the Apycula DB file name, else `GW1N-9C`.
    fn family_code(&self, db: &str) -> CliResult<String> {
        let inferred = Path::new(db)
            .file_name()
            .and_then(|s| s.to_str())
            .and_then(|s| s.strip_suffix(APYCULA_SUFFIX));
        match (&self.family, inferred) {
            (Some(explicit), Some(inferred)) if explicit != inferred => Err(format!(
                "--family `{explicit}` conflicts with Apycula DB filename family `{inferred}`"
            )
            .into()),
            (Some(explicit), _) => Ok(explicit.clone()),
            (None, Some(inferred)) => Ok(inferred.to_owned()),
            (None, None) => Ok("GW1N-9C".to_owned()),
        }
    }

    /// Load the device from `--db`, going through the `--archive` cache if given.
    fn load_device(
        &self,
        db: &str,
        part: &str,
        raw: &[u8],
    ) -> CliResult<(Arc<dyn GowinDb>, ArchiveUse)> {
        let is_apycula = db.ends_with(APYCULA_SUFFIX);
        let family = self.family_code(db)?;
        let parse = || -> CliResult<GowinDevice> {
            Ok(if is_apycula {
                GowinDevice::from_apycula_msgpack_xz(raw, &family, part, None)?
            } else {
                GowinDevice::from_gwdb(std::str::from_utf8(raw)?)?
            })
        };
        let digest = if is_apycula {
            apycula_archive_digest(raw, &family, part)
        } else {
            fnv1a_bytes(raw)
        };
        let automatic = self.run.archive.is_none();
        let path = self
            .run
            .archive
            .clone()
            .or_else(|| run::archive_path("gowin", digest));
        let Some(path) = path.as_deref() else {
            return Ok((Arc::new(parse()?), ArchiveUse::TextOnly));
        };
        match GowinArchivedDevice::open(path, digest) {
            Ok(dev) => Ok((Arc::new(dev), ArchiveUse::Hit)),
            Err(reason) => {
                if Path::new(path).exists() {
                    eprintln!("siloom gowin: rebuilding archive `{path}` ({reason})");
                }
                let parsed = parse()?;
                match GowinArchivedDevice::write_cache(&parsed, digest, path) {
                    Ok(dev) => Ok((Arc::new(dev), ArchiveUse::Rebuilt)),
                    Err(_) if automatic => Ok((Arc::new(parsed), ArchiveUse::TextOnly)),
                    Err(err) => Err(err.into()),
                }
            }
        }
    }
}

pub(crate) fn run(args: GowinArgs) -> CliResult<()> {
    args.source.validate()?;
    let board = args
        .run
        .board
        .as_deref()
        .map(siloom_board::BoardProfile::resolve)
        .transpose()?;
    if let Some(profile) = &board {
        let meta = profile.meta();
        if meta.family != "gowin" || args.part.as_ref().is_some_and(|p| p != &meta.part) {
            return Err(format!("Gowin target conflicts with board part {}", meta.part).into());
        }
    }
    let part = args
        .part
        .as_deref()
        .or_else(|| board.as_ref().map(|b| b.meta().part.as_str()))
        .unwrap_or("GW1NR-LV9QN88PC6/I5");
    let db = match &args.db {
        Some(path) => path.clone(),
        None => {
            let family = args
                .family
                .as_deref()
                .or_else(|| (part == "GW1NR-LV9QN88PC6/I5").then_some("GW1N-9C"))
                .ok_or("cannot infer board database; pass --db")?;
            let name = format!("{family}{APYCULA_SUFFIX}");
            let root = std::env::var_os("APYCULA_DIR")
                .ok_or("pass --db or set APYCULA_DIR to the Apycula database directory")?;
            Path::new(&root)
                .join(name)
                .into_os_string()
                .into_string()
                .map_err(|_| "non-UTF8 database path")?
        }
    };
    let mut paths = vec![db.as_str(), args.cst.as_str()];
    let names = args
        .run
        .archive
        .as_deref()
        .map(GowinArchivedDevice::names_path);
    let fuse_path = args.run.archive.as_ref().map(|p| format!("{p}.gwfuses"));
    for path in [names.as_deref(), fuse_path.as_deref()]
        .into_iter()
        .flatten()
    {
        args.run
            .validate_output("--archive sidecar", path, &args.source, &paths)?;
        paths.push(path);
    }
    for (flag, path) in [("--pnr-json", &args.pnr_json), ("--fs", &args.fs)] {
        if let Some(path) = path {
            args.run.validate_output(flag, path, &args.source, &paths)?;
            paths.push(path);
        }
    }
    args.run.validate_timing_output(&args.source, &paths)?;

    let t0 = Instant::now();
    let raw = fs::read(&db)?;
    let fuses = if args.fs.is_some() {
        use siloom_arch_gowin::GowinFuseDb;
        let family = args.family_code(&db)?;
        let automatic = fuse_path.is_none();
        let path = fuse_path.clone().or_else(|| {
            run::archive_path("gowin", apycula_archive_digest(&raw, &family, part))
                .map(|p| format!("{p}.gwfuses"))
        });
        Some(
            match GowinFuseDb::open_cached(&family, &raw, path.as_deref()) {
                Err(_) if automatic && path.is_some() => GowinFuseDb::open(&family, &raw)?,
                result => result?,
            },
        )
    } else {
        None
    };
    let (loaded, archive_use) = args.load_device(&db, part, &raw)?;
    let device = loaded.as_ref();
    let view: &dyn DeviceView = device;
    let t_db = t0.elapsed();

    let mut cst = GowinCst::parse(&fs::read_to_string(&args.cst)?)?;
    cst.i2c_as_gpio = args.i2c_as_gpio;
    cst.sspi_as_gpio = args.sspi_as_gpio;
    cst.ff_d_from_sel = args.ff_d_from_sel;
    let protected_insts: Vec<String> = cst.ins_locs.keys().cloned().collect();

    let mut frontend = gowin_frontend_options(Some(view));
    frontend.lib.ff_d_routing.direct_from_routing = args.ff_d_from_sel;
    let lib = frontend.lib.clone();
    let design = run::load_design(
        &args.source,
        &args.run,
        args.opt.effort.into(),
        frontend,
        &protected_insts,
    )?;
    let netlist = &design.netlist;
    if let Some(board) = &args.run.board {
        let top_ports = Some(netlist.top_ports.as_slice());
        check_board(board, &args.cst, Constraints::Cst, top_ports, false)?;
    }
    let mut buffered = netlist.clone();
    let buffered = (promote_global_clocks(device, &mut buffered)? > 0).then_some(&buffered);
    let sdc = run::load_sdc(args.run.sdc.as_deref())?;

    let arch = GowinArch::from_device(device);
    let target = Target {
        view,
        arch: &arch,
        lib: &lib,
        buffered,
        packer: &GowinPacker { device, cst: &cst },
    };
    let mut routed = run::route(&target, &design, &sdc, &args.opt)?;
    // External JSON packers lack the characterized fixed links and gate bits.
    let loaded = if args.fs.is_some() && args.pnr_json.is_none() {
        refine_enables(loaded, &mut routed, &arch, &sdc, args.opt.threads)
    } else {
        loaded
    };
    let device = loaded.as_ref();
    let view: &dyn DeviceView = device;
    let done = routed.emit(&args.run, |legal| {
        let emitter = GowinEmitter { device };
        let image = if let Some(db) = &fuses {
            let config = emitter.configure_with_gpio(view, legal, db, &args.config_gpio)?;
            let text = config.fs()?;
            if args.run.verify {
                siloom_verify::gowin::check_fs(
                    device.family_code(),
                    &text,
                    config.logic(),
                    config.ram(),
                )?;
                eprintln!(
                    "siloom: FS frames match configuration; checking routed JSON equivalence"
                );
            }
            Some(text)
        } else {
            None
        };
        if args.pnr_json.is_some() || args.run.verify {
            let json = emitter.emit_config(view, legal)?;
            if args.run.verify {
                let resolver = gowin_wire_resolver(device, legal.pr());
                let verdict = verify_gowin_pnr_json(netlist, &json, None, Some(&resolver));
                crate::verify::report_verdict("gowin", &verdict)?;
            }
            if let Some(path) = &args.pnr_json {
                fs::write(path, &json)?;
            }
        }
        if let (Some(path), Some(image)) = (&args.fs, image) {
            fs::write(path, image)?;
        }
        Ok(())
    })?;
    let (packed, pr) = (done.outcome.packed(), done.outcome.pr());
    if let run::Emission::Emitted = &done.emission {
        let meta = view.meta();
        run::print_summary(
            "gowin",
            &format!(
                "part={} pkg={} speed={}",
                meta.part, meta.package, meta.speed_grade
            ),
            &format!("db_load={}ms", t_db.as_millis()),
            &done,
            archive_use,
            t0,
        );
        if let Some(path) = &args.run.summary_json {
            run::write_summary_json(path, "gowin", meta, &done, t0)?;
        }
    }
    done.emission.finish(|| {
        if args.run.report_timing > 0 {
            crate::report::print_timing_paths(
                "gowin",
                loaded.as_ref(),
                &arch,
                packed,
                pr,
                &sdc,
                args.run.report_timing,
            )?;
        }
        if let Some(html_path) = &args.run.html_report {
            crate::report::write_html_report(html_path, loaded, Arc::new(arch), packed, pr, &sdc)?;
        }
        Ok(())
    })
}
