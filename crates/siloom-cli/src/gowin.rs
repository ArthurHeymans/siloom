//! `siloom gowin`: Gowin flow emitting native FS and/or PNR JSON.

use crate::CliResult;
use crate::args::{OptArgs, RunArgs, SourceArgs};
use crate::preflight::{Constraints, check_board};
use crate::run::{self, ArchiveUse, Target};
use clap::Args;
use siloom_arch_gowin::{
    GowinArch, GowinArchivedDevice, GowinCst, GowinDb, GowinDevice, GowinEmitter, GowinPacker,
    apycula_archive_digest, promote_global_clocks,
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

#[derive(Debug, Args)]
#[command(group(clap::ArgGroup::new("output").required(true).multiple(true).args(["pnr_json", "fs"])))]
pub(crate) struct GowinArgs {
    /// Path to Gowin device DB (`.msgpack.xz` Apycula DB or `.gwdb`).
    #[arg(long)]
    db: String,
    /// Exact Gowin part number.
    #[arg(long, default_value = "GW1NR-LV9QN88PC6/I5")]
    part: String,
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
    /// Auto-promote high-fanout clock nets onto dedicated `BUFG` global spines.
    #[arg(long)]
    auto_bufg: bool,
    /// Release GW5A dual-purpose I2C pins as GPIO (`PINCFG.I2C`).
    #[arg(long)]
    i2c_as_gpio: bool,
    /// Release GW5A dual-purpose SSPI pins as GPIO (`PINCFG.SSPI`).
    #[arg(long)]
    sspi_as_gpio: bool,
    /// Release GW2A configuration pins after boot (comma-separated names).
    #[arg(long,requires="fs",value_delimiter=',',value_parser=["mspi","sspi","done","ready"])]
    config_gpio: Vec<String>,
    /// Route unpaired DFF `D` inputs via `SEL{i} -> XD{i}` instead of passthrough `LUT1`s.
    #[arg(long)]
    ff_d_from_sel: bool,
    #[command(flatten)]
    pub(crate) source: SourceArgs,
    #[command(flatten)]
    run: RunArgs,
    #[command(flatten)]
    pub(crate) opt: OptArgs,
}

/// Where the device database came from: parsed text or a `.slmar` cache.
enum LoadedDevice {
    Text(GowinDevice),
    Archived(GowinArchivedDevice),
}

impl LoadedDevice {
    fn db(&self) -> &dyn GowinDb {
        match self {
            Self::Text(d) => d,
            Self::Archived(d) => d,
        }
    }

    fn into_view(self) -> Arc<dyn DeviceView> {
        match self {
            Self::Text(d) => Arc::new(d),
            Self::Archived(d) => Arc::new(d),
        }
    }
}

impl GowinArgs {
    /// Family code: `--family`, else the Apycula DB file name, else `GW1N-9C`.
    fn family_code(&self) -> CliResult<String> {
        let inferred = Path::new(&self.db)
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
    fn load_device(&self, raw: &[u8]) -> CliResult<(LoadedDevice, ArchiveUse)> {
        let is_apycula = self.db.ends_with(APYCULA_SUFFIX);
        let family = self.family_code()?;
        let parse = || -> CliResult<GowinDevice> {
            Ok(if is_apycula {
                GowinDevice::from_apycula_msgpack_xz(raw, &family, &self.part, None)?
            } else {
                GowinDevice::from_gwdb(std::str::from_utf8(raw)?)?
            })
        };
        let Some(path) = self.run.archive.as_deref() else {
            return Ok((LoadedDevice::Text(parse()?), ArchiveUse::TextOnly));
        };
        let digest = if is_apycula {
            apycula_archive_digest(raw, &family, &self.part)
        } else {
            fnv1a_bytes(raw)
        };
        match GowinArchivedDevice::open(path, digest) {
            Ok(dev) => Ok((LoadedDevice::Archived(dev), ArchiveUse::Hit)),
            Err(reason) => {
                eprintln!("siloom gowin: rebuilding archive `{path}` ({reason})");
                let dev = GowinArchivedDevice::write_cache(&parse()?, digest, path)?;
                Ok((LoadedDevice::Archived(dev), ArchiveUse::Rebuilt))
            }
        }
    }
}

pub(crate) fn run(args: GowinArgs) -> CliResult<()> {
    args.source.validate()?;
    let mut paths = vec![args.db.as_str(), args.cst.as_str()];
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
    if args.opt.gpu {
        siloom_route::gpu_warmup_async();
    }

    let t0 = Instant::now();
    let raw = fs::read(&args.db)?;
    let fuses = if args.fs.is_some() {
        Some(siloom_arch_gowin::GowinFuseDb::open_cached(
            &args.family_code()?,
            &raw,
            fuse_path.as_deref(),
        )?)
    } else {
        None
    };
    let (loaded, archive_use) = args.load_device(&raw)?;
    let device = loaded.db();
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
    let mut netlist =
        run::load_design_with_protected(&args.source, &args.opt, frontend, &protected_insts)?;
    if let Some(board) = &args.run.board {
        let top_ports = Some(netlist.top_ports.as_slice());
        check_board(board, &args.cst, Constraints::Cst, top_ports, false)?;
    }
    if args.auto_bufg {
        promote_global_clocks(device, &mut netlist)?;
    }
    let sdc = run::load_sdc(args.run.sdc.as_deref())?;

    let arch = GowinArch::from_device(device);
    let target = Target {
        view,
        arch: &arch,
        lib: &lib,
        packer: &GowinPacker { device, cst: &cst },
    };
    let done = run::implement(&target, &netlist, &sdc, &args.opt, &args.run, |legal| {
        let emitter = GowinEmitter { device };
        let image = if let Some(db) = &fuses {
            use siloom_arch_gowin::ConfigPin;
            let pins = args
                .config_gpio
                .iter()
                .map(|s| match s.as_str() {
                    "done" => ConfigPin::Done,
                    "ready" => ConfigPin::Ready,
                    "mspi" => ConfigPin::Mspi,
                    "sspi" => ConfigPin::Sspi,
                    _ => unreachable!("validated by clap"),
                })
                .collect::<Vec<_>>();
            let config = emitter.configure_with_gpio(view, legal, db, &pins)?;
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
                let verdict = verify_gowin_pnr_json(&netlist, &json, None, Some(&resolver));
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
    }
    done.emission.finish(|| {
        if args.run.report_timing > 0 {
            crate::report::print_timing_paths(
                "gowin",
                loaded.db(),
                &arch,
                packed,
                pr,
                &sdc,
                args.run.report_timing,
            )?;
        }
        if let Some(html_path) = &args.run.html_report {
            crate::report::write_html_report(
                html_path,
                loaded.into_view(),
                Arc::new(arch),
                packed,
                pr,
                &sdc,
            )?;
        }
        Ok(())
    })
}
