//! `siloom ice40`: Lattice iCE40 flow emitting `.asc` and native `.bin`.

use crate::CliResult;
use crate::args::{OptArgs, RunArgs, SourceArgs};
use crate::preflight::{Constraints, check_board};
use crate::run::{self, ArchiveUse, Target};
use clap::{Args, ValueEnum};
use siloom_arch_ice40::{
    Ice40Arch, Ice40Device, Ice40Emitter, Ice40Packer, Ice40Pcf, Ice40SpeedGrade,
};
use siloom_archive::{LoadedArchive, fnv1a_bytes};
use siloom_cli::targets::{ice40_boundary_map, ice40_frontend_options};
use siloom_physdb::DeviceView;
use siloom_verify::{AscFile, Ice40BitDb, verify_ice40_config};
use std::fs;
use std::sync::Arc;
use std::time::Instant;

#[derive(Debug, Args)]
#[command(group(clap::ArgGroup::new("output").required(true).multiple(true).args(["asc", "bin"])))]
pub(crate) struct Ice40Args {
    /// Path to IceStorm text chipdb (`chipdb-*.txt`).
    #[arg(long)]
    chipdb: String,
    /// Package name (default: `sg48`).
    #[arg(long, default_value = "sg48")]
    package: String,
    /// Optional speed grade override (`hx`, `lp`, `up5k`).
    #[arg(long, value_enum)]
    speed: Option<Ice40SpeedArg>,
    /// Path to `.pcf` pin constraint file.
    #[arg(long)]
    pcf: String,
    /// Output `.asc` file path.
    #[arg(long)]
    asc: Option<String>,
    /// Output a native single-image SPI bitstream, with or without --asc.
    #[arg(long)]
    bin: Option<String>,
    #[command(flatten)]
    pub(crate) source: SourceArgs,
    #[command(flatten)]
    run: RunArgs,
    #[command(flatten)]
    pub(crate) opt: OptArgs,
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

/// Load the `--archive` cache for `device`, rebuilding it when missing, stale,
/// or built for another part/package/speed grade (delays depend on the grade).
fn open_archive(
    path: &str,
    digest: u64,
    device: &Ice40Device,
) -> CliResult<(LoadedArchive, ArchiveUse)> {
    let loaded = LoadedArchive::from_file_with_digest(path, digest)
        .map_err(|e| e.to_string())
        .and_then(|a| {
            let (meta, want) = (a.meta(), &device.meta);
            if meta.package != want.package
                || meta.part != want.part
                || meta.speed_grade != want.speed_grade
            {
                Err(format!(
                    "archive is for {}/{}/{} but {}/{}/{} was requested",
                    meta.part,
                    meta.package,
                    meta.speed_grade,
                    want.part,
                    want.package,
                    want.speed_grade
                ))
            } else {
                Ok(a)
            }
        });
    match loaded {
        Ok(a) => Ok((a, ArchiveUse::Hit)),
        Err(reason) => {
            if std::path::Path::new(path).exists() {
                eprintln!("siloom ice40: rebuilding archive `{path}` ({reason})");
            }
            let a =
                LoadedArchive::write_cache(device, &Ice40Arch::for_device(device), digest, path)?;
            Ok((a, ArchiveUse::Rebuilt))
        }
    }
}

pub(crate) fn run(args: Ice40Args) -> CliResult<()> {
    args.source.validate()?;
    let mut paths = vec![args.chipdb.as_str(), args.pcf.as_str()];
    if let Some(path) = args.asc.as_deref() {
        args.run
            .validate_output("--asc", path, &args.source, &paths)?;
        paths.push(path);
    }
    if let Some(path) = args.bin.as_deref() {
        args.run
            .validate_output("--bin", path, &args.source, &paths)?;
        paths.push(path);
    }
    args.run.validate_timing_output(&args.source, &paths)?;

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

    let frontend = ice40_frontend_options();
    let lib = frontend.lib.clone();
    let design = run::load_design(
        &args.source,
        &args.run,
        args.opt.effort.into(),
        frontend,
        &[],
    )?;
    let netlist = &design.netlist;
    // Before the archive, which a failed check should not build.
    if let Some(board) = &args.run.board {
        let top_ports = Some(netlist.top_ports.as_slice());
        check_board(board, &args.pcf, Constraints::Pcf, top_ports, false)?;
    }

    let t_arch = Instant::now();
    let digest = fnv1a_bytes(&chipdb_raw);
    let cached = match &args.run.archive {
        Some(path) => Some(open_archive(path, digest, &device)?),
        None => {
            let meta = &device.meta;
            let key = fnv1a_bytes(
                format!(
                    "{digest}:{}:{}:{}",
                    meta.part, meta.package, meta.speed_grade
                )
                .as_bytes(),
            );
            run::archive_path("ice40", key)
                .and_then(|path| open_archive(&path, digest, &device).ok())
        }
    };
    let (archive, archive_use) = match cached {
        Some((a, used)) => (Some(a), used),
        None => (None, ArchiveUse::TextOnly),
    };
    let t_arch = t_arch.elapsed();
    let view: &dyn DeviceView = match &archive {
        Some(a) => a,
        None => &device,
    };

    let pcf_txt = fs::read_to_string(&args.pcf)?;
    let pcf = Ice40Pcf::parse(&pcf_txt)?;
    let sdc = run::load_sdc(args.run.sdc.as_deref())?;

    let arch = Ice40Arch::for_device(&device);
    let target = Target {
        view,
        arch: &arch,
        lib: &lib,
        buffered: None,
        packer: &Ice40Packer {
            device: &device,
            pcf: &pcf,
        },
    };
    let routed = run::route(&target, &design, &sdc, &args.opt)?;
    let done = routed.emit(&args.run, view, &arch, &sdc, |legal| {
        let config = Ice40Emitter { device: &device }.configure(view, legal)?;
        let bin = args.bin.as_ref().map(|_| config.bin()).transpose()?;
        let asc = args.asc.as_ref().map(|_| config.asc());
        if args.run.verify {
            let bit_db = Ice40BitDb::parse(chipdb_txt)?;
            let bmap = ice40_boundary_map(netlist, legal.packed(), legal.pr(), view);
            let bmap = (!bmap.is_empty()).then_some(&bmap);
            let verify = |parsed: AscFile| {
                let verdict =
                    verify_ice40_config(netlist, &parsed, &bit_db, &pcf_txt, &args.package, bmap);
                crate::verify::report_verdict("ice40", &verdict)
            };
            if let Some(text) = &asc {
                verify(AscFile::parse(text)?)?;
            }
            if let Some(bytes) = &bin {
                verify(AscFile::from_bin(bytes, &bit_db)?)?;
            }
        }
        if let (Some(path), Some(text)) = (&args.asc, &asc) {
            fs::write(path, text)?;
        }
        if let (Some(path), Some(bytes)) = (&args.bin, bin) {
            fs::write(path, bytes)?;
        }
        Ok(())
    })?;
    let (packed, pr) = (done.outcome.packed(), done.outcome.pr());
    if let run::Emission::Emitted = &done.emission {
        run::print_summary(
            "ice40",
            &format!("part={} pkg={}", view.meta().part, view.meta().package),
            &format!(
                "text_db_load={}ms archive_load={}ms",
                t_text.as_millis(),
                t_arch.as_millis()
            ),
            &done,
            archive_use,
            t0,
        );
        if let Some(path) = &args.run.summary_json {
            run::write_summary_json(path, "ice40", view.meta(), &done, t0)?;
        }
        if let Some(path) = &args.run.sdf {
            fs::write(path, siloom_sta::export_sdf(view, &arch, packed, pr))?;
        }
        if let Some(path) = &args.run.checkpoint_out {
            siloom_flow::DesignCheckpoint::capture(&done.outcome.legal, &sdc, &done.outcome.report)
                .save(path)?;
        }
    }
    done.emission.finish(|| {
        if args.run.report_timing > 0 {
            let view: &dyn DeviceView = match &archive {
                Some(a) => a,
                None => &device,
            };
            crate::report::print_timing_paths(
                "ice40",
                view,
                &arch,
                packed,
                pr,
                &sdc,
                args.run.report_timing,
            )?;
        }
        if let Some(html_path) = &args.run.html_report {
            let db: Arc<dyn DeviceView> = match archive {
                Some(a) => Arc::new(a),
                None => Arc::new(device),
            };
            crate::report::write_html_report(html_path, db, Arc::new(arch), packed, pr, &sdc)?;
        }
        Ok(())
    })
}
