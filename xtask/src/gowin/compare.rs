//! Alternate two binaries on identical inputs and check the cache contract.
use super::Result;
use regex::Regex;
use serde_json::json;
use sha2::{Digest, Sha256};
use std::{
    collections::BTreeMap,
    fs,
    path::{Path, PathBuf},
    process::Command,
    time::{Instant, SystemTime},
};

#[derive(clap::Args)]
pub(super) struct Options {
    #[arg(long)]
    before: PathBuf,
    #[arg(long)]
    after: PathBuf,
    #[arg(long)]
    json: PathBuf,
    #[arg(long)]
    db: PathBuf,
    #[arg(long)]
    part: String,
    #[arg(long)]
    cst: PathBuf,
    #[arg(long)]
    sdc: Option<PathBuf>,
    #[arg(long)]
    nextpnr: Option<PathBuf>,
    #[arg(long)]
    chipdb: Option<PathBuf>,
    #[arg(long)]
    gpio: bool,
    #[arg(long, default_value_t = 16)]
    threads: usize,
    #[arg(long, default_value_t = 3)]
    repeat: usize,
}

fn timed(cmd: &mut Command) -> Result<(u128, String)> {
    let start = Instant::now();
    let out = cmd.output()?;
    let elapsed = start.elapsed().as_millis();
    if !out.status.success() {
        return Err(format!(
            "{cmd:?}: {}{}",
            String::from_utf8_lossy(&out.stdout),
            String::from_utf8_lossy(&out.stderr)
        )
        .into());
    }
    Ok((elapsed, String::from_utf8(out.stdout)?))
}

fn fields(root: &Path) -> Result<BTreeMap<PathBuf, SystemTime>> {
    let mut entries = BTreeMap::new();
    for dir in fs::read_dir(root.join("siloom/lookahead"))? {
        let dir = dir?;
        if !dir.file_name().to_string_lossy().starts_with("v1-") {
            continue;
        }
        for entry in fs::read_dir(dir.path())? {
            let entry = entry?;
            entries.insert(entry.path(), entry.metadata()?.modified()?);
        }
    }
    Ok(entries)
}

pub(super) fn run(opts: Options) -> Result<()> {
    let work = tempfile::tempdir()?;
    let path = work.path();
    let pnr = path.join("pnr.json");
    let cache = path.join("after-cache");
    let common = |cmd: &mut Command| {
        cmd.arg("--json")
            .arg(&opts.json)
            .arg("--threads")
            .arg(opts.threads.to_string());
        if let Some(sdc) = &opts.sdc {
            cmd.arg("--sdc").arg(sdc);
        }
    };
    let build = |after: bool| -> Result<_> {
        let mut cmd = Command::new(if after { &opts.after } else { &opts.before });
        cmd.env(
            "XDG_CACHE_HOME",
            if after {
                cache.clone()
            } else {
                path.join("before-cache")
            },
        )
        .arg("gowin");
        common(&mut cmd);
        cmd.arg("--db")
            .arg(&opts.db)
            .arg("--part")
            .arg(&opts.part)
            .arg("--cst")
            .arg(&opts.cst)
            .arg("--archive")
            .arg(path.join("device.slmar"))
            .args(["--effort", "fast", "--pnr-json"])
            .arg(&pnr);
        if opts.gpio {
            cmd.args(["--i2c-as-gpio", "--sspi-as-gpio"]);
        }
        if pnr.exists() {
            fs::remove_file(&pnr)?;
        }
        let (ms, log) = timed(&mut cmd)?;
        let hash = Sha256::digest(fs::read(&pnr)?);
        Ok((ms, log, format!("{hash:x}")))
    };
    let (_, _, reference) = build(false)?;
    let metrics = Regex::new(
        r"(?: |\(|,)(cells|nets|pips|hpwl|wns|whs|fmax|place|route|iters|pops|pnr)=(-?\d+)",
    )?;
    let clocks = Regex::new(r"clocks=\[.*?\]")?;
    let mut baseline = BTreeMap::new();
    for i in 0..=opts.repeat {
        for after in [i.is_multiple_of(2), !i.is_multiple_of(2)] {
            if i == 0 && !after {
                continue;
            }
            let case = if i == 0 {
                "cold"
            } else if after {
                "warm"
            } else {
                "before"
            };
            let (ms, log, digest) = build(after)?;
            if digest != reference {
                return Err(format!("{case}: output changed: {digest} != {reference}").into());
            }
            if after {
                let entries = fields(&cache)?;
                if entries.is_empty() || (i > 0 && baseline != entries) {
                    return Err("cache missing or rewritten".into());
                }
                baseline = entries;
            }
            let line = log
                .lines()
                .find(|line| line.contains("siloom gowin OK:"))
                .ok_or("missing summary")?;
            if !line.contains("device=archive-hit") {
                return Err(format!("device archive miss: {line}").into());
            }
            let mut row = json!({"case":case,"run":i,"wall_ms":ms,"sha256":digest});
            for m in metrics.captures_iter(&clocks.replace_all(line, "")) {
                row[&m[1]] = m[2].parse::<i64>()?.into();
            }
            println!("{row}");
        }
    }
    let entry = baseline.keys().next().ok_or("no cached field")?;
    let original = fs::read(entry)?;
    let mut broken = original.clone();
    *broken.first_mut().ok_or("empty field")? ^= 1;
    fs::write(entry, broken)?;
    if build(true)?.2 != reference || fs::read(entry)? != original {
        return Err("failed to restore a corrupt field without changing the route".into());
    }
    if let Some(binary) = &opts.nextpnr {
        let mut cmd = Command::new(binary);
        common(&mut cmd);
        let name = opts
            .db
            .file_name()
            .and_then(|s| s.to_str())
            .ok_or("invalid DB filename")?;
        let report = path.join("timing.json");
        cmd.arg("--device")
            .arg(&opts.part)
            .arg("--vopt")
            .arg(format!(
                "family={}",
                name.strip_suffix(".msgpack.xz").unwrap_or(name)
            ))
            .arg("--vopt")
            .arg(format!("cst={}", opts.cst.display()))
            .arg("--report")
            .arg(&report)
            .arg("--write")
            .arg(&pnr)
            .arg("--timing-allow-fail");
        if let Some(db) = opts.chipdb {
            cmd.arg("--chipdb").arg(db);
        }
        if opts.gpio {
            cmd.args(["--vopt", "i2c_as_gpio", "--vopt", "sspi_as_gpio"]);
        }
        let (ms, _) = timed(&mut cmd)?;
        let doc: serde_json::Value = serde_json::from_slice(&fs::read(report)?)?;
        let clocks = doc.get("fmax").ok_or("missing nextpnr fmax")?;
        println!("{}", json!({"case":"nextpnr","wall_ms":ms,"clocks":clocks}));
    }
    Ok(())
}
