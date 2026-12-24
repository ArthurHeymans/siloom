//! `cargo xtask fuzz`: build seed corpora from real artifacts, then run every
//! cargo-fuzz target in `fuzz/`.
//!
//! Seeds are regenerated into `target/fuzz-seeds/<target>/` on every run and
//! never checked in. They come from:
//! - checked-in `benchmarks/` inputs (Verilog, SDC, PCF, CST, ASC, Yosys JSON),
//!   plus the PicoRV32 core from the nextpnr `attosoc` smoketest when present;
//! - Yosys `synth_ice40`/`synth_gowin` JSON of the benchmark designs;
//! - excerpts of the IceStorm chipdbs and Apycula databases on this machine;
//! - `ChipArchive`/`GowinNamesArchive` bytes of the devices those Apycula
//!   excerpts load as.
//!
//! A missing database or tool drops its seeds with a `SKIP` line, or fails
//! under `SILOOM_REQUIRE_REAL_DB=1`.

use rmpv::Value;
use siloom_arch_gowin::{GowinArch, GowinDevice, GowinNamesArchive};
use siloom_archive::ChipArchive;
use siloom_testkit::devices::{
    find_apycula_db, find_attosoc_dir, find_ice40_chipdb, require_real_db, tool_in_path,
};
use std::collections::{BTreeMap, BTreeSet};
use std::fs;
use std::io::Cursor;
use std::path::{Path, PathBuf};
use std::process::Command;

type Res<T> = Result<T, Box<dyn std::error::Error>>;

const TARGETS: &[&str] = &[
    "fuzz_archive",
    "fuzz_yosys_json",
    "fuzz_sdc",
    "fuzz_pcf",
    "fuzz_cst",
    "fuzz_asc",
    "fuzz_sv",
    "fuzz_gwdb",
    "fuzz_apycula",
    "fuzz_gowin_names",
    "fuzz_ice40_chipdb",
];

/// IceStorm chipdbs excerpted into `fuzz_ice40_chipdb` seeds, each with the
/// variable that overrides that one device's path (the 5k and 8k names match
/// the real-device tests).
const ICE40_CHIPDBS: &[(&str, &str)] = &[
    ("384", "SILOOM_ICE40_CHIPDB_384"),
    ("1k", "SILOOM_ICE40_CHIPDB_1K"),
    ("5k", "SILOOM_ICE40_CHIPDB"),
    ("8k", "SILOOM_ICE40_CHIPDB_8K"),
];
/// Apycula families excerpted into `fuzz_apycula` seeds (GW5A exercises the
/// family-specific import paths), each with its per-device override variable.
const APYCULA_FAMILIES: &[(&str, &str)] = &[
    ("GW1NZ-1", "SILOOM_GOWIN_DB_1NZ1"),
    ("GW1N-9C", "SILOOM_GOWIN_DB"),
    ("GW2A-18C", "SILOOM_GOWIN_DB_2A18C"),
    ("GW5A-25A", "SILOOM_GOWIN_DB_5A25A"),
];

/// Chipdb excerpt: the first `EXCERPT_BLOCKS` sections of each `.kind`, each
/// cut to `EXCERPT_LINES` lines.
const EXCERPT_BLOCKS: usize = 2;
const EXCERPT_LINES: usize = 64;
/// Apycula excerpt: top-left `APY_GRID` x `APY_GRID` tiles, every nested map
/// or array cut to `APY_ITEMS` entries.
const APY_GRID: usize = 4;
const APY_ITEMS: usize = 8;
/// libFuzzer's default input length cap (`kMaxSaneLen`).
const LIBFUZZER_MAX_LEN: u64 = 1 << 20;

/// What `cargo xtask fuzz` does after building the seed corpora.
#[derive(Clone, Copy, PartialEq, Eq)]
pub enum Mode {
    /// Fuzz each target for 60 s.
    Full,
    /// Fuzz each target for 10 s.
    Smoke,
    /// Only write `target/fuzz-seeds/`, for running `cargo fuzz` by hand.
    SeedsOnly,
}

/// Build seeds, then fuzz `targets` (all when empty). Runs every requested
/// target and fails at the end if any of them found a crash.
pub fn run_fuzz(root: &Path, mode: Mode, targets: &[String]) -> Res<()> {
    if let Some(bad) = targets.iter().find(|t| !TARGETS.contains(&t.as_str())) {
        return Err(format!("unknown fuzz target `{bad}` (expected one of {TARGETS:?})").into());
    }
    // `cargo fuzz run` has no `--locked`; fail here instead of letting it
    // rewrite a stale `fuzz/Cargo.lock`.
    let status = Command::new("cargo")
        .args(["fetch", "--locked", "--manifest-path", "fuzz/Cargo.toml"])
        .current_dir(root)
        .status()?;
    if !status.success() {
        return Err("fuzz/Cargo.lock is out of date".into());
    }
    let seeds = root.join("target/fuzz-seeds");
    build_seeds(root, &seeds)?;
    let max_time = match mode {
        Mode::Full => "-max_total_time=60",
        Mode::Smoke => "-max_total_time=10",
        Mode::SeedsOnly => return Ok(()),
    };
    let mut failed = Vec::new();
    let selected = TARGETS
        .iter()
        .filter(|&&t| targets.is_empty() || targets.iter().any(|s| s == t));
    for &target in selected {
        let corpus = root.join("fuzz/corpus").join(target);
        fs::create_dir_all(&corpus)?;
        let seed_dir = seeds.join(target);
        // libFuzzer caps inputs at 1 MiB unless told otherwise and truncates
        // larger seeds, so raise the cap to the largest seed when needed.
        let mut largest = 0;
        for entry in fs::read_dir(&seed_dir)? {
            largest = largest.max(entry?.metadata()?.len());
        }
        let max_len = (largest > LIBFUZZER_MAX_LEN).then(|| format!("-max_len={largest}"));
        println!("==> cargo +nightly fuzz run {target}");
        let status = Command::new("cargo")
            .args(["+nightly", "fuzz", "run", target])
            .arg(&corpus)
            .arg(&seed_dir)
            .args(["--", max_time, "-timeout=30"])
            .args(max_len)
            .current_dir(root)
            .status()?;
        if !status.success() {
            failed.push(target);
        }
    }
    if failed.is_empty() {
        Ok(())
    } else {
        Err(format!(
            "fuzz targets failed: {} (crash inputs under fuzz/artifacts/)",
            failed.join(", ")
        )
        .into())
    }
}

struct Seeds {
    dir: PathBuf,
    count: BTreeMap<&'static str, usize>,
}

impl Seeds {
    fn add(&mut self, target: &'static str, name: &str, bytes: &[u8]) -> Res<()> {
        let dir = self.dir.join(target);
        fs::create_dir_all(&dir)?;
        fs::write(dir.join(name), bytes)?;
        *self.count.entry(target).or_default() += 1;
        Ok(())
    }
}

fn missing(what: &str) -> Res<()> {
    if require_real_db() {
        return Err(format!("fuzz seeds: required but unavailable: {what}").into());
    }
    eprintln!("SKIP fuzz seeds: {what}");
    Ok(())
}

fn build_seeds(root: &Path, out: &Path) -> Res<()> {
    if out.exists() {
        fs::remove_dir_all(out)?;
    }
    let mut seeds = Seeds {
        dir: out.to_path_buf(),
        count: BTreeMap::new(),
    };
    for &target in TARGETS {
        fs::create_dir_all(out.join(target))?;
    }
    benchmark_seeds(root, &mut seeds)?;
    ice40_seeds(&mut seeds)?;
    gowin_seeds(&mut seeds)?;
    for &target in TARGETS {
        let n = seeds.count.get(target).copied().unwrap_or(0);
        println!("    {target}: {n} seeds");
    }
    Ok(())
}

fn seed_name(root: &Path, path: &Path) -> String {
    path.strip_prefix(root)
        .unwrap_or(path)
        .to_string_lossy()
        .replace('/', "__")
}

fn benchmark_seeds(root: &Path, seeds: &mut Seeds) -> Res<()> {
    let mut files = Vec::new();
    collect_files(&root.join("benchmarks"), &mut files)?;
    let mut designs = Vec::new();
    for path in &files {
        let target = match path.extension().and_then(|e| e.to_str()) {
            Some("v" | "sv") => {
                designs.push(path.clone());
                let flow = if path.starts_with(root.join("benchmarks/ice40_smoke")) {
                    "ice40"
                } else {
                    "gowin"
                };
                let mut seed = format!("{flow}\n\n").into_bytes();
                seed.extend_from_slice(&fs::read(path)?);
                seeds.add("fuzz_sv", &seed_name(root, path), &seed)?;
                continue;
            }
            Some("sdc") => "fuzz_sdc",
            Some("pcf") => "fuzz_pcf",
            Some("cst") => "fuzz_cst",
            Some("asc") => "fuzz_asc",
            Some("json") => "fuzz_yosys_json",
            _ => continue,
        };
        seeds.add(target, &seed_name(root, path), &fs::read(path)?)?;
    }

    match find_attosoc_dir() {
        // `attosoc.v` itself uses constructs the frontend rejects; the CPU
        // core elaborates and reaches lowering.
        Some(dir) => {
            let mut seed = b"ice40\npicorv32\n".to_vec();
            seed.extend_from_slice(&fs::read(dir.join("picorv32.v"))?);
            seeds.add("fuzz_sv", "attosoc__picorv32.v", &seed)?;
        }
        None => missing("nextpnr attosoc sources")?,
    }

    if !tool_in_path("yosys") {
        return missing("yosys (Yosys JSON seeds)");
    }
    let tmp = std::env::temp_dir().join(format!("siloom_fuzz_seeds_{}", std::process::id()));
    fs::create_dir_all(&tmp)?;
    for design in &designs {
        let synths: &[&str] = if design.starts_with(root.join("benchmarks/ice40_smoke")) {
            &["synth_ice40"]
        } else if design.ends_with("gw5a_pll_rom.sv") {
            // Yosys 0.52, which CI has, cannot parse its own GW5A cell library.
            continue;
        } else if design.starts_with(root.join("benchmarks/gowin_smoke")) {
            &["synth_gowin"]
        } else {
            &["synth_ice40", "synth_gowin"]
        };
        for &synth in synths {
            let json = tmp.join("design.json");
            let out = Command::new("yosys")
                .args(["-q", "-p"])
                .arg(format!(
                    "read_verilog -sv {}; {synth} -json {}",
                    design.display(),
                    json.display()
                ))
                .output()?;
            if !out.status.success() {
                let _ = fs::remove_dir_all(&tmp);
                return Err(format!(
                    "yosys {synth} failed on {}: {}",
                    design.display(),
                    String::from_utf8_lossy(&out.stderr)
                )
                .into());
            }
            let name = format!("{}__{synth}.json", seed_name(root, design));
            seeds.add("fuzz_yosys_json", &name, &fs::read(&json)?)?;
        }
    }
    fs::remove_dir_all(&tmp)?;
    Ok(())
}

fn collect_files(dir: &Path, out: &mut Vec<PathBuf>) -> Res<()> {
    let mut entries: Vec<PathBuf> = fs::read_dir(dir)?
        .map(|e| e.map(|e| e.path()))
        .collect::<Result<_, _>>()?;
    entries.sort();
    for path in entries {
        if path.is_dir() {
            collect_files(&path, out)?;
        } else {
            out.push(path);
        }
    }
    Ok(())
}

fn ice40_seeds(seeds: &mut Seeds) -> Res<()> {
    for &(code, env_var) in ICE40_CHIPDBS {
        let Some(path) = find_ice40_chipdb(code, env_var) else {
            missing(&format!("iCE40 chipdb-{code}.txt"))?;
            continue;
        };
        let text = fs::read_to_string(&path)?;
        let Some(package) = first_pins_package(&text) else {
            return Err(format!("{} has no `.pins` section", path.display()).into());
        };
        let seed = format!("{package}\n{}", chipdb_excerpt(&text));
        seeds.add(
            "fuzz_ice40_chipdb",
            &format!("chipdb-{code}"),
            seed.as_bytes(),
        )?;
    }
    Ok(())
}

fn first_pins_package(chipdb: &str) -> Option<&str> {
    chipdb
        .lines()
        .find_map(|l| l.strip_prefix(".pins "))
        .map(str::trim)
}

/// Keep the first [`EXCERPT_BLOCKS`] sections of each `.kind`, each cut to
/// [`EXCERPT_LINES`] lines, so every section grammar appears in a few KiB.
fn chipdb_excerpt(chipdb: &str) -> String {
    let mut seen: BTreeMap<&str, usize> = BTreeMap::new();
    let mut out = String::new();
    let (mut keep, mut lines) = (false, 0);
    for line in chipdb.lines() {
        if line.starts_with('#') {
            continue;
        }
        if let Some(rest) = line.strip_prefix('.') {
            let kind = rest.split_whitespace().next().unwrap_or("");
            let n = seen.entry(kind).or_default();
            *n += 1;
            keep = *n <= EXCERPT_BLOCKS;
            lines = 0;
        }
        if keep && lines < EXCERPT_LINES {
            out.push_str(line);
            out.push('\n');
            lines += 1;
        }
    }
    out
}

fn gowin_seeds(seeds: &mut Seeds) -> Res<()> {
    for &(family, env_var) in APYCULA_FAMILIES {
        let Some(path) = find_apycula_db(family, env_var) else {
            missing(&format!("Apycula {family}.msgpack.xz"))?;
            continue;
        };
        let mut raw = Vec::new();
        lzma_rs::xz_decompress(&mut Cursor::new(fs::read(&path)?), &mut raw)?;
        let root = rmpv::decode::read_value(&mut raw.as_slice())?;
        let (part, excerpt) = apycula_excerpt(&root)
            .ok_or_else(|| format!("{}: unexpected Apycula layout", path.display()))?;
        let mut payload = Vec::new();
        rmpv::encode::write_value(&mut payload, &excerpt)?;
        let mut seed = format!("{family}\n{part}\n").into_bytes();
        seed.extend_from_slice(&payload);
        seeds.add("fuzz_apycula", family, &seed)?;

        // Whole-device archives are megabytes, past libFuzzer's 1 MiB input
        // cap, so the archive loaders get the device built from the excerpt.
        let mut xz = Vec::new();
        lzma_rs::xz_compress(&mut payload.as_slice(), &mut xz)?;
        let dev = GowinDevice::from_apycula_msgpack_xz(&xz, family, &part, None)
            .map_err(|e| format!("{family} excerpt is not a loadable device: {e}"))?;
        let arch = GowinArch::from_device(&dev);
        let archive = ChipArchive::from_device_view(&dev, &arch, 0).to_bytes()?;
        seeds.add("fuzz_archive", &format!("{family}.slmar"), &archive)?;
        let names = GowinNamesArchive::from_device(&dev, 0)?.to_bytes()?;
        seeds.add("fuzz_gowin_names", &format!("{family}.gwnames"), &names)?;
    }
    Ok(())
}

fn map_get<'a>(map: &'a [(Value, Value)], key: &str) -> Option<&'a Value> {
    map.iter()
        .find(|(k, _)| k.as_str() == Some(key))
        .map(|(_, v)| v)
}

/// Shrink a decoded Apycula root map to the top-left [`APY_GRID`] tiles, the
/// tile types and `extra_func` entries they use, the first part's package and
/// pinout, and
/// [`APY_ITEMS`] entries per nested collection. Returns `(part, excerpt)`.
fn apycula_excerpt(root: &Value) -> Option<(String, Value)> {
    let entries = root.as_map()?;
    let (part, pkg_entry) = map_get(entries, "packages")?.as_map()?.first()?;
    let part = part.as_str()?.to_owned();
    let pkg_tuple = pkg_entry.as_array()?;
    let (pkg, variant) = (pkg_tuple.first()?.as_str()?, pkg_tuple.get(1)?.as_str()?);

    let grid: Vec<Value> = map_get(entries, "grid")?
        .as_array()?
        .iter()
        .take(APY_GRID)
        .map(|row| {
            Some(Value::Array(
                row.as_array()?.iter().take(APY_GRID).cloned().collect(),
            ))
        })
        .collect::<Option<_>>()?;
    let used_types: BTreeSet<i64> = grid
        .iter()
        .filter_map(Value::as_array)
        .flatten()
        .filter_map(Value::as_i64)
        .collect();

    let excerpt = entries
        .iter()
        .map(|(k, v)| {
            let v = match k.as_str() {
                Some("grid") => Value::Array(grid.clone()),
                Some("packages") => {
                    Value::Map(vec![(Value::from(part.as_str()), pkg_entry.clone())])
                }
                Some("tiles") => Value::Map(
                    v.as_map()?
                        .iter()
                        .filter(|(t, _)| t.as_i64().is_some_and(|t| used_types.contains(&t)))
                        .map(|(t, tile)| (t.clone(), truncate(tile)))
                        .collect(),
                ),
                Some("extra_func") => Value::Map(
                    v.as_map()?
                        .iter()
                        .filter(|(rc, _)| {
                            rc.as_array().is_some_and(|rc| {
                                rc.iter()
                                    .all(|x| x.as_u64().is_some_and(|x| x < APY_GRID as u64))
                            })
                        })
                        .map(|(rc, f)| (rc.clone(), truncate(f)))
                        .collect(),
                ),
                Some("pinout") => {
                    let pins = map_get(map_get(v.as_map()?, variant)?.as_map()?, pkg)?;
                    Value::Map(vec![(
                        Value::from(variant),
                        Value::Map(vec![(Value::from(pkg), truncate(pins))]),
                    )])
                }
                _ => truncate(v),
            };
            Some((k.clone(), v))
        })
        .collect::<Option<_>>()?;
    Some((part, Value::Map(excerpt)))
}

fn truncate(v: &Value) -> Value {
    match v {
        Value::Array(a) => Value::Array(a.iter().take(APY_ITEMS).map(truncate).collect()),
        Value::Map(m) => Value::Map(
            m.iter()
                .take(APY_ITEMS)
                .map(|(k, v)| (k.clone(), truncate(v)))
                .collect(),
        ),
        other => other.clone(),
    }
}
