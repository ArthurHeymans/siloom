//! `cargo xtask` — Workspace hygiene, CI, and QoR oracle harness.
//!
//! Subcommands:
//! - `cargo xtask ci`: run the full local/CI gate (fmt, clippy, test, doc, workspace checks, bench).
//! - `cargo xtask check-workspace`: structurally verify manifest inheritance, crate dependency
//!   layering, uniform `siloom-arch-*` module skeletons, frontend vendor-neutrality, and
//!   `unsafe_code` quarantine.
//! - `cargo xtask bench [--fast]`: run the synthetic QoR, `archcheck`, equal-budget worker-count
//!   determinism (1T vs 4T), and incremental-STA oracle suite.
#![allow(clippy::print_stdout, clippy::print_stderr)]

mod hw_selftest;

use serde::Serialize;
use serde_json::Value;
use siloom_ir::{Netlist, PortDir};
use siloom_pack::{MockPacker, Packer};
use siloom_physdb::{ChipDb, MockArch, PlacedRouted, archcheck};
use siloom_place::{BaselinePlacer, Placer};
use siloom_route::RouterCtx;
use siloom_sta::{SdcConstraints, StaEngine, TimingEngine};
use std::collections::BTreeSet;
use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;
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
    thread_deterministic_ok: bool,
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
    const ROUTE_ITERS: usize = 64;
    let arch = MockArch;
    let sdc = SdcConstraints::parse_subset("create_clock -period 10.0 clk")?;
    let raw = synthetic_chain(name, depth)?;

    let t0 = Instant::now();
    let packed = MockPacker.pack(&raw, db)?;
    let state = BaselinePlacer.place(db, &arch, &packed, 42)?;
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
    let elapsed_us = t0.elapsed().as_micros();

    // Oracle 1: independent archcheck.
    let archcheck_ok = archcheck(db, &arch, &packed, &pr_1t).is_ok();

    // Oracle 2: equal-budget worker-count determinism (same parallel quadrant algorithm, 1T vs 4T).
    let state2 = BaselinePlacer.place(db, &arch, &packed, 42)?;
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
    let mut sta = StaEngine::default();
    let full = sta.full_analyze(db, &arch, &packed, &pr_1t, &sdc)?;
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
        cells: packed.netlist.cells.len(),
        nets: packed.netlist.nets.len(),
        hpwl: state.hpwl(db, &packed.netlist),
        wns_ps: full.wns_ps,
        fmax_mhz: full.fmax_mhz,
        archcheck_ok,
        thread_deterministic_ok,
        inc_sta_mutated_ok,
        canonical_fnv1a_hash: format!("{h1:016x}"),
        hardware_oracle: "not_verified",
        elapsed_us,
    })
}

fn run_bench(fast: bool) -> Result<(), Box<dyn std::error::Error>> {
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

fn workspace_root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .expect("xtask lives directly under workspace root")
        .to_path_buf()
}

fn collect_rs_files(dir: &Path, out: &mut Vec<PathBuf>) -> Result<(), Box<dyn std::error::Error>> {
    if !dir.exists() {
        return Ok(());
    }
    for entry in fs::read_dir(dir)? {
        let path = entry?.path();
        if path.is_dir() {
            collect_rs_files(&path, out)?;
        } else if path.extension().and_then(|e| e.to_str()) == Some("rs") {
            out.push(path);
        }
    }
    Ok(())
}

/// Structurally validate a workspace member's `Cargo.toml` via `toml::Value`.
fn validate_manifest_toml(name: &str, manifest_txt: &str, violations: &mut Vec<String>) {
    let doc: toml::Value = match toml::from_str(manifest_txt) {
        Ok(v) => v,
        Err(err) => {
            violations.push(format!("{name}: invalid Cargo.toml ({err})"));
            return;
        }
    };

    let pkg = doc.get("package").and_then(toml::Value::as_table);
    for field in ["version", "edition", "license"] {
        let inherited = pkg
            .and_then(|p| p.get(field))
            .and_then(toml::Value::as_table)
            .and_then(|t| t.get("workspace"))
            .and_then(toml::Value::as_bool)
            == Some(true);
        if !inherited {
            violations.push(format!(
                "{name}: Cargo.toml missing `{field}.workspace = true`"
            ));
        }
    }

    let lints_inherited = doc
        .get("lints")
        .and_then(toml::Value::as_table)
        .and_then(|t| t.get("workspace"))
        .and_then(toml::Value::as_bool)
        == Some(true);
    if !lints_inherited {
        violations.push(format!(
            "{name}: Cargo.toml missing `[lints] workspace = true`"
        ));
    }

    let check_dep_table = |section_label: &str,
                           deps: &toml::map::Map<String, toml::Value>,
                           out: &mut Vec<String>| {
        for (dep_name, spec) in deps {
            if let Some(path) = spec
                .as_table()
                .and_then(|t| t.get("path"))
                .and_then(toml::Value::as_str)
                && path.starts_with("../siloom-")
            {
                out.push(format!(
                        "{name}: [{section_label}].{dep_name} uses relative `path = \"{path}\"` instead of `.workspace = true`"
                    ));
            }
        }
    };

    for section in ["dependencies", "dev-dependencies", "build-dependencies"] {
        if let Some(deps) = doc.get(section).and_then(toml::Value::as_table) {
            check_dep_table(section, deps, violations);
        }
    }
    if let Some(targets) = doc.get("target").and_then(toml::Value::as_table) {
        for (cfg, target_tbl) in targets {
            let Some(tbl) = target_tbl.as_table() else {
                continue;
            };
            for section in ["dependencies", "dev-dependencies", "build-dependencies"] {
                if let Some(deps) = tbl.get(section).and_then(toml::Value::as_table) {
                    check_dep_table(&format!("target.{cfg}.{section}"), deps, violations);
                }
            }
        }
    }
}

/// Detect any `#![allow(...unsafe_code...)]` or `#[allow(...unsafe_code...)]` attribute
/// using `syn` AST parsing (immune to comments, raw strings, and formatting variations).
fn has_unsafe_code_allow(src: &str) -> bool {
    use syn::visit::{self, Visit};

    struct UnsafeAllowFinder {
        found: bool,
    }

    impl<'ast> Visit<'ast> for UnsafeAllowFinder {
        fn visit_attribute(&mut self, attr: &'ast syn::Attribute) {
            if self.found {
                return;
            }
            if attr.path().is_ident("allow") {
                let _ = attr.parse_nested_meta(|meta| {
                    if meta.path.is_ident("unsafe_code") {
                        self.found = true;
                    }
                    Ok(())
                });
            }
            visit::visit_attribute(self, attr);
        }
    }

    let Ok(file) = syn::parse_file(src) else {
        return false;
    };
    let mut finder = UnsafeAllowFinder { found: false };
    finder.visit_file(&file);
    finder.found
}

/// Check via `syn` AST whether `lib.rs` declares an external `mod <mod_name>;` item.
fn lib_declares_module(src: &str, mod_name: &str) -> bool {
    let Ok(file) = syn::parse_file(src) else {
        return false;
    };
    file.items.iter().any(|item| {
        matches!(
            item,
            syn::Item::Mod(m) if m.ident == mod_name && m.content.is_none()
        )
    })
}

/// Mechanically enforce workspace structure, dependency layering, and hygiene.
fn check_workspace() -> Result<(), Box<dyn std::error::Error>> {
    let root = workspace_root();
    let mut violations: Vec<String> = Vec::new();

    // 1. Query `cargo metadata --no-deps` for authoritative workspace graph.
    let output = Command::new("cargo")
        .args(["metadata", "--no-deps", "--format-version", "1"])
        .current_dir(&root)
        .output()?;
    if !output.status.success() {
        return Err(format!(
            "cargo metadata failed: {}",
            String::from_utf8_lossy(&output.stderr)
        )
        .into());
    }
    let meta: Value = serde_json::from_slice(&output.stdout)?;
    let packages = meta["packages"]
        .as_array()
        .ok_or("cargo metadata missing packages array")?;

    let member_names: BTreeSet<String> = packages
        .iter()
        .filter_map(|p| p["name"].as_str().map(str::to_owned))
        .collect();

    for pkg in packages {
        let name = pkg["name"].as_str().unwrap_or("");
        let manifest_path = PathBuf::from(pkg["manifest_path"].as_str().unwrap_or(""));
        let manifest_txt = fs::read_to_string(&manifest_path)?;

        // 1a. Structural TOML manifest inheritance checks.
        validate_manifest_toml(name, &manifest_txt, &mut violations);

        // 1b. Dependency layering rules (normal workspace dependencies).
        let normal_internal_deps: Vec<&str> = pkg["dependencies"]
            .as_array()
            .into_iter()
            .flatten()
            .filter(|d| d["kind"].is_null())
            .filter_map(|d| d["name"].as_str())
            .filter(|d| member_names.contains(*d))
            .collect();

        if name == "siloom-ir" && !normal_internal_deps.is_empty() {
            violations.push(format!(
                "siloom-ir must be the leaf IR crate, but depends on: {normal_internal_deps:?}"
            ));
        }
        if name == "siloom-physdb" {
            for dep in &normal_internal_deps {
                if *dep != "siloom-ir" {
                    violations.push(format!(
                        "siloom-physdb may only depend on siloom-ir, not `{dep}`"
                    ));
                }
            }
        }
        // Any non-CLI, non-xtask, non-arch crate is a core library and must not depend on `siloom-arch-*`.
        let is_core = name != "siloom-cli" && name != "xtask" && !name.starts_with("siloom-arch-");
        if is_core {
            for dep in &normal_internal_deps {
                if dep.starts_with("siloom-arch-") {
                    violations.push(format!(
                        "core crate `{name}` must not depend on architecture crate `{dep}`"
                    ));
                }
            }
        }
        if name.starts_with("siloom-arch-") {
            for dep in &normal_internal_deps {
                if dep.starts_with("siloom-arch-")
                    || *dep == "siloom-cli"
                    || *dep == "siloom-frontend"
                {
                    violations.push(format!(
                        "architecture crate `{name}` must not depend on `{dep}`"
                    ));
                }
            }

            // 1c. Uniform `siloom-arch-*` module skeleton (non-empty and declared in lib.rs).
            let crate_dir = manifest_path.parent().expect("manifest has parent dir");
            let lib_path = crate_dir.join("src/lib.rs");
            let lib_txt = fs::read_to_string(&lib_path).unwrap_or_default();
            for mod_name in ["device", "arch", "pack", "emit"] {
                let mod_path = crate_dir.join(format!("src/{mod_name}.rs"));
                let non_empty = fs::read_to_string(&mod_path)
                    .map(|s| !s.trim().is_empty())
                    .unwrap_or(false);
                if !non_empty {
                    violations.push(format!(
                        "architecture crate `{name}` missing non-empty `src/{mod_name}.rs`"
                    ));
                }
                if !lib_declares_module(&lib_txt, mod_name) {
                    violations.push(format!(
                        "architecture crate `{name}` src/lib.rs does not declare `mod {mod_name};`"
                    ));
                }
            }
        }
    }

    // 2. Frontend must stay free of vendor-specific stub files.
    let mut frontend_files = Vec::new();
    collect_rs_files(
        &root.join("crates/siloom-frontend/src"),
        &mut frontend_files,
    )?;
    for file in &frontend_files {
        let rel = file.strip_prefix(&root).unwrap_or(file);
        let fname = file.file_name().and_then(|s| s.to_str()).unwrap_or("");
        if fname.contains("gowin") || fname.contains("ice40") {
            violations.push(format!(
                "siloom-frontend must not contain vendor-specific file `{}`",
                rel.display()
            ));
        }
    }

    // 3. `unsafe_code` quarantine: only `crates/siloom-archive/src/lib.rs` may allow unsafe_code.
    let mut all_rs = Vec::new();
    collect_rs_files(&root.join("crates"), &mut all_rs)?;
    collect_rs_files(&root.join("xtask/src"), &mut all_rs)?;
    for file in &all_rs {
        let rel = file.strip_prefix(&root).unwrap_or(file);
        let body = fs::read_to_string(file)?;
        if has_unsafe_code_allow(&body) && rel != Path::new("crates/siloom-archive/src/lib.rs") {
            violations.push(format!(
                "`allow(unsafe_code)` is only permitted in crates/siloom-archive/src/lib.rs, found in {}",
                rel.display()
            ));
        }
    }

    if !violations.is_empty() {
        eprintln!(
            "workspace hygiene check failed ({} violation(s)):",
            violations.len()
        );
        for v in &violations {
            eprintln!("  - {v}");
        }
        return Err("workspace hygiene violations found".into());
    }

    println!(
        "workspace hygiene check: OK ({} crates verified)",
        packages.len()
    );
    Ok(())
}

fn run_cmd(
    program: &str,
    args: &[&str],
    envs: &[(&str, &str)],
) -> Result<(), Box<dyn std::error::Error>> {
    println!("==> {program} {}", args.join(" "));
    let mut cmd = Command::new(program);
    cmd.args(args).current_dir(workspace_root());
    for &(k, v) in envs {
        cmd.env(k, v);
    }
    let status = cmd.status()?;
    if !status.success() {
        return Err(format!(
            "command `{program} {}` exited with {status}",
            args.join(" ")
        )
        .into());
    }
    Ok(())
}

fn run_ci() -> Result<(), Box<dyn std::error::Error>> {
    run_cmd("cargo", &["fmt", "--all", "--", "--check"], &[])?;
    run_cmd(
        "cargo",
        &[
            "clippy",
            "--workspace",
            "--all-targets",
            "--locked",
            "--",
            "-D",
            "warnings",
        ],
        &[],
    )?;
    run_cmd("cargo", &["test", "--workspace", "--locked"], &[])?;
    run_cmd(
        "cargo",
        &["doc", "--workspace", "--no-deps", "--locked"],
        &[("RUSTDOCFLAGS", "-D warnings")],
    )?;
    check_workspace()?;
    run_bench(true)?;
    hw_selftest::run_hw_selftest(std::iter::once("--dry-run".to_owned()))?;
    println!("==> CI OK");
    Ok(())
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mut args = std::env::args().skip(1);
    let cmd = args.next().unwrap_or_else(|| "bench".into());
    match cmd.as_str() {
        "bench" => {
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
            run_bench(fast)
        }
        "check-workspace" => check_workspace(),
        "ci" => run_ci(),
        "hw-selftest" => hw_selftest::run_hw_selftest(args),
        other => {
            eprintln!(
                "Usage: cargo xtask <ci | check-workspace | bench [--fast] | hw-selftest --dry-run | --port <dev>> (got `{other}`)"
            );
            std::process::exit(2);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn manifest_validator_accepts_inherited_and_rejects_faked_lints_or_relative_paths() {
        let good = r#"
[package]
name = "siloom-demo"
version.workspace = true
edition.workspace = true
license.workspace = true

[dependencies]
siloom-ir.workspace = true

[lints]
workspace = true
"#;
        let mut violations = Vec::new();
        validate_manifest_toml("siloom-demo", good, &mut violations);
        assert!(
            violations.is_empty(),
            "unexpected violations: {violations:?}"
        );

        // Own [lints] table without workspace = true must fail even though
        // `version.workspace = true` appears earlier in the file.
        let fake_lints = r#"
[package]
name = "siloom-demo"
version.workspace = true
edition.workspace = true
license.workspace = true

[dependencies]
siloom-ir = { path = "../siloom-ir" }

[lints.rust]
unsafe_code = "allow"
"#;
        let mut bad = Vec::new();
        validate_manifest_toml("siloom-demo", fake_lints, &mut bad);
        assert_eq!(bad.len(), 2, "expected 2 violations, got: {bad:?}");
    }

    #[test]
    fn unsafe_code_allow_detector_catches_multiline_and_grouped_and_ignores_comments_and_strings() {
        assert!(has_unsafe_code_allow("#![allow(unsafe_code)]"));
        assert!(has_unsafe_code_allow(
            "#[allow /* reason */ (\n  dead_code,\n  unsafe_code\n)]\nfn f() {}"
        ));
        assert!(!has_unsafe_code_allow(
            "// #[allow(unsafe_code)]\n/* #[allow(unsafe_code)] */\nconst S: &str = r#\"#[allow(unsafe_code)]\"#;"
        ));
        assert!(lib_declares_module("mod device;\npub mod pack;", "device"));
        assert!(!lib_declares_module("// mod device;\n", "device"));
    }
}
