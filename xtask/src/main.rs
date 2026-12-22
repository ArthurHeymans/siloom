//! `cargo xtask` — Workspace hygiene, CI, and QoR oracle harness.
//!
//! Subcommands:
//! - `cargo xtask ci`: run the full local/CI gate (fmt, clippy, test, doc, workspace checks,
//!   `bench --fast`, `hw-selftest --dry-run`).
//! - `cargo xtask check-workspace`: structurally verify manifest inheritance, crate dependency
//!   layering, uniform `siloom-arch-*` module skeletons, no vendor-named frontend modules,
//!   `unsafe_code` quarantine, unchanged sources of the Verus proofs, and the fuzz lock file.
//! - `cargo xtask bench [--fast]`: run the synthetic QoR, `archcheck`, equal-budget worker-count
//!   determinism (1T vs 4T), and incremental-STA oracle suite.
//! - `cargo xtask bench --real [--compare-nextpnr]`: QoR and stage timing on real iCE40/Gowin
//!   device databases (see `benchmarks/README.md`).
//! - `cargo xtask bench [--real] --update-baseline`: record the measured QoR in
//!   `benchmarks/qor_baseline.json` instead of comparing against it.
//! - `cargo xtask fuzz [--smoke | --seeds-only] [TARGET...]`: build real-artifact seed corpora
//!   and run the cargo-fuzz targets in `fuzz/` for 60 s each (10 s with `--smoke`).
//! - `cargo xtask hw-selftest`: Tang Nano 9K self-test host verifier (`--dry-run` or `--port`).
#![expect(
    clippy::print_stdout,
    clippy::print_stderr,
    reason = "xtask prints CI and benchmark output"
)]

mod bench;
mod fuzz;
mod gowin;
mod hw_selftest;
mod mirrors;
mod qor;

use serde_json::Value;
use std::collections::BTreeSet;
use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;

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

/// Detect any `#![allow/expect(...unsafe_code...)]` or `#[allow/expect(...unsafe_code...)]`
/// attribute using `syn` AST parsing (immune to comments, raw strings, and formatting variations).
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
            if attr.path().is_ident("allow") || attr.path().is_ident("expect") {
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

    // Generated reports, virtual environments and third-party checkouts under
    // target/ are not repository tooling. Use Git's view, including new files.
    let files = Command::new("git")
        .current_dir(&root)
        .args([
            "ls-files",
            "-z",
            "--cached",
            "--others",
            "--exclude-standard",
        ])
        .output()?;
    if !files.status.success() {
        return Err(format!("git ls-files: {}", String::from_utf8_lossy(&files.stderr)).into());
    }
    for name in files.stdout.split(|&b| b == 0).filter(|s| !s.is_empty()) {
        let path = Path::new(std::ffi::OsStr::new(std::str::from_utf8(name)?));
        let full = root.join(path);
        if !full.is_file() || full.is_symlink() {
            continue;
        }
        let ext = path
            .extension()
            .and_then(|e| e.to_str())
            .unwrap_or_default();
        let script = matches!(ext, "py" | "pyw" | "sh" | "bash" | "zsh" | "ksh" | "fish") || {
            use std::io::Read;
            let mut prefix = [0; 256];
            let n = fs::File::open(&full)?.read(&mut prefix)?;
            let line = prefix[..n]
                .split(|&b| b == b'\n')
                .next()
                .unwrap_or_default();
            line.starts_with(b"#!")
                && String::from_utf8_lossy(line)
                    .split_ascii_whitespace()
                    .any(|token| {
                        let tool = token.rsplit('/').next().unwrap_or_default();
                        tool.starts_with("python")
                            || matches!(tool, "sh" | "bash" | "dash" | "zsh" | "ksh" | "fish")
                    })
        };
        if script {
            violations.push(format!(
                "{}: write repository tooling in Rust under xtask, not Python or shell",
                path.display()
            ));
        }
    }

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
        // Leaf-adjacent crates: the device model and the logic-synthesis core
        // (AIG, LUT mapping, equivalence) only build on the IR, so the
        // frontend, verifier and arch crates do not pull in PnR machinery.
        if matches!(name, "siloom-physdb" | "siloom-synth") {
            for dep in &normal_internal_deps {
                if *dep != "siloom-ir" {
                    violations.push(format!("{name} may only depend on siloom-ir, not `{dep}`"));
                }
            }
        }
        if name == "siloom-testkit" {
            for dep in &normal_internal_deps {
                if !matches!(*dep, "siloom-ir" | "siloom-physdb") {
                    violations.push(format!(
                        "{name} may only depend on siloom-ir/siloom-physdb, not `{dep}`"
                    ));
                }
            }
        }
        // Any non-CLI, non-xtask, non-arch crate is a core library and must not depend on `siloom-arch-*`.
        let is_core = name != "siloom-cli" && name != "xtask" && !name.starts_with("siloom-arch-");
        if is_core {
            for dep in &normal_internal_deps {
                // `siloom-cli`'s library pulls in every architecture crate.
                if dep.starts_with("siloom-arch-") || *dep == "siloom-cli" {
                    violations.push(format!(
                        "core crate `{name}` must not depend on `{dep}` (architecture code)"
                    ));
                }
            }
        }
        // Test helpers are dev-only (xtask is tooling, so it may use them).
        if name != "xtask" && normal_internal_deps.contains(&"siloom-testkit") {
            violations.push(format!(
                "`{name}` may only use siloom-testkit as a dev-dependency"
            ));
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

    // 2. No vendor-named modules in the frontend (vendor primitive stubs live in
    //    the arch crates; see `siloom_synth::generic` for the shared cell set).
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

    // 3. `unsafe_code` quarantine: only `crates/siloom-archive/src/lib.rs` and
    //    `crates/siloom-gpu/src/lib.rs` may allow unsafe_code.
    let mut all_rs = Vec::new();
    collect_rs_files(&root.join("crates"), &mut all_rs)?;
    collect_rs_files(&root.join("xtask/src"), &mut all_rs)?;
    for file in &all_rs {
        let rel = file.strip_prefix(&root).unwrap_or(file);
        let body = fs::read_to_string(file)?;
        let unsafe_ok = rel == Path::new("crates/siloom-archive/src/lib.rs")
            || rel == Path::new("crates/siloom-gpu/src/lib.rs");
        if has_unsafe_code_allow(&body) && !unsafe_ok {
            violations.push(format!(
                "`allow(unsafe_code)` is only permitted in crates/siloom-archive/src/lib.rs or crates/siloom-gpu/src/lib.rs, found in {}",
                rel.display()
            ));
        }

        // 4a. `LegalDesign::unchecked` must never appear in non-test production code.
        let is_test_file = rel.components().any(|c| c.as_os_str() == "tests")
            || rel.file_name().and_then(|s| s.to_str()) == Some("tests.rs")
            || rel == Path::new("crates/siloom-physdb/src/lib.rs")
            || rel == Path::new("xtask/src/main.rs");
        if !is_test_file && has_non_test_unchecked_legal_design(&body) {
            violations.push(format!(
                "`LegalDesign::unchecked` is forbidden outside test code, found in {}",
                rel.display()
            ));
        }
    }

    // 4b. Proof types (`LegalDesign`) must not derive or implement `Deserialize`.
    let physdb_lib = fs::read_to_string(root.join("crates/siloom-physdb/src/lib.rs"))?;
    if legal_design_has_deserialize(&physdb_lib) {
        violations.push(
            "`LegalDesign` must not derive or implement `Deserialize` (proof tokens cannot be deserialized)".into(),
        );
    }

    // 4c. No workspace crate (or root `[workspace.dependencies]`) may enable
    //     `siloom-physdb`'s `testing` feature in normal dependencies or features.
    let root_manifest = fs::read_to_string(root.join("Cargo.toml"))?;
    if let Ok(root_doc) = toml::from_str::<toml::Value>(&root_manifest)
        && let Some(ws_deps) = root_doc
            .get("workspace")
            .and_then(|w| w.get("dependencies"))
            .and_then(toml::Value::as_table)
        && let Some(physdb) = ws_deps.get("siloom-physdb").and_then(toml::Value::as_table)
        && let Some(feats) = physdb.get("features").and_then(toml::Value::as_array)
        && feats.iter().any(|f| f.as_str() == Some("testing"))
    {
        violations.push(
            "root [workspace.dependencies].siloom-physdb must not enable feature `testing`".into(),
        );
    }
    for pkg in packages {
        let name = pkg["name"].as_str().unwrap_or("");
        if let Some(deps) = pkg["dependencies"].as_array() {
            for dep in deps {
                let dep_name = dep["name"].as_str().unwrap_or("");
                let kind = dep["kind"].as_str(); // None == normal dependency
                if dep_name == "siloom-physdb"
                    && kind.is_none()
                    && dep["features"]
                        .as_array()
                        .is_some_and(|fs| fs.iter().any(|f| f.as_str() == Some("testing")))
                {
                    violations.push(format!(
                        "`{name}` enables `siloom-physdb` feature `testing` in normal dependencies (only dev-dependencies allowed)"
                    ));
                }
            }
        }
        if let Some(feats) = pkg["features"].as_object() {
            for (feat_name, targets) in feats {
                if targets.as_array().is_some_and(|arr| {
                    arr.iter()
                        .any(|v| v.as_str() == Some("siloom-physdb/testing"))
                }) {
                    violations.push(format!(
                        "`{name}` feature `{feat_name}` enables `siloom-physdb/testing` (forbidden outside dev-dependencies)"
                    ));
                }
            }
        }
    }

    // 5. The Verus proofs are about copies of production code.
    mirrors::check(&root, &mut violations)?;

    // 6. The fuzz workspace has its own lock file, which `cargo xtask fuzz` and
    //    CI use as it is.
    let fuzz_lock = Command::new("cargo")
        .args(["metadata", "--locked", "--format-version", "1"])
        .current_dir(root.join("fuzz"))
        .output()?;
    if !fuzz_lock.status.success() {
        violations.push(format!(
            "fuzz/Cargo.lock cannot be used as it is; if it is out of date, run \
             `cargo update --workspace` in fuzz/: {}",
            String::from_utf8_lossy(&fuzz_lock.stderr).trim()
        ));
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

fn legal_design_has_deserialize(src: &str) -> bool {
    let Ok(file) = syn::parse_file(src) else {
        return false;
    };
    for item in &file.items {
        match item {
            syn::Item::Struct(s) if s.ident == "LegalDesign" => {
                for attr in &s.attrs {
                    if attr.path().is_ident("derive") {
                        let mut found = false;
                        let _ = attr.parse_nested_meta(|meta| {
                            if meta
                                .path
                                .segments
                                .last()
                                .is_some_and(|seg| seg.ident == "Deserialize")
                            {
                                found = true;
                            }
                            Ok(())
                        });
                        if found {
                            return true;
                        }
                    }
                }
            }
            syn::Item::Impl(imp) => {
                let is_deser = imp
                    .trait_
                    .as_ref()
                    .and_then(|(_, path, _)| path.segments.last())
                    .is_some_and(|seg| seg.ident == "Deserialize");
                let is_legal = match &*imp.self_ty {
                    syn::Type::Path(tp) => tp
                        .path
                        .segments
                        .last()
                        .is_some_and(|seg| seg.ident == "LegalDesign"),
                    _ => false,
                };
                if is_deser && is_legal {
                    return true;
                }
            }
            _ => {}
        }
    }
    false
}

fn is_cfg_test_attr(attrs: &[syn::Attribute]) -> bool {
    attrs.iter().any(|attr| {
        if !attr.path().is_ident("cfg") {
            return false;
        }
        let mut is_test = false;
        let _ = attr.parse_nested_meta(|meta| {
            if meta.path.is_ident("test") {
                is_test = true;
            }
            Ok(())
        });
        is_test
    })
}

fn has_non_test_unchecked_legal_design(src: &str) -> bool {
    if !src.contains("LegalDesign::unchecked") {
        return false;
    }
    let Ok(file) = syn::parse_file(src) else {
        return true;
    };
    use syn::visit::Visit;
    struct Checker {
        found: bool,
    }
    impl<'ast> Visit<'ast> for Checker {
        fn visit_item_mod(&mut self, i: &'ast syn::ItemMod) {
            if is_cfg_test_attr(&i.attrs) {
                return;
            }
            syn::visit::visit_item_mod(self, i);
        }
        fn visit_item_fn(&mut self, i: &'ast syn::ItemFn) {
            if is_cfg_test_attr(&i.attrs) {
                return;
            }
            syn::visit::visit_item_fn(self, i);
        }
        fn visit_expr_path(&mut self, p: &'ast syn::ExprPath) {
            let segs: Vec<String> = p
                .path
                .segments
                .iter()
                .map(|s| s.ident.to_string())
                .collect();
            if segs
                .windows(2)
                .any(|w| w[0] == "LegalDesign" && w[1] == "unchecked")
            {
                self.found = true;
            }
            syn::visit::visit_expr_path(self, p);
        }
    }
    let mut checker = Checker { found: false };
    checker.visit_file(&file);
    checker.found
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
    run_cmd(
        "cargo",
        &[
            "clippy",
            "-p",
            "siloom-gpu",
            "-p",
            "siloom-route",
            "-p",
            "siloom-cli",
            "--features",
            "siloom-cli/gpu",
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
    bench::run_bench(bench::BenchMode::SyntheticFast, &workspace_root())?;
    hw_selftest::run_hw_selftest(std::iter::once("--dry-run".to_owned()))?;
    println!("==> CI OK");
    Ok(())
}

fn find_miri_toolchain() -> Result<String, Box<dyn std::error::Error>> {
    if let Ok(tc) = std::env::var("MIRI_TOOLCHAIN")
        && !tc.is_empty()
    {
        return Ok(tc);
    }
    let out = Command::new("rustup")
        .args(["toolchain", "list"])
        .output()?;
    if !out.status.success() {
        return Err("failed to query `rustup toolchain list`".into());
    }
    let list = String::from_utf8(out.stdout)?;
    for line in list.lines() {
        let tc = line.split_whitespace().next().unwrap_or("");
        if !tc.starts_with("nightly") {
            continue;
        }
        let comps = Command::new("rustup")
            .args(["component", "list", "--installed", "--toolchain", tc])
            .output()?;
        if comps.status.success() && String::from_utf8_lossy(&comps.stdout).contains("miri") {
            return Ok(tc.to_owned());
        }
    }
    Err("no nightly toolchain with `miri` component found; set MIRI_TOOLCHAIN or run `rustup component add --toolchain nightly miri`".into())
}

fn run_miri() -> Result<(), Box<dyn std::error::Error>> {
    let tc = find_miri_toolchain()?;
    let plus_tc = format!("+{tc}");
    run_cmd(
        "cargo",
        &[&plus_tc, "miri", "test", "-p", "siloom-archive"],
        &[("MIRIFLAGS", "-Zmiri-tree-borrows -Zmiri-disable-isolation")],
    )
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mut args = std::env::args().skip(1);
    const USAGE: &str = "Usage: cargo xtask <ci | check-workspace | miri | fuzz [--smoke | --seeds-only] [TARGET...] | bench [--fast | --real [--compare-nextpnr]] [--update-baseline] | gowin <calibrate | fanout | compare | longwire | primer | silicon> ... | hw-selftest <--dry-run | --port <dev>>>";
    let Some(cmd) = args.next() else {
        eprintln!("{USAGE}");
        std::process::exit(2);
    };
    match cmd.as_str() {
        "bench" => {
            let mode = bench::BenchMode::from_args(args).unwrap_or_else(|e| {
                eprintln!("{e}");
                std::process::exit(2);
            });
            bench::run_bench(mode, &workspace_root())
        }
        "gowin" => gowin::run(&args.collect::<Vec<_>>()),
        "check-workspace" => check_workspace(),
        "ci" => run_ci(),
        "miri" => run_miri(),
        "fuzz" => {
            let mut mode = fuzz::Mode::Full;
            let mut targets = Vec::new();
            for arg in args {
                let flag_mode = match arg.as_str() {
                    "--smoke" => fuzz::Mode::Smoke,
                    "--seeds-only" => fuzz::Mode::SeedsOnly,
                    flag if flag.starts_with('-') => {
                        eprintln!("unknown flag `{flag}` (expected `--smoke` or `--seeds-only`)");
                        std::process::exit(2);
                    }
                    _ => {
                        targets.push(arg);
                        continue;
                    }
                };
                if mode != fuzz::Mode::Full {
                    eprintln!("`--smoke` and `--seeds-only` are mutually exclusive");
                    std::process::exit(2);
                }
                mode = flag_mode;
            }
            fuzz::run_fuzz(&workspace_root(), mode, &targets)
        }
        "hw-selftest" => hw_selftest::run_hw_selftest(args),
        other => {
            eprintln!("{USAGE} (got `{other}`)");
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

    #[test]
    fn proof_type_drift_detectors_catch_deserialize_and_non_test_unchecked() {
        assert!(legal_design_has_deserialize(
            "#[derive(Debug, Deserialize)] pub struct LegalDesign {}"
        ));
        assert!(legal_design_has_deserialize(
            "impl<'de> serde::Deserialize<'de> for LegalDesign {}"
        ));
        assert!(!legal_design_has_deserialize(
            "#[derive(Debug, Clone)] pub struct LegalDesign {}"
        ));

        assert!(has_non_test_unchecked_legal_design(
            "fn emit() { let _ = LegalDesign::unchecked(p, r, m); }"
        ));
        assert!(!has_non_test_unchecked_legal_design(
            "#[cfg(test)] mod tests { fn t() { let _ = LegalDesign::unchecked(p, r, m); } }"
        ));
    }
}
