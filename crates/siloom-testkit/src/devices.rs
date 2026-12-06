//! Discovery of real device databases and external tools.
//!
//! | What | Lookup order |
//! |---|---|
//! | iCE40 chipdb | the variable passed in (e.g. `$SILOOM_ICE40_CHIPDB`), `$ICESTORM_INSTALL_PREFIX/share/{icebox,fpga-icestorm/chipdb}`, `/usr/share/...` |
//! | Apycula DB | the variable passed in (e.g. `$SILOOM_GOWIN_DB`), `$APYCULA_DIR`, the installed `apycula` Python package |
//! | PicoRV32 attosoc | `$SILOOM_ATTOSOC_DIR`, then a `nextpnr` checkout next to the repository |
//!
//! Tests skip when a database or tool is missing unless `SILOOM_REQUIRE_REAL_DB=1`
//! (see [`require_real_db`]), which CI sets in the `real-device-e2e` job. Skips
//! go through [`skip_or_fail`] so they are visible in `cargo test` output
//! instead of silently reporting `ok`.

use std::io::Write;
use std::path::{Path, PathBuf};
use std::process::Command;

/// Root of the siloom workspace.
pub fn repo_root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .ancestors()
        .nth(2)
        .expect("siloom-testkit lives under crates/siloom-testkit")
        .to_path_buf()
}

/// Whether missing real device databases or tools must fail instead of skip
/// (`SILOOM_REQUIRE_REAL_DB=1` or `true`).
pub fn require_real_db() -> bool {
    env_flag("SILOOM_REQUIRE_REAL_DB")
}

/// Whether the boolean environment variable `var` is set to `1` or `true`.
pub fn env_flag(var: &str) -> bool {
    std::env::var(var).is_ok_and(|v| v == "1" || v.eq_ignore_ascii_case("true"))
}

/// Give up on the current test because `missing` is unavailable.
///
/// Panics when `required` is set (typically [`require_real_db`]); otherwise
/// prints a `SKIP` line naming the test. The line is written straight to the
/// process stderr so libtest's output capture cannot hide it: an `ok` next to
/// a `SKIP` line means nothing was checked.
#[track_caller]
pub fn skip_or_fail(required: bool, missing: &str) {
    let test = std::thread::current()
        .name()
        .unwrap_or("<unnamed test>")
        .to_owned();
    assert!(!required, "{test}: required but unavailable: {missing}");
    let _ = writeln!(std::io::stderr(), "SKIP {test}: {missing}");
}

fn env_file(var: &str) -> Option<PathBuf> {
    let p = PathBuf::from(std::env::var_os(var)?);
    p.is_file().then_some(p)
}

/// Locate IceStorm `chipdb-<code>.txt` (`code` is e.g. `"5k"` or `"8k"`),
/// preferring the file named by `env_var`.
pub fn find_ice40_chipdb(code: &str, env_var: &str) -> Option<PathBuf> {
    if let Some(p) = env_file(env_var) {
        return Some(p);
    }
    let file = format!("chipdb-{code}.txt");
    let prefixes = std::env::var_os("ICESTORM_INSTALL_PREFIX")
        .map(PathBuf::from)
        .into_iter()
        .chain([PathBuf::from("/usr")]);
    prefixes
        .flat_map(|base| {
            ["share/icebox", "share/fpga-icestorm/chipdb"].map(|rel| base.join(rel).join(&file))
        })
        .find(|p| p.is_file())
}

/// Locate an Apycula device database `<family>.msgpack.xz` (e.g. `"GW1N-9C"`),
/// preferring the file named by `env_var`.
pub fn find_apycula_db(family: &str, env_var: &str) -> Option<PathBuf> {
    if let Some(p) = env_file(env_var) {
        return Some(p);
    }
    let file = format!("{family}.msgpack.xz");
    if let Some(dir) = std::env::var_os("APYCULA_DIR") {
        let p = PathBuf::from(dir).join(&file);
        if p.is_file() {
            return Some(p);
        }
    }
    let out = Command::new("python3")
        .args([
            "-c",
            "import apycula, os; print(os.path.dirname(apycula.__file__))",
        ])
        .output()
        .ok()
        .filter(|o| o.status.success())?;
    let p = PathBuf::from(String::from_utf8_lossy(&out.stdout).trim()).join(file);
    p.is_file().then_some(p)
}

/// Locate nextpnr's PicoRV32 `attosoc` smoketest directory.
pub fn find_attosoc_dir() -> Option<PathBuf> {
    if let Some(p) = std::env::var_os("SILOOM_ATTOSOC_DIR").map(PathBuf::from)
        && p.join("attosoc.v").is_file()
    {
        return Some(p);
    }
    // A `nextpnr` checkout next to the repository, also when running from a
    // `.jj-worktrees/<name>/` workspace two levels deeper.
    let root = repo_root();
    [root.parent(), root.ancestors().nth(3)]
        .into_iter()
        .flatten()
        .map(|p| p.join("nextpnr/ice40/smoketest/attosoc"))
        .find(|dir| dir.join("attosoc.v").is_file())
}

/// Whether executable `name` is on `PATH`.
pub fn tool_in_path(name: &str) -> bool {
    std::env::var_os("PATH")
        .is_some_and(|paths| std::env::split_paths(&paths).any(|dir| dir.join(name).is_file()))
}
