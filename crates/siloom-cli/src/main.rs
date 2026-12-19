//! `siloom` command-line interface.
#![expect(
    clippy::print_stdout,
    clippy::print_stderr,
    reason = "the CLI reports progress and results on stdout/stderr"
)]

mod args;
mod gowin;
mod ice40;
mod mock;
mod preflight;
mod report;
mod run;
mod verify;

use clap::{Parser, Subcommand};

/// Result of a CLI subcommand: any stage, I/O, or parse error, reported by `main`.
pub(crate) type CliResult<T> = Result<T, Box<dyn std::error::Error>>;

#[derive(Debug, Parser)]
#[command(
    name = "siloom",
    version,
    about = "Pure-Rust FPGA synthesis, placement, routing, STA, and verification"
)]
struct Cli {
    #[command(subcommand)]
    command: Command,
}

#[derive(Debug, Subcommand)]
enum Command {
    /// Run a small synthetic mock-grid smoke flow.
    Mock,
    /// Synthesize (optional `--sv`), place, route, and emit `.asc` or `.bin` for Lattice iCE40.
    Ice40(ice40::Ice40Args),
    /// Synthesize (optional `--sv`), place, route, and emit Gowin PNR JSON or `.fs`.
    Gowin(gowin::GowinArgs),
    /// Run board-aware electrical & PCB preflight checks on `.cst` or `.pcf` constraints.
    Preflight(preflight::PreflightArgs),
    /// Independently decode emitted `.asc`, `.bin` or Gowin PNR JSON and prove functional equivalence.
    Verify(verify::VerifyArgs),
}

fn run(command: Command) -> CliResult<()> {
    match command {
        Command::Mock => mock::run(),
        Command::Ice40(args) => ice40::run(args),
        Command::Gowin(args) => gowin::run(args),
        Command::Preflight(args) => preflight::run(args),
        Command::Verify(args) => verify::run(args),
    }
}

/// Report errors with their `Display` text (not `Debug`) and exit with 1.
fn main() -> std::process::ExitCode {
    match run(Cli::parse().command) {
        Ok(()) => std::process::ExitCode::SUCCESS,
        Err(err) => {
            eprintln!("Error: {err}");
            std::process::ExitCode::FAILURE
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use siloom_flow::Effort;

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
            Command::Gowin(g) => {
                assert_eq!(g.source.sv, vec!["blink.sv"]);
                assert_eq!(Effort::from(g.opt.effort), Effort::High);
                assert_eq!(g.opt.threads, 2);
            }
            other => panic!("unexpected command: {other:?}"),
        }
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
            Command::Ice40(_)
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
            Command::Preflight(_)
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
            Command::Verify(_)
        ));
        assert!(Cli::try_parse_from(["siloom"]).is_err());
    }

    #[test]
    fn clap_parses_defines_incdirs_params_seed_and_summary_json() {
        let cli = Cli::try_parse_from([
            "siloom",
            "gowin",
            "--db",
            "GW2A-18C.msgpack.xz",
            "--sv",
            "top.sv",
            "--cst",
            "top.cst",
            "--pnr-json",
            "out.json",
            "-D",
            "FOO=1",
            "-I",
            "rtl/inc",
            "-G",
            "WIDTH=16",
            "--seed",
            "7",
            "--summary-json",
            "summary.json",
        ])
        .unwrap();
        match cli.command {
            Command::Gowin(g) => {
                assert_eq!(
                    g.source.sv_args(),
                    vec![
                        "+define+FOO=1",
                        "+incdir+rtl/inc",
                        "-G",
                        "WIDTH=16",
                        "top.sv",
                    ]
                );
                assert_eq!(g.opt.seed, Some(7));
                assert_eq!(g.run.summary_json.as_deref(), Some("summary.json"));
            }
            other => panic!("unexpected command: {other:?}"),
        }
        let ver = Cli::try_parse_from(["siloom", "--version"]).unwrap_err();
        assert_eq!(ver.kind(), clap::error::ErrorKind::DisplayVersion);
    }

    #[test]
    fn preflight_on_checked_in_constraints() {
        let root = siloom_testkit::devices::repo_root();
        let gowin_cst = root.join("benchmarks/gowin_smoke/tangnano9k.cst");
        preflight::run(preflight::PreflightArgs {
            board: "tangnano9k".into(),
            cst: Some(gowin_cst.to_string_lossy().into_owned()),
            pcf: None,
            strict: false,
        })
        .expect("tangnano9k smoke cst preflight should pass");

        let mch_pcf = root.join("benchmarks/ice40_smoke/mch2022.pcf");
        preflight::run(preflight::PreflightArgs {
            board: "mch2022".into(),
            cst: None,
            pcf: Some(mch_pcf.to_string_lossy().into_owned()),
            strict: false,
        })
        .expect("mch2022 smoke pcf preflight should pass");
    }
}
