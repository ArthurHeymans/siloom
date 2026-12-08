//! `siloom` command-line interface.
#![allow(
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
mod synth;
mod verify;

use clap::{Parser, Subcommand};

/// Result of a CLI subcommand: any stage, I/O, or parse error, reported by `main`.
pub(crate) type CliResult<T> = Result<T, Box<dyn std::error::Error>>;

#[derive(Debug, Parser)]
#[command(
    name = "siloom",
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
    /// Synthesize (optional `--sv`), place, route, and emit `.asc` for Lattice iCE40.
    Ice40(ice40::Ice40Args),
    /// Synthesize (optional `--sv`), place, route, and emit PNR JSON for Gowin.
    Gowin(gowin::GowinArgs),
    /// Synthesize to a primitive netlist for another tool (Xilinx UNISIM Verilog for Vivado).
    Synth(synth::SynthArgs),
    /// Run board-aware electrical & PCB preflight checks on `.cst` or `.pcf` constraints.
    Preflight(preflight::PreflightArgs),
    /// Independently decode emitted `.asc` or Gowin PNR JSON and prove functional equivalence.
    Verify(verify::VerifyArgs),
}

fn run(command: Command) -> CliResult<()> {
    match command {
        Command::Mock => mock::run(),
        Command::Ice40(args) => ice40::run(args),
        Command::Gowin(args) => gowin::run(args),
        Command::Synth(args) => synth::run(args),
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
        assert!(matches!(
            Cli::try_parse_from([
                "siloom",
                "synth",
                "--sv",
                "top.sv",
                "--top",
                "top",
                "--carry",
                "carry4",
                "--blackbox",
                "ram_wrapper",
                "--verify-opt",
                "-o",
                "out.v",
            ])
            .unwrap()
            .command,
            Command::Synth(_)
        ));
        assert!(Cli::try_parse_from(["siloom"]).is_err());
    }

    #[test]
    fn preflight_on_checked_in_constraints_and_verify_on_inline_pnr_json() {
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

        let tmp = std::env::temp_dir().join(format!("siloom_cli_verify_{}", std::process::id()));
        std::fs::create_dir_all(&tmp).expect("create temp dir");
        let gowin_json = r#"{
          "creator": "siloom",
          "modules": {
            "top": {
              "attributes": { "top": "00000000000000000000000000000001" },
              "ports": {
                "a": { "direction": "input", "bits": [2] },
                "b": { "direction": "input", "bits": [3] },
                "y": { "direction": "output", "bits": [4] }
              },
              "cells": {
                "a_ibuf": {
                  "type": "IBUF",
                  "parameters": { "NET_I": "NET", "NET_O": "NET" },
                  "attributes": { "NEXTPNR_BEL": "X0Y1/IOBA" },
                  "port_directions": { "I": "input", "O": "output" },
                  "connections": { "I": [2], "O": [5] }
                },
                "b_ibuf": {
                  "type": "IBUF",
                  "parameters": { "NET_I": "NET", "NET_O": "NET" },
                  "attributes": { "NEXTPNR_BEL": "X0Y2/IOBA" },
                  "port_directions": { "I": "input", "O": "output" },
                  "connections": { "I": [3], "O": [6] }
                },
                "u_nand": {
                  "type": "LUT4",
                  "parameters": { "INIT": "0000111111111111" },
                  "attributes": { "NEXTPNR_BEL": "X1Y1/LUT0" },
                  "port_directions": { "I2": "input", "I3": "input", "F": "output" },
                  "connections": { "I2": [5], "I3": [6], "F": [7] }
                },
                "y_obuf": {
                  "type": "OBUF",
                  "parameters": { "NET_I": "NET", "NET_O": "NET" },
                  "attributes": { "NEXTPNR_BEL": "X0Y3/IOBA" },
                  "port_directions": { "I": "input", "O": "output" },
                  "connections": { "I": [7], "O": [4] }
                }
              },
              "netnames": {
                "a_buf": { "bits": [5], "attributes": { "ROUTING": "X0Y1/O;;1;X1Y1/C0;P_A_TO_C0;1" } },
                "b_buf": { "bits": [6], "attributes": { "ROUTING": "X0Y2/O;;1;X1Y1/D0;P_B_TO_D0;1" } },
                "y_lut": { "bits": [7], "attributes": { "ROUTING": "X1Y1/F0;;1;X0Y3/I;P_F0_TO_Y;1" } },
                "$PACKER_GND": { "bits": [0], "attributes": { "ROUTING": "" } },
                "$PACKER_VCC": { "bits": [1], "attributes": { "ROUTING": "" } }
              }
            }
          }
        }"#;
        let gowin_in = tmp.join("inv_and.json");
        let gowin_pnr = tmp.join("inv_and_pnr.json");
        std::fs::write(&gowin_in, gowin_json).expect("write ref json");
        std::fs::write(&gowin_pnr, gowin_json).expect("write pnr json");
        verify::run(verify::VerifyArgs {
            target: verify::VerifyTarget::Gowin {
                json: gowin_in.to_string_lossy().into_owned(),
                pnr_json: gowin_pnr.to_string_lossy().into_owned(),
                top: None,
            },
        })
        .expect("gowin inv_and post-emit verification should pass");
        let _ = std::fs::remove_dir_all(&tmp);
    }
}
