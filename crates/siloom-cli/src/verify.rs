//! `siloom verify` and reporting of post-emit equivalence verdicts.

use crate::CliResult;
use clap::{Args, Subcommand};
use siloom_ir::Netlist;
use siloom_verify::{
    AscFile, Ice40BitDb, Verdict, VerdictOutcome, verify_gowin_pnr_json, verify_ice40_config,
};
use std::fs;

#[derive(Debug, Args)]
pub(crate) struct VerifyArgs {
    #[command(subcommand)]
    pub(crate) target: VerifyTarget,
}

#[derive(Debug, Subcommand)]
pub(crate) enum VerifyTarget {
    /// Independently decode an iCE40 `.asc` or `.bin` bitstream and prove equivalence vs. Yosys JSON.
    Ice40 {
        #[arg(long)]
        json: String,
        #[arg(long, required_unless_present = "bin", conflicts_with = "bin")]
        asc: Option<String>,
        #[arg(long)]
        bin: Option<String>,
        #[arg(long)]
        chipdb: String,
        #[arg(long)]
        pcf: String,
        #[arg(long, default_value = "sg48")]
        package: String,
    },
    /// Independently decode Gowin PNR JSON and prove equivalence vs. pre-PnR Yosys JSON.
    ///
    /// Without a device database only cell endpoints are checked
    /// (`RoutingCoverage::EndpointsOnly`); `siloom gowin --verify` also checks
    /// every routing PIP.
    Gowin {
        #[arg(long)]
        json: String,
        #[arg(long)]
        pnr_json: String,
        #[arg(long)]
        top: Option<String>,
    },
}

pub(crate) fn run(args: VerifyArgs) -> CliResult<()> {
    match args.target {
        VerifyTarget::Ice40 {
            json,
            asc,
            bin,
            chipdb,
            pcf,
            package,
        } => {
            let reference = Netlist::from_yosys_json(&fs::read_to_string(&json)?, None)?;
            let db = Ice40BitDb::parse(&fs::read_to_string(&chipdb)?)?;
            let config = match (asc, bin) {
                (Some(path), None) => AscFile::parse(&fs::read_to_string(path)?)?,
                (None, Some(path)) => AscFile::from_bin(&fs::read(path)?, &db)?,
                _ => return Err("specify one of --asc or --bin".into()),
            };
            let pcf_txt = fs::read_to_string(&pcf)?;
            let verdict = verify_ice40_config(&reference, &config, &db, &pcf_txt, &package, None);
            report_verdict("ice40", &verdict)
        }
        VerifyTarget::Gowin {
            json,
            pnr_json,
            top,
        } => {
            let reference = Netlist::from_yosys_json(&fs::read_to_string(&json)?, None)?;
            let pnr_txt = fs::read_to_string(&pnr_json)?;
            let verdict = verify_gowin_pnr_json(&reference, &pnr_txt, top.as_deref(), None);
            report_verdict("gowin", &verdict)
        }
    }
}

/// Print a successful verdict, or turn a failed one into an error.
pub(crate) fn report_verdict(target: &str, verdict: &Verdict) -> CliResult<()> {
    match &verdict.outcome {
        VerdictOutcome::Proved {
            coverage,
            unmodeled,
        } => {
            if unmodeled.is_empty() {
                println!("siloom verify {target} OK: equivalence verified (coverage={coverage:?})");
            } else {
                println!(
                    "siloom verify {target} OK: equivalence verified (coverage={coverage:?}, unmodeled_boxes={})",
                    unmodeled.len()
                );
            }
            Ok(())
        }
        VerdictOutcome::Refuted(ce) => {
            Err(format!("siloom verify {target} FAILED: counterexample found ({ce:?})").into())
        }
        VerdictOutcome::Inconclusive(reason) => {
            Err(format!("siloom verify {target} NOT VERIFIED: {reason}").into())
        }
    }
}
