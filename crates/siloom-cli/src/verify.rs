//! `siloom verify` and reporting of post-emit equivalence verdicts.

use clap::{Args, Subcommand};
use siloom_flow::FlowResult;
use siloom_ir::Netlist;
use siloom_synth::EquivalenceResult;
use siloom_verify::{Ice40BitDb, Verdict, verify_gowin_pnr_json, verify_ice40_asc};
use std::fs;

#[derive(Debug, Args)]
pub(crate) struct VerifyArgs {
    #[command(subcommand)]
    pub(crate) target: VerifyTarget,
}

#[derive(Debug, Subcommand)]
pub(crate) enum VerifyTarget {
    /// Independently decode an iCE40 `.asc` bitstream and prove equivalence vs. Yosys JSON.
    Ice40 {
        #[arg(long)]
        json: String,
        #[arg(long)]
        asc: String,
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

pub(crate) fn run(args: VerifyArgs) -> FlowResult<()> {
    match args.target {
        VerifyTarget::Ice40 {
            json,
            asc,
            chipdb,
            pcf,
            package,
        } => {
            let reference = Netlist::from_yosys_json(&fs::read_to_string(&json)?, None)?;
            let asc_txt = fs::read_to_string(&asc)?;
            let db = Ice40BitDb::parse(&fs::read_to_string(&chipdb)?)?;
            let pcf_txt = fs::read_to_string(&pcf)?;
            let verdict = verify_ice40_asc(&reference, &asc_txt, &db, &pcf_txt, &package, None);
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
pub(crate) fn report_verdict(target: &str, verdict: &Verdict) -> FlowResult<()> {
    match &verdict.result {
        EquivalenceResult::Verified => {
            println!(
                "siloom verify {target} OK: equivalence verified (coverage={:?})",
                verdict.coverage
            );
            Ok(())
        }
        EquivalenceResult::Counterexample(ce) => {
            Err(format!("siloom verify {target} FAILED: counterexample found ({ce:?})").into())
        }
        EquivalenceResult::NotVerified(reason) => Err(format!(
            "siloom verify {target} NOT VERIFIED ({:?}): {reason}",
            verdict.coverage
        )
        .into()),
    }
}
