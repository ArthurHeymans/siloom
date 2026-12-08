//! Quality-of-results baseline for `cargo xtask bench`.
//!
//! `benchmarks/qor_baseline.json` records the size, wirelength and timing of
//! every benchmark design. The bench compares what it measures against that
//! file and fails on a difference, so a change in QoR shows up in a pull
//! request as a change to the baseline file instead of passing unnoticed.
//!
//! Siloom is deterministic, so a design that siloom synthesizes itself must
//! match its row exactly; an improvement fails too, until the baseline is
//! updated with `--update-baseline`. A design synthesized by an external tool
//! (Yosys) depends on that tool's version, so its row only has to stay within
//! a tolerance and is allowed to improve.

use serde::{Deserialize, Serialize};
use std::fmt::Write as _;
use std::path::{Path, PathBuf};

/// Path of the baseline file relative to the workspace root.
pub const BASELINE_PATH: &str = "benchmarks/qor_baseline.json";

/// Allowed loss of Fmax on an externally synthesized design.
const EXTERNAL_FMAX_DROP_PERCENT: u64 = 15;
/// Allowed growth in cells, LUTs, flip-flops and nets on such a design.
const EXTERNAL_AREA_GROWTH_PERCENT: u64 = 5;
/// Allowed growth in wirelength and routing PIPs on such a design.
const EXTERNAL_ROUTE_GROWTH_PERCENT: u64 = 10;

/// The QoR of one benchmark design.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct QorRow {
    /// `"synthetic"` (mock grid) or `"real"` (real device database).
    pub suite: String,
    /// `"mock"`, `"ice40"` or `"gowin"`.
    pub target: String,
    pub design: String,
    pub cells: u64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub luts: Option<u64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub dffs: Option<u64>,
    pub nets: u64,
    pub hpwl: u64,
    pub total_pips: u64,
    pub wns_ps: i64,
    pub fmax_mhz: u64,
    /// The netlist comes from an external synthesis tool, so the row is
    /// compared with a tolerance instead of exactly.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub external_synthesis: bool,
}

impl QorRow {
    fn key(&self) -> (&str, &str, &str) {
        (&self.suite, &self.target, &self.design)
    }

    fn name(&self) -> String {
        format!("{} {} {}", self.suite, self.target, self.design)
    }

    /// `(name, value, higher_is_better)` of every metric the row has.
    fn metrics(&self) -> Vec<(&'static str, i64, bool)> {
        let count = |v: u64| i64::try_from(v).unwrap_or(i64::MAX);
        let mut out = vec![("cells", count(self.cells), false)];
        if let Some(luts) = self.luts {
            out.push(("luts", count(luts), false));
        }
        if let Some(dffs) = self.dffs {
            out.push(("dffs", count(dffs), false));
        }
        out.extend([
            ("nets", count(self.nets), false),
            ("hpwl", count(self.hpwl), false),
            ("total_pips", count(self.total_pips), false),
            ("wns_ps", self.wns_ps, true),
            ("fmax_mhz", count(self.fmax_mhz), true),
        ]);
        out
    }
}

/// How far `metric` of an externally synthesized design may move in the bad
/// direction, in percent of the baseline; `None` if it is not gated.
fn external_tolerance_percent(metric: &str) -> Option<u64> {
    match metric {
        "fmax_mhz" => Some(EXTERNAL_FMAX_DROP_PERCENT),
        "cells" | "luts" | "dffs" | "nets" => Some(EXTERNAL_AREA_GROWTH_PERCENT),
        "hpwl" | "total_pips" => Some(EXTERNAL_ROUTE_GROWTH_PERCENT),
        // Slack depends on the constraints; Fmax already covers timing.
        _ => None,
    }
}

/// Differences between `measured` and `baseline` that fail the gate, one
/// line each. Baseline rows that were not measured are ignored: a design is
/// skipped when its device database or tools are not installed.
pub fn compare(baseline: &[QorRow], measured: &[QorRow]) -> Vec<String> {
    let mut problems = Vec::new();
    for row in measured {
        let Some(base) = baseline.iter().find(|b| b.key() == row.key()) else {
            problems.push(format!("{}: no baseline row", row.name()));
            continue;
        };
        if base.external_synthesis != row.external_synthesis {
            problems.push(format!(
                "{}: the baseline row disagrees on external_synthesis",
                row.name()
            ));
            continue;
        }
        let base_metrics = base.metrics();
        let row_metrics = row.metrics();
        if base_metrics.len() != row_metrics.len() {
            problems.push(format!(
                "{}: the baseline row has different metrics",
                row.name()
            ));
            continue;
        }
        for (&(metric, was, higher_is_better), &(_, now, _)) in
            base_metrics.iter().zip(&row_metrics)
        {
            if was == now {
                continue;
            }
            let worse = (now > was) != higher_is_better;
            let verdict = if worse { "worse" } else { "better" };
            if !base.external_synthesis {
                problems.push(format!(
                    "{}: {metric} {was} -> {now} ({verdict})",
                    row.name()
                ));
                continue;
            }
            let Some(percent) = external_tolerance_percent(metric) else {
                continue;
            };
            // Compare `|now - was| * 100` with `|was| * percent` to stay in integers.
            let moved = (i128::from(now) - i128::from(was)).unsigned_abs() * 100;
            let allowed = i128::from(was).unsigned_abs() * u128::from(percent);
            if worse && moved > allowed {
                problems.push(format!(
                    "{}: {metric} {was} -> {now} (worse by more than {percent}%)",
                    row.name()
                ));
            }
        }
    }
    problems
}

/// `baseline` with every measured row replaced or added, in a stable order.
pub fn merged(baseline: &[QorRow], measured: &[QorRow]) -> Vec<QorRow> {
    let mut rows: Vec<QorRow> = baseline
        .iter()
        .filter(|b| !measured.iter().any(|m| m.key() == b.key()))
        .cloned()
        .collect();
    rows.extend(measured.iter().cloned());
    // Synthetic rows first, then by target and design.
    rows.sort_by(|a, b| (a.suite != "synthetic", a.key()).cmp(&(b.suite != "synthetic", b.key())));
    rows
}

fn baseline_file(root: &Path) -> PathBuf {
    root.join(BASELINE_PATH)
}

fn load(root: &Path) -> Result<Vec<QorRow>, Box<dyn std::error::Error>> {
    let path = baseline_file(root);
    let text = std::fs::read_to_string(&path)
        .map_err(|e| format!("cannot read {}: {e}", path.display()))?;
    serde_json::from_str(&text).map_err(|e| format!("cannot parse {}: {e}", path.display()).into())
}

/// One row per line, so a QoR change reads as a short diff.
fn render(rows: &[QorRow]) -> Result<String, serde_json::Error> {
    let mut out = String::from("[\n");
    for (i, row) in rows.iter().enumerate() {
        let comma = if i + 1 == rows.len() { "" } else { "," };
        let _ = writeln!(out, "  {}{comma}", serde_json::to_string(row)?);
    }
    out.push_str("]\n");
    Ok(out)
}

/// Compare `measured` with the baseline file, or rewrite the file from
/// `measured` when `update` is set.
pub fn gate(
    root: &Path,
    measured: &[QorRow],
    update: bool,
    update_command: &str,
) -> Result<(), Box<dyn std::error::Error>> {
    if update {
        let path = baseline_file(root);
        let baseline = if path.exists() {
            load(root)?
        } else {
            Vec::new()
        };
        std::fs::write(&path, render(&merged(&baseline, measured))?)?;
        println!("==> wrote {} row(s) to {BASELINE_PATH}", measured.len());
        return Ok(());
    }
    let problems = compare(&load(root)?, measured);
    if problems.is_empty() {
        println!(
            "==> QoR matches {BASELINE_PATH} ({} design(s))",
            measured.len()
        );
        return Ok(());
    }
    eprintln!("QoR differs from {BASELINE_PATH}:");
    for problem in &problems {
        eprintln!("  {problem}");
    }
    eprintln!("If the change is intended, run `{update_command}` and commit the file.");
    Err(format!("{} QoR difference(s) from {BASELINE_PATH}", problems.len()).into())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn row(design: &str, fmax_mhz: u64, luts: u64) -> QorRow {
        QorRow {
            suite: "real".into(),
            target: "gowin".into(),
            design: design.into(),
            cells: luts + 10,
            luts: Some(luts),
            dffs: Some(8),
            nets: 40,
            hpwl: 100,
            total_pips: 200,
            wns_ps: 1000,
            fmax_mhz,
            external_synthesis: false,
        }
    }

    #[test]
    fn exact_rows_fail_on_any_change_and_say_which_way() {
        let baseline = [row("a", 100, 50), row("b", 80, 20)];
        assert!(compare(&baseline, &baseline).is_empty());
        // Measuring only some designs is fine.
        assert!(compare(&baseline, &baseline[..1]).is_empty());

        let slower = compare(&baseline, &[row("a", 99, 50)]);
        assert_eq!(slower, ["real gowin a: fmax_mhz 100 -> 99 (worse)"]);
        let faster = compare(&baseline, &[row("a", 101, 50)]);
        assert_eq!(faster, ["real gowin a: fmax_mhz 100 -> 101 (better)"]);
        let bigger = compare(&baseline, &[row("b", 80, 21)]);
        assert_eq!(
            bigger,
            [
                "real gowin b: cells 30 -> 31 (worse)",
                "real gowin b: luts 20 -> 21 (worse)"
            ]
        );
        let mut negative_slack = row("a", 100, 50);
        negative_slack.wns_ps = -5;
        assert_eq!(
            compare(&baseline, &[negative_slack]),
            ["real gowin a: wns_ps 1000 -> -5 (worse)"]
        );
    }

    #[test]
    fn a_design_without_a_baseline_row_fails() {
        let baseline = [row("a", 100, 50)];
        assert_eq!(
            compare(&baseline, &[row("new", 100, 50)]),
            ["real gowin new: no baseline row"]
        );
        let mut other_suite = row("a", 100, 50);
        other_suite.suite = "synthetic".into();
        assert_eq!(compare(&baseline, &[other_suite]).len(), 1);
        let mut no_luts = row("a", 100, 50);
        no_luts.luts = None;
        assert_eq!(
            compare(&baseline, &[no_luts]),
            ["real gowin a: the baseline row has different metrics"]
        );
    }

    #[test]
    fn external_rows_only_fail_when_worse_than_the_tolerance() {
        let external = |fmax_mhz, luts| QorRow {
            external_synthesis: true,
            ..row("soc", fmax_mhz, luts)
        };
        let baseline = [external(100, 1000)];
        // Better in every metric, by a lot.
        let better = QorRow {
            hpwl: 50,
            total_pips: 90,
            ..external(140, 700)
        };
        assert!(compare(&baseline, &[better]).is_empty());
        // Worse, but inside the tolerance: 15% Fmax, 5% area.
        assert!(compare(&baseline, &[external(85, 1050)]).is_empty());
        // Slack is not gated on these rows.
        let slack = QorRow {
            wns_ps: -900,
            ..external(100, 1000)
        };
        assert!(compare(&baseline, &[slack]).is_empty());
        // Just outside.
        assert_eq!(
            compare(&baseline, &[external(84, 1000)]),
            ["real gowin soc: fmax_mhz 100 -> 84 (worse by more than 15%)"]
        );
        assert_eq!(
            compare(&baseline, &[external(100, 1051)]),
            [
                "real gowin soc: cells 1010 -> 1061 (worse by more than 5%)",
                "real gowin soc: luts 1000 -> 1051 (worse by more than 5%)"
            ]
        );
        let routed = QorRow {
            total_pips: 221,
            ..external(100, 1000)
        };
        assert_eq!(
            compare(&baseline, &[routed]),
            ["real gowin soc: total_pips 200 -> 221 (worse by more than 10%)"]
        );
        // The bench and the baseline must agree on which rows are external.
        assert_eq!(
            compare(&baseline, &[row("soc", 100, 1000)]),
            ["real gowin soc: the baseline row disagrees on external_synthesis"]
        );
    }

    #[test]
    fn update_replaces_measured_rows_and_keeps_the_rest() {
        let mut external = row("soc", 100, 1000);
        external.external_synthesis = true;
        let mut synthetic = row("chain", 500, 4);
        synthetic.suite = "synthetic".into();
        synthetic.target = "mock".into();
        let baseline = [row("b", 80, 20), external.clone(), synthetic.clone()];

        let mut remeasured = row("soc", 120, 900);
        remeasured.external_synthesis = true;
        let rows = merged(&baseline, &[remeasured.clone(), row("a", 100, 50)]);
        assert_eq!(
            rows,
            [
                synthetic,
                row("a", 100, 50),
                row("b", 80, 20),
                remeasured.clone()
            ]
        );
        assert!(compare(&rows, &[remeasured]).is_empty());

        // The file round-trips and keeps one row per line.
        let text = render(&rows).unwrap();
        assert_eq!(text.lines().count(), rows.len() + 2);
        assert_eq!(serde_json::from_str::<Vec<QorRow>>(&text).unwrap(), rows);
    }
}
