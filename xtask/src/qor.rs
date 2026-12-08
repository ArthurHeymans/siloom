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
//! a tolerance and is allowed to improve; `--update-baseline` leaves such a
//! row alone while it passes, so one machine's Yosys does not overwrite the
//! numbers of another's.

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
#[serde(deny_unknown_fields)]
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
    fn metrics(&self) -> Vec<(&'static str, i128, bool)> {
        let mut out = vec![("cells", i128::from(self.cells), false)];
        if let Some(luts) = self.luts {
            out.push(("luts", i128::from(luts), false));
        }
        if let Some(dffs) = self.dffs {
            out.push(("dffs", i128::from(dffs), false));
        }
        out.extend([
            ("nets", i128::from(self.nets), false),
            ("hpwl", i128::from(self.hpwl), false),
            ("total_pips", i128::from(self.total_pips), false),
            ("wns_ps", i128::from(self.wns_ps), true),
            ("fmax_mhz", i128::from(self.fmax_mhz), true),
        ]);
        out
    }
}

/// The first key that occurs twice in `rows`.
fn duplicate_key(rows: &[QorRow]) -> Option<String> {
    rows.iter()
        .enumerate()
        .find(|(i, row)| rows[..*i].iter().any(|earlier| earlier.key() == row.key()))
        .map(|(_, row)| row.name())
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
/// line each. Baseline rows that were not measured are ignored here: a design
/// is skipped when its device database or tools are not installed (see
/// [`unmeasured`]).
pub fn compare(baseline: &[QorRow], measured: &[QorRow]) -> Vec<String> {
    let mut problems = Vec::new();
    for (what, rows) in [("baseline", baseline), ("measured rows", measured)] {
        if let Some(name) = duplicate_key(rows) {
            problems.push(format!("{name}: listed twice in the {what}"));
        }
    }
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
        if base_metrics.len() != row_metrics.len()
            || base_metrics
                .iter()
                .zip(&row_metrics)
                .any(|(b, r)| b.0 != r.0)
        {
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
            let moved = (now - was).unsigned_abs() * 100;
            let allowed = was.unsigned_abs() * u128::from(percent);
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

/// Baseline rows of `suite` that were not measured.
pub fn unmeasured(baseline: &[QorRow], measured: &[QorRow], suite: &str) -> Vec<String> {
    baseline
        .iter()
        .filter(|b| b.suite == suite && !measured.iter().any(|m| m.key() == b.key()))
        .map(QorRow::name)
        .collect()
}

/// `baseline` updated from `measured`, in a stable order: every measured row
/// is replaced or added, except an externally synthesized row that still
/// passes, which keeps its baseline numbers.
pub fn merged(baseline: &[QorRow], measured: &[QorRow]) -> Vec<QorRow> {
    let keeps_baseline = |row: &QorRow| {
        row.external_synthesis
            && baseline.iter().any(|b| b.key() == row.key())
            && compare(baseline, std::slice::from_ref(row)).is_empty()
    };
    let updated: Vec<&QorRow> = measured.iter().filter(|m| !keeps_baseline(m)).collect();
    let mut rows: Vec<QorRow> = baseline
        .iter()
        .filter(|b| !updated.iter().any(|m| m.key() == b.key()))
        .cloned()
        .collect();
    rows.extend(updated.into_iter().cloned());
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

/// How [`gate`] treats one run of a suite.
pub struct Gate<'a> {
    /// `"synthetic"` or `"real"`.
    pub suite: &'a str,
    /// Rewrite the baseline from the measured rows instead of comparing.
    pub update: bool,
    /// Every baseline row of the suite must have been measured.
    pub complete: bool,
    /// The command that updates the baseline, for the failure message.
    pub update_command: &'a str,
}

/// Compare `measured` with the baseline file, or rewrite the file from
/// `measured` when `gate.update` is set.
pub fn gate(
    root: &Path,
    measured: &[QorRow],
    gate: &Gate<'_>,
) -> Result<(), Box<dyn std::error::Error>> {
    if measured.is_empty() {
        return Err("no benchmark design was measured".into());
    }
    if let Some(name) = duplicate_key(measured) {
        return Err(format!("{name}: measured twice").into());
    }
    let path = baseline_file(root);
    if gate.update {
        let baseline = if path.exists() {
            load(root)?
        } else {
            Vec::new()
        };
        if let Some(name) = duplicate_key(&baseline) {
            return Err(format!("{name}: listed twice in {BASELINE_PATH}").into());
        }
        let rows = merged(&baseline, measured);
        let changed = rows.iter().filter(|r| !baseline.contains(r)).count();
        std::fs::write(&path, render(&rows)?)?;
        println!("==> {BASELINE_PATH}: {changed} row(s) changed");
        return Ok(());
    }
    let baseline = load(root)?;
    let mut problems = compare(&baseline, measured);
    if gate.complete {
        for name in unmeasured(&baseline, measured, gate.suite) {
            problems.push(format!("{name}: in the baseline but not measured"));
        }
    }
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
    eprintln!(
        "If the change is intended, run `{}` and commit the file.",
        gate.update_command
    );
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
        let external = |fmax_mhz, luts| QorRow {
            external_synthesis: true,
            ..row("soc", fmax_mhz, luts)
        };
        let synthetic = QorRow {
            suite: "synthetic".into(),
            target: "mock".into(),
            ..row("chain", 500, 4)
        };
        let baseline = [row("b", 80, 20), external(100, 1000), synthetic.clone()];

        // A new row, a changed exact row, and an external row that fails.
        let rows = merged(
            &baseline,
            &[external(120, 2000), row("a", 100, 50), row("b", 81, 20)],
        );
        assert_eq!(
            rows,
            [
                synthetic.clone(),
                row("a", 100, 50),
                row("b", 81, 20),
                external(120, 2000)
            ]
        );
        assert!(compare(&rows, &[external(120, 2000)]).is_empty());

        // An external row that still passes keeps its baseline numbers, so a
        // different Yosys does not overwrite them.
        for passing in [external(140, 700), external(90, 1040)] {
            assert_eq!(
                merged(&baseline, &[passing]),
                [synthetic.clone(), row("b", 80, 20), external(100, 1000)]
            );
        }

        // The file round-trips and keeps one row per line.
        let text = render(&rows).unwrap();
        assert_eq!(text.lines().count(), rows.len() + 2);
        assert_eq!(serde_json::from_str::<Vec<QorRow>>(&text).unwrap(), rows);
        assert!(!text.contains("null") && text.matches("external_synthesis").count() == 1);
        assert!(
            serde_json::from_str::<Vec<QorRow>>(&text.replace("\"hpwl\"", "\"hpwl_typo\""))
                .is_err()
        );
    }

    #[test]
    fn mismatched_metrics_duplicates_and_unmeasured_rows_are_reported() {
        let baseline = [row("a", 100, 50), row("b", 80, 20)];
        // The same number of metrics, but not the same ones.
        let no_luts = QorRow {
            luts: None,
            ..row("a", 100, 50)
        };
        let no_dffs = QorRow {
            dffs: None,
            ..row("a", 100, 50)
        };
        assert_eq!(
            compare(&[no_luts], &[no_dffs]),
            ["real gowin a: the baseline row has different metrics"]
        );

        let twice = [row("a", 100, 50), row("a", 100, 50)];
        assert_eq!(
            compare(&twice, &baseline[..1]),
            ["real gowin a: listed twice in the baseline"]
        );
        assert_eq!(
            compare(&baseline, &twice),
            ["real gowin a: listed twice in the measured rows"]
        );

        // The same design on another target is a different row.
        let ice40 = QorRow {
            target: "ice40".into(),
            ..row("a", 100, 50)
        };
        assert_eq!(
            compare(&baseline, &[ice40]),
            ["real ice40 a: no baseline row"]
        );

        assert_eq!(
            unmeasured(&baseline, &baseline[..1], "real"),
            ["real gowin b"]
        );
        assert!(unmeasured(&baseline, &baseline, "real").is_empty());
        assert!(unmeasured(&baseline, &[], "synthetic").is_empty());
    }

    #[test]
    fn every_metric_is_compared_in_its_own_direction() {
        let base = row("a", 100, 50);
        let cases: [(&str, QorRow, &str); 6] = [
            (
                "dffs",
                QorRow {
                    dffs: Some(7),
                    ..base.clone()
                },
                "dffs 8 -> 7 (better)",
            ),
            (
                "nets",
                QorRow {
                    nets: 41,
                    ..base.clone()
                },
                "nets 40 -> 41 (worse)",
            ),
            (
                "hpwl",
                QorRow {
                    hpwl: 99,
                    ..base.clone()
                },
                "hpwl 100 -> 99 (better)",
            ),
            (
                "total_pips",
                QorRow {
                    total_pips: 201,
                    ..base.clone()
                },
                "total_pips 200 -> 201 (worse)",
            ),
            (
                "wns_ps",
                QorRow {
                    wns_ps: 1001,
                    ..base.clone()
                },
                "wns_ps 1000 -> 1001 (better)",
            ),
            (
                "cells",
                QorRow {
                    cells: 59,
                    ..base.clone()
                },
                "cells 60 -> 59 (better)",
            ),
        ];
        for (metric, changed, expected) in cases {
            assert_eq!(
                compare(std::slice::from_ref(&base), &[changed]),
                [format!("real gowin a: {expected}")],
                "{metric}"
            );
        }
        // Negative slack: closer to zero is better.
        let late = QorRow {
            wns_ps: -500,
            ..base.clone()
        };
        let later = QorRow {
            wns_ps: -600,
            ..base.clone()
        };
        assert_eq!(
            compare(std::slice::from_ref(&late), std::slice::from_ref(&later)),
            ["real gowin a: wns_ps -500 -> -600 (worse)"]
        );
        assert_eq!(
            compare(&[later], &[late]),
            ["real gowin a: wns_ps -600 -> -500 (better)"]
        );
        // The tolerance of an external row rounds in the design's favour only
        // up to the exact bound: 15% of 59 MHz is 8.85.
        let external = |fmax_mhz| QorRow {
            external_synthesis: true,
            ..row("soc", fmax_mhz, 1000)
        };
        assert!(compare(&[external(59)], &[external(51)]).is_empty());
        assert_eq!(compare(&[external(59)], &[external(50)]).len(), 1);
        // A baseline of zero tolerates no growth.
        let zero = QorRow {
            hpwl: 0,
            ..external(59)
        };
        let one = QorRow {
            hpwl: 1,
            ..external(59)
        };
        assert_eq!(compare(&[zero], &[one]).len(), 1);
    }

    #[test]
    fn the_checked_in_baseline_is_canonical() {
        let path = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("..")
            .join(BASELINE_PATH);
        let text = std::fs::read_to_string(&path).unwrap();
        let rows: Vec<QorRow> = serde_json::from_str(&text).unwrap();
        assert!(!rows.is_empty());
        assert_eq!(duplicate_key(&rows), None);
        // Sorted and formatted the way `--update-baseline` writes it.
        assert_eq!(render(&merged(&rows, &[])).unwrap(), text);
    }
}
