//! Optional post-implementation reports (`--report-timing`, `--html-report`).

use siloom_flow::FlowResult;
use siloom_physdb::{Arch, DeviceView, PackedDesign, PlacedRouted};
use siloom_report::{Design, render_html_report};
use siloom_sta::{SdcConstraints, SourceLoc, StaEngine, TimingPath};
use std::fs;
use std::sync::Arc;

/// Print the `max_paths` worst setup and hold paths with HDL provenance.
pub(crate) fn print_timing_paths(
    label: &str,
    db: &dyn DeviceView,
    arch: &dyn Arch,
    packed: &PackedDesign,
    pr: &PlacedRouted,
    sdc: &SdcConstraints,
    max_paths: usize,
) -> FlowResult<()> {
    let mut sta = StaEngine::default();
    let detailed = sta.full_analyze_detailed(db, arch, packed, pr, sdc, max_paths)?;
    println!(
        "siloom {label} timing details: setup_wns={}ps hold_wns={}ps hold_tns={}ps",
        detailed.report.wns_ps, detailed.details.hold_wns_ps, detailed.details.hold_tns_ps
    );
    for (kind, paths) in [
        ("setup", &detailed.details.setup_paths),
        ("hold", &detailed.details.hold_paths),
    ] {
        if paths.is_empty() {
            continue;
        }
        println!("siloom {label} top {} worst {kind} path(s):", paths.len());
        for (idx, path) in paths.iter().enumerate() {
            print_path(idx, path);
        }
    }
    Ok(())
}

fn format_sources(sources: &[SourceLoc]) -> String {
    if sources.is_empty() {
        String::new()
    } else {
        let joined: Vec<String> = sources.iter().map(ToString::to_string).collect();
        format!(" [{}]", joined.join(", "))
    }
}

/// Print one path; the worst path (`idx == 0`) also lists every stage.
fn print_path(idx: usize, path: &TimingPath) {
    let launch = path.launch_clock.as_deref().unwrap_or("<unclocked>");
    let capture = path.capture_clock.as_deref().unwrap_or("<unclocked>");
    let src = format_sources(&path.endpoint_sources);
    println!(
        "  #{}: slack={}ps arrival={}ps required={}ps ({launch} -> {capture}) endpoint={}{src}",
        idx + 1,
        path.slack_ps,
        path.arrival_ps,
        path.required_ps,
        path.endpoint_name
    );
    if idx != 0 {
        return;
    }
    for stage in &path.stages {
        let port_str = match (&stage.in_port, &stage.out_port) {
            (Some(i), Some(o)) => format!(" .{i}->.{o}"),
            (None, Some(o)) => format!(" .{o}"),
            (Some(i), None) => format!(" .{i}"),
            (None, None) => String::new(),
        };
        let ssrc = format_sources(&stage.sources);
        println!(
            "      arr={}ps (+{}ps cell, +{}ps wire) {} ({}){port_str}{ssrc}",
            stage.arrival_ps,
            stage.cell_delay_ps,
            stage.wire_delay_ps,
            stage.cell_name,
            stage.cell_kind
        );
    }
}

/// Write a self-contained HTML floorplan/timing report to `out_path`.
pub(crate) fn write_html_report(
    out_path: &str,
    db: Arc<dyn DeviceView>,
    arch: Arc<dyn Arch>,
    packed: &PackedDesign,
    pr: &PlacedRouted,
    sdc: &SdcConstraints,
) -> FlowResult<()> {
    let design = Design::new(db, arch, packed.clone(), pr.clone(), sdc.clone())?;
    fs::write(out_path, render_html_report(&design, 10))?;
    println!("siloom: wrote HTML report to `{out_path}`");
    Ok(())
}
