//! Self-contained single-file HTML report generator (inline SVG + CSS + vanilla JS).
//!
//! Zero external network or CDN dependencies. All untrusted design strings are
//! escaped via [`escape_html`] and never interpolated into executable JS, CSS,
//! element IDs, or URLs. The bundled `<style>` and `<script>` blocks are
//! authorized via SHA-256 CSP hashes with no `'unsafe-inline'`.

use crate::analysis::{congestion_map, design_summary, permille, timing_report};
use crate::design::Design;
use base64::prelude::{BASE64_STANDARD, Engine as _};
use sha2::{Digest as _, Sha256};
use siloom_physdb::BelId;
use std::fmt::Write as _;

const TILE_PX: usize = 24;

const REPORT_CSS: &str = r#"
:root { color-scheme: dark light; --bg: #0f172a; --card: #1e293b; --fg: #e2e8f0; --muted: #94a3b8; --border: #334155; --accent: #38bdf8; --ok: #4ade80; --bad: #f87171; }
@media (prefers-color-scheme: light) { :root { --bg: #f8fafc; --card: #ffffff; --fg: #0f172a; --muted: #475569; --border: #cbd5e1; --accent: #0284c7; --ok: #16a34a; --bad: #dc2626; } }
* { box-sizing: border-box; }
body { margin: 0; padding: 20px; font-family: ui-sans-serif, system-ui, -apple-system, sans-serif; background: var(--bg); color: var(--fg); line-height: 1.45; }
h1 { margin: 0 0 6px; font-size: 1.35rem; }
h2 { margin: 20px 0 10px; font-size: 1.05rem; }
.sub { color: var(--muted); font-size: 0.9rem; margin-bottom: 16px; }
.cards { display: grid; grid-template-columns: repeat(auto-fit, minmax(140px, 1fr)); gap: 10px; margin-bottom: 18px; }
.card { background: var(--card); border: 1px solid var(--border); border-radius: 8px; padding: 10px 12px; }
.card .k { color: var(--muted); font-size: 0.75rem; text-transform: uppercase; letter-spacing: 0.04em; }
.card .v { font-size: 1.2rem; font-weight: 600; margin-top: 2px; font-variant-numeric: tabular-nums; }
.bad { color: var(--bad); }
.ok { color: var(--ok); }
.controls { display: flex; flex-wrap: wrap; gap: 14px; align-items: center; margin-bottom: 10px; font-size: 0.9rem; }
.legend { display: inline-flex; align-items: center; gap: 6px; color: var(--muted); font-size: 0.8rem; }
.swatch { width: 12px; height: 12px; border-radius: 2px; display: inline-block; }
.sw-bel { background: #38bdf8; }
.sw-wire { background: #ef4444; }
.sw-path { background: #facc15; }
.grid-wrap { background: var(--card); border: 1px solid var(--border); border-radius: 8px; padding: 12px; overflow: auto; }
svg { display: block; max-width: 100%; height: auto; }
#grid rect { fill: transparent; stroke: var(--border); stroke-width: 0.75; }
#grid rect.hl { stroke: #facc15; stroke-width: 2.2; }
#path-line { fill: none; stroke: #facc15; stroke-width: 2.4; stroke-linecap: round; stroke-linejoin: round; pointer-events: none; }
.hidden { display: none; }
table { width: 100%; border-collapse: collapse; background: var(--card); border: 1px solid var(--border); border-radius: 8px; overflow: hidden; font-size: 0.85rem; }
th, td { padding: 8px 10px; border-bottom: 1px solid var(--border); text-align: left; vertical-align: top; font-variant-numeric: tabular-nums; }
th { color: var(--muted); font-weight: 600; }
tbody tr.path-row { cursor: pointer; }
tbody tr.path-row:hover, tbody tr.path-row.active { background: rgba(56, 189, 248, 0.14); }
details summary { cursor: pointer; color: var(--accent); }
.steps { margin: 6px 0 0; padding-left: 16px; font-family: ui-monospace, SFMono-Regular, monospace; font-size: 0.78rem; }
.span { color: var(--muted); }
"#;

const REPORT_JS: &str = r##"
(function(){
  var data = JSON.parse(document.getElementById("siloom-data").textContent);
  var bindToggle = function(cbId, gId) {
    var cb = document.getElementById(cbId);
    var g = document.getElementById(gId);
    if (!cb || !g) return;
    cb.addEventListener("change", function() {
      g.classList.toggle("hidden", !cb.checked);
    });
  };
  bindToggle("toggle-placement", "placement");
  bindToggle("toggle-congestion", "congestion");
  var line = document.getElementById("path-line");
  var rows = document.querySelectorAll("tr.path-row");
  var selectPath = function(idx) {
    var tiles = data.paths[idx] || [];
    var half = data.tile_px / 2;
    document.querySelectorAll("#grid rect.hl").forEach(function(r){ r.classList.remove("hl"); });
    rows.forEach(function(r){ r.classList.toggle("active", Number(r.getAttribute("data-i")) === idx); });
    var pts = [];
    for (var i = 0; i < tiles.length; i++) {
      var x = tiles[i][0], y = tiles[i][1];
      var rect = document.getElementById("t-" + x + "-" + y);
      if (rect) rect.classList.add("hl");
      pts.push((x * data.tile_px + half) + "," + (y * data.tile_px + half));
    }
    if (line) line.setAttribute("points", pts.join(" "));
  };
  rows.forEach(function(row) {
    row.addEventListener("click", function() {
      selectPath(Number(row.getAttribute("data-i")));
    });
  });
  if (data.paths.length > 0) selectPath(0);
})();
"##;

/// Escape HTML text nodes and double-quoted attribute values.
///
/// Maps `&`, `<`, `>`, `"`, `'` to entities and strips C0 control characters
/// other than `\t` and `\n`.
pub fn escape_html(input: &str) -> String {
    let mut out = String::with_capacity(input.len());
    for ch in input.chars() {
        match ch {
            '&' => out.push_str("&amp;"),
            '<' => out.push_str("&lt;"),
            '>' => out.push_str("&gt;"),
            '"' => out.push_str("&quot;"),
            '\'' => out.push_str("&#39;"),
            c if c.is_control() && c != '\t' && c != '\n' => {}
            c => out.push(c),
        }
    }
    out
}

/// Escape serialized JSON for safe embedding inside `<script type="application/json">`.
///
/// Neutralizes `</script>`, `<!--`, and JS line separators U+2028 / U+2029.
pub fn escape_json_for_script(json: &str) -> String {
    let mut out = String::with_capacity(json.len());
    for ch in json.chars() {
        match ch {
            '<' => out.push_str("\\u003c"),
            '>' => out.push_str("\\u003e"),
            '&' => out.push_str("\\u0026"),
            '\u{2028}' => out.push_str("\\u2028"),
            '\u{2029}' => out.push_str("\\u2029"),
            c => out.push(c),
        }
    }
    out
}

/// SHA-256 digest of `data` as used by Content-Security-Policy `'sha256-...'`
/// source expressions.
pub(crate) fn sha256_base64(data: &[u8]) -> String {
    BASE64_STANDARD.encode(Sha256::digest(data))
}

/// Render a self-contained single-file HTML report visualizing the chip tile
/// grid, BEL placement heatmap, routing congestion overlay, and interactive
/// critical-path table.
pub fn render_html_report(design: &Design, top_n: usize) -> String {
    let summary = design_summary(design);
    let timing = timing_report(design, top_n);
    let cong = congestion_map(design, top_n, true);

    let db = &*design.db;
    let nl = &design.packed.netlist;
    let width = usize::from(summary.device.width);
    let height = usize::from(summary.device.height);
    let ntiles = width.saturating_mul(height);

    let mut tile_bel_total = vec![0usize; ntiles];
    for idx in 0..db.num_bels() {
        if let Some(c) = db.bel_coord(BelId(idx as u32)) {
            let ti = usize::from(c.y) * width + usize::from(c.x);
            if ti < ntiles {
                tile_bel_total[ti] += 1;
            }
        }
    }

    let mut tile_cells: Vec<Vec<&str>> = vec![Vec::new(); ntiles];
    for (&cell_id, &bel_id) in &design.pr.cell_to_bel {
        if let (Some(c), Some(cell)) = (db.bel_coord(bel_id), nl.cells.get(cell_id.0 as usize)) {
            let ti = usize::from(c.y) * width + usize::from(c.x);
            if ti < ntiles {
                tile_cells[ti].push(cell.hier_name.as_str());
            }
        }
    }

    let cong_grid = cong.grid.as_deref().unwrap_or(&[]);
    let svg_w = width.max(1) * TILE_PX;
    let svg_h = height.max(1) * TILE_PX;

    let style_hash = sha256_base64(REPORT_CSS.as_bytes());
    let script_hash = sha256_base64(REPORT_JS.as_bytes());

    let mut html = String::with_capacity(16 * 1024);
    let escaped_design = escape_html(&summary.design);
    let escaped_part = escape_html(&summary.device.part);
    let escaped_family = escape_html(&summary.device.family);

    let _ = write!(
        html,
        r#"<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta http-equiv="Content-Security-Policy" content="default-src 'none'; style-src 'sha256-{style_hash}'; script-src 'sha256-{script_hash}'">
<title>Siloom Report - {escaped_design}</title>
<style>{REPORT_CSS}</style>
</head>
<body>
<header>
<h1>Siloom Report: {escaped_design}</h1>
<div class="sub">Device: {escaped_family} / {escaped_part} ({width}&times;{height} tiles) &middot; Cells: {placed}/{total_cells} &middot; Nets: {routed_nets}/{total_nets} ({total_pips} PIPs)</div>
<div class="cards">
<div class="card"><div class="k">WNS</div><div class="v {wns_cls}">{wns} ps</div></div>
<div class="card"><div class="k">TNS</div><div class="v {tns_cls}">{tns} ps</div></div>
<div class="card"><div class="k">Fmax</div><div class="v">{fmax} MHz</div></div>
<div class="card"><div class="k">HPWL</div><div class="v">{hpwl}</div></div>
<div class="card"><div class="k">Peak Tile Util</div><div class="v">{max_util_pct:.1}%</div></div>
</div>
</header>
<section>
<h2>Chip Floorplan &amp; Congestion</h2>
<div class="controls">
<label><input type="checkbox" id="toggle-placement" checked> BEL Placement Heatmap</label>
<label><input type="checkbox" id="toggle-congestion" checked> Routing Congestion Overlay</label>
<span class="legend"><span class="swatch sw-bel"></span>BEL fill</span>
<span class="legend"><span class="swatch sw-wire"></span>Wire util</span>
<span class="legend"><span class="swatch sw-path"></span>Selected critical path</span>
</div>
<div class="grid-wrap">
<svg viewBox="0 0 {svg_w} {svg_h}" width="{svg_w}" height="{svg_h}" role="img" aria-label="Chip tile grid">
<g id="placement">
"#,
        placed = summary.cells.placed,
        total_cells = summary.cells.total,
        routed_nets = summary.nets.routed,
        total_nets = summary.nets.total,
        total_pips = summary.nets.total_pips,
        wns_cls = if timing.wns_ps < 0 { "bad" } else { "ok" },
        wns = timing.wns_ps,
        tns_cls = if timing.tns_ps < 0 { "bad" } else { "ok" },
        tns = timing.tns_ps,
        fmax = timing.fmax_mhz,
        hpwl = summary.hpwl,
        max_util_pct = f64::from(cong.max_utilization_permille) / 10.0,
    );

    for y in 0..height {
        for x in 0..width {
            let ti = y * width + x;
            let used = tile_cells[ti].len();
            if used == 0 {
                continue;
            }
            let total = tile_bel_total[ti].max(1);
            let pm = permille(used, total);
            let opacity = 0.15 + 0.75 * (f64::from(pm) / 1000.0);
            let cell_list = tile_cells[ti]
                .iter()
                .take(8)
                .map(|s| escape_html(s))
                .collect::<Vec<_>>()
                .join(", ");
            let _ = writeln!(
                html,
                "<rect x=\"{}\" y=\"{}\" width=\"{}\" height=\"{}\" fill=\"#38bdf8\" fill-opacity=\"{opacity:.3}\"><title>Tile ({x},{y}) BELs {used}/{total}: {cell_list}</title></rect>",
                x * TILE_PX + 1,
                y * TILE_PX + 1,
                TILE_PX - 2,
                TILE_PX - 2,
            );
        }
    }
    html.push_str("</g>\n<g id=\"congestion\">\n");

    for y in 0..height {
        for x in 0..width {
            let pm = cong_grid
                .get(y)
                .and_then(|row| row.get(x))
                .copied()
                .unwrap_or(0);
            if pm == 0 {
                continue;
            }
            let opacity = 0.12 + 0.78 * (f64::from(pm) / 1000.0);
            let pct = f64::from(pm) / 10.0;
            let _ = writeln!(
                html,
                "<rect x=\"{}\" y=\"{}\" width=\"{}\" height=\"{}\" fill=\"#ef4444\" fill-opacity=\"{opacity:.3}\"><title>Tile ({x},{y}) Wire utilization: {pct:.1}%</title></rect>",
                x * TILE_PX + 4,
                y * TILE_PX + 4,
                TILE_PX - 8,
                TILE_PX - 8,
            );
        }
    }
    html.push_str("</g>\n<g id=\"grid\">\n");

    for y in 0..height {
        for x in 0..width {
            let _ = writeln!(
                html,
                "<rect id=\"t-{x}-{y}\" x=\"{}\" y=\"{}\" width=\"{TILE_PX}\" height=\"{TILE_PX}\"/>",
                x * TILE_PX,
                y * TILE_PX,
            );
        }
    }
    html.push_str("</g>\n<polyline id=\"path-line\" points=\"\"/>\n</svg>\n</div>\n</section>\n");

    html.push_str("<section>\n<h2>Critical Paths</h2>\n<table id=\"paths\">\n<thead><tr><th>#</th><th>Slack (ps)</th><th>Arrival (ps)</th><th>Startpoint</th><th>Endpoint</th><th>Logic / Route (ps)</th><th>Breakdown</th></tr></thead>\n<tbody>\n");
    for path in &timing.paths {
        let slack_cls = if path.slack_ps < 0 { "bad" } else { "ok" };
        let start_str = format!(
            "{}.{}",
            escape_html(&path.startpoint.cell),
            escape_html(&path.startpoint.port)
        );
        let end_str = format!(
            "{}.{}",
            escape_html(&path.endpoint.cell),
            escape_html(&path.endpoint.port)
        );
        let _ = write!(
            html,
            "<tr class=\"path-row\" data-i=\"{}\"><td>{}</td><td class=\"{slack_cls}\">{}</td><td>{}</td><td>{start_str}</td><td>{end_str}</td><td>{} / {}</td><td><details><summary>{} steps</summary><ol class=\"steps\">",
            path.rank,
            path.rank + 1,
            path.slack_ps,
            path.arrival_ps,
            path.logic_delay_ps,
            path.route_delay_ps,
            path.steps.len(),
        );
        for step in &path.steps {
            let kind_lbl = escape_html(step.kind);
            let name_lbl = escape_html(&step.name);
            let span_suffix = step.spans.first().map_or_else(String::new, |sp| {
                format!(
                    " <span class=\"span\">[{}:{}:{}]</span>",
                    escape_html(&sp.file),
                    sp.start_line,
                    sp.start_col
                )
            });
            let _ = write!(
                html,
                "<li>[{kind_lbl}] {name_lbl} (+{} ps, arr {} ps){span_suffix}</li>",
                step.delay_ps, step.arrival_ps
            );
        }
        html.push_str("</ol></details></td></tr>\n");
    }
    html.push_str("</tbody>\n</table>\n</section>\n");

    let path_tiles: Vec<&[(u16, u16)]> = timing.paths.iter().map(|p| p.tiles.as_slice()).collect();
    let payload = serde_json::json!({
        "tile_px": TILE_PX,
        "paths": path_tiles,
    });
    let safe_json = escape_json_for_script(&payload.to_string());

    let _ = writeln!(
        html,
        "<script type=\"application/json\" id=\"siloom-data\">{safe_json}</script>"
    );
    let _ = write!(html, "<script>{REPORT_JS}</script>\n</body>\n</html>\n");

    html
}
