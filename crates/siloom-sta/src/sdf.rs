//! IEEE 1497 Standard Delay Format (SDF 3.0) back-annotation exporter.

use siloom_ir::{Netlist, PortDir, Signal};
use siloom_physdb::{
    ArcStart, Arch, ClockEdge, DelayPair, DeviceView, PackedDesign, PlacedRouted, WireId,
};
use std::collections::{BTreeMap, VecDeque};
use std::fmt::Write as _;

/// Format a `DelayPair` as an SDF `(min:typ:max)` triplet in picoseconds.
fn fmt_triplet(d: DelayPair) -> String {
    let min = d.min.0;
    let max = d.max.0;
    let typ = min + (max - min) / 2;
    format!("({min}:{typ}:{max})")
}

/// Escape an SDF identifier if it contains non-identifier characters.
fn escape_sdf_ident(s: &str) -> String {
    let mut out = String::with_capacity(s.len());
    for ch in s.chars() {
        if ch.is_ascii_alphanumeric() || matches!(ch, '_' | '/' | '$') {
            out.push(ch);
        } else {
            out.push('\\');
            out.push(ch);
        }
    }
    out
}

/// Compute exact driver-to-sink wire delays `(min, max)` along `pr.net_pips`
/// for a single net, matching `StaEngine`.
fn net_wire_delays(
    db: &dyn DeviceView,
    pr: &PlacedRouted,
    drv_wire: WireId,
    pips: &[siloom_physdb::PipId],
) -> BTreeMap<WireId, DelayPair> {
    let mut adj: BTreeMap<WireId, Vec<(WireId, DelayPair)>> = BTreeMap::new();
    for &pid in pips {
        if let (Some(u), Some(v)) = (db.pip_src(pid), db.pip_dst(pid)) {
            let dp = db.pip_delay(pid).unwrap_or_default();
            adj.entry(u).or_default().push((v, dp));
        }
    }
    let mut delays: BTreeMap<WireId, DelayPair> = BTreeMap::new();
    delays.insert(drv_wire, DelayPair::default());
    let mut q = VecDeque::from([drv_wire]);
    while let Some(u) = q.pop_front() {
        let cur = delays[&u];
        if let Some(edges) = adj.get(&u) {
            for &(v, dp) in edges {
                if let std::collections::btree_map::Entry::Vacant(e) = delays.entry(v) {
                    e.insert(DelayPair {
                        min: siloom_physdb::DelayPs(cur.min.0.saturating_add(dp.min.0)),
                        max: siloom_physdb::DelayPs(cur.max.0.saturating_add(dp.max.0)),
                    });
                    q.push_back(v);
                }
            }
        }
    }
    let _ = pr;
    delays
}

fn cell_clock_port<'a>(
    arch: &dyn Arch,
    nl: &'a Netlist,
    cell: &siloom_ir::Cell,
    pin_name: &str,
) -> Option<&'a str> {
    let kind = nl.interner.resolve(cell.kind);
    let preferred = arch.pin_clock_port(kind, pin_name);
    let mut first = None;
    for p in &cell.ports {
        if p.dir == PortDir::Input {
            let pname = nl.interner.resolve(p.port);
            if arch.is_clock_port(kind, pname) {
                if preferred == Some(pname) {
                    return Some(pname);
                }
                if first.is_none() {
                    first = Some(pname);
                }
            }
        }
    }
    first
}

/// Export an IEEE 1497 SDF 3.0 back-annotation file for a placed-and-routed design.
pub fn export_sdf(
    db: &dyn DeviceView,
    arch: &dyn Arch,
    packed: &PackedDesign,
    pr: &PlacedRouted,
) -> String {
    let nl = &packed.netlist;
    let mut out = String::new();
    let _ = writeln!(out, "(DELAYFILE");
    let _ = writeln!(out, "  (SDFVERSION \"3.0\")");
    let _ = writeln!(out, "  (DESIGN \"{}\")", nl.top_module);
    let _ = writeln!(out, "  (VENDOR \"siloom\")");
    let _ = writeln!(out, "  (PROGRAM \"siloom\")");
    let _ = writeln!(out, "  (DIVIDER /)");
    let _ = writeln!(out, "  (TIMESCALE 1ps)");

    // Top-level INTERCONNECT delays for all routed nets.
    let mut interconnects = Vec::new();
    for net in &nl.nets {
        let Some(drv) = &net.driver else {
            continue;
        };
        let Some(&drv_bel) = pr.cell_to_bel.get(&drv.cell) else {
            continue;
        };
        let drv_port = nl.interner.resolve(drv.port);
        let Some(drv_wire) = db.bel_pin_wire(drv_bel, drv_port) else {
            continue;
        };
        let pips = pr.net_pips.get(&net.id).map_or(&[][..], Vec::as_slice);
        let wire_delays = net_wire_delays(db, pr, drv_wire, pips);
        let drv_inst = escape_sdf_ident(&nl.cells[drv.cell].hier_name);
        let drv_pin = escape_sdf_ident(drv_port);

        for u in &net.users {
            let Some(&sink_bel) = pr.cell_to_bel.get(&u.cell) else {
                continue;
            };
            let sink_port = nl.interner.resolve(u.port);
            let Some(sink_wire) = db.bel_pin_wire(sink_bel, sink_port) else {
                continue;
            };
            let dp = wire_delays.get(&sink_wire).copied().unwrap_or_default();
            let sink_inst = escape_sdf_ident(&nl.cells[u.cell].hier_name);
            let sink_pin = escape_sdf_ident(sink_port);
            interconnects.push(format!(
                "        (INTERCONNECT {drv_inst}/{drv_pin} {sink_inst}/{sink_pin} {})",
                fmt_triplet(dp)
            ));
        }
    }

    if !interconnects.is_empty() {
        let _ = writeln!(out, "  (CELL");
        let _ = writeln!(out, "    (CELLTYPE \"{}\")", nl.top_module);
        let _ = writeln!(out, "    (INSTANCE)");
        let _ = writeln!(out, "    (DELAY");
        let _ = writeln!(out, "      (ABSOLUTE");
        for line in interconnects {
            let _ = writeln!(out, "{line}");
        }
        let _ = writeln!(out, "      )");
        let _ = writeln!(out, "    )");
        let _ = writeln!(out, "  )");
    }

    // Per-cell IOPATH and TIMINGCHECK blocks.
    for cell in &nl.cells {
        let kind = nl.interner.resolve(cell.kind);
        let is_ep = arch.cell_role(nl, cell).is_endpoint();
        let is_io = arch.cell_role(nl, cell).is_io();
        let mut iopaths = Vec::new();
        let mut checks = Vec::new();

        for op in &cell.ports {
            if op.dir != PortDir::Output {
                continue;
            }
            let out_port = nl.interner.resolve(op.port);
            if is_ep
                && !is_io
                && !arch.is_comb_output_on_endpoint(kind, out_port)
                && let Some(clk_port) = cell_clock_port(arch, nl, cell, out_port)
            {
                let edge = match arch.clock_edge(nl, cell, clk_port) {
                    ClockEdge::Rising => "posedge",
                    ClockEdge::Falling => "negedge",
                };
                let dp = arch.arc(kind, ArcStart::Clock, out_port).delay();
                iopaths.push(format!(
                    "        (IOPATH ({edge} {}) {} {})",
                    escape_sdf_ident(clk_port),
                    escape_sdf_ident(out_port),
                    fmt_triplet(dp)
                ));
            }
            for ip in &cell.ports {
                if ip.dir != PortDir::Input || !matches!(ip.signal, Signal::Net(_)) {
                    continue;
                }
                let in_port = nl.interner.resolve(ip.port);
                if is_ep && !arch.is_comb_arc_on_endpoint(kind, in_port, out_port) {
                    continue;
                }
                let dp = arch.arc(kind, ArcStart::Pin(in_port), out_port).delay();
                iopaths.push(format!(
                    "        (IOPATH {} {} {})",
                    escape_sdf_ident(in_port),
                    escape_sdf_ident(out_port),
                    fmt_triplet(dp)
                ));
            }
        }

        if is_ep && !is_io {
            for ip in &cell.ports {
                if ip.dir != PortDir::Input || !matches!(ip.signal, Signal::Net(_)) {
                    continue;
                }
                let in_port = nl.interner.resolve(ip.port);
                if arch.is_clock_port(kind, in_port)
                    || arch.is_comb_input_on_endpoint(kind, in_port)
                {
                    continue;
                }
                let Some(clk_port) = cell_clock_port(arch, nl, cell, in_port) else {
                    continue;
                };
                let edge = match arch.clock_edge(nl, cell, clk_port) {
                    ClockEdge::Rising => "posedge",
                    ClockEdge::Falling => "negedge",
                };
                let setup = arch.setup_time(kind, in_port).0;
                if setup > 0 {
                    checks.push(format!(
                        "      (SETUP {} ({edge} {}) ({setup}:{setup}:{setup}))",
                        escape_sdf_ident(in_port),
                        escape_sdf_ident(clk_port)
                    ));
                }
                let hold = arch.hold_time(kind, in_port).0;
                if hold > 0 {
                    checks.push(format!(
                        "      (HOLD {} ({edge} {}) ({hold}:{hold}:{hold}))",
                        escape_sdf_ident(in_port),
                        escape_sdf_ident(clk_port)
                    ));
                }
            }
        }

        if !iopaths.is_empty() || !checks.is_empty() {
            let _ = writeln!(out, "  (CELL");
            let _ = writeln!(out, "    (CELLTYPE \"{kind}\")");
            let _ = writeln!(out, "    (INSTANCE {})", escape_sdf_ident(&cell.hier_name));
            if !iopaths.is_empty() {
                let _ = writeln!(out, "    (DELAY");
                let _ = writeln!(out, "      (ABSOLUTE");
                for line in iopaths {
                    let _ = writeln!(out, "{line}");
                }
                let _ = writeln!(out, "      )");
                let _ = writeln!(out, "    )");
            }
            if !checks.is_empty() {
                let _ = writeln!(out, "    (TIMINGCHECK");
                for line in checks {
                    let _ = writeln!(out, "{line}");
                }
                let _ = writeln!(out, "    )");
            }
            let _ = writeln!(out, "  )");
        }
    }

    let _ = writeln!(out, ")");
    out
}

#[cfg(test)]
mod tests {
    use super::export_sdf;
    use siloom_ir::{Netlist, PortDir};
    use siloom_physdb::{ChipDb, MockArch, PackedDesign, PlacedRouted};

    #[test]
    fn export_sdf_emits_iopath_interconnect_and_timingcheck() {
        struct SdfTestArch;
        impl siloom_physdb::Arch for SdfTestArch {
            fn name(&self) -> &str {
                "sdf-test"
            }
            fn cell_role(
                &self,
                nl: &siloom_ir::Netlist,
                cell: &siloom_ir::Cell,
            ) -> siloom_physdb::CellRole {
                MockArch.cell_role(nl, cell)
            }
            fn pin_swaps(&self, _: &siloom_ir::Cell, _: &str) -> siloom_physdb::PinSwaps {
                siloom_physdb::PinSwaps::Always
            }
            fn is_clock_port(&self, cell_kind: &str, port: &str) -> bool {
                MockArch.is_clock_port(cell_kind, port)
            }
            fn arc(
                &self,
                kind: &str,
                start: siloom_physdb::ArcStart<'_>,
                out: &str,
            ) -> siloom_physdb::Arc {
                MockArch.arc(kind, start, out)
            }
            fn setup_time(&self, _cell_kind: &str, _port: &str) -> siloom_physdb::DelayPs {
                siloom_physdb::DelayPs(150)
            }
            fn hold_time(&self, _cell_kind: &str, _port: &str) -> siloom_physdb::DelayPs {
                siloom_physdb::DelayPs(50)
            }
            fn bel_accepts_cell(&self, bel_kind: &str, cell_kind: &str) -> bool {
                MockArch.bel_accepts_cell(bel_kind, cell_kind)
            }
        }

        let db = ChipDb::mock_grid(3, 3);
        let arch = SdfTestArch;
        let mut nl = Netlist::new("sdf_smoke");
        let clk = nl.add_net("clk");
        let q0 = nl.add_net("q0");
        let mid = nl.add_net("mid");
        let d0 = nl.add_cell("d0", "DFF");
        let lut = nl.add_cell("lut0", "LUT4");
        let d1 = nl.add_cell("d1", "DFF");
        nl.connect(d0, "CLK", PortDir::Input, clk).unwrap();
        nl.connect(d0, "Q", PortDir::Output, q0).unwrap();
        nl.connect(lut, "I0", PortDir::Input, q0).unwrap();
        nl.connect(lut, "F", PortDir::Output, mid).unwrap();
        nl.connect(d1, "CLK", PortDir::Input, clk).unwrap();
        nl.connect(d1, "D", PortDir::Input, mid).unwrap();

        let packed = PackedDesign::from_netlist(nl);
        let pr = PlacedRouted::default();
        let sdf = export_sdf(&db, &arch, &packed, &pr);

        assert!(sdf.contains("(SDFVERSION \"3.0\")"));
        assert!(sdf.contains("(DESIGN \"sdf_smoke\")"));
        assert!(sdf.contains("(IOPATH (posedge CLK) Q "));
        assert!(sdf.contains("(IOPATH I0 F "));
        assert!(sdf.contains("(TIMINGCHECK"));
        assert!(sdf.contains("(SETUP D (posedge CLK) (150:150:150))"));
        assert!(sdf.contains("(HOLD D (posedge CLK) (50:50:50))"));
    }
}
