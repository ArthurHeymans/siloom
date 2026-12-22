//! Nets as the router sees them: driver and sink wires, criticality, order.

use crate::{
    CRITICALITY_CAP, CRITICALITY_SCALE, Criticality, FreePinAlts, RouteError, RouteTarget,
    SinkCritKey,
};
use siloom_ir::NetId;
use siloom_physdb::{FastRouterGraph, PlacedRouted, WireId};
use std::cmp::Reverse;

/// One routable net: driver wire, sink wires, criticalities, and clock flag.
#[derive(Debug, Clone)]
pub(crate) struct NetSpec {
    pub(crate) id: NetId,
    pub(crate) drv: WireId,
    pub(crate) is_clock: bool,
    /// Sink wires, sorted by descending sink criticality (ties keep pin order).
    pub(crate) sinks: Vec<WireId>,
    /// Optional alternative free input-pin `(wire, extra_cell_delay_ps)` targets per sink.
    pub(crate) alt_targets: Vec<Vec<(WireId, i32)>>,
    /// Fixed-point sink criticality (`0..=CRITICALITY_SCALE`) for tree seeding.
    pub(crate) sink_crit: Vec<i64>,
    /// Fixed-point edge criticality (`0..=CRITICALITY_CAP`) for A* step cost.
    pub(crate) edge_crit: Vec<i64>,
    /// Effective net-level criticality in `0..=CRITICALITY_CAP` for net ordering.
    pub(crate) crit: i64,
    /// Bounding box `(min_x, max_x, min_y, max_y)` of driver and all sinks.
    pub(crate) bbox: (i32, i32, i32, i32),
}

/// Deterministic routing order: clocks first (so they claim global spines cleanly),
/// then most critical nets first, then `NetId`.
pub(crate) fn route_order(a: &NetSpec) -> (Reverse<bool>, Reverse<i64>, NetId) {
    (Reverse(a.is_clock), Reverse(a.crit), a.id)
}

/// Metadata for sinks that offered alternative LUT pins, used after convergence
/// to report which sinks routed to a non-nominal pin wire.
pub(crate) struct AltPinRecord {
    pub(crate) net_id: NetId,
    pub(crate) key: SinkCritKey,
    pub(crate) primary_port: String,
    pub(crate) alts: Vec<(String, WireId)>,
}

/// Collect routable nets in `NetId` order.
pub(crate) fn collect_nets(
    target: RouteTarget<'_>,
    graph: &FastRouterGraph<'_>,
    pr: &PlacedRouted,
    crit: Criticality<'_>,
    free_pins: &FreePinAlts,
) -> Result<(Vec<NetSpec>, Vec<AltPinRecord>), RouteError> {
    let RouteTarget { db, arch, packed } = target;
    let net_criticality = crit.nets;
    let sink_criticality = crit.sinks;
    let netlist = &packed.netlist;
    let has_sink_crit = !sink_criticality.is_empty();
    let has_free_pins = !free_pins.is_empty();
    let mut out = Vec::new();
    let mut alt_records = Vec::new();
    for net in &netlist.nets {
        let Some(drv) = &net.driver else {
            continue;
        };
        if net.users.is_empty() {
            continue;
        }
        let drv_bel = pr.cell_to_bel[&drv.cell];
        let drv_port = packed.netlist.interner.resolve(drv.port);
        let drv_wire =
            db.bel_pin_wire(drv_bel, drv_port)
                .ok_or_else(|| RouteError::MissingPin {
                    net: net.id,
                    pin: drv_port.to_owned(),
                })?;
        let dc = graph.wire_coords[drv_wire.0 as usize];
        let (mut min_x, mut max_x) = (i32::from(dc.x), i32::from(dc.x));
        let (mut min_y, mut max_y) = (i32::from(dc.y), i32::from(dc.y));

        let net_crit_fallback = net_criticality
            .get(&net.id)
            .map_or(0, |&c| i64::from(c.min(CRITICALITY_SCALE)));
        let mut is_clock = net.is_clock;
        type SinkEntry = (i64, WireId, Vec<(WireId, i32)>);
        let mut sinks: Vec<SinkEntry> = Vec::with_capacity(net.users.len());
        for u in &net.users {
            let u_bel = pr.cell_to_bel[&u.cell];
            let logical = netlist.interner.resolve(u.port);
            if !is_clock {
                let ukind = netlist.cell_kind(u.cell);
                if arch.is_clock_port(ukind, logical) {
                    is_clock = true;
                }
            }
            let key = (u.cell, u.port);
            let sc = if !has_sink_crit {
                net_crit_fallback
            } else {
                sink_criticality
                    .get(&key)
                    .map_or(0, |&c| i64::from(c.min(CRITICALITY_SCALE)))
            };
            let u_port = packed.netlist.interner.resolve(u.port);
            let u_wire = db
                .bel_pin_wire(u_bel, u_port)
                .ok_or_else(|| RouteError::MissingPin {
                    net: net.id,
                    pin: u_port.to_owned(),
                })?;
            let uc = graph.wire_coords[u_wire.0 as usize];
            min_x = min_x.min(i32::from(uc.x));
            max_x = max_x.max(i32::from(uc.x));
            min_y = min_y.min(i32::from(uc.y));
            max_y = max_y.max(i32::from(uc.y));
            let mut alts_for_sink = Vec::new();
            if has_free_pins
                && !is_clock
                && let Some(alt_list) = free_pins.get(&key)
                && !alt_list.is_empty()
            {
                let mut meta_alts = Vec::with_capacity(alt_list.len());
                for (ap, aw, extra_ps) in alt_list {
                    alts_for_sink.push((*aw, *extra_ps));
                    meta_alts.push((ap.clone(), *aw));
                }
                alt_records.push(AltPinRecord {
                    net_id: net.id,
                    key,
                    primary_port: logical.to_owned(),
                    alts: meta_alts,
                });
            }
            sinks.push((sc, u_wire, alts_for_sink));
        }
        let max_sink = sinks.iter().map(|&(c, _, _)| c).max().unwrap_or(0);
        let crit = net_criticality
            .get(&net.id)
            .map_or(max_sink, |&c| i64::from(c.min(CRITICALITY_SCALE)))
            .min(CRITICALITY_CAP);
        sinks.sort_by_key(|&(c, _, _)| Reverse(c));
        let mut sink_crit: Vec<i64> = sinks.iter().map(|&(c, _, _)| c).collect();
        let edge_crit: Vec<i64> = if has_sink_crit {
            sink_crit.iter().map(|&c| c.min(CRITICALITY_CAP)).collect()
        } else {
            vec![crit; sink_crit.len()]
        };
        // Tree seeding is independent of the congestion cost above. On a
        // register bank every load is a capture endpoint, so 150 is a floor,
        // not a replacement for the measured priority of a slower branch.
        if sinks.len() > 64 {
            let bank = !is_clock && siloom_physdb::drives_register_bank(arch, netlist, net);
            for priority in &mut sink_crit {
                if *priority < 750 {
                    *priority = if is_clock {
                        0
                    } else if bank {
                        (*priority).max(150)
                    } else {
                        150
                    };
                }
            }
        }
        let mut sink_wires = Vec::with_capacity(sinks.len());
        let mut alt_targets = Vec::with_capacity(sinks.len());
        for (_, w, alts) in sinks {
            sink_wires.push(w);
            alt_targets.push(alts);
        }
        out.push(NetSpec {
            id: net.id,
            drv: drv_wire,
            is_clock,
            sink_crit,
            edge_crit,
            sinks: sink_wires,
            alt_targets,
            crit,
            bbox: (min_x, max_x, min_y, max_y),
        });
    }
    Ok((out, alt_records))
}
