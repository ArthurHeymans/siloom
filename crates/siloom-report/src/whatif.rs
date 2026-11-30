//! Transactional speculative move & incremental reroute (`siloom_what_if_move`).
//!
//! Operates exclusively on a cloned [`PlacedRouted`] so the base [`Design`]
//! is never mutated.

use crate::analysis::{compute_endpoint_tns, compute_hpwl};
use crate::design::Design;
use serde::{Deserialize, Serialize};
use siloom_ir::{CellId, NetId};
use siloom_physdb::{BelId, DeviceView, PlacedRouted, TileBelIndex, archcheck};
use siloom_route::RouterCtx;
use siloom_sta::{StaEngine, TimingEngine};
use std::collections::{BTreeMap, BTreeSet};
use thiserror::Error;

/// Domain or argument validation error surfaced as an MCP tool error (`isError: true`).
#[derive(Debug, Error)]
pub enum ToolError {
    #[error("{0}")]
    InvalidArguments(String),
    #[error("unknown cell `{0}`")]
    UnknownCell(String),
    #[error("unknown BEL id {0}")]
    UnknownBel(u32),
    #[error("BEL {bel} (`{bel_kind}`) cannot accept cell `{cell}` (`{cell_kind}`)")]
    IncompatibleBel {
        cell: String,
        cell_kind: String,
        bel: u32,
        bel_kind: String,
    },
    #[error("no free compatible BEL for cell `{cell}` (`{cell_kind}`) at tile ({x}, {y})")]
    NoFreeBelInTile {
        cell: String,
        cell_kind: String,
        x: u16,
        y: u16,
    },
    #[error("cell `{0}` is locked to a fixed BEL and cannot be moved")]
    CellFixed(String),
    #[error("cell `{0}` belongs to a relative placement cluster and cannot be moved independently")]
    CellInCluster(String),
    #[error("placement legality check failed: {0}")]
    IllegalPlacement(String),
    #[error("incremental reroute failed: {0}")]
    Unroutable(String),
    #[error("post-move archcheck failed: {0}")]
    ArchCheckFailed(String),
    #[error("post-move STA failed: {0}")]
    StaFailed(String),
}

impl ToolError {
    /// Stable machine-readable error code for tool error payloads.
    pub fn code(&self) -> &'static str {
        match self {
            Self::InvalidArguments(_) => "invalid_arguments",
            Self::UnknownCell(_) => "unknown_cell",
            Self::UnknownBel(_) => "unknown_bel",
            Self::IncompatibleBel { .. } | Self::NoFreeBelInTile { .. } => "incompatible_bel",
            Self::CellFixed(_) => "cell_fixed",
            Self::CellInCluster(_) => "cell_in_cluster",
            Self::IllegalPlacement(_) | Self::ArchCheckFailed(_) => "illegal_placement",
            Self::Unroutable(_) => "unroutable",
            Self::StaFailed(_) => "sta_failed",
        }
    }
}

/// Single cell relocation target: either an explicit `bel` ID or a tile `(x, y)`.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct MoveSpec {
    pub cell: String,
    pub bel: Option<u32>,
    pub x: Option<u16>,
    pub y: Option<u16>,
}

/// Arguments for `siloom_what_if_move`.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct WhatIfMoveArgs {
    pub moves: Vec<MoveSpec>,
    pub max_route_iters: Option<usize>,
}

/// Physical BEL location summary.
#[derive(Debug, Clone, Serialize, PartialEq, Eq)]
pub struct BelLocation {
    pub bel: u32,
    pub kind: String,
    pub x: u16,
    pub y: u16,
    pub z: u16,
}

/// One applied cell move (with optional swapped occupant).
#[derive(Debug, Clone, Serialize, PartialEq, Eq)]
pub struct AppliedMove {
    pub cell: String,
    pub from: BelLocation,
    pub to: BelLocation,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub displaced: Option<String>,
}

/// Headline QoR metrics before or after a speculative move.
#[derive(Debug, Clone, Copy, Serialize, PartialEq, Eq)]
pub struct MoveMetrics {
    pub hpwl: u64,
    pub wns_ps: i32,
    pub tns_ps: i64,
    pub fmax_mhz: u32,
    pub total_pips: usize,
}

/// Signed metric deltas (`after - before`).
#[derive(Debug, Clone, Copy, Serialize, PartialEq, Eq)]
pub struct MoveMetricsDelta {
    pub hpwl: i64,
    pub wns_ps: i32,
    pub tns_ps: i64,
    pub fmax_mhz: i64,
    pub total_pips: i64,
}

/// Structured output of `siloom_what_if_move`.
#[derive(Debug, Clone, Serialize, PartialEq, Eq)]
pub struct WhatIfMoveResult {
    pub applied: Vec<AppliedMove>,
    pub rerouted_nets: Vec<String>,
    pub before: MoveMetrics,
    pub after: MoveMetrics,
    pub delta: MoveMetricsDelta,
    /// Always `false`: speculative runs never mutate the base design.
    pub committed: bool,
}

fn bel_location(db: &dyn DeviceView, bel: BelId) -> Result<BelLocation, ToolError> {
    let kind = db
        .bel_kind(bel)
        .ok_or(ToolError::UnknownBel(bel.0))?
        .to_owned();
    let coord = db.bel_coord(bel).ok_or(ToolError::UnknownBel(bel.0))?;
    let z = db.bel_z(bel).ok_or(ToolError::UnknownBel(bel.0))?;
    Ok(BelLocation {
        bel: bel.0,
        kind,
        x: coord.x,
        y: coord.y,
        z,
    })
}

fn total_pips(pr: &PlacedRouted) -> usize {
    pr.net_pips.values().map(Vec::len).sum()
}

/// Execute a transactional speculative move + incremental reroute + STA on a
/// clone of `design.pr`. Never mutates `design`.
pub fn what_if_move(design: &Design, args: &WhatIfMoveArgs) -> Result<WhatIfMoveResult, ToolError> {
    if args.moves.is_empty() || args.moves.len() > 16 {
        return Err(ToolError::InvalidArguments(
            "`moves` must contain between 1 and 16 entries".to_owned(),
        ));
    }
    let max_route_iters = args.max_route_iters.unwrap_or(32);
    if !(1..=256).contains(&max_route_iters) {
        return Err(ToolError::InvalidArguments(
            "`max_route_iters` must be between 1 and 256".to_owned(),
        ));
    }

    let db = &*design.db;
    let arch = &*design.arch;
    let packed = &design.packed;
    let nl = &packed.netlist;
    let meta = db.meta();

    let name_to_cell: BTreeMap<&str, CellId> = nl
        .cells
        .iter()
        .map(|c| (c.hier_name.as_str(), c.id))
        .collect();

    let clustered_cells: BTreeSet<CellId> = packed
        .clusters
        .iter()
        .flat_map(|cl| std::iter::once(cl.root).chain(cl.members.iter().map(|&(cid, _, _, _)| cid)))
        .collect();

    let tile_bels = TileBelIndex::build(db);
    let mut pr = design.pr.clone();
    let mut bel_to_cell: BTreeMap<BelId, CellId> =
        pr.cell_to_bel.iter().map(|(&c, &b)| (b, c)).collect();

    let mut seen_cells: BTreeSet<CellId> = BTreeSet::new();
    let mut dirty_cells: BTreeSet<CellId> = BTreeSet::new();
    let mut applied: Vec<AppliedMove> = Vec::with_capacity(args.moves.len());

    for spec in &args.moves {
        let cell_id = *name_to_cell
            .get(spec.cell.as_str())
            .ok_or_else(|| ToolError::UnknownCell(spec.cell.clone()))?;
        if !seen_cells.insert(cell_id) {
            return Err(ToolError::InvalidArguments(format!(
                "duplicate move for cell `{}`",
                spec.cell
            )));
        }
        if packed.fixed_bels.contains_key(&cell_id) {
            return Err(ToolError::CellFixed(spec.cell.clone()));
        }
        if clustered_cells.contains(&cell_id) {
            return Err(ToolError::CellInCluster(spec.cell.clone()));
        }

        let cell = &nl.cells[cell_id.0 as usize];
        let cell_kind = nl.interner.resolve(cell.kind);
        let src_bel = *pr.cell_to_bel.get(&cell_id).ok_or_else(|| {
            ToolError::IllegalPlacement(format!("cell `{}` is unplaced", spec.cell))
        })?;
        let src_loc = bel_location(db, src_bel)?;

        let dst_bel = match (spec.bel, spec.x, spec.y) {
            (Some(raw_bel), None, None) => {
                let bid = BelId(raw_bel);
                let bel_kind = db.bel_kind(bid).ok_or(ToolError::UnknownBel(raw_bel))?;
                if !arch.bel_accepts_cell(bel_kind, cell_kind) {
                    return Err(ToolError::IncompatibleBel {
                        cell: spec.cell.clone(),
                        cell_kind: cell_kind.to_owned(),
                        bel: raw_bel,
                        bel_kind: bel_kind.to_owned(),
                    });
                }
                bid
            }
            (None, Some(x), Some(y)) => {
                if x >= meta.width || y >= meta.height {
                    return Err(ToolError::InvalidArguments(format!(
                        "tile ({x}, {y}) is out of bounds for {}x{} grid",
                        meta.width, meta.height
                    )));
                }
                tile_bels
                    .tile_bels(x, y)
                    .iter()
                    .copied()
                    .find(|&bid| {
                        (bid == src_bel || !bel_to_cell.contains_key(&bid))
                            && db
                                .bel_kind(bid)
                                .is_some_and(|bk| arch.bel_accepts_cell(bk, cell_kind))
                    })
                    .ok_or_else(|| ToolError::NoFreeBelInTile {
                        cell: spec.cell.clone(),
                        cell_kind: cell_kind.to_owned(),
                        x,
                        y,
                    })?
            }
            _ => {
                return Err(ToolError::InvalidArguments(format!(
                    "move for `{}` must specify either `bel` or both `x` and `y`",
                    spec.cell
                )));
            }
        };

        let dst_loc = bel_location(db, dst_bel)?;
        if dst_bel == src_bel {
            applied.push(AppliedMove {
                cell: spec.cell.clone(),
                from: src_loc,
                to: dst_loc,
                displaced: None,
            });
            continue;
        }

        let displaced = if let Some(&occ_id) = bel_to_cell.get(&dst_bel) {
            let occ_cell = &nl.cells[occ_id.0 as usize];
            let occ_kind = nl.interner.resolve(occ_cell.kind);
            if packed.fixed_bels.contains_key(&occ_id) {
                return Err(ToolError::CellFixed(occ_cell.hier_name.clone()));
            }
            if clustered_cells.contains(&occ_id) {
                return Err(ToolError::CellInCluster(occ_cell.hier_name.clone()));
            }
            if !arch.bel_accepts_cell(&src_loc.kind, occ_kind) {
                return Err(ToolError::IncompatibleBel {
                    cell: occ_cell.hier_name.clone(),
                    cell_kind: occ_kind.to_owned(),
                    bel: src_bel.0,
                    bel_kind: src_loc.kind.clone(),
                });
            }
            pr.cell_to_bel.insert(occ_id, src_bel);
            pr.cell_to_bel.insert(cell_id, dst_bel);
            bel_to_cell.insert(src_bel, occ_id);
            bel_to_cell.insert(dst_bel, cell_id);
            dirty_cells.insert(cell_id);
            dirty_cells.insert(occ_id);
            Some(occ_cell.hier_name.clone())
        } else {
            bel_to_cell.remove(&src_bel);
            pr.cell_to_bel.insert(cell_id, dst_bel);
            bel_to_cell.insert(dst_bel, cell_id);
            dirty_cells.insert(cell_id);
            None
        };

        applied.push(AppliedMove {
            cell: spec.cell.clone(),
            from: src_loc,
            to: dst_loc,
            displaced,
        });
    }

    arch.check_placement_legality(db, packed, &pr.cell_to_bel)
        .map_err(ToolError::IllegalPlacement)?;

    let dirty_nets: Vec<NetId> = nl
        .nets
        .iter()
        .filter(|net| {
            net.driver.is_some()
                && !net.users.is_empty()
                && (net
                    .driver
                    .as_ref()
                    .is_some_and(|d| dirty_cells.contains(&d.cell))
                    || net.users.iter().any(|u| dirty_cells.contains(&u.cell)))
        })
        .map(|net| net.id)
        .collect();

    if !dirty_nets.is_empty() {
        for &nid in &dirty_nets {
            pr.net_pips.remove(&nid);
        }
        let mut router = RouterCtx::new(db, 1);
        router
            .reroute_nets(
                db,
                arch,
                packed,
                &mut pr,
                &dirty_nets,
                &design.report.net_criticality,
                &design.report.sink_criticality,
                max_route_iters,
            )
            .map_err(|e| ToolError::Unroutable(e.to_string()))?;
        // Preserve any explicit empty `net_pips` entries on unroutable/sinkless nets
        // that `reroute_nets` omits when rebuilding `pr.net_pips`.
        for net in &nl.nets {
            if (net.driver.is_none() || net.users.is_empty())
                && let Some(orig) = design.pr.net_pips.get(&net.id)
                && orig.is_empty()
            {
                pr.net_pips.entry(net.id).or_default();
            }
        }
    }

    archcheck(db, arch, packed, &pr).map_err(|e| ToolError::ArchCheckFailed(e.to_string()))?;
    let mut sta = StaEngine::default();
    let after_report = sta
        .full_analyze(db, arch, packed, &pr, &design.sdc)
        .map_err(|e| ToolError::StaFailed(e.to_string()))?;

    let before = MoveMetrics {
        hpwl: compute_hpwl(db, nl, &design.pr),
        wns_ps: design.report.wns_ps,
        tns_ps: compute_endpoint_tns(arch, nl, &design.report, &design.sdc),
        fmax_mhz: design.report.fmax_mhz,
        total_pips: total_pips(&design.pr),
    };
    let after = MoveMetrics {
        hpwl: compute_hpwl(db, nl, &pr),
        wns_ps: after_report.wns_ps,
        tns_ps: compute_endpoint_tns(arch, nl, &after_report, &design.sdc),
        fmax_mhz: after_report.fmax_mhz,
        total_pips: total_pips(&pr),
    };
    let delta = MoveMetricsDelta {
        hpwl: after.hpwl as i64 - before.hpwl as i64,
        wns_ps: after.wns_ps - before.wns_ps,
        tns_ps: after.tns_ps - before.tns_ps,
        fmax_mhz: i64::from(after.fmax_mhz) - i64::from(before.fmax_mhz),
        total_pips: after.total_pips as i64 - before.total_pips as i64,
    };

    // Report nets actually processed by incremental rerouting: every routable
    // dirty net (including zero-PIP direct routes) plus any non-dirty net whose
    // routed PIP sequence changed due to PathFinder negotiation.
    let dirty_set: BTreeSet<NetId> = dirty_nets.iter().copied().collect();
    let rerouted_nets = nl
        .nets
        .iter()
        .filter(|net| {
            if dirty_set.contains(&net.id) {
                return true;
            }
            let before_pips = design
                .pr
                .net_pips
                .get(&net.id)
                .map_or(&[][..], Vec::as_slice);
            let after_pips = pr.net_pips.get(&net.id).map_or(&[][..], Vec::as_slice);
            after_pips != before_pips
        })
        .map(|net| net.hier_name.clone())
        .collect();

    Ok(WhatIfMoveResult {
        applied,
        rerouted_nets,
        before,
        after,
        delta,
        committed: false,
    })
}
