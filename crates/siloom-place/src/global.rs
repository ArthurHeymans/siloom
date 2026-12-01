use crate::legalize::{PlacementCtx, Point};
use crate::timing::PlacementTiming;
use siloom_ir::{CellId, NetId, Netlist};
use siloom_physdb::{Arch, TileCoord};
use std::collections::{BTreeMap, BTreeSet};

pub(crate) const SCALE: i64 = 1024; // sub-tile precision
const MAX_NET_PINS: usize = 64;

pub(crate) struct SteeringNet {
    pub id: NetId,
    pub pins: Vec<CellId>,
    pub weight: u64, // thousandths of unit weight
}

pub(crate) struct SteeringNets {
    pub nets: Vec<SteeringNet>,
    pub by_cell: Vec<Vec<usize>>,
}

impl SteeringNets {
    pub fn weight_for(crit: u32, pin_count: usize) -> u64 {
        let c = u64::from(crit);
        let base_weight = 1000 + c + (c * c) / 100;
        let fanout_div = if pin_count > 8 {
            ((pin_count as u64 - 1).isqrt()).max(1)
        } else {
            1
        };
        (base_weight / fanout_div).max(100)
    }

    pub fn new(arch: &dyn Arch, nl: &Netlist, weights: &BTreeMap<NetId, u32>) -> Self {
        let mut nets = Vec::new();
        let mut by_cell = vec![Vec::new(); nl.cells.len()];
        for n in &nl.nets {
            let pin_count = n.users.len() + usize::from(n.driver.is_some());
            // Keep 2-pin pad-to-global-buffer feeds (e.g. `SB_IO -> SB_GB`) in
            // steering nets so the global buffer is placed beside its input pad.
            let is_clk_buf_feed = n.users.len() == 1
                && arch
                    .clock_buffer_ports(
                        nl.interner
                            .resolve(nl.cells[n.users[0].cell.0 as usize].kind),
                    )
                    .is_some_and(|(in_p, _)| nl.interner.resolve(n.users[0].port) == in_p);
            if !(2..=MAX_NET_PINS).contains(&pin_count)
                || (n.is_clock && !is_clk_buf_feed)
                || n.driver.as_ref().is_some_and(|p| {
                    matches!(
                        nl.interner.resolve(nl.cells[p.cell.0 as usize].kind),
                        "VCC" | "GND"
                    )
                })
                || (!is_clk_buf_feed
                    && n.users.iter().any(|p| {
                        arch.is_clock_port(
                            nl.interner.resolve(nl.cells[p.cell.0 as usize].kind),
                            nl.interner.resolve(p.port),
                        )
                    }))
            {
                continue;
            }
            let mut pins: Vec<_> = n.driver.iter().chain(&n.users).map(|p| p.cell).collect();
            pins.sort_unstable();
            pins.dedup();
            if pins.len() < 2 {
                continue;
            }
            let weight = Self::weight_for(weights.get(&n.id).copied().unwrap_or(0), pins.len());
            for &p in &pins {
                by_cell[p.0 as usize].push(nets.len());
            }
            nets.push(SteeringNet {
                id: n.id,
                pins,
                weight,
            });
        }
        Self { nets, by_cell }
    }
}

/// Solve a symmetric positive-definite sparse linear system `A x = rhs`
/// (where `A[i, i] = diag[i]` and `A[i, j] = -w` for `(j, w)` in `off[i]`)
/// using Jacobi-preconditioned Conjugate Gradient.
fn solve_pcg(
    diag: &[f64],
    off: &[Vec<(usize, f64)>],
    rhs: &[f64],
    x: &mut [f64],
    max_iters: usize,
) {
    let n = diag.len();
    if n == 0 {
        return;
    }
    let mut r = vec![0.0f64; n];
    let mut z = vec![0.0f64; n];
    let mut p = vec![0.0f64; n];
    let mut ap = vec![0.0f64; n];

    let mut rhs_norm2 = 0.0f64;
    for i in 0..n {
        let mut ax = diag[i] * x[i];
        for &(j, w) in &off[i] {
            ax -= w * x[j];
        }
        r[i] = rhs[i] - ax;
        rhs_norm2 += rhs[i] * rhs[i];
    }
    let tol2 = 1e-10 * rhs_norm2.max(1.0);
    let mut rz = 0.0f64;
    for i in 0..n {
        let inv_d = if diag[i] > 1e-12 { 1.0 / diag[i] } else { 1.0 };
        z[i] = r[i] * inv_d;
        p[i] = z[i];
        rz += r[i] * z[i];
    }
    if rz <= tol2 {
        return;
    }

    for _ in 0..max_iters {
        let mut pap = 0.0f64;
        for i in 0..n {
            let mut v = diag[i] * p[i];
            for &(j, w) in &off[i] {
                v -= w * p[j];
            }
            ap[i] = v;
            pap += p[i] * v;
        }
        if pap <= 1e-18 {
            break;
        }
        let alpha = rz / pap;
        let mut r_norm2 = 0.0f64;
        for i in 0..n {
            x[i] += alpha * p[i];
            r[i] -= alpha * ap[i];
            r_norm2 += r[i] * r[i];
        }
        if r_norm2 <= tol2 {
            break;
        }
        let mut rz_new = 0.0f64;
        for i in 0..n {
            let inv_d = if diag[i] > 1e-12 { 1.0 / diag[i] } else { 1.0 };
            z[i] = r[i] * inv_d;
            rz_new += r[i] * z[i];
        }
        if rz_new <= 1e-18 {
            break;
        }
        let beta = rz_new / rz;
        for i in 0..n {
            p[i] = z[i] + beta * p[i];
        }
        rz = rz_new;
    }
}

/// Bound-to-Bound (B2B) quadratic global placer with Jacobi-preconditioned
/// Conjugate Gradient and recursive capacity spreading (HeAP / SimPL style).
///
/// Solves at the rigid-unit level so multi-cell clusters (ALU carry chains,
/// wide-LUT muxes) move cohesively while B2B edge weights linearize L1 HPWL
/// so long I/O nets do not stretch the logic core across the chip.
pub(crate) fn relax(
    ctx: &PlacementCtx<'_>,
    nets: &SteeringNets,
    iterations: usize,
    timing: Option<&PlacementTiming>,
) -> Vec<Point> {
    let meta = ctx.db.meta();
    let max_x = f64::from(meta.width.saturating_sub(1));
    let max_y = f64::from(meta.height.saturating_sub(1));
    let cx = max_x * 0.5;
    let cy = max_y * 0.5;

    let num_cells = ctx.cell_kinds.len();
    let center = ((cx * SCALE as f64) as i64, (cy * SCALE as f64) as i64);
    let mut pos = vec![center; num_cells];
    let mut fixed_cell = vec![false; num_cells];
    for (&cell, &bel) in &ctx.packed.fixed_bels {
        fixed_cell[cell.0 as usize] = true;
        if let Some(c) = ctx.coords.get(bel.0 as usize).copied().flatten() {
            pos[cell.0 as usize] = (i64::from(c.x) * SCALE, i64::from(c.y) * SCALE);
        }
    }

    let mut pools = density_pools(ctx, &fixed_cell);
    if iterations == 0 || nets.nets.is_empty() {
        for (cut, cells) in &mut pools {
            cut.spread(cells, &mut pos);
        }
        return pos;
    }

    // Map each cell to its rigid unit (clusters move as one variable).
    let num_units = ctx.units.len();
    let mut cell_to_unit = vec![0usize; num_cells];
    let mut unit_fixed = vec![false; num_units];
    let mut ux = vec![cx; num_units];
    let mut uy = vec![cy; num_units];
    for (ui, u) in ctx.units.iter().enumerate() {
        let mut is_fix = false;
        let mut fx_sum = 0.0f64;
        let mut fy_sum = 0.0f64;
        let mut f_cnt = 0usize;
        for c in u.cells() {
            cell_to_unit[c.0 as usize] = ui;
            if fixed_cell[c.0 as usize] {
                is_fix = true;
                fx_sum += pos[c.0 as usize].0 as f64 / SCALE as f64;
                fy_sum += pos[c.0 as usize].1 as f64 / SCALE as f64;
                f_cnt += 1;
            }
        }
        unit_fixed[ui] = is_fix;
        if is_fix && f_cnt > 0 {
            ux[ui] = fx_sum / f_cnt as f64;
            uy[ui] = fy_sum / f_cnt as f64;
        }
    }

    // Compact list of movable units (`unit_id -> var_idx`).
    let mut unit_to_var: Vec<Option<usize>> = vec![None; num_units];
    let mut var_to_unit: Vec<usize> = Vec::new();
    for (ui, &is_fix) in unit_fixed.iter().enumerate() {
        if !is_fix {
            unit_to_var[ui] = Some(var_to_unit.len());
            var_to_unit.push(ui);
        }
    }
    let n_vars = var_to_unit.len();
    if n_vars == 0 {
        return pos;
    }

    // Deduplicate each steering net's pins at the unit level, keeping `(NetId, upins, base_w, eff_w)`.
    let mut unit_nets: Vec<(NetId, Vec<usize>, f64, f64)> = nets
        .nets
        .iter()
        .filter_map(|n| {
            let mut upins: Vec<usize> = n.pins.iter().map(|c| cell_to_unit[c.0 as usize]).collect();
            upins.sort_unstable();
            upins.dedup();
            let base_w = n.weight as f64 / 1000.0;
            (upins.len() >= 2).then_some((n.id, upins, base_w, base_w))
        })
        .collect();

    let outer_iters = (iterations / 5).clamp(4, 8);
    let mut crit_springs: Vec<(usize, usize, f64)> = Vec::new();
    let mut anchor_x = vec![cx; n_vars];
    let mut anchor_y = vec![cy; n_vars];
    let mut sol_x = vec![cx; n_vars];
    let mut sol_y = vec![cy; n_vars];
    let mut diag = vec![0.0f64; n_vars];
    let mut rhs = vec![0.0f64; n_vars];
    let mut off: Vec<Vec<(usize, f64)>> = vec![Vec::new(); n_vars];

    for outer in 0..outer_iters {
        // Gentle anchor on iter 0 pulls logic together cleanly; progressively
        // stronger anchors on later iterations honor capacity spreading.
        let alpha = if outer == 0 {
            1e-3
        } else {
            0.04 * (outer as f64)
        };

        for axis in 0..2 {
            diag.fill(alpha);
            for i in 0..n_vars {
                rhs[i] = alpha * if axis == 0 { anchor_x[i] } else { anchor_y[i] };
                off[i].clear();
            }
            let coords = if axis == 0 { &ux } else { &uy };
            for (_, upins, _, wn) in &unit_nets {
                let p = upins.len();
                let mut min_u = upins[0];
                let mut max_u = upins[0];
                let mut min_c = coords[min_u];
                let mut max_c = coords[max_u];
                for &u in &upins[1..] {
                    let c = coords[u];
                    if c < min_c {
                        min_c = c;
                        min_u = u;
                    }
                    if c > max_c {
                        max_c = c;
                        max_u = u;
                    }
                }
                let scale = 2.0 * wn / ((p - 1) as f64);
                let mut add_edge = |a: usize, b: usize| {
                    let w = scale / (coords[a] - coords[b]).abs().max(1.0);
                    match (unit_to_var[a], unit_to_var[b]) {
                        (Some(va), Some(vb)) => {
                            diag[va] += w;
                            diag[vb] += w;
                            off[va].push((vb, w));
                            off[vb].push((va, w));
                        }
                        (Some(va), None) => {
                            diag[va] += w;
                            rhs[va] += w * coords[b];
                        }
                        (None, Some(vb)) => {
                            diag[vb] += w;
                            rhs[vb] += w * coords[a];
                        }
                        (None, None) => {}
                    }
                };
                for &u in upins {
                    if u != min_u {
                        add_edge(u, min_u);
                    }
                    if u != max_u && u != min_u {
                        add_edge(u, max_u);
                    }
                }
            }
            // Per-edge critical springs (HeAP-style): pull critical `(drv, sink)`
            // pairs directly together using a sub-linear `1/sqrt(d)` denominator
            // so long cross-chip critical hops attract their cones without
            // distorting non-critical sinks or inflating global HPWL.
            for &(du, su, w_edge) in &crit_springs {
                let d = (coords[du] - coords[su]).abs().max(1.0);
                let w = 2.0 * w_edge / d.sqrt();
                match (unit_to_var[du], unit_to_var[su]) {
                    (Some(va), Some(vb)) => {
                        diag[va] += w;
                        diag[vb] += w;
                        off[va].push((vb, w));
                        off[vb].push((va, w));
                    }
                    (Some(va), None) => {
                        diag[va] += w;
                        rhs[va] += w * coords[su];
                    }
                    (None, Some(vb)) => {
                        diag[vb] += w;
                        rhs[vb] += w * coords[du];
                    }
                    (None, None) => {}
                }
            }
            let sol = if axis == 0 { &mut sol_x } else { &mut sol_y };
            solve_pcg(&diag, &off, &rhs, sol, 40);
            let limit = if axis == 0 { max_x } else { max_y };
            let out_u = if axis == 0 { &mut ux } else { &mut uy };
            for (vi, &ui) in var_to_unit.iter().enumerate() {
                let v = sol[vi].clamp(0.0, limit);
                sol[vi] = v;
                out_u[ui] = v;
            }
        }

        // Write unit positions to cells, then apply capacity spreading.
        for (ui, u) in ctx.units.iter().enumerate() {
            if !unit_fixed[ui] {
                let pt = (
                    (ux[ui] * SCALE as f64) as i64,
                    (uy[ui] * SCALE as f64) as i64,
                );
                for c in u.cells() {
                    pos[c.0 as usize] = pt;
                }
            }
        }
        for (cut, cells) in &mut pools {
            cut.spread(cells, &mut pos);
        }
        // Update anchors from spread unit centroids.
        for (vi, &ui) in var_to_unit.iter().enumerate() {
            let root = ctx.units[ui].root;
            let (sx, sy) = pos[root.0 as usize];
            anchor_x[vi] = sx as f64 / SCALE as f64;
            anchor_y[vi] = sy as f64 / SCALE as f64;
            ux[ui] = anchor_x[vi];
            uy[ui] = anchor_y[vi];
            sol_x[vi] = anchor_x[vi];
            sol_y[vi] = anchor_y[vi];
        }
        // Timing-weighted B2B + per-edge critical springs: refresh from current
        // spread coordinates so subsequent CG solves pull critical paths tight.
        if let Some(pt) = timing
            && outer + 1 < outer_iters
        {
            let (crits, edges) = pt.point_critical_edges(&pos, SCALE, 750);
            if !crits.is_empty() {
                for (nid, upins, base_w, eff_w) in &mut unit_nets {
                    let c = f64::from(crits.get(nid).copied().unwrap_or(0)) / 1000.0;
                    // Mild net boost; per-edge springs carry the strong timing pull.
                    let fo_atten = if upins.len() > 8 {
                        8.0 / (upins.len() as f64)
                    } else {
                        1.0
                    };
                    *eff_w = *base_w * (1.0 + 1.5 * c * c * fo_atten);
                }
            }
            crit_springs.clear();
            for (drv, sink, crit) in edges {
                let du = cell_to_unit[drv.0 as usize];
                let su = cell_to_unit[sink.0 as usize];
                if du != su {
                    let t = (f64::from(crit.saturating_sub(700)) / 300.0).clamp(0.0, 1.0);
                    let w = 0.5 + 8.0 * t * t * t;
                    crit_springs.push((du, su, w));
                }
            }
        }
    }
    pos
}

/// Each pool groups cells that accept the same set of BEL kinds (e.g. LUT1–4
/// on Gowin). Count actual free BELs, not the area of the device bounding box.
/// Architecture-specific interactions between pools and rigid cluster shapes
/// are handled by legalization, not by this continuous approximation.
fn density_pools(ctx: &PlacementCtx<'_>, fixed: &[bool]) -> Vec<(Cut, Vec<usize>)> {
    let kinds: BTreeSet<_> = ctx.bel_kinds.iter().flatten().copied().collect();
    let mut accepted = BTreeMap::new();
    let mut cells_by_pool = BTreeMap::<Vec<&str>, Vec<usize>>::new();
    for (ci, &kind) in ctx.cell_kinds.iter().enumerate() {
        if !fixed[ci] {
            let pool = accepted.entry(kind).or_insert_with(|| {
                kinds
                    .iter()
                    .copied()
                    .filter(|k| ctx.arch.bel_accepts_cell(k, kind))
                    .collect::<Vec<_>>()
            });
            cells_by_pool.entry(pool.clone()).or_default().push(ci);
        }
    }
    let mut locked = vec![false; ctx.bel_kinds.len()];
    for bel in ctx.packed.fixed_bels.values() {
        if let Some(slot) = locked.get_mut(bel.0 as usize) {
            *slot = true;
        }
    }
    cells_by_pool
        .into_iter()
        .filter_map(|(kinds, cells)| {
            let mut caps = BTreeMap::new();
            for (i, (&kind, &coord)) in ctx.bel_kinds.iter().zip(&ctx.coords).enumerate() {
                if let (Some(k), Some(c)) = (kind, coord)
                    && !locked[i]
                    && kinds.contains(&k)
                {
                    *caps.entry((c.x, c.y)).or_insert(0usize) += 1;
                }
            }
            let mut tiles: Vec<_> = caps
                .into_iter()
                .map(|((x, y), cap)| (TileCoord { x, y }, cap))
                .collect();
            (!tiles.is_empty()).then(|| (Cut::build(&mut tiles), cells))
        })
        .collect()
}

struct Cut {
    capacity: usize,
    region: Region,
}

enum Region {
    Tile(Point),
    Split {
        x_axis: bool,
        at: i64,
        left: Box<Cut>,
        right: Box<Cut>,
    },
}

impl Cut {
    fn build(tiles: &mut [(TileCoord, usize)]) -> Self {
        if let [(c, capacity)] = tiles {
            return Self {
                capacity: *capacity,
                region: Region::Tile((i64::from(c.x) * SCALE, i64::from(c.y) * SCALE)),
            };
        }
        let (mut xmin, mut xmax, mut ymin, mut ymax) = (u16::MAX, 0, u16::MAX, 0);
        for &(c, _) in tiles.iter() {
            xmin = xmin.min(c.x);
            xmax = xmax.max(c.x);
            ymin = ymin.min(c.y);
            ymax = ymax.max(c.y);
        }
        let x_axis = xmax - xmin >= ymax - ymin;
        let (min, max) = if x_axis { (xmin, xmax) } else { (ymin, ymax) };
        let mid = min + (max - min) / 2;
        let key = |c: TileCoord| if x_axis { c.x } else { c.y };
        tiles.sort_unstable_by_key(|&(c, _)| key(c));
        let n = tiles.partition_point(|&(c, _)| key(c) <= mid);
        let (a, b) = tiles.split_at_mut(n);
        let left = Box::new(Self::build(a));
        let right = Box::new(Self::build(b));
        Self {
            capacity: left.capacity + right.capacity,
            region: Region::Split {
                x_axis,
                at: i64::from(mid) * SCALE + SCALE / 2,
                left,
                right,
            },
        }
    }

    /// Keep the natural spatial ordering at each cut, but shift enough cells
    /// across it to fit both halves. A leaf projects into one tile's Voronoi
    /// bin; it preserves sub-tile placement when that bin already has room.
    fn spread(&self, cells: &mut [usize], pos: &mut [Point]) {
        if cells.is_empty() {
            return;
        }
        let half = SCALE / 2;
        match &self.region {
            Region::Tile((x, y)) => {
                for &c in cells.iter() {
                    pos[c].0 = pos[c].0.clamp((x - half).max(0), x + half - 1);
                    pos[c].1 = pos[c].1.clamp((y - half).max(0), y + half - 1);
                }
            }
            Region::Split {
                x_axis,
                at,
                left,
                right,
            } => {
                let axis = |c: usize| if *x_axis { pos[c].0 } else { pos[c].1 };
                let natural = cells.iter().filter(|&&c| axis(c) < *at).count();
                let n = if cells.len() <= self.capacity {
                    natural.clamp(
                        cells.len().saturating_sub(right.capacity),
                        left.capacity.min(cells.len()),
                    )
                } else {
                    // Oversubscribed pool: apportion overflow proportionally;
                    // the legalizer will report any actual capacity failure.
                    (cells.len() as u64 * left.capacity as u64 / self.capacity as u64) as usize
                };
                if n != 0 && n != cells.len() {
                    cells.select_nth_unstable_by_key(n, |&c| (axis(c), c));
                }
                let (a, b) = cells.split_at_mut(n);
                left.spread(a, pos);
                right.spread(b, pos);
            }
        }
    }
}
