use crate::PhysState;
use crate::legalize::{PlacementCtx, Point};
use crate::rng::XorShift64;
use crate::timing::PlacementTiming;
use siloom_ir::{CellId, NetId, Netlist};
use siloom_physdb::{Arch, TileCoord};
use std::collections::{BTreeMap, BTreeSet};

pub(crate) const SCALE: i64 = 1024; // sub-tile precision
const MAX_NET_PINS: usize = 256;
// A bank enable describes which registers should stay near the driver.
// Bound per-move work even for these nets; larger trees retain timing edges.
const MAX_BANK_SINKS: usize = 512;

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
            if pin_count < 2
                || (pin_count > MAX_NET_PINS
                    && (n.users.len() > MAX_BANK_SINKS
                        || !siloom_physdb::drives_register_bank(arch, nl, n)))
                || (n.is_clock && !is_clk_buf_feed)
                || n.driver
                    .as_ref()
                    .is_some_and(|p| matches!(nl.cell_kind(p.cell), "VCC" | "GND"))
                || (!is_clk_buf_feed
                    && n.users.iter().any(|p| {
                        arch.is_clock_port(nl.cell_kind(p.cell), nl.interner.resolve(p.port))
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

type UnitPin = (usize, f64, f64);
type UnitNet = (NetId, Vec<UnitPin>, f64, f64);
type CritSpring = (usize, f64, f64, usize, f64, f64, f64);

/// Bound-to-Bound (B2B) quadratic global placer with Jacobi-preconditioned
/// Conjugate Gradient and recursive capacity spreading (HeAP / SimPL style).
///
/// Solves at the rigid-unit level with exact member `(dx, dy)` pin offsets so
/// multi-cell clusters (ALU carry chains, wide-LUT muxes) move cohesively and
/// pull their fanin/fanout cones toward the actual tile of each member pin.
pub(crate) fn relax(
    ctx: &PlacementCtx<'_>,
    nets: &SteeringNets,
    iterations: usize,
    timing: Option<&PlacementTiming<'_>>,
    seed: u64,
    extra_fixed: Option<&PhysState>,
    initial_pos: Option<&[Point]>,
) -> Vec<Point> {
    let meta = ctx.db.meta();
    let max_x = f64::from(meta.width.saturating_sub(1));
    let max_y = f64::from(meta.height.saturating_sub(1));
    let cx = max_x * 0.5;
    let cy = max_y * 0.5;

    let num_cells = ctx.cell_kinds.len();
    let center = ((cx * SCALE as f64) as i64, (cy * SCALE as f64) as i64);
    let mut pos = initial_pos
        .filter(|p| p.len() == num_cells)
        .map_or_else(|| vec![center; num_cells], |p| p.to_vec());
    let mut fixed_cell = vec![false; num_cells];
    for (&cell, &bel) in &ctx.packed.fixed_bels {
        fixed_cell[cell.0 as usize] = true;
        if let Some(c) = ctx.coords.get(bel.0 as usize).copied().flatten() {
            pos[cell.0 as usize] = (i64::from(c.x) * SCALE, i64::from(c.y) * SCALE);
        }
    }
    if let Some(st) = extra_fixed {
        for (ci, bel_opt) in st.cell_to_bel().iter().enumerate() {
            if let Some(bel) = bel_opt {
                fixed_cell[ci] = true;
                if let Some(c) = ctx.coords.get(bel.0 as usize).copied().flatten() {
                    pos[ci] = (i64::from(c.x) * SCALE, i64::from(c.y) * SCALE);
                }
            }
        }
    }

    let mut pools = density_pools(ctx, &fixed_cell, extra_fixed);
    if iterations == 0 || nets.nets.is_empty() {
        for (cut, cells) in &mut pools {
            cut.spread(cells, &mut pos);
        }
        return pos;
    }

    // Map each cell to its rigid unit and record its `(dx, dy)` tile offset
    // relative to the unit root, plus valid root coordinate bounds.
    let num_units = ctx.units.len();
    let mut cell_to_unit = vec![0usize; num_cells];
    let mut cell_ox = vec![0i16; num_cells];
    let mut cell_oy = vec![0i16; num_cells];
    let mut unit_fixed = vec![false; num_units];
    let mut unit_min_x = vec![0.0f64; num_units];
    let mut unit_max_x = vec![max_x; num_units];
    let mut unit_min_y = vec![0.0f64; num_units];
    let mut unit_max_y = vec![max_y; num_units];
    let mut ux = vec![cx; num_units];
    let mut uy = vec![cy; num_units];
    let mut rng = (seed > 1 && initial_pos.is_none()).then(|| XorShift64::new(seed));

    for (ui, u) in ctx.units.iter().enumerate() {
        cell_to_unit[u.root.0 as usize] = ui;
        let (mut min_dx, mut max_dx, mut min_dy, mut max_dy) = (0i16, 0i16, 0i16, 0i16);
        for &(c, dx, dy, _) in &u.members {
            cell_to_unit[c.0 as usize] = ui;
            cell_ox[c.0 as usize] = dx;
            cell_oy[c.0 as usize] = dy;
            min_dx = min_dx.min(dx);
            max_dx = max_dx.max(dx);
            min_dy = min_dy.min(dy);
            max_dy = max_dy.max(dy);
        }
        unit_min_x[ui] = f64::from(-min_dx).clamp(0.0, max_x);
        unit_max_x[ui] = (max_x - f64::from(max_dx)).clamp(unit_min_x[ui], max_x);
        unit_min_y[ui] = f64::from(-min_dy).clamp(0.0, max_y);
        unit_max_y[ui] = (max_y - f64::from(max_dy)).clamp(unit_min_y[ui], max_y);

        let mut is_fix = false;
        let mut fx_sum = 0.0f64;
        let mut fy_sum = 0.0f64;
        let mut f_cnt = 0usize;
        for c in u.cells() {
            let ci = c.0 as usize;
            if fixed_cell[ci] {
                is_fix = true;
                fx_sum += pos[ci].0 as f64 / SCALE as f64 - f64::from(cell_ox[ci]);
                fy_sum += pos[ci].1 as f64 / SCALE as f64 - f64::from(cell_oy[ci]);
                f_cnt += 1;
            }
        }
        unit_fixed[ui] = is_fix;
        if is_fix && f_cnt > 0 {
            ux[ui] = fx_sum / f_cnt as f64;
            uy[ui] = fy_sum / f_cnt as f64;
        } else if initial_pos.is_some() {
            let root_pt = pos[u.root.0 as usize];
            ux[ui] = (root_pt.0 as f64 / SCALE as f64).clamp(unit_min_x[ui], unit_max_x[ui]);
            uy[ui] = (root_pt.1 as f64 / SCALE as f64).clamp(unit_min_y[ui], unit_max_y[ui]);
        } else if let Some(r) = rng.as_mut() {
            let jx = (f64::from(r.next_u32() % 4096) / 4096.0 - 0.5) * 4.0;
            let jy = (f64::from(r.next_u32() % 4096) / 4096.0 - 0.5) * 4.0;
            ux[ui] = (cx + jx).clamp(unit_min_x[ui], unit_max_x[ui]);
            uy[ui] = (cy + jy).clamp(unit_min_y[ui], unit_max_y[ui]);
        } else {
            ux[ui] = cx.clamp(unit_min_x[ui], unit_max_x[ui]);
            uy[ui] = cy.clamp(unit_min_y[ui], unit_max_y[ui]);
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

    // Deduplicate each steering net's pins at the `(unit, dx, dy)` level so
    // cells in different tiles of a carry chain retain their exact pin offsets.
    let mut unit_nets: Vec<UnitNet> = nets
        .nets
        .iter()
        .filter_map(|n| {
            let mut raw: Vec<(usize, i16, i16)> = n
                .pins
                .iter()
                .map(|c| {
                    let ci = c.0 as usize;
                    (cell_to_unit[ci], cell_ox[ci], cell_oy[ci])
                })
                .collect();
            raw.sort_unstable();
            raw.dedup();
            // Need at least two distinct units for the net to exert a force.
            let first_u = raw.first()?.0;
            if raw.iter().all(|&(u, _, _)| u == first_u) {
                return None;
            }
            let upins: Vec<UnitPin> = raw
                .into_iter()
                .map(|(u, ox, oy)| (u, f64::from(ox), f64::from(oy)))
                .collect();
            let base_w = n.weight as f64 / 1000.0;
            Some((n.id, upins, base_w, base_w))
        })
        .collect();

    let outer_iters = (iterations / 5).clamp(4, 8);
    let spring_gain = match seed {
        0 | 1 => 1.0,
        _ => match seed % 4 {
            2 => 1.15,
            3 => 0.9,
            0 => 1.3,
            _ => 1.05,
        },
    };
    let mut crit_springs: Vec<CritSpring> = Vec::new();
    let mut anchor_x: Vec<f64> = var_to_unit.iter().map(|&ui| ux[ui]).collect();
    let mut anchor_y: Vec<f64> = var_to_unit.iter().map(|&ui| uy[ui]).collect();
    let mut sol_x = anchor_x.clone();
    let mut sol_y = anchor_y.clone();
    let mut diag = vec![0.0f64; n_vars];
    let mut rhs = vec![0.0f64; n_vars];
    let mut off: Vec<Vec<(usize, f64)>> = vec![Vec::new(); n_vars];

    // If warm-starting from Stage 1 (e.g. macro-anchored Stage 2), seed timing
    // springs immediately from the current coordinates.
    if initial_pos.is_some()
        && let Some(pt) = timing
    {
        update_timing_weights(
            pt,
            &pos,
            &cell_to_unit,
            UnitOffsets {
                ox: &cell_ox,
                oy: &cell_oy,
            },
            spring_gain,
            &mut unit_nets,
            &mut crit_springs,
        );
    }

    for outer in 0..outer_iters {
        // Gentle anchor on iter 0 pulls logic together cleanly; progressively
        // stronger anchors on later iterations honor capacity spreading.
        let alpha = if outer == 0 {
            if initial_pos.is_some() { 0.02 } else { 1e-3 }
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
                let pin_pos =
                    |(u, ox, oy): (usize, f64, f64)| coords[u] + if axis == 0 { ox } else { oy };
                let mut min_p = upins[0];
                let mut max_p = upins[0];
                let mut min_c = pin_pos(min_p);
                let mut max_c = min_c;
                for &pin in &upins[1..] {
                    let c = pin_pos(pin);
                    if c < min_c {
                        min_c = c;
                        min_p = pin;
                    }
                    if c > max_c {
                        max_c = c;
                        max_p = pin;
                    }
                }
                let scale = 2.0 * wn / ((p - 1) as f64);
                let mut add_edge = |a: (usize, f64, f64), b: (usize, f64, f64)| {
                    if a.0 == b.0 {
                        return;
                    }
                    let oa = if axis == 0 { a.1 } else { a.2 };
                    let ob = if axis == 0 { b.1 } else { b.2 };
                    let w = scale / ((coords[a.0] + oa) - (coords[b.0] + ob)).abs().max(1.0);
                    match (unit_to_var[a.0], unit_to_var[b.0]) {
                        (Some(va), Some(vb)) => {
                            diag[va] += w;
                            diag[vb] += w;
                            off[va].push((vb, w));
                            off[vb].push((va, w));
                            rhs[va] += w * (ob - oa);
                            rhs[vb] += w * (oa - ob);
                        }
                        (Some(va), None) => {
                            diag[va] += w;
                            rhs[va] += w * (coords[b.0] + ob - oa);
                        }
                        (None, Some(vb)) => {
                            diag[vb] += w;
                            rhs[vb] += w * (coords[a.0] + oa - ob);
                        }
                        (None, None) => {}
                    }
                };
                for &pin in upins {
                    if pin != min_p {
                        add_edge(pin, min_p);
                    }
                    if pin != max_p && pin != min_p {
                        add_edge(pin, max_p);
                    }
                }
            }
            // Per-edge critical springs (HeAP-style) with exact member offsets:
            // pull critical `(drv, sink)` pairs directly toward each other's
            // actual pin tile using a sub-linear `1/sqrt(d)` denominator.
            for &(du, dox, doy, su, sox, soy, w_edge) in &crit_springs {
                if du == su {
                    continue;
                }
                let od = if axis == 0 { dox } else { doy };
                let os = if axis == 0 { sox } else { soy };
                let d = ((coords[du] + od) - (coords[su] + os)).abs().max(1.0);
                let w = 2.0 * w_edge / d.sqrt();
                match (unit_to_var[du], unit_to_var[su]) {
                    (Some(va), Some(vb)) => {
                        diag[va] += w;
                        diag[vb] += w;
                        off[va].push((vb, w));
                        off[vb].push((va, w));
                        rhs[va] += w * (os - od);
                        rhs[vb] += w * (od - os);
                    }
                    (Some(va), None) => {
                        diag[va] += w;
                        rhs[va] += w * (coords[su] + os - od);
                    }
                    (None, Some(vb)) => {
                        diag[vb] += w;
                        rhs[vb] += w * (coords[du] + od - os);
                    }
                    (None, None) => {}
                }
            }
            let sol = if axis == 0 { &mut sol_x } else { &mut sol_y };
            solve_pcg(&diag, &off, &rhs, sol, 40);
            let out_u = if axis == 0 { &mut ux } else { &mut uy };
            let mins = if axis == 0 { &unit_min_x } else { &unit_min_y };
            let maxs = if axis == 0 { &unit_max_x } else { &unit_max_y };
            for (vi, &ui) in var_to_unit.iter().enumerate() {
                let v = sol[vi].clamp(mins[ui], maxs[ui]);
                sol[vi] = v;
                out_u[ui] = v;
            }
        }

        // Write rigid member coordinates to `pos`, then apply capacity spreading.
        write_rigid_unit_positions(
            ctx,
            &unit_fixed,
            (&ux, &uy),
            UnitOffsets {
                ox: &cell_ox,
                oy: &cell_oy,
            },
            (max_x, max_y),
            &mut pos,
        );
        for (cut, cells) in &mut pools {
            cut.spread(cells, &mut pos);
        }
        // Update unit anchors from the mean implied root position across all
        // members of each movable unit so carry chains stay coherent.
        for (vi, &ui) in var_to_unit.iter().enumerate() {
            let u = &ctx.units[ui];
            let mut sx = 0.0f64;
            let mut sy = 0.0f64;
            let mut cnt = 0usize;
            for c in u.cells() {
                let ci = c.0 as usize;
                sx += pos[ci].0 as f64 / SCALE as f64 - f64::from(cell_ox[ci]);
                sy += pos[ci].1 as f64 / SCALE as f64 - f64::from(cell_oy[ci]);
                cnt += 1;
            }
            let ax = (sx / cnt.max(1) as f64).clamp(unit_min_x[ui], unit_max_x[ui]);
            let ay = (sy / cnt.max(1) as f64).clamp(unit_min_y[ui], unit_max_y[ui]);
            anchor_x[vi] = ax;
            anchor_y[vi] = ay;
            ux[ui] = ax;
            uy[ui] = ay;
            sol_x[vi] = ax;
            sol_y[vi] = ay;
        }
        // Reconstruct coherent rigid positions for all movable clusters before
        // running timing estimation or returning final coordinates.
        write_rigid_unit_positions(
            ctx,
            &unit_fixed,
            (&ux, &uy),
            UnitOffsets {
                ox: &cell_ox,
                oy: &cell_oy,
            },
            (max_x, max_y),
            &mut pos,
        );
        // Timing-weighted B2B + per-edge critical springs: refresh from current
        // coherent coordinates so subsequent CG solves pull critical paths tight.
        if let Some(pt) = timing
            && outer + 1 < outer_iters
        {
            update_timing_weights(
                pt,
                &pos,
                &cell_to_unit,
                UnitOffsets {
                    ox: &cell_ox,
                    oy: &cell_oy,
                },
                spring_gain,
                &mut unit_nets,
                &mut crit_springs,
            );
        }
    }
    pos
}

#[derive(Clone, Copy)]
struct UnitOffsets<'a> {
    ox: &'a [i16],
    oy: &'a [i16],
}

fn write_rigid_unit_positions(
    ctx: &PlacementCtx<'_>,
    unit_fixed: &[bool],
    (ux, uy): (&[f64], &[f64]),
    offsets: UnitOffsets<'_>,
    (max_x, max_y): (f64, f64),
    pos: &mut [Point],
) {
    let UnitOffsets {
        ox: cell_ox,
        oy: cell_oy,
    } = offsets;
    for (ui, u) in ctx.units.iter().enumerate() {
        if unit_fixed[ui] {
            continue;
        }
        for c in u.cells() {
            let ci = c.0 as usize;
            let px = (ux[ui] + f64::from(cell_ox[ci])).clamp(0.0, max_x);
            let py = (uy[ui] + f64::from(cell_oy[ci])).clamp(0.0, max_y);
            pos[ci] = ((px * SCALE as f64) as i64, (py * SCALE as f64) as i64);
        }
    }
}

fn update_timing_weights(
    pt: &PlacementTiming<'_>,
    pos: &[Point],
    cell_to_unit: &[usize],
    offsets: UnitOffsets<'_>,
    spring_gain: f64,
    unit_nets: &mut [UnitNet],
    crit_springs: &mut Vec<CritSpring>,
) {
    let UnitOffsets {
        ox: cell_ox,
        oy: cell_oy,
    } = offsets;
    let (crits, edges) = pt.point_critical_edges(pos, SCALE, 750);
    if !crits.is_empty() {
        for (nid, upins, base_w, eff_w) in unit_nets.iter_mut() {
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
        let di = drv.0 as usize;
        let si = sink.0 as usize;
        let du = cell_to_unit[di];
        let su = cell_to_unit[si];
        if du != su {
            let t = (f64::from(crit.saturating_sub(700)) / 300.0).clamp(0.0, 1.0);
            let w = (0.5 + 8.0 * t * t * t) * spring_gain;
            crit_springs.push((
                du,
                f64::from(cell_ox[di]),
                f64::from(cell_oy[di]),
                su,
                f64::from(cell_ox[si]),
                f64::from(cell_oy[si]),
                w,
            ));
        }
    }
}

/// Each pool groups cells that accept the same set of BEL kinds (e.g. LUT1–4
/// on Gowin). Count actual free BELs, not the area of the device bounding box.
/// Architecture-specific interactions between pools and rigid cluster shapes
/// are handled by legalization, not by this continuous approximation.
fn density_pools(
    ctx: &PlacementCtx<'_>,
    fixed: &[bool],
    extra_fixed: Option<&PhysState>,
) -> Vec<(Cut, Vec<usize>)> {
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
    if let Some(st) = extra_fixed {
        for (bi, occ) in st.bel_to_cell().iter().enumerate() {
            if occ.is_some()
                && let Some(slot) = locked.get_mut(bi)
            {
                *slot = true;
            }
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
