use crate::legalize::{PlacementCtx, Point};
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
            if !(2..=MAX_NET_PINS).contains(&pin_count)
                || n.is_clock
                || n.driver.as_ref().is_some_and(|p| {
                    matches!(
                        nl.interner.resolve(nl.cells[p.cell.0 as usize].kind),
                        "VCC" | "GND"
                    )
                })
                || n.users.iter().any(|p| {
                    arch.is_clock_port(
                        nl.interner.resolve(nl.cells[p.cell.0 as usize].kind),
                        nl.interner.resolve(p.port),
                    )
                })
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

pub(crate) fn relax(ctx: &PlacementCtx<'_>, nets: &SteeringNets, iterations: usize) -> Vec<Point> {
    let meta = ctx.db.meta();
    let center = (
        i64::from(meta.width.saturating_sub(1)) * SCALE / 2,
        i64::from(meta.height.saturating_sub(1)) * SCALE / 2,
    );
    let mut pos = vec![center; ctx.cell_kinds.len()];
    let mut fixed = vec![false; pos.len()];
    for (&cell, &bel) in &ctx.packed.fixed_bels {
        fixed[cell.0 as usize] = true;
        if let Some(c) = ctx.coords.get(bel.0 as usize).copied().flatten() {
            pos[cell.0 as usize] = (i64::from(c.x) * SCALE, i64::from(c.y) * SCALE);
        }
    }
    let mut pools = density_pools(ctx, &fixed);
    let mut centers = vec![center; nets.nets.len()];
    let mut next = pos.clone();
    for i in 0..iterations {
        for (n, point) in nets.nets.iter().zip(&mut centers) {
            let (x, y) = n
                .pins
                .iter()
                .map(|c| pos[c.0 as usize])
                .fold((0, 0), |(sx, sy), (x, y)| (sx + x, sy + y));
            *point = (x / n.pins.len() as i64, y / n.pins.len() as i64);
        }
        for c in 0..pos.len() {
            if fixed[c] || nets.by_cell[c].is_empty() {
                next[c] = pos[c];
                continue;
            }
            let (mut x, mut y, mut w) = (0i128, 0i128, 0i128);
            for &ni in &nets.by_cell[c] {
                let weight = i128::from(nets.nets[ni].weight);
                x += i128::from(centers[ni].0) * weight;
                y += i128::from(centers[ni].1) * weight;
                w += weight;
            }
            next[c] = (
                (pos[c].0 + (x / w) as i64) / 2,
                (pos[c].1 + (y / w) as i64) / 2,
            );
        }
        std::mem::swap(&mut pos, &mut next);
        if (i + 1) % 4 == 0 || i + 1 == iterations {
            for (cut, cells) in &mut pools {
                cut.spread(cells, &mut pos);
            }
        }
    }
    if iterations == 0 {
        for (cut, cells) in &mut pools {
            cut.spread(cells, &mut pos);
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
