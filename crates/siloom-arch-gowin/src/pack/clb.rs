//! Gowin CLB packing: wide-LUT (`MUX2_LUT5..8`) trees, fast-pin promotion, and ALU carry chains.

use super::{ConstNets, net_driven_by, rewire_port};
use crate::arch::{ALU0_Z, ALUS_PER_TILE, gowin_mux_level, is_gowin_lut};
use rustc_hash::{FxHashMap, FxHashSet};
use siloom_ir::{CellId, NetId, Netlist, PortDir, Signal};
use siloom_pack::PackError;
use siloom_physdb::RelativeCluster;

fn mux_canonical_z(level: u8) -> i16 {
    match level {
        5 => 16,
        6 => 18,
        7 => 22,
        _ => 29,
    }
}

/// `(port, dx, dz)` of the two children of a wide-LUT mux, mirroring nextpnr
/// `GowinPacker::pack_wideluts` (`MUX2_LUT8.I0` comes from the next tile).
fn mux_children(level: u8) -> [(&'static str, i16, i16); 2] {
    match level {
        8 => [("I0", 1, -7), ("I1", 0, -7)],
        7 => [("I0", 0, 4), ("I1", 0, -4)],
        6 => [("I0", 0, 2), ("I1", 0, -2)],
        _ => [("I0", 0, -16), ("I1", 0, 2 - 16)],
    }
}

/// Position of a LUT leaf inside a wide-LUT cluster.
#[derive(Debug, Clone, Copy)]
pub(super) struct WideLutPos {
    pub(super) cluster: usize,
    pub(super) dx: i16,
    /// `z` offset from the cluster root.
    pub(super) dz: i16,
    /// `z` of the LUT when the root sits at its canonical (lowest) `z`.
    pub(super) canon_z: i16,
}

/// Match result for a 2:1 mux LUT: `(d0_port, d1_port, sel_port, inv_d0, inv_d1)`.
struct Mux2Match {
    d0_port: &'static str,
    d1_port: &'static str,
    sel_port: &'static str,
    inv_d0: bool,
    inv_d1: bool,
}

/// If `lut_kind`/`init` implements a 2:1 mux `sel ? (d1 ^ inv_d1) : (d0 ^ inv_d0)`
/// over any 3 of its inputs (`I0..I2` for `LUT3`, any 3 of `I0..I3` for `LUT4`),
/// return its pin mapping and input polarities.
fn match_mux2_lut(kind: &str, init: &str) -> Option<Mux2Match> {
    const PORTS4: [&str; 4] = ["I0", "I1", "I2", "I3"];
    let (tt, active_ports): (u16, [&'static str; 3]) = match kind {
        "LUT3" => (
            u16::try_from(siloom_ir::param::parse_exact_lut_init(init, 3)?).ok()?,
            ["I0", "I1", "I2"],
        ),
        "LUT4" => {
            let full = u16::try_from(siloom_ir::param::parse_exact_lut_init(init, 4)?).ok()?;
            // Find the single unused variable (if any) among I0..I3.
            let mut unused = None;
            for v in 0..4usize {
                let stride = 1usize << v;
                let indep = (0..16usize)
                    .filter(|&i| (i & stride) == 0)
                    .all(|i| ((full >> i) & 1) == ((full >> (i | stride)) & 1));
                if indep {
                    unused = Some(v);
                    break;
                }
            }
            let drop_v = unused?;
            let mut rem = [0usize; 3];
            let mut ri = 0;
            for v in 0..4usize {
                if v != drop_v {
                    rem[ri] = v;
                    ri += 1;
                }
            }
            let mut compact = 0u16;
            for r in 0..8usize {
                let mut idx4 = 0usize;
                for (bit, &v) in rem.iter().enumerate() {
                    if ((r >> bit) & 1) != 0 {
                        idx4 |= 1 << v;
                    }
                }
                compact |= ((full >> idx4) & 1) << r;
            }
            (compact, [PORTS4[rem[0]], PORTS4[rem[1]], PORTS4[rem[2]]])
        }
        _ => return None,
    };
    // Try non-inverted polarities first so we avoid unnecessary child INIT flips.
    for &(inv0, inv1) in &[(false, false), (true, false), (false, true), (true, true)] {
        for (sel, &sel_port) in active_ports.iter().enumerate() {
            let others: [usize; 2] = match sel {
                0 => [1, 2],
                1 => [0, 2],
                _ => [0, 1],
            };
            for &(d0, d1) in &[(others[0], others[1]), (others[1], others[0])] {
                let mut expected = 0u16;
                for r in 0..8u16 {
                    let s = (r >> sel) & 1;
                    let bit = if s != 0 {
                        ((r >> d1) & 1) ^ u16::from(inv1)
                    } else {
                        ((r >> d0) & 1) ^ u16::from(inv0)
                    };
                    expected |= bit << r;
                }
                if tt == expected {
                    return Some(Mux2Match {
                        d0_port: active_ports[d0],
                        d1_port: active_ports[d1],
                        sel_port,
                        inv_d0: inv0,
                        inv_d1: inv1,
                    });
                }
            }
        }
    }
    None
}

/// Whether `cid` or any descendant leaf/mux cell in its `I0`/`I1` mux tree is
/// `INS_LOC`-locked. Merging a locked subtree into a wider `MUX2_LUT6..8` can
/// change its fixed relative BEL slot and make the lock unsatisfiable.
fn subtree_has_locked_cell(nl: &Netlist, cid: CellId, locked_cells: &FxHashSet<CellId>) -> bool {
    if locked_cells.contains(&cid) {
        return true;
    }
    if gowin_mux_level(nl.cell_kind(cid)).is_some() {
        for p in ["I0", "I1"] {
            if let Some(n) = nl.port_net(cid, p)
                && let Some(drv) = nl.nets[n].driver.as_ref()
                && subtree_has_locked_cell(nl, drv.cell, locked_cells)
            {
                return true;
            }
        }
    }
    false
}

/// Whether a single-fanout `LUT1..4` or `MUX2_LUT*` subtree can have its output
/// polarity inverted by flipping its leaf LUT `INIT` bits without disturbing
/// any externally observed top-level port net or protected (`keep`/`INS_LOC`) cell.
fn can_invert_mux_subtree(
    nl: &Netlist,
    cid: CellId,
    locked_cells: &FxHashSet<CellId>,
    top_port_nets: &FxHashSet<NetId>,
) -> bool {
    if locked_cells.contains(&cid) || siloom_synth::is_keep_attr(&nl.cells[cid]) {
        return false;
    }
    let cell = &nl.cells[cid];
    let kind = nl.interner.resolve(cell.kind);
    if is_gowin_lut(kind) {
        if nl
            .port_net(cid, "F")
            .is_some_and(|n| top_port_nets.contains(&n))
        {
            return false;
        }
        return cell
            .params
            .get("INIT")
            .is_some_and(|s| !s.is_empty() && s.bytes().all(|b| b == b'0' || b == b'1'));
    }
    if gowin_mux_level(kind).is_some() {
        if nl
            .port_net(cid, "O")
            .is_some_and(|n| top_port_nets.contains(&n))
        {
            return false;
        }
        let (Some(n0), Some(n1)) = (nl.port_net(cid, "I0"), nl.port_net(cid, "I1")) else {
            return false;
        };
        if nl.nets[n0].users.len() != 1
            || nl.nets[n1].users.len() != 1
            || top_port_nets.contains(&n0)
            || top_port_nets.contains(&n1)
        {
            return false;
        }
        let (Some(d0), Some(d1)) = (
            nl.nets[n0].driver.as_ref().map(|d| d.cell),
            nl.nets[n1].driver.as_ref().map(|d| d.cell),
        ) else {
            return false;
        };
        return can_invert_mux_subtree(nl, d0, locked_cells, top_port_nets)
            && can_invert_mux_subtree(nl, d1, locked_cells, top_port_nets);
    }
    false
}

/// Invert the output of a single-fanout `LUT1..4` or `MUX2_LUT*` subtree by
/// flipping all leaf LUT `INIT` bits.
fn invert_mux_subtree(nl: &mut Netlist, cid: CellId) {
    let kind = nl.cell_kind(cid).to_owned();
    if is_gowin_lut(&kind) {
        if let Some(init) = nl.cells[cid].params.get_mut("INIT") {
            let flipped: String = init
                .bytes()
                .map(|b| if b == b'0' { '1' } else { '0' })
                .collect();
            *init = flipped;
        }
        return;
    }
    if gowin_mux_level(&kind).is_some() {
        let d0 = nl
            .port_net(cid, "I0")
            .and_then(|n| nl.nets[n].driver.as_ref().map(|d| d.cell));
        let d1 = nl
            .port_net(cid, "I1")
            .and_then(|n| nl.nets[n].driver.as_ref().map(|d| d.cell));
        if let Some(c0) = d0 {
            invert_mux_subtree(nl, c0);
        }
        if let Some(c1) = d1 {
            invert_mux_subtree(nl, c1);
        }
    }
}

/// Infer Gowin hardwired wide-LUT muxes (`MUX2_LUT5`, `MUX2_LUT6`, `MUX2_LUT7`)
/// from 2:1 mux `LUT3`/`LUT4` cells (in any input permutation or input polarity)
/// whose two data inputs are distinct single-fanout `LUT1..4` (or lower-level
/// `MUX2_LUT*`) cells.
pub(super) fn infer_gowin_wide_muxes(
    nl: &mut Netlist,
    locked_cells: &FxHashSet<CellId>,
    ff_d_from_sel: bool,
) -> Result<(), PackError> {
    let mut top_port_nets: FxHashSet<NetId> = FxHashSet::default();
    for port in &nl.top_ports {
        for &sig in &port.bits {
            if let Signal::Net(n) = sig {
                top_port_nets.insert(n);
            }
        }
    }
    // Never promote or absorb `INS_LOC`-locked cells or leaves already owned by
    // pre-existing `MUX2_LUT5..8` cells (e.g. from native K=5 AIG mapping).
    keep_overflow_on_carry_chain(nl, locked_cells, &top_port_nets)?;
    let mut claimed: FxHashSet<CellId> = locked_cells.clone();
    for cell in &nl.cells {
        if matches!(
            nl.interner.resolve(cell.kind),
            "MUX2_LUT5" | "MUX2_LUT6" | "MUX2_LUT7" | "MUX2_LUT8"
        ) {
            for p in ["I0", "I1"] {
                if let Some(n) = nl.port_net(cell.id, p)
                    && let Some(drv) = nl.nets[n].driver.as_ref()
                {
                    claimed.insert(drv.cell);
                }
            }
        }
    }
    // Without `ff_d_from_sel`, a `MUX2_LUT*` cannot drive `DFF.D` without a
    // `$pass_lut`, so skip promoting a root `LUT3` that directly feeds `DFF.D`.
    let mut dff_d_nets: FxHashSet<NetId> = FxHashSet::default();
    if !ff_d_from_sel {
        for cell in &nl.cells {
            if crate::arch::is_gowin_dff(nl.interner.resolve(cell.kind))
                && let Some(n) = nl.port_net(cell.id, "D")
            {
                dff_d_nets.insert(n);
            }
        }
    }
    let promote_levels = |nl: &mut Netlist,
                          claimed: &mut FxHashSet<CellId>,
                          cur_locked: &FxHashSet<CellId>,
                          levels: &[(&str, Option<u8>)]|
     -> Result<(), PackError> {
        for &(target_kind, child_lvl) in levels {
            let mut upgrades: Vec<(CellId, Mux2Match, CellId, CellId)> = Vec::new();
            let mut promoted_this_pass: FxHashSet<CellId> = FxHashSet::default();
            for ci in 0..nl.cells.len() {
                let cid = CellId(ci as u32);
                if claimed.contains(&cid) {
                    continue;
                }
                let cell = &nl.cells[ci];
                let kind = nl.interner.resolve(cell.kind);
                let Some(init) = cell.params.get("INIT").map(String::as_str) else {
                    continue;
                };
                let Some(m) = match_mux2_lut(kind, init) else {
                    continue;
                };
                let (Some(n0), Some(n1), Some(_ns), Some(nf)) = (
                    nl.port_net(cid, m.d0_port),
                    nl.port_net(cid, m.d1_port),
                    nl.port_net(cid, m.sel_port),
                    nl.port_net(cid, "F"),
                ) else {
                    continue;
                };
                if !ff_d_from_sel && dff_d_nets.contains(&nf) {
                    continue;
                }
                if nl.nets[n0].users.len() != 1 || nl.nets[n1].users.len() != 1 {
                    continue;
                }
                let (Some(d0), Some(d1)) = (
                    nl.nets[n0].driver.as_ref().map(|d| d.cell),
                    nl.nets[n1].driver.as_ref().map(|d| d.cell),
                ) else {
                    continue;
                };
                if d0 == d1
                    || claimed.contains(&d0)
                    || claimed.contains(&d1)
                    || promoted_this_pass.contains(&d0)
                    || promoted_this_pass.contains(&d1)
                {
                    continue;
                }
                let child_ok = |c: CellId| {
                    let k = nl.cell_kind(c);
                    match child_lvl {
                        None => is_gowin_lut(k),
                        Some(lvl) => gowin_mux_level(k) == Some(lvl),
                    }
                };
                if child_ok(d0)
                    && child_ok(d1)
                    && !subtree_has_locked_cell(nl, d0, cur_locked)
                    && !subtree_has_locked_cell(nl, d1, cur_locked)
                    && (!m.inv_d0 || can_invert_mux_subtree(nl, d0, cur_locked, &top_port_nets))
                    && (!m.inv_d1 || can_invert_mux_subtree(nl, d1, cur_locked, &top_port_nets))
                {
                    claimed.insert(d0);
                    claimed.insert(d1);
                    promoted_this_pass.insert(cid);
                    upgrades.push((cid, m, d0, d1));
                }
            }
            for (cid, m, d0, d1) in upgrades {
                if m.inv_d0 {
                    invert_mux_subtree(nl, d0);
                }
                if m.inv_d1 {
                    invert_mux_subtree(nl, d1);
                }
                let i0 = nl.port_net(cid, m.d0_port).unwrap();
                let i1 = nl.port_net(cid, m.d1_port).unwrap();
                let ns = nl.port_net(cid, m.sel_port).unwrap();
                let nf = nl.port_net(cid, "F").unwrap();
                for p in ["I0", "I1", "I2", "I3", "F"] {
                    nl.disconnect_port(cid, p);
                }
                nl.cells[cid].kind = nl.interner.intern(target_kind);
                nl.cells[cid].params.remove("INIT");
                nl.connect(cid, "I0", PortDir::Input, i0)?;
                nl.connect(cid, "I1", PortDir::Input, i1)?;
                nl.connect(cid, "S0", PortDir::Input, ns)?;
                nl.connect(cid, "O", PortDir::Output, nf)?;
            }
        }
        Ok(())
    };
    promote_levels(
        nl,
        &mut claimed,
        locked_cells,
        &[
            ("MUX2_LUT5", None),
            ("MUX2_LUT6", Some(5u8)),
            ("MUX2_LUT7", Some(6u8)),
        ],
    )?;
    let remap = crate::shannon::infer_shannon_wide_muxes(
        nl,
        &mut claimed,
        locked_cells,
        &top_port_nets,
        ff_d_from_sel,
    )?;
    // Re-run MUX2_LUT6/7 promotion so newly created Shannon MUX2_LUT5/6 cells can merge upward.
    // Remap `locked_cells` using the compaction map returned by `remove_cells`.
    let post_locked: FxHashSet<CellId> = if let Some(remap) = remap {
        locked_cells
            .iter()
            .filter_map(|&c| remap[c.0 as usize])
            .collect()
    } else {
        locked_cells.clone()
    };
    let mut post_claimed: FxHashSet<CellId> = post_locked.clone();
    for cell in &nl.cells {
        if matches!(
            nl.interner.resolve(cell.kind),
            "MUX2_LUT5" | "MUX2_LUT6" | "MUX2_LUT7" | "MUX2_LUT8"
        ) {
            for p in ["I0", "I1"] {
                if let Some(n) = nl.port_net(cell.id, p)
                    && let Some(drv) = nl.nets[n].driver.as_ref()
                {
                    post_claimed.insert(drv.cell);
                }
            }
        }
    }
    promote_levels(
        nl,
        &mut post_claimed,
        &post_locked,
        &[("MUX2_LUT6", Some(5u8)), ("MUX2_LUT7", Some(6u8))],
    )?;
    Ok(())
}

/// Promote `LUT1`/`LUT2`/`LUT3` cells to `LUT4` using the fastest input pins
/// (`I3`, `I2..I3`, `I1..I3`) instead of the slowest `I0..I2` pins.
///
/// On Gowin silicon, `I3 -> F` (`d_f`) is ~180–400 ps faster than `I0 -> F`
/// (`a_f`), so shifting small LUTs to the upper pins saves ~100–200 ps per LUT
/// stage at zero area or routing cost.
pub(crate) fn promote_small_luts_to_fast_pins(nl: &mut Netlist) -> Result<(), PackError> {
    let lut4_sym = nl.interner.intern("LUT4");
    for ci in 0..nl.cells.len() {
        let cid = CellId(ci as u32);
        let kind = nl.interner.resolve(nl.cells[ci].kind);
        let (shift, expected_len, pin_map): (u8, usize, &[(&str, &str)]) = match kind {
            "LUT1" => (3, 2, &[("I0", "I3")]),
            "LUT2" => (2, 4, &[("I0", "I2"), ("I1", "I3")]),
            "LUT3" => (1, 8, &[("I0", "I1"), ("I1", "I2"), ("I2", "I3")]),
            _ => continue,
        };
        let Some(init) = nl.cells[ci].params.get("INIT").cloned() else {
            continue;
        };
        if init.len() != expected_len || !init.bytes().all(|b| b == b'0' || b == b'1') {
            continue;
        }
        // Only promote when all connected input ports are in `pin_map` and driven by nets.
        let mut remapped_nets: Vec<(&str, &str, NetId)> = Vec::with_capacity(pin_map.len());
        let mut can_promote = true;
        for &(old_p, new_p) in pin_map {
            if let Some(p) = nl.cells[ci]
                .ports
                .iter()
                .find(|p| p.dir == PortDir::Input && nl.interner.resolve(p.port) == old_p)
            {
                match p.signal {
                    Signal::Net(nid) => remapped_nets.push((old_p, new_p, nid)),
                    _ => {
                        can_promote = false;
                        break;
                    }
                }
            }
        }
        if !can_promote || remapped_nets.is_empty() {
            continue;
        }
        let old_bytes = init.as_bytes();
        let mask = expected_len - 1;
        let mut new_init = String::with_capacity(16);
        for idx in (0..16usize).rev() {
            let old_idx = (idx >> shift) & mask;
            let ch = old_bytes[mask - old_idx] as char;
            new_init.push(ch);
        }
        for &(old_p, _, _) in &remapped_nets {
            nl.disconnect_port(cid, old_p);
        }
        nl.cells[ci].kind = lut4_sym;
        nl.cells[ci].params.insert("INIT".into(), new_init);
        for &(_, new_p, nid) in &remapped_nets {
            nl.connect(cid, new_p, PortDir::Input, nid)?;
        }
    }
    Ok(())
}

/// Pack `MUX2_LUT5..8` trees into `RelativeCluster`s rooted at the widest mux
/// (`LUT4`s -> `MUX2_LUT5` -> `MUX2_LUT6` -> `MUX2_LUT7` -> `MUX2_LUT8`).
#[expect(
    clippy::type_complexity,
    reason = "existing internal type; alias if touched further"
)]
pub(super) fn pack_wide_luts(
    nl: &Netlist,
    clusters: &mut Vec<RelativeCluster>,
) -> Result<
    (
        FxHashMap<CellId, WideLutPos>,
        FxHashMap<CellId, (usize, u8)>,
    ),
    PackError,
> {
    let mut leaves: FxHashMap<CellId, WideLutPos> = FxHashMap::default();
    let mut mux_roots: FxHashMap<CellId, (usize, u8)> = FxHashMap::default();
    let mut clustered: FxHashSet<CellId> = FxHashSet::default();
    let mut roots: Vec<(std::cmp::Reverse<u8>, CellId)> = Vec::new();
    for cell in &nl.cells {
        let kind = nl.interner.resolve(cell.kind);
        let Some(level) = gowin_mux_level(kind) else {
            continue;
        };
        for p in &cell.ports {
            let pn = nl.interner.resolve(p.port);
            let ok = match pn {
                "I0" | "I1" | "S0" => p.dir == PortDir::Input,
                "O" => p.dir == PortDir::Output,
                _ => false,
            };
            if !ok {
                return Err(PackError::Failed(format!(
                    "{kind} `{}` has unsupported port `{pn}` ({:?})",
                    cell.hier_name, p.dir
                )));
            }
        }
        roots.push((std::cmp::Reverse(level), cell.id));
    }
    // Widest muxes first, then CellId order (deterministic).
    roots.sort();
    for (std::cmp::Reverse(level), root) in roots {
        if clustered.contains(&root) {
            continue;
        }
        let cluster_idx = clusters.len();
        clustered.insert(root);
        let mut members = Vec::new();
        // DFS stack of (cell, level, dx, dz).
        let mut stack = vec![(root, level, 0i16, 0i16)];
        while let Some((cur, lvl, dx, dz)) = stack.pop() {
            for (port, cdx, cdz) in mux_children(lvl) {
                let cur_name = &nl.cells[cur].hier_name;
                let net = nl.port_net(cur, port).ok_or_else(|| {
                    PackError::Failed(format!("MUX2_LUT{lvl} `{cur_name}` has no net on `{port}`"))
                })?;
                let (want_kind, want_port) = if lvl == 5 {
                    (None, "F")
                } else {
                    (Some(format!("MUX2_LUT{}", lvl - 1)), "O")
                };
                let drv = nl.nets[net].driver.as_ref().filter(|d| {
                    let dk = nl.cell_kind(d.cell);
                    nl.interner.resolve(d.port) == want_port
                        && want_kind.as_deref().map_or(is_gowin_lut(dk), |w| w == dk)
                });
                let Some(drv) = drv else {
                    return Err(PackError::Failed(format!(
                        "MUX2_LUT{lvl} `{cur_name}`.{port} must be driven by {}.{want_port}",
                        want_kind.as_deref().unwrap_or("LUT1..4")
                    )));
                };
                let child = drv.cell;
                if !clustered.insert(child) {
                    return Err(PackError::Failed(format!(
                        "wide-LUT child `{}` of `{cur_name}` is shared by another MUX2 tree",
                        nl.cells[child].hier_name
                    )));
                }
                let (ndx, ndz) = (dx + cdx, dz + cdz);
                members.push((child, ndx, 0, ndz));
                if lvl == 5 {
                    leaves.insert(
                        child,
                        WideLutPos {
                            cluster: cluster_idx,
                            dx: ndx,
                            dz: ndz,
                            canon_z: mux_canonical_z(level) + ndz,
                        },
                    );
                } else {
                    stack.push((child, lvl - 1, ndx, ndz));
                }
            }
        }
        // Deterministic member order: by (dx, dz).
        members.sort_by_key(|&(c, dx, _, dz)| (dx, dz, c));
        clusters.push(RelativeCluster {
            root,
            require_root_z: None,
            members,
        });
        if (5..=7).contains(&level) {
            mux_roots.insert(root, (cluster_idx, level));
        }
    }
    Ok((leaves, mux_roots))
}

/// Position of a packed ALU inside its carry-chain cluster.
#[derive(Debug, Clone, Copy)]
pub(super) struct AluPos {
    pub(super) cluster: usize,
    /// Chain index (`0` = carry-in block at `ALU0`).
    pub(super) k: usize,
}

/// `RAW_ALU_LUT` and disconnect those pins.
fn optimize_alu_mode2(nl: &mut Netlist, consts: &ConstNets, alu: CellId) {
    let i3 = nl.port_net(alu, "I3");
    if !consts.is_const(i3) {
        return;
    }
    let addition = consts.is_vcc(i3);
    for i in 0..2 {
        let pin = if i == 0 { "I0" } else { "I1" };
        let n = nl.port_net(alu, pin);
        if !consts.is_const(n) {
            continue;
        }
        let vcc = consts.is_vcc(n);
        let lut: u32 = match (i, vcc, addition) {
            (0, true, true) => 0x303f,
            (0, true, false) => 0xc0cf,
            (0, false, true) => 0xc0c0,
            (0, false, false) => 0x3030,
            (_, true, true) => 0x505a,
            (_, true, false) => 0xa0aa,
            (_, false, true) => 0xa0aa,
            (_, false, false) => 0x505a,
        };
        nl.disconnect_port(alu, pin);
        nl.disconnect_port(alu, "I3");
        nl.cells[alu]
            .params
            .insert("RAW_ALU_LUT".into(), format!("{lut:032b}"));
        return;
    }
}

/// Signed overflow is CIN XOR COUT, or equivalently equal operand signs
/// and a different result sign. Using SUM avoids a fabric exit and re-entry
/// when the overflow detector is the only other consumer of an internal carry.
fn keep_overflow_on_carry_chain(
    nl: &mut Netlist,
    locked: &FxHashSet<CellId>,
    top: &FxHashSet<NetId>,
) -> Result<(), PackError> {
    for i in 0..nl.cells.len() {
        let alu = CellId(i as u32);
        let cell = &nl.cells[alu];
        if nl.cell_kind(alu) != "ALU"
            || cell
                .params
                .get("ALU_MODE")
                .and_then(|v| siloom_ir::param::parse_int(v))
                != Some(2)
            || cell.params.contains_key("RAW_ALU_LUT")
            || cell.attrs.contains_key("RAW_ALU_LUT")
            || locked.contains(&alu)
            || siloom_synth::is_keep_attr(cell)
        {
            continue;
        }
        let [
            Some(cin),
            Some(cout),
            Some(sum),
            Some(a),
            Some(b),
            Some(add),
        ] = ["CIN", "COUT", "SUM", "I0", "I1", "I3"].map(|p| nl.port_net(alu, p))
        else {
            continue;
        };
        let users = &nl.nets[cin].users;
        if users.len() != 2 || top.contains(&cin) || net_driven_by(nl, cin, "ALU", "COUT").is_none()
        {
            continue;
        }
        let Some(lut) = users.iter().find(|u| u.cell != alu).map(|u| u.cell) else {
            continue;
        };
        if nl.cell_kind(lut) != "LUT2"
            || locked.contains(&lut)
            || siloom_synth::is_keep_attr(&nl.cells[lut])
        {
            continue;
        }
        let [Some(x), Some(y)] = ["I0", "I1"].map(|p| nl.port_net(lut, p)) else {
            continue;
        };
        if (x, y) != (cin, cout) && (x, y) != (cout, cin) {
            continue;
        }
        let invert = match nl.cells[lut].params.get("INIT").map(String::as_str) {
            Some("0110") => false,
            Some("1001") => true,
            _ => continue,
        };
        // ADDSUB inverts B for subtraction. LUT input order: A,B,ADD,SUM.
        let init: String = (0..16)
            .rev()
            .map(|row| {
                let sign_a = row & 1 != 0;
                let sign_b = (row & 2 != 0) ^ (row & 4 == 0);
                let overflow = sign_a == sign_b && sign_a != (row & 8 != 0);
                if overflow ^ invert { '1' } else { '0' }
            })
            .collect();
        nl.cells[lut].kind = nl.interner.intern("LUT4");
        nl.cells[lut].params.insert("INIT".into(), init);
        for (port, net) in [("I0", a), ("I1", b), ("I2", add), ("I3", sum)] {
            rewire_port(nl, lut, port, PortDir::Input, net)?;
        }
    }
    Ok(())
}

/// Pack `ALU` carry chains into `RelativeCluster`s rooted at a carry-in block
/// on `ALU0` (mirrors nextpnr `GowinPacker::pack_alus` for chips without
/// `CIN_MUX`, e.g. GW1N-9C). Returns the per-ALU chain positions.
pub(super) fn pack_alu_chains(
    nl: &mut Netlist,
    consts: &mut ConstNets,
    alu_cells: &[CellId],
    clusters: &mut Vec<RelativeCluster>,
) -> Result<FxHashMap<CellId, AluPos>, PackError> {
    let mut pos: FxHashMap<CellId, AluPos> = FxHashMap::default();
    if alu_cells.is_empty() {
        return Ok(pos);
    }
    // Validate pins and find chain heads up front (before any rewiring).
    let mut heads = Vec::new();
    for &a in alu_cells {
        let cell = &nl.cells[a];
        for p in &cell.ports {
            let pn = nl.interner.resolve(p.port);
            let ok = match pn {
                "I0" | "I1" | "I2" | "I3" | "CIN" => p.dir == PortDir::Input,
                "SUM" | "COUT" => p.dir == PortDir::Output,
                _ => false,
            };
            if !ok {
                return Err(PackError::Failed(format!(
                    "ALU `{}` has unsupported port `{pn}` ({:?})",
                    cell.hier_name, p.dir
                )));
            }
        }
        let cin = nl.port_net(a, "CIN").ok_or_else(|| {
            PackError::Failed(format!("CIN disconnected at ALU `{}`", cell.hier_name))
        })?;
        let chained =
            nl.nets[cin].users.len() == 1 && net_driven_by(nl, cin, "ALU", "COUT").is_some();
        if !chained {
            heads.push(a);
        }
    }

    for head in heads {
        let cluster_idx = clusters.len();
        let head_name = nl.cells[head].hier_name.clone();
        let cin_net = nl.port_net(head, "CIN").expect("validated above");
        let vcc = consts.get_or_create(nl, true)?;

        // Carry-in block on ALU0: CIN == 0 (C2L), CIN == 1 (ONE2C), or CIN from logic.
        let blk_name = format!("{head_name}_HEAD_ALULC");
        let blk = nl.add_cell(blk_name.clone(), "ALU");
        let blk_net = nl.add_net(blk_name);
        rewire_port(nl, head, "CIN", PortDir::Input, blk_net)?;
        let connect =
            |nl: &mut Netlist, c, p, d, n| -> Result<(), PackError> { Ok(nl.connect(c, p, d, n)?) };
        connect(nl, blk, "COUT", PortDir::Output, blk_net)?;
        connect(nl, blk, "I2", PortDir::Input, vcc)?;
        let blk_params = &mut nl.cells[blk].params;
        if consts.is_gnd(Some(cin_net)) {
            blk_params.insert("ALU_MODE".into(), "C2L".into());
        } else if consts.is_vcc(Some(cin_net)) {
            blk_params.insert("ALU_MODE".into(), "ONE2C".into());
        } else {
            // 0000_0000_0000_1010: ignore I1, I3 and CIN, carry out = I0.
            blk_params.insert("ALU_MODE".into(), "C2L".into());
            blk_params.insert("RAW_ALU_LUT".into(), format!("{:032b}", 0x000a_u32));
            blk_params.insert("CIN_NETTYPE".into(), "LOGIC".into());
            connect(nl, blk, "I0", PortDir::Input, cin_net)?;
        }

        let mut chain = vec![blk];
        let mut cur = head;
        loop {
            if pos.contains_key(&cur) || chain.contains(&cur) {
                return Err(PackError::Failed(format!(
                    "cyclic ALU carry chain at `{}`",
                    nl.cells[cur].hier_name
                )));
            }
            pos.insert(
                cur,
                AluPos {
                    cluster: cluster_idx,
                    k: chain.len(),
                },
            );
            chain.push(cur);
            let params = &nl.cells[cur].params;
            let mode = params
                .get("ALU_MODE")
                .map(String::as_str)
                .unwrap_or("0")
                .to_owned();
            let raw_lut = params
                .get("RAW_ALU_LUT")
                .or_else(|| nl.cells[cur].attrs.get("RAW_ALU_LUT"));
            if let Some(raw_val) = raw_lut {
                let valid = matches!(raw_val.len(), 16 | 32)
                    && raw_val.bytes().all(|b| b == b'0' || b == b'1');
                if !valid {
                    return Err(PackError::Failed(format!(
                        "invalid RAW_ALU_LUT `{raw_val}` on ALU `{}` (expected 16- or 32-bit binary string)",
                        nl.cells[cur].hier_name
                    )));
                }
            }
            let has_raw = raw_lut.is_some();
            if !params.contains_key("ALU_MODE") {
                nl.cells[cur].params.insert("ALU_MODE".into(), "0".into());
            }
            if !has_raw && siloom_ir::param::parse_int(&mode) == Some(2) {
                optimize_alu_mode2(nl, consts, cur);
            }
            // I2 (pin C) must be 1 for all non-MUL ALU modes.
            match nl.port_signal(cur, "I2") {
                None => connect(nl, cur, "I2", PortDir::Input, vcc)?,
                Some(Signal::Net(n)) if n == vcc => {}
                Some(other) => {
                    return Err(PackError::Failed(format!(
                        "ALU `{}` I2 must be VCC, got {other:?}",
                        nl.cells[cur].hier_name
                    )));
                }
            }

            let Some(cout) = nl.port_net(cur, "COUT") else {
                break;
            };
            let users = &nl.nets[cout].users;
            if users.is_empty() {
                break;
            }
            let next = (users.len() == 1)
                .then(|| users[0].clone())
                .filter(|u| nl.cell_kind(u.cell) == "ALU" && nl.interner.resolve(u.port) == "CIN");
            if let Some(u) = next {
                cur = u.cell;
                continue;
            }
            // Carry leaves the chain into fabric: add a carry-out block (CIN -> SUM).
            let cur_name = nl.cells[cur].hier_name.clone();
            let tail_name = format!("{cur_name}_TAIL_ALULC");
            let tail = nl.add_cell(tail_name.clone(), "ALU");
            let tail_net = nl.add_net(tail_name);
            nl.disconnect_port(cur, "COUT");
            connect(nl, cur, "COUT", PortDir::Output, tail_net)?;
            connect(nl, tail, "CIN", PortDir::Input, tail_net)?;
            connect(nl, tail, "SUM", PortDir::Output, cout)?;
            connect(nl, tail, "I2", PortDir::Input, vcc)?;
            nl.cells[tail]
                .params
                .insert("ALU_MODE".into(), "C2L".into());
            chain.push(tail);
            break;
        }
        // ALUs are always paired within a CLS.
        if chain.len() % 2 == 1 {
            let last_name = nl.cells[chain[chain.len() - 1].0 as usize]
                .hier_name
                .clone();
            let dummy = nl.add_cell(format!("{last_name}_DUMMY_ALULC"), "ALU");
            nl.cells[dummy]
                .params
                .insert("ALU_MODE".into(), "C2L".into());
            chain.push(dummy);
        }
        let members = chain
            .iter()
            .enumerate()
            .skip(1)
            .map(|(k, &c)| (c, (k / ALUS_PER_TILE) as i16, 0, (k % ALUS_PER_TILE) as i16))
            .collect();
        clusters.push(RelativeCluster {
            root: blk,
            require_root_z: Some(ALU0_Z),
            members,
        });
    }

    for &a in alu_cells {
        if !pos.contains_key(&a) {
            return Err(PackError::Failed(format!(
                "pure cyclic ALU carry loop involving `{}`",
                nl.cells[a].hier_name
            )));
        }
    }
    Ok(pos)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn add_lut(
        nl: &mut Netlist,
        name: &str,
        kind: &str,
        ins: &[NetId],
        out: NetId,
        init: &str,
    ) -> CellId {
        const PORTS: [&str; 4] = ["I0", "I1", "I2", "I3"];
        let c = nl.add_cell(name, kind);
        nl.cells[c.0 as usize]
            .params
            .insert("INIT".into(), init.into());
        for (i, &n) in ins.iter().enumerate() {
            nl.connect(c, PORTS[i], PortDir::Input, n).unwrap();
        }
        nl.connect(c, "F", PortDir::Output, out).unwrap();
        c
    }

    #[test]
    fn overflow_tap_preserves_add_and_sub_for_both_polarities() {
        for (init, invert) in [("0110", false), ("1001", true)] {
            let mut nl = Netlist::new("overflow");
            let [a, b, add, cin, cout, sum, out] =
                ["a", "b", "add", "cin", "cout", "sum", "out"].map(|s| nl.add_net(s));
            let low = nl.add_cell("low", "ALU");
            nl.connect(low, "COUT", PortDir::Output, cin).unwrap();
            let high = nl.add_cell("high", "ALU");
            nl.cells[high].params.insert("ALU_MODE".into(), "10".into());
            for (p, n) in [("I0", a), ("I1", b), ("I3", add), ("CIN", cin)] {
                nl.connect(high, p, PortDir::Input, n).unwrap();
            }
            nl.connect(high, "COUT", PortDir::Output, cout).unwrap();
            nl.connect(high, "SUM", PortDir::Output, sum).unwrap();
            let lut = add_lut(&mut nl, "flag", "LUT2", &[cout, cin], out, init);
            let empty = FxHashSet::default();
            keep_overflow_on_carry_chain(&mut nl, &[lut].into_iter().collect(), &empty).unwrap();
            assert_eq!(nl.nets[cin].users.len(), 2);
            keep_overflow_on_carry_chain(&mut nl, &FxHashSet::default(), &empty).unwrap();
            assert_eq!(nl.nets[cin].users.len(), 1);
            assert_eq!(
                ["I0", "I1", "I2", "I3"].map(|p| nl.port_net(lut, p).unwrap()),
                [a, b, add, sum]
            );
            let table = u16::from_str_radix(&nl.cells[lut].params["INIT"], 2).unwrap();
            for row in 0..16 {
                let a = row & 1;
                let b = (row >> 1 & 1) ^ usize::from(row & 4 == 0);
                let carry = row >> 3;
                let total = a + b + carry;
                let index = (row & 7) | ((total & 1) << 3);
                assert_eq!((table >> index) & 1 != 0, (carry != total >> 1) ^ invert);
            }
        }
    }

    #[test]
    fn infer_gowin_wide_muxes_skips_mux5_with_locked_descendant_leaf() {
        let mut nl = Netlist::new("locked_mux5_promote");
        let a = nl.add_net("a");
        let b = nl.add_net("b");
        let c = nl.add_net("c");
        let d = nl.add_net("d");
        let s0 = nl.add_net("s0");
        let s1 = nl.add_net("s1");
        let n0 = nl.add_net("n0");
        let n1 = nl.add_net("n1");
        let n2 = nl.add_net("n2");
        let n3 = nl.add_net("n3");
        let m5_0 = nl.add_net("m5_0");
        let m5_1 = nl.add_net("m5_1");
        let y = nl.add_net("y");

        let leaf0 = add_lut(
            &mut nl,
            "u_locked_leaf",
            "LUT4",
            &[a, b, c, d],
            n0,
            "1000000000000000",
        );
        add_lut(
            &mut nl,
            "u_leaf1",
            "LUT4",
            &[a, b, c, d],
            n1,
            "1111111111111110",
        );
        add_lut(
            &mut nl,
            "u_leaf2",
            "LUT4",
            &[a, b, c, d],
            n2,
            "0110100110010110",
        );
        add_lut(
            &mut nl,
            "u_leaf3",
            "LUT4",
            &[a, b, c, d],
            n3,
            "1001011001101001",
        );
        let mux0 = nl.add_cell("u_mux5_0", "MUX2_LUT5");
        nl.connect(mux0, "I0", PortDir::Input, n0).unwrap();
        nl.connect(mux0, "I1", PortDir::Input, n1).unwrap();
        nl.connect(mux0, "S0", PortDir::Input, s0).unwrap();
        nl.connect(mux0, "O", PortDir::Output, m5_0).unwrap();
        let mux1 = nl.add_cell("u_mux5_1", "MUX2_LUT5");
        nl.connect(mux1, "I0", PortDir::Input, n2).unwrap();
        nl.connect(mux1, "I1", PortDir::Input, n3).unwrap();
        nl.connect(mux1, "S0", PortDir::Input, s0).unwrap();
        nl.connect(mux1, "O", PortDir::Output, m5_1).unwrap();
        add_lut(&mut nl, "u_root", "LUT3", &[m5_0, m5_1, s1], y, "11001010");

        let mut locked = FxHashSet::default();
        locked.insert(leaf0);

        infer_gowin_wide_muxes(&mut nl, &locked, true).unwrap();

        let root = nl
            .cells
            .iter()
            .find(|c| c.hier_name == "u_root")
            .expect("root LUT3 must remain");
        assert_eq!(
            nl.interner.resolve(root.kind),
            "LUT3",
            "MUX2_LUT5 with INS_LOC-locked leaf must not be promoted into MUX2_LUT6"
        );
    }
}
