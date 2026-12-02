//! Gowin CLB packing: wide-LUT (`MUX2_LUT5..8`) trees, fast-pin promotion, and ALU carry chains.

use super::{
    ConstNets, disconnect_port, net_driven_by, parse_int_param, port_net, port_sig, rewire_port,
};
use crate::arch::{ALU0_Z, ALUS_PER_TILE, gowin_mux_level, is_gowin_lut};
use rustc_hash::{FxHashMap, FxHashSet};
use siloom_ir::{CellId, NetId, Netlist, PortDir, Signal};
use siloom_pack::PackError;
use siloom_physdb::{BelId, RelativeCluster};
use std::collections::BTreeMap;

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
/// over `I0..I2`, return its pin mapping and input polarities.
fn match_mux2_lut(kind: &str, init: &str) -> Option<Mux2Match> {
    let tt: u16 = match kind {
        "LUT3" if init.len() == 8 && init.bytes().all(|b| b == b'0' || b == b'1') => {
            u16::from_str_radix(init, 2).ok()?
        }
        "LUT4" if init.len() == 16 && init.bytes().all(|b| b == b'0' || b == b'1') => {
            let full = u16::from_str_radix(init, 2).ok()?;
            // Must be independent of I3 (upper and lower 8 bits identical).
            if (full >> 8) != (full & 0xff) {
                return None;
            }
            full & 0xff
        }
        _ => return None,
    };
    const PORTS: [&str; 3] = ["I0", "I1", "I2"];
    // Try non-inverted polarities first so we avoid unnecessary child INIT flips.
    for &(inv0, inv1) in &[(false, false), (true, false), (false, true), (true, true)] {
        for (sel, &sel_port) in PORTS.iter().enumerate() {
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
                        d0_port: PORTS[d0],
                        d1_port: PORTS[d1],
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

/// Whether a single-fanout `LUT1..4` or `MUX2_LUT*` subtree can have its output
/// polarity inverted by flipping its leaf LUT `INIT` bits.
fn can_invert_mux_subtree(nl: &Netlist, cid: CellId) -> bool {
    let cell = &nl.cells[cid.0 as usize];
    let kind = nl.interner.resolve(cell.kind);
    if is_gowin_lut(kind) {
        return cell
            .params
            .get("INIT")
            .is_some_and(|s| !s.is_empty() && s.bytes().all(|b| b == b'0' || b == b'1'));
    }
    if gowin_mux_level(kind).is_some() {
        let (Some(n0), Some(n1)) = (port_net(nl, cid, "I0"), port_net(nl, cid, "I1")) else {
            return false;
        };
        if nl.nets[n0.0 as usize].users.len() != 1 || nl.nets[n1.0 as usize].users.len() != 1 {
            return false;
        }
        let (Some(d0), Some(d1)) = (
            nl.nets[n0.0 as usize].driver.as_ref().map(|d| d.cell),
            nl.nets[n1.0 as usize].driver.as_ref().map(|d| d.cell),
        ) else {
            return false;
        };
        return can_invert_mux_subtree(nl, d0) && can_invert_mux_subtree(nl, d1);
    }
    false
}

/// Invert the output of a single-fanout `LUT1..4` or `MUX2_LUT*` subtree by
/// flipping all leaf LUT `INIT` bits.
fn invert_mux_subtree(nl: &mut Netlist, cid: CellId) {
    let kind = nl
        .interner
        .resolve(nl.cells[cid.0 as usize].kind)
        .to_owned();
    if is_gowin_lut(&kind) {
        if let Some(init) = nl.cells[cid.0 as usize].params.get_mut("INIT") {
            let flipped: String = init
                .bytes()
                .map(|b| if b == b'0' { '1' } else { '0' })
                .collect();
            *init = flipped;
        }
        return;
    }
    if gowin_mux_level(&kind).is_some() {
        let d0 = port_net(nl, cid, "I0")
            .and_then(|n| nl.nets[n.0 as usize].driver.as_ref().map(|d| d.cell));
        let d1 = port_net(nl, cid, "I1")
            .and_then(|n| nl.nets[n.0 as usize].driver.as_ref().map(|d| d.cell));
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
    fixed_bels: &BTreeMap<CellId, BelId>,
) -> Result<(), PackError> {
    // Never promote or absorb `INS_LOC`-locked cells into hardwired `MUX2_LUT*` clusters.
    let mut claimed: FxHashSet<CellId> = fixed_bels.keys().copied().collect();
    for (target_kind, child_lvl) in [
        ("MUX2_LUT5", None),
        ("MUX2_LUT6", Some(5u8)),
        ("MUX2_LUT7", Some(6u8)),
    ] {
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
            let (Some(n0), Some(n1), Some(_ns), Some(_nf)) = (
                port_net(nl, cid, m.d0_port),
                port_net(nl, cid, m.d1_port),
                port_net(nl, cid, m.sel_port),
                port_net(nl, cid, "F"),
            ) else {
                continue;
            };
            if nl.nets[n0.0 as usize].users.len() != 1 || nl.nets[n1.0 as usize].users.len() != 1 {
                continue;
            }
            let (Some(d0), Some(d1)) = (
                nl.nets[n0.0 as usize].driver.as_ref().map(|d| d.cell),
                nl.nets[n1.0 as usize].driver.as_ref().map(|d| d.cell),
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
                let k = nl.interner.resolve(nl.cells[c.0 as usize].kind);
                match child_lvl {
                    None => is_gowin_lut(k),
                    Some(lvl) => gowin_mux_level(k) == Some(lvl),
                }
            };
            if child_ok(d0)
                && child_ok(d1)
                && (!m.inv_d0 || can_invert_mux_subtree(nl, d0))
                && (!m.inv_d1 || can_invert_mux_subtree(nl, d1))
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
            let i0 = port_net(nl, cid, m.d0_port).unwrap();
            let i1 = port_net(nl, cid, m.d1_port).unwrap();
            let ns = port_net(nl, cid, m.sel_port).unwrap();
            let nf = port_net(nl, cid, "F").unwrap();
            for p in ["I0", "I1", "I2", "I3", "F"] {
                disconnect_port(nl, cid, p);
            }
            nl.cells[cid.0 as usize].kind = nl.interner.intern(target_kind);
            nl.cells[cid.0 as usize].params.remove("INIT");
            nl.connect(cid, "I0", PortDir::Input, i0)
                .map_err(|e| PackError::Failed(e.to_string()))?;
            nl.connect(cid, "I1", PortDir::Input, i1)
                .map_err(|e| PackError::Failed(e.to_string()))?;
            nl.connect(cid, "S0", PortDir::Input, ns)
                .map_err(|e| PackError::Failed(e.to_string()))?;
            nl.connect(cid, "O", PortDir::Output, nf)
                .map_err(|e| PackError::Failed(e.to_string()))?;
        }
    }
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
            disconnect_port(nl, cid, old_p);
        }
        nl.cells[ci].kind = lut4_sym;
        nl.cells[ci].params.insert("INIT".into(), new_init);
        for &(_, new_p, nid) in &remapped_nets {
            nl.connect(cid, new_p, PortDir::Input, nid)
                .map_err(|e| PackError::Failed(e.to_string()))?;
        }
    }
    Ok(())
}

/// Pack `MUX2_LUT5..8` trees into `RelativeCluster`s rooted at the widest mux
/// (`LUT4`s -> `MUX2_LUT5` -> `MUX2_LUT6` -> `MUX2_LUT7` -> `MUX2_LUT8`).
pub(super) fn pack_wide_luts(
    nl: &Netlist,
    clusters: &mut Vec<RelativeCluster>,
) -> Result<FxHashMap<CellId, WideLutPos>, PackError> {
    let mut leaves: FxHashMap<CellId, WideLutPos> = FxHashMap::default();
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
                let cur_name = &nl.cells[cur.0 as usize].hier_name;
                let net = port_net(nl, cur, port).ok_or_else(|| {
                    PackError::Failed(format!("MUX2_LUT{lvl} `{cur_name}` has no net on `{port}`"))
                })?;
                let (want_kind, want_port) = if lvl == 5 {
                    (None, "F")
                } else {
                    (Some(format!("MUX2_LUT{}", lvl - 1)), "O")
                };
                let drv = nl.nets[net.0 as usize].driver.as_ref().filter(|d| {
                    let dk = nl.interner.resolve(nl.cells[d.cell.0 as usize].kind);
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
                        nl.cells[child.0 as usize].hier_name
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
    }
    Ok(leaves)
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
    let i3 = port_net(nl, alu, "I3");
    if !consts.is_const(i3) {
        return;
    }
    let addition = consts.is_vcc(i3);
    for i in 0..2 {
        let pin = if i == 0 { "I0" } else { "I1" };
        let n = port_net(nl, alu, pin);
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
        disconnect_port(nl, alu, pin);
        disconnect_port(nl, alu, "I3");
        nl.cells[alu.0 as usize]
            .params
            .insert("RAW_ALU_LUT".into(), format!("{lut:032b}"));
        return;
    }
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
        let cell = &nl.cells[a.0 as usize];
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
        let cin = port_net(nl, a, "CIN").ok_or_else(|| {
            PackError::Failed(format!("CIN disconnected at ALU `{}`", cell.hier_name))
        })?;
        let chained = nl.nets[cin.0 as usize].users.len() == 1
            && net_driven_by(nl, cin, "ALU", "COUT").is_some();
        if !chained {
            heads.push(a);
        }
    }

    for head in heads {
        let cluster_idx = clusters.len();
        let head_name = nl.cells[head.0 as usize].hier_name.clone();
        let cin_net = port_net(nl, head, "CIN").expect("validated above");
        let vcc = consts.get_or_create(nl, true)?;

        // Carry-in block on ALU0: CIN == 0 (C2L), CIN == 1 (ONE2C), or CIN from logic.
        let blk_name = format!("{head_name}_HEAD_ALULC");
        let blk = nl.add_cell(blk_name.clone(), "ALU");
        let blk_net = nl.add_net(blk_name);
        rewire_port(nl, head, "CIN", PortDir::Input, blk_net)?;
        let connect = |nl: &mut Netlist, c, p, d, n| {
            nl.connect(c, p, d, n)
                .map_err(|e| PackError::Failed(e.to_string()))
        };
        connect(nl, blk, "COUT", PortDir::Output, blk_net)?;
        connect(nl, blk, "I2", PortDir::Input, vcc)?;
        let blk_params = &mut nl.cells[blk.0 as usize].params;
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
                    nl.cells[cur.0 as usize].hier_name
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
            let params = &nl.cells[cur.0 as usize].params;
            let mode = params
                .get("ALU_MODE")
                .map(String::as_str)
                .unwrap_or("0")
                .to_owned();
            let raw_lut = params
                .get("RAW_ALU_LUT")
                .or_else(|| nl.cells[cur.0 as usize].attrs.get("RAW_ALU_LUT"));
            if let Some(raw_val) = raw_lut {
                let valid = matches!(raw_val.len(), 16 | 32)
                    && raw_val.bytes().all(|b| b == b'0' || b == b'1');
                if !valid {
                    return Err(PackError::Failed(format!(
                        "invalid RAW_ALU_LUT `{raw_val}` on ALU `{}` (expected 16- or 32-bit binary string)",
                        nl.cells[cur.0 as usize].hier_name
                    )));
                }
            }
            let has_raw = raw_lut.is_some();
            if !params.contains_key("ALU_MODE") {
                nl.cells[cur.0 as usize]
                    .params
                    .insert("ALU_MODE".into(), "0".into());
            }
            if !has_raw && parse_int_param(&mode) == Some(2) {
                optimize_alu_mode2(nl, consts, cur);
            }
            // I2 (pin C) must be 1 for all non-MUL ALU modes.
            match port_sig(nl, cur, "I2") {
                None => connect(nl, cur, "I2", PortDir::Input, vcc)?,
                Some(Signal::Net(n)) if n == vcc => {}
                Some(other) => {
                    return Err(PackError::Failed(format!(
                        "ALU `{}` I2 must be VCC, got {other:?}",
                        nl.cells[cur.0 as usize].hier_name
                    )));
                }
            }

            let Some(cout) = port_net(nl, cur, "COUT") else {
                break;
            };
            let users = &nl.nets[cout.0 as usize].users;
            if users.is_empty() {
                break;
            }
            let next = (users.len() == 1).then(|| users[0].clone()).filter(|u| {
                nl.interner.resolve(nl.cells[u.cell.0 as usize].kind) == "ALU"
                    && nl.interner.resolve(u.port) == "CIN"
            });
            if let Some(u) = next {
                cur = u.cell;
                continue;
            }
            // Carry leaves the chain into fabric: add a carry-out block (CIN -> SUM).
            let cur_name = nl.cells[cur.0 as usize].hier_name.clone();
            let tail_name = format!("{cur_name}_TAIL_ALULC");
            let tail = nl.add_cell(tail_name.clone(), "ALU");
            let tail_net = nl.add_net(tail_name);
            disconnect_port(nl, cur, "COUT");
            connect(nl, cur, "COUT", PortDir::Output, tail_net)?;
            connect(nl, tail, "CIN", PortDir::Input, tail_net)?;
            connect(nl, tail, "SUM", PortDir::Output, cout)?;
            connect(nl, tail, "I2", PortDir::Input, vcc)?;
            nl.cells[tail.0 as usize]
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
            nl.cells[dummy.0 as usize]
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
                nl.cells[a.0 as usize].hier_name
            )));
        }
    }
    Ok(pos)
}
