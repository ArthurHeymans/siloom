//! Gowin packer: wide-LUT trees, ALU carry chains, BSRAM, PLL/OSC/DSP, and global clocks.

use crate::arch::{
    ALU0_Z, ALUS_PER_TILE, GowinArch, gowin_mux_level, is_gowin_dff, is_gowin_dsp, is_gowin_lut,
    is_gowin_osc,
};
use crate::cst::GowinCst;
use crate::device::GowinDb;
use crate::legality::{DffSig, dff_sig};
use rustc_hash::{FxHashMap, FxHashSet};
use siloom_ir::{CellId, NetId, Netlist, PortDir, Signal};
use siloom_pack::{PackError, Packer};
use siloom_physdb::{Arch, BelId, DeviceView, PackedDesign, RelativeCluster};
use std::collections::BTreeMap;

/// Lowest legal BEL `z` of each wide-LUT level (`MUX20_Z`, `MUX21_Z`, `MUX23_Z`, `MUX27_Z`).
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
struct WideLutPos {
    cluster: usize,
    dx: i16,
    /// `z` offset from the cluster root.
    dz: i16,
    /// `z` of the LUT when the root sits at its canonical (lowest) `z`.
    canon_z: i16,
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
fn infer_gowin_wide_muxes(nl: &mut Netlist) -> Result<(), PackError> {
    let mut claimed: FxHashSet<CellId> = FxHashSet::default();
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
fn pack_wide_luts(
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

pub(crate) fn port_sig(nl: &Netlist, cell: CellId, port: &str) -> Option<Signal> {
    let sym = nl.interner.get(port)?;
    nl.cells[cell.0 as usize]
        .ports
        .iter()
        .find(|p| p.port == sym)
        .map(|p| p.signal)
}

pub(crate) fn port_net(nl: &Netlist, cell: CellId, port: &str) -> Option<NetId> {
    match port_sig(nl, cell, port) {
        Some(Signal::Net(n)) => Some(n),
        _ => None,
    }
}

/// Is `net` driven by `kind.port`?
pub(crate) fn net_driven_by(nl: &Netlist, net: NetId, kind: &str, port: &str) -> Option<CellId> {
    let drv = nl.nets[net.0 as usize].driver.as_ref()?;
    let dk = nl.interner.resolve(nl.cells[drv.cell.0 as usize].kind);
    (dk == kind && nl.interner.resolve(drv.port) == port).then_some(drv.cell)
}

/// Remove `cell.port` and detach it from its net (driver or user).
fn disconnect_port(nl: &mut Netlist, cell: CellId, port: &str) {
    let Some(sym) = nl.interner.get(port) else {
        return;
    };
    let c = &mut nl.cells[cell.0 as usize];
    let Some(pos) = c.ports.iter().position(|p| p.port == sym) else {
        return;
    };
    let pc = c.ports.remove(pos);
    if let Signal::Net(n) = pc.signal {
        let net = &mut nl.nets[n.0 as usize];
        if net
            .driver
            .as_ref()
            .is_some_and(|d| d.cell == cell && d.port == sym)
        {
            net.driver = None;
        }
        net.users.retain(|u| !(u.cell == cell && u.port == sym));
    }
}

pub(crate) fn rewire_port(
    nl: &mut Netlist,
    cell: CellId,
    port: &str,
    dir: PortDir,
    net: NetId,
) -> Result<(), PackError> {
    disconnect_port(nl, cell, port);
    nl.connect(cell, port, dir, net)
        .map_err(|e| PackError::Failed(e.to_string()))
}

/// Rename `cell.old_port` to `cell.new_port`, updating net driver/user `PinRef`s.
fn rename_cell_port(nl: &mut Netlist, cell: CellId, old_port: &str, new_port: &str) -> bool {
    let Some(old_sym) = nl.interner.get(old_port) else {
        return false;
    };
    let new_sym = nl.interner.intern(new_port);
    if old_sym == new_sym {
        return nl.cells[cell.0 as usize]
            .ports
            .iter()
            .any(|p| p.port == old_sym);
    }
    let Some(pos) = nl.cells[cell.0 as usize]
        .ports
        .iter()
        .position(|p| p.port == old_sym)
    else {
        return false;
    };
    let sig = nl.cells[cell.0 as usize].ports[pos].signal;
    nl.cells[cell.0 as usize].ports[pos].port = new_sym;
    if let Signal::Net(n) = sig {
        let net = &mut nl.nets[n.0 as usize];
        if let Some(d) = net.driver.as_mut()
            && d.cell == cell
            && d.port == old_sym
        {
            d.port = new_sym;
        }
        for u in &mut net.users {
            if u.cell == cell && u.port == old_sym {
                u.port = new_sym;
            }
        }
    }
    true
}

/// Copy an input port's net on `cell` to a second port name `dst_port`.
fn copy_cell_port(
    nl: &mut Netlist,
    cell: CellId,
    src_port: &str,
    dst_port: &str,
) -> Result<(), PackError> {
    if let Some(n) = port_net(nl, cell, src_port) {
        rewire_port(nl, cell, dst_port, PortDir::Input, n)?;
    }
    Ok(())
}

/// Remove `[` and `]` from all port names on `cell` (mirrors nextpnr `remove_brackets`).
fn strip_port_brackets(nl: &mut Netlist, cell: CellId) {
    let renames: Vec<(String, String)> = nl.cells[cell.0 as usize]
        .ports
        .iter()
        .filter_map(|p| {
            let name = nl.interner.resolve(p.port);
            if name.contains('[') || name.contains(']') {
                Some((name.to_owned(), name.replace(['[', ']'], "")))
            } else {
                None
            }
        })
        .collect();
    for (old, new) in renames {
        rename_cell_port(nl, cell, &old, &new);
    }
}

/// Canonical `$PACKER_VCC` / `$PACKER_GND` nets (each driven by exactly one `VCC`/`GND` cell).
#[derive(Debug, Default, Clone, Copy)]
struct ConstNets {
    vcc: Option<NetId>,
    gnd: Option<NetId>,
}

impl ConstNets {
    fn is_vcc(&self, n: Option<NetId>) -> bool {
        n.is_some() && n == self.vcc
    }
    fn is_gnd(&self, n: Option<NetId>) -> bool {
        n.is_some() && n == self.gnd
    }
    fn is_const(&self, n: Option<NetId>) -> bool {
        self.is_vcc(n) || self.is_gnd(n)
    }

    fn get_or_create(&mut self, nl: &mut Netlist, one: bool) -> Result<NetId, PackError> {
        let slot = if one { &mut self.vcc } else { &mut self.gnd };
        if let Some(n) = *slot {
            return Ok(n);
        }
        let (kind, port, name) = if one {
            ("VCC", "V", "$PACKER_VCC")
        } else {
            ("GND", "G", "$PACKER_GND")
        };
        if nl.nets.iter().any(|n| n.hier_name == name) {
            return Err(PackError::Failed(format!(
                "netlist already contains a non-constant net named `{name}`"
            )));
        }
        let n = nl.add_net(name);
        let c = nl.add_cell(format!("{name}$drv"), kind);
        nl.connect(c, port, PortDir::Output, n)
            .map_err(|e| PackError::Failed(e.to_string()))?;
        *slot = Some(n);
        Ok(n)
    }
}

/// Remove `remove` cells, densely renumbering the rest (and their provenance).
fn compact_remove_cells(nl: &mut Netlist, remove: &FxHashSet<CellId>) {
    let old_cells = std::mem::take(&mut nl.cells);
    let mut map: Vec<Option<CellId>> = vec![None; old_cells.len()];
    let old_prov = std::mem::take(&mut nl.provenance);
    let mut prov = siloom_ir::ProvenanceTable::default();
    let copy_spans = |prov: &mut siloom_ir::ProvenanceTable, spans: &[siloom_ir::SpanId]| {
        spans
            .iter()
            .map(|&sid| {
                let sp = old_prov.span(sid).clone();
                let file = prov.intern_file(old_prov.file_path(sp.file));
                prov.add_span(siloom_ir::SourceSpan { file, ..sp })
            })
            .collect::<Vec<_>>()
    };
    for mut c in old_cells {
        if remove.contains(&c.id) {
            continue;
        }
        let new_id = CellId(nl.cells.len() as u32);
        map[c.id.0 as usize] = Some(new_id);
        for sid in copy_spans(&mut prov, old_prov.cell_spans(c.id)) {
            prov.attach_cell_span(new_id, sid);
        }
        c.id = new_id;
        nl.cells.push(c);
    }
    for net in &mut nl.nets {
        net.driver = net.driver.take().and_then(|mut d| {
            d.cell = map[d.cell.0 as usize]?;
            Some(d)
        });
        net.users.retain_mut(|u| match map[u.cell.0 as usize] {
            Some(nc) => {
                u.cell = nc;
                true
            }
            None => false,
        });
        for sid in copy_spans(&mut prov, old_prov.net_spans(net.id)) {
            prov.attach_net_span(net.id, sid);
        }
    }
    nl.provenance = prov;
}

/// Merge all Yosys `VCC`/`GND` cells into single `$PACKER_VCC`/`$PACKER_GND`
/// nets, and lower literal `0`/`1` bits on `ALU` inputs onto those nets.
/// Literal constants on every other primitive still fail closed (in `pack`).
fn normalize_constants(nl: &mut Netlist) -> Result<ConstNets, PackError> {
    let mut consts = ConstNets::default();
    let mut remove: FxHashSet<CellId> = FxHashSet::default();
    for ci in 0..nl.cells.len() {
        let kind = nl.interner.resolve(nl.cells[ci].kind);
        let (one, pname, canon_name) = match kind {
            "VCC" => (true, "V", "$PACKER_VCC"),
            "GND" => (false, "G", "$PACKER_GND"),
            _ => continue,
        };
        let cell = &nl.cells[ci];
        if cell.ports.len() != 1
            || nl.interner.resolve(cell.ports[0].port) != pname
            || cell.ports[0].dir != PortDir::Output
        {
            return Err(PackError::Failed(format!(
                "{kind} cell `{}` must have exactly one output port `{pname}`",
                cell.hier_name
            )));
        }
        let cid = cell.id;
        let Signal::Net(n) = cell.ports[0].signal else {
            remove.insert(cid);
            continue;
        };
        let slot = if one {
            &mut consts.vcc
        } else {
            &mut consts.gnd
        };
        match *slot {
            None => {
                if nl
                    .nets
                    .iter()
                    .any(|other| other.id != n && other.hier_name == canon_name)
                {
                    return Err(PackError::Failed(format!(
                        "netlist already contains a non-constant net named `{canon_name}`"
                    )));
                }
                *slot = Some(n);
                nl.nets[n.0 as usize].hier_name = canon_name.into();
            }
            Some(canon) => {
                let users = std::mem::take(&mut nl.nets[n.0 as usize].users);
                for u in users {
                    for p in &mut nl.cells[u.cell.0 as usize].ports {
                        if p.port == u.port && p.signal == Signal::Net(n) {
                            p.signal = Signal::Net(canon);
                        }
                    }
                    nl.nets[canon.0 as usize].users.push(u);
                }
                for tp in &mut nl.top_ports {
                    for b in &mut tp.bits {
                        if *b == Signal::Net(n) {
                            *b = Signal::Net(canon);
                        }
                    }
                }
                nl.nets[n.0 as usize].driver = None;
                remove.insert(cid);
            }
        }
    }
    if !remove.is_empty() {
        compact_remove_cells(nl, &remove);
    }

    // Lower literal 0/1 constants on supported primitive inputs onto the canonical constant nets.
    for ci in 0..nl.cells.len() {
        let kind = nl.interner.resolve(nl.cells[ci].kind).to_owned();
        if !matches!(
            kind.as_str(),
            "ALU"
                | "LUT1"
                | "LUT2"
                | "LUT3"
                | "LUT4"
                | "IBUF"
                | "OBUF"
                | "IOBUF"
                | "TBUF"
                | "BUFG"
                | "SP"
                | "SPX9"
                | "SDP"
                | "SDPB"
                | "SDPX9B"
                | "DP"
                | "DPB"
                | "DPX9B"
                | "RAM16SDP4"
                | "rPLL"
                | "PLLVR"
                | "PLLA"
                | "PINCFG"
                | "GSR"
        ) && !is_gowin_osc(kind.as_str())
            && !is_gowin_dsp(kind.as_str())
        {
            continue;
        }
        let is_bsram = matches!(
            kind.as_str(),
            "SP" | "SPX9" | "SDP" | "SDPB" | "SDPX9B" | "DP" | "DPB" | "DPX9B"
        );
        for pi in 0..nl.cells[ci].ports.len() {
            let p = nl.cells[ci].ports[pi].clone();
            let Signal::Const(cb) = p.signal else {
                continue;
            };
            let pname = nl.interner.resolve(p.port).to_owned();
            let one = match (p.dir, cb) {
                (PortDir::Input, siloom_ir::ConstBit::Zero) => false,
                (PortDir::Input, siloom_ir::ConstBit::One) => true,
                (PortDir::Input, siloom_ir::ConstBit::X) if is_bsram => false,
                _ => {
                    return Err(PackError::Failed(format!(
                        "unsupported constant {cb:?} on {kind} `{}` port `{pname}`",
                        nl.cells[ci].hier_name
                    )));
                }
            };
            let n = consts.get_or_create(nl, one)?;
            nl.cells[ci].ports[pi].signal = Signal::Net(n);
            nl.nets[n.0 as usize].users.push(siloom_ir::PinRef {
                cell: CellId(ci as u32),
                port: p.port,
            });
        }
    }
    Ok(consts)
}

/// Parse a Yosys/nextpnr integer parameter (`"0000...010"` binary or decimal).
pub(crate) fn parse_int_param(v: &str) -> Option<u64> {
    if !v.is_empty() && v.chars().all(|c| c == '0' || c == '1') {
        u64::from_str_radix(v, 2).ok()
    } else {
        v.parse().ok()
    }
}

/// Position of a packed ALU inside its carry-chain cluster.
#[derive(Debug, Clone, Copy)]
struct AluPos {
    cluster: usize,
    /// Chain index (`0` = carry-in block at `ALU0`).
    k: usize,
}

/// Gowin packer (`LUT1..4`, `MUX2_LUT5..8` wide-LUT clusters, `ALU` carry
/// chains, `DFF*` with `LUT+DFF` / `ALU+DFF` slice pairing, `IBUF`, `OBUF`,
/// `VCC`/`GND`).
pub struct GowinPacker<'a> {
    pub device: &'a dyn GowinDb,
    pub cst: &'a GowinCst,
}

impl GowinPacker<'_> {
    fn const_bel(&self, kind: &str) -> Result<BelId, PackError> {
        (0..self.device.num_bels())
            .map(|i| BelId(i as u32))
            .find(|&b| self.device.bel_kind(b) == Some(kind))
            .ok_or_else(|| {
                PackError::Failed(format!(
                    "device DB has no `{kind}` constant-driver BEL (re-export the .gwdb)"
                ))
            })
    }
}

/// Mirror of nextpnr `GowinPacker::optimize_alu_lut` for `ALU_MODE=2` (ADDSUB):
/// when `I3` (add/sub select) and `I0` or `I1` are constant, fold them into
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
fn pack_alu_chains(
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

/// Mirror of nextpnr `GowinPacker::bsram_rename_ports`:
/// Gowin BSRAMs are physically 36-bit (four 9-bit bytes); 16-bit and 32-bit
/// modes skip every 9th pin on `DI` / `DO`.
fn bsram_rename_ports(nl: &mut Netlist, cell: CellId, bit_width: u64, prefix: &str, offset: usize) {
    let num = if matches!(bit_width, 9 | 18 | 36) {
        36
    } else {
        32
    };
    let mut j = offset;
    for i in 0..num {
        if i > 0 && i % 8 == 0 && matches!(bit_width, 16 | 32) {
            j += 1;
        }
        let dst = if offset != 0 { j % 36 } else { j };
        rename_cell_port(
            nl,
            cell,
            &format!("{prefix}[{i}]"),
            &format!("{prefix}{dst}"),
        );
        j += 1;
    }
}

/// Ensure a BSRAM integer parameter is stored as a fixed-width binary string (as required by
/// `gowin_pack`), rejecting malformed or out-of-range values instead of silently defaulting.
fn ensure_bsram_bin_param(
    nl: &mut Netlist,
    cell: CellId,
    key: &str,
    default: u64,
    width: usize,
) -> Result<u64, PackError> {
    let cell_name = nl.cells[cell.0 as usize].hier_name.clone();
    let params = &mut nl.cells[cell.0 as usize].params;
    let val = if let Some(cur) = params.get(key) {
        parse_int_param(cur).ok_or_else(|| {
            PackError::Failed(format!(
                "BSRAM `{cell_name}` has malformed parameter `{key}={cur}`"
            ))
        })?
    } else {
        default
    };
    if width < 64 && val >= (1u64 << width) {
        return Err(PackError::Failed(format!(
            "BSRAM `{cell_name}` parameter `{key}={val}` exceeds {width}-bit width"
        )));
    }
    params.insert(key.into(), format!("{val:0width$b}"));
    Ok(val)
}

/// Fail closed if any `BLKSEL*` pin on `cell` is driven by a non-GND net (`NEED_BLKSEL_FIX`).
fn reject_nonzero_blksel_pins(
    nl: &Netlist,
    consts: &ConstNets,
    cell: CellId,
    prefixes: &[&str],
) -> Result<(), PackError> {
    let cell_name = &nl.cells[cell.0 as usize].hier_name;
    for prefix in prefixes {
        for i in 0..3 {
            let p_bracket = format!("{prefix}[{i}]");
            let p_flat = format!("{prefix}{i}");
            for pname in [&p_bracket, &p_flat] {
                if let Some(net) = port_net(nl, cell, pname)
                    && !consts.is_gnd(Some(net))
                {
                    return Err(PackError::Failed(format!(
                        "BSRAM `{cell_name}` uses dynamic/non-zero `{pname}` (NEED_BLKSEL_FIX not yet implemented)"
                    )));
                }
            }
        }
    }
    Ok(())
}

/// Pack a Gowin `SP` / `SPX9` / `SDP` / `SDPB` / `SDPX9B` / `DP` / `DPB` / `DPX9B` cell onto the `BSRAM` BEL pinout.
fn pack_bsram_cell(
    nl: &mut Netlist,
    consts: &mut ConstNets,
    cell: CellId,
    family_code: &str,
) -> Result<(), PackError> {
    let kind = nl
        .interner
        .resolve(nl.cells[cell.0 as usize].kind)
        .to_owned();
    let cell_name = nl.cells[cell.0 as usize].hier_name.clone();
    // Fail closed on families requiring chip-specific BSRAM logic workarounds not yet implemented.
    if matches!(family_code, "GW1N-1" | "GW1N-4" | "GW1N-9" | "GW2A-18") {
        return Err(PackError::Failed(format!(
            "BSRAM `{cell_name}` ({kind}) is not yet supported on {family_code} (NEED_SP_FIX)"
        )));
    }
    let needs_outreg_fix = matches!(family_code, "GW1N-9C" | "GW2A-18C");
    let lacks_single_sp32 = matches!(family_code, "GW1N-9C" | "GW1NS-4" | "GW1NS-4C");
    let is_gw5a = family_code.starts_with("GW5A");

    match kind.as_str() {
        "SP" | "SPX9" => {
            let is_x9 = kind == "SPX9";
            let default_bw = if is_x9 { 36 } else { 32 };
            nl.cells[cell.0 as usize]
                .attrs
                .insert("BSRAM_SUBTYPE".into(), if is_x9 { "X9" } else { "" }.into());
            let bw = ensure_bsram_bin_param(nl, cell, "BIT_WIDTH", default_bw, 32)?;
            let blk_sel = ensure_bsram_bin_param(nl, cell, "BLK_SEL", 0, 3)?;
            let read_mode = ensure_bsram_bin_param(nl, cell, "READ_MODE", 0, 1)?;
            ensure_bsram_bin_param(nl, cell, "WRITE_MODE", 0, 2)?;
            nl.cells[cell.0 as usize]
                .params
                .entry("RESET_MODE".into())
                .or_insert_with(|| "SYNC".into());

            let wide = bw == 32 || bw == 36;
            if wide && lacks_single_sp32 {
                return Err(PackError::Failed(format!(
                    "BSRAM `{cell_name}` ({kind} BIT_WIDTH={bw}) requires two-BSRAM splitting on {family_code}"
                )));
            }
            if needs_outreg_fix && read_mode == 1 && bw < 16 {
                return Err(PackError::Failed(format!(
                    "BSRAM `{cell_name}` ({kind} READ_MODE=1 BIT_WIDTH={bw}) requires NEED_BSRAM_OUTREG_FIX on {family_code}"
                )));
            }
            if blk_sel != 0 {
                return Err(PackError::Failed(format!(
                    "BSRAM `{cell_name}` ({kind} BLK_SEL={blk_sel}) requires NEED_BLKSEL_FIX"
                )));
            }
            reject_nonzero_blksel_pins(nl, consts, cell, &["BLKSEL"])?;

            for i in 0..3 {
                rename_cell_port(nl, cell, &format!("BLKSEL[{i}]"), &format!("BLKSEL{i}"));
                if wide {
                    copy_cell_port(nl, cell, &format!("BLKSEL{i}"), &format!("BLKSELB{i}"))?;
                }
            }
            for i in 0..14 {
                rename_cell_port(nl, cell, &format!("AD[{i}]"), &format!("AD{i}"));
                if wide {
                    if i < 4 {
                        if i > 1 {
                            let gnd = consts.get_or_create(nl, false)?;
                            if let Some(n) = port_net(nl, cell, &format!("AD{i}")) {
                                rewire_port(nl, cell, &format!("ADB{}", i - 2), PortDir::Input, n)?;
                            }
                            rewire_port(nl, cell, &format!("AD{i}"), PortDir::Input, gnd)?;
                            rewire_port(nl, cell, &format!("ADB{i}"), PortDir::Input, gnd)?;
                        }
                    } else {
                        copy_cell_port(nl, cell, &format!("AD{i}"), &format!("ADB{i}"))?;
                    }
                }
            }
            if wide {
                for (a, b) in [
                    ("CLK", "CLKB"),
                    ("OCE", "OCEB"),
                    ("CE", "CEB"),
                    ("RESET", "RESETB"),
                    ("WRE", "WREB"),
                ] {
                    copy_cell_port(nl, cell, a, b)?;
                }
                let gnd = consts.get_or_create(nl, false)?;
                let vcc = consts.get_or_create(nl, true)?;
                rewire_port(nl, cell, "AD4", PortDir::Input, gnd)?;
                rewire_port(nl, cell, "ADB4", PortDir::Input, vcc)?;
            }
            bsram_rename_ports(nl, cell, bw, "DI", 0);
            bsram_rename_ports(nl, cell, bw, "DO", 0);
            strip_port_brackets(nl, cell);
            nl.cells[cell.0 as usize].kind = nl.interner.intern("SP");
            Ok(())
        }
        "SDP" | "SDPB" | "SDPX9B" => {
            let is_x9 = kind == "SDPX9B";
            let default_bw = if is_x9 { 36 } else { 32 };
            nl.cells[cell.0 as usize]
                .attrs
                .insert("BSRAM_SUBTYPE".into(), if is_x9 { "X9" } else { "" }.into());
            // Legacy `SDP` uses a single `BLK_SEL` parameter; translate it to `BLK_SEL_0`/`BLK_SEL_1`.
            if kind == "SDP"
                && let Some(legacy_blk) = nl.cells[cell.0 as usize].params.remove("BLK_SEL")
            {
                let p = &mut nl.cells[cell.0 as usize].params;
                p.entry("BLK_SEL_0".into())
                    .or_insert_with(|| legacy_blk.clone());
                p.entry("BLK_SEL_1".into()).or_insert(legacy_blk);
            }
            let bw0 = ensure_bsram_bin_param(nl, cell, "BIT_WIDTH_0", default_bw, 32)?;
            let bw1 = ensure_bsram_bin_param(nl, cell, "BIT_WIDTH_1", default_bw, 32)?;
            let blk0 = ensure_bsram_bin_param(nl, cell, "BLK_SEL_0", 0, 3)?;
            let blk1 = ensure_bsram_bin_param(nl, cell, "BLK_SEL_1", 0, 3)?;
            let read_mode = ensure_bsram_bin_param(nl, cell, "READ_MODE", 0, 1)?;
            nl.cells[cell.0 as usize]
                .params
                .entry("RESET_MODE".into())
                .or_insert_with(|| "SYNC".into());

            if bw0 != bw1 {
                return Err(PackError::Failed(format!(
                    "BSRAM `{cell_name}` ({kind}) asymmetric widths BIT_WIDTH_0={bw0} != BIT_WIDTH_1={bw1} are not yet supported"
                )));
            }
            if needs_outreg_fix && read_mode == 1 && bw1 < 16 {
                return Err(PackError::Failed(format!(
                    "BSRAM `{cell_name}` ({kind} READ_MODE=1 BIT_WIDTH_1={bw1}) requires NEED_BSRAM_OUTREG_FIX on {family_code}"
                )));
            }
            if blk0 != 0 || blk1 != 0 {
                return Err(PackError::Failed(format!(
                    "BSRAM `{cell_name}` ({kind} BLK_SEL_0={blk0} BLK_SEL_1={blk1}) requires NEED_BLKSEL_FIX"
                )));
            }
            reject_nonzero_blksel_pins(nl, consts, cell, &["BLKSELA", "BLKSELB", "BLKSEL"])?;

            if port_net(nl, cell, "OCEB").is_none() {
                copy_cell_port(nl, cell, "OCE", "OCEB")?;
            }
            if port_net(nl, cell, "RESETB").is_none() {
                rename_cell_port(nl, cell, "RESET", "RESETB");
            }
            let vcc = consts.get_or_create(nl, true)?;
            let gnd = consts.get_or_create(nl, false)?;
            if port_net(nl, cell, "WREA").is_none() {
                rewire_port(nl, cell, "WREA", PortDir::Input, vcc)?;
            }
            let wide_b = bw1 == 32 || bw1 == 36;
            if is_gw5a && wide_b {
                // GW5A `NEED_SDP_FIX`: split 32/36-bit SDP into two 16/18-bit SDPs (`<name>` + `<name>_AUX`).
                let half_bw = bw1 / 2;
                let half_bw_bin = format!("{half_bw:032b}");
                nl.cells[cell.0 as usize]
                    .params
                    .insert("BIT_WIDTH_0".into(), half_bw_bin.clone());
                nl.cells[cell.0 as usize]
                    .params
                    .insert("BIT_WIDTH_1".into(), half_bw_bin);

                let aux = nl.add_cell(format!("{cell_name}_AUX"), "SDP");
                let main_params = nl.cells[cell.0 as usize].params.clone();
                let main_subtype = nl.cells[cell.0 as usize]
                    .attrs
                    .get("BSRAM_SUBTYPE")
                    .cloned()
                    .unwrap_or_default();
                nl.cells[aux.0 as usize]
                    .attrs
                    .insert("BSRAM_SUBTYPE".into(), main_subtype);
                nl.cells[aux.0 as usize]
                    .attrs
                    .insert("AUX".into(), "00000000000000000000000000000001".into());
                for (k, v) in &main_params {
                    if !k.starts_with("INIT_RAM_") {
                        nl.cells[aux.0 as usize].params.insert(k.clone(), v.clone());
                    }
                }
                // Handle INIT_RAM_* if any non-zero bits exist (fail closed if non-zero init needs interleaving,
                // or drop all-zero INIT_RAM_* rows which are redundant).
                let init_keys: Vec<String> = nl.cells[cell.0 as usize]
                    .params
                    .keys()
                    .filter(|k| k.starts_with("INIT_RAM_"))
                    .cloned()
                    .collect();
                for k in init_keys {
                    let v = nl.cells[cell.0 as usize]
                        .params
                        .remove(&k)
                        .unwrap_or_default();
                    if v.bytes().any(|b| b == b'1') {
                        return Err(PackError::Failed(format!(
                            "BSRAM `{cell_name}` ({kind} BIT_WIDTH={bw1}) non-zero `{k}` splitting not yet implemented on {family_code}"
                        )));
                    }
                }

                // Shared control signals for aux.
                for pname in [
                    "CLKA",
                    "CLKB",
                    "CEA",
                    "CEB",
                    "OCE",
                    "OCEB",
                    "RESETB",
                    "BLKSELA[0]",
                    "BLKSELA[1]",
                    "BLKSELA[2]",
                    "BLKSELB[0]",
                    "BLKSELB[1]",
                    "BLKSELB[2]",
                ] {
                    if let Some(n) = port_net(nl, cell, pname) {
                        rewire_port(nl, aux, pname, PortDir::Input, n)?;
                    }
                }
                rewire_port(nl, cell, "WREB", PortDir::Input, gnd)?;
                rewire_port(nl, aux, "WREA", PortDir::Input, vcc)?;
                rewire_port(nl, aux, "WREB", PortDir::Input, gnd)?;

                // Byte enables & address lines:
                // Main: ADA0..1 = orig ADA[0..1], ADA2..4 = GND, ADB0..4 = GND, ADA5..13/ADB5..13 unchanged.
                // Aux:  ADA0..1 = orig ADA[2..3], ADA2..3 = GND, ADA4 = VCC, ADB0..3 = GND, ADB4 = VCC, ADA5..13/ADB5..13 copied.
                let ada2 = port_net(nl, cell, "ADA[2]").unwrap_or(gnd);
                let ada3 = port_net(nl, cell, "ADA[3]").unwrap_or(gnd);
                rewire_port(nl, aux, "ADA0", PortDir::Input, ada2)?;
                rewire_port(nl, aux, "ADA1", PortDir::Input, ada3)?;
                for i in 2..=4 {
                    rewire_port(nl, cell, &format!("ADA[{i}]"), PortDir::Input, gnd)?;
                }
                rewire_port(nl, aux, "ADA2", PortDir::Input, gnd)?;
                rewire_port(nl, aux, "ADA3", PortDir::Input, gnd)?;
                rewire_port(nl, aux, "ADA4", PortDir::Input, vcc)?;
                for i in 0..=4 {
                    rewire_port(nl, cell, &format!("ADB[{i}]"), PortDir::Input, gnd)?;
                }
                for i in 0..=3 {
                    rewire_port(nl, aux, &format!("ADB{i}"), PortDir::Input, gnd)?;
                }
                rewire_port(nl, aux, "ADB4", PortDir::Input, vcc)?;
                for i in 5..14 {
                    if let Some(n) = port_net(nl, cell, &format!("ADA[{i}]")) {
                        rewire_port(nl, aux, &format!("ADA{i}"), PortDir::Input, n)?;
                    }
                    if let Some(n) = port_net(nl, cell, &format!("ADB[{i}]")) {
                        rewire_port(nl, aux, &format!("ADB{i}"), PortDir::Input, n)?;
                    }
                }

                // Move upper half of DI/DO to aux, then rename both halves for 16/18-bit mode.
                let half = half_bw as usize;
                for i in 0..half {
                    let src_di = format!("DI[{}]", i + half);
                    if let Some(n) = port_net(nl, cell, &src_di) {
                        disconnect_port(nl, cell, &src_di);
                        rewire_port(nl, aux, &format!("DI[{i}]"), PortDir::Input, n)?;
                    }
                    let src_do = format!("DO[{}]", i + half);
                    if let Some(n) = port_net(nl, cell, &src_do) {
                        disconnect_port(nl, cell, &src_do);
                        rewire_port(nl, aux, &format!("DO[{i}]"), PortDir::Output, n)?;
                    }
                }
                bsram_rename_ports(nl, cell, half_bw, "DI", 0);
                bsram_rename_ports(nl, cell, half_bw, "DO", 18);
                bsram_rename_ports(nl, aux, half_bw, "DI", 0);
                bsram_rename_ports(nl, aux, half_bw, "DO", 18);
                strip_port_brackets(nl, cell);
                strip_port_brackets(nl, aux);
                nl.cells[cell.0 as usize].kind = nl.interner.intern("SDP");
                return Ok(());
            }

            if port_net(nl, cell, "WREB").is_none() {
                rewire_port(
                    nl,
                    cell,
                    "WREB",
                    PortDir::Input,
                    if wide_b { vcc } else { gnd },
                )?;
            }
            bsram_rename_ports(nl, cell, bw1, "DO", if wide_b { 0 } else { 18 });
            bsram_rename_ports(nl, cell, bw1, "DI", 0);
            strip_port_brackets(nl, cell);
            nl.cells[cell.0 as usize].kind = nl.interner.intern("SDP");
            Ok(())
        }
        "DP" | "DPB" | "DPX9B" => {
            let is_x9 = kind == "DPX9B";
            let default_bw = if is_x9 { 18 } else { 16 };
            nl.cells[cell.0 as usize]
                .attrs
                .insert("BSRAM_SUBTYPE".into(), if is_x9 { "X9" } else { "" }.into());
            let bw0 = ensure_bsram_bin_param(nl, cell, "BIT_WIDTH_0", default_bw, 32)?;
            let bw1 = ensure_bsram_bin_param(nl, cell, "BIT_WIDTH_1", default_bw, 32)?;
            let blk0 = ensure_bsram_bin_param(nl, cell, "BLK_SEL_0", 0, 3)?;
            let blk1 = ensure_bsram_bin_param(nl, cell, "BLK_SEL_1", 0, 3)?;
            let rm0 = ensure_bsram_bin_param(nl, cell, "READ_MODE0", 0, 1)?;
            let rm1 = ensure_bsram_bin_param(nl, cell, "READ_MODE1", 0, 1)?;
            ensure_bsram_bin_param(nl, cell, "WRITE_MODE0", 0, 32)?;
            ensure_bsram_bin_param(nl, cell, "WRITE_MODE1", 0, 32)?;
            nl.cells[cell.0 as usize]
                .params
                .entry("RESET_MODE".into())
                .or_insert_with(|| "SYNC".into());

            if bw0 >= 32 || bw1 >= 32 {
                return Err(PackError::Failed(format!(
                    "BSRAM `{cell_name}` ({kind}) unsupported DP width BIT_WIDTH_0={bw0} BIT_WIDTH_1={bw1}"
                )));
            }
            if needs_outreg_fix && ((rm0 == 1 && bw0 < 16) || (rm1 == 1 && bw1 < 16)) {
                return Err(PackError::Failed(format!(
                    "BSRAM `{cell_name}` ({kind}) requires NEED_BSRAM_OUTREG_FIX on {family_code}"
                )));
            }
            if blk0 != 0 || blk1 != 0 {
                return Err(PackError::Failed(format!(
                    "BSRAM `{cell_name}` ({kind} BLK_SEL_0={blk0} BLK_SEL_1={blk1}) requires NEED_BLKSEL_FIX"
                )));
            }
            reject_nonzero_blksel_pins(nl, consts, cell, &["BLKSELA", "BLKSELB"])?;

            bsram_rename_ports(nl, cell, bw0, "DIA", 0);
            bsram_rename_ports(nl, cell, bw0, "DOA", 0);
            bsram_rename_ports(nl, cell, bw1, "DIB", 0);
            bsram_rename_ports(nl, cell, bw1, "DOB", 0);
            strip_port_brackets(nl, cell);
            nl.cells[cell.0 as usize].kind = nl.interner.intern("DP");
            Ok(())
        }
        other => Err(PackError::UnsupportedPrimitive(
            other.to_owned(),
            "gowin".into(),
        )),
    }
}

/// Pack a Gowin `rPLL` / `PLLVR` cell: strip bus brackets so ports match the Apycula BEL pins.
fn pack_pll_cell(nl: &mut Netlist, cell: CellId) -> Result<(), PackError> {
    strip_port_brackets(nl, cell);
    Ok(())
}

/// Pack a Gowin internal oscillator (`OSC`/`OSCZ`/`OSCH`/`OSCF`/`OSCW`/`OSCO`/`OSCA`):
/// normalize `FREQ_DIV` to a binary string and reject odd divisors (required by `gowin_pack`).
fn pack_osc_cell(nl: &mut Netlist, cell: CellId) -> Result<(), PackError> {
    let cell_name = nl.cells[cell.0 as usize].hier_name.clone();
    let kind = nl
        .interner
        .resolve(nl.cells[cell.0 as usize].kind)
        .to_owned();
    if let Some(raw) = nl.cells[cell.0 as usize].params.get("FREQ_DIV").cloned() {
        let is_bin = !raw.is_empty() && raw.bytes().all(|b| b == b'0' || b == b'1');
        let val = if is_bin {
            u64::from_str_radix(&raw, 2).ok()
        } else {
            raw.parse::<u64>().ok()
        }
        .ok_or_else(|| {
            PackError::Failed(format!(
                "{kind} `{cell_name}` has malformed FREQ_DIV `{raw}`"
            ))
        })?;
        if val == 0 || val % 2 != 0 {
            return Err(PackError::Failed(format!(
                "{kind} `{cell_name}` FREQ_DIV={val} must be a positive even integer"
            )));
        }
        if !is_bin {
            nl.cells[cell.0 as usize]
                .params
                .insert("FREQ_DIV".into(), format!("{val:032b}"));
        }
    }
    Ok(())
}

/// Record `NET_{port}` (`VCC`/`GND`/`NET`/empty) on a DSP cell, matching nextpnr
/// `GowinPacker::pass_net_type` for `gowin_pack`.
fn set_dsp_net_type_attr(nl: &mut Netlist, consts: &ConstNets, cell: CellId, port: &str) {
    let tag = match port_net(nl, cell, port) {
        Some(n) if consts.is_vcc(Some(n)) => "VCC",
        Some(n) if consts.is_gnd(Some(n)) => "GND",
        Some(_) => "NET",
        None => "",
    };
    nl.cells[cell.0 as usize]
        .attrs
        .insert(format!("NET_{port}"), tag.into());
}

/// Disconnect all ports on `cell` whose name starts with any prefix in `prefixes`.
fn disconnect_port_prefixes(nl: &mut Netlist, cell: CellId, prefixes: &[&str]) {
    let to_drop: Vec<String> = nl.cells[cell.0 as usize]
        .ports
        .iter()
        .filter_map(|p| {
            let name = nl.interner.resolve(p.port);
            prefixes
                .iter()
                .any(|pfx| name.starts_with(pfx))
                .then(|| name.to_owned())
        })
        .collect();
    for name in to_drop {
        disconnect_port(nl, cell, &name);
    }
}

/// Map `CLK`/`CE`/`RESET` onto DSP BEL channel 0 (`CLK0`/`CE0`/`RESET0`) and record
/// the channel index attributes required by `gowin_pack`.
fn bind_dsp_control_channel0(nl: &mut Netlist, cell: CellId) {
    let zero_32 = format!("{:032b}", 0u32);
    for (src, dst) in [("CLK", "CLK0"), ("CE", "CE0"), ("RESET", "RESET0")] {
        if rename_cell_port(nl, cell, src, dst) || port_net(nl, cell, dst).is_some() {
            nl.cells[cell.0 as usize]
                .attrs
                .insert(src.into(), zero_32.clone());
        }
    }
}

/// Fail closed if any DSP cascade/shift bus port is actively connected to a non-constant
/// fabric/cascade signal (instead of silently disconnecting it and altering the circuit).
fn reject_connected_dsp_cascade_ports(
    nl: &Netlist,
    consts: &ConstNets,
    cell: CellId,
    prefixes: &[&str],
) -> Result<(), PackError> {
    let c = &nl.cells[cell.0 as usize];
    for p in &c.ports {
        let pname = nl.interner.resolve(p.port);
        if !prefixes.iter().any(|pfx| pname.starts_with(pfx)) {
            continue;
        }
        let Signal::Net(n) = p.signal else {
            continue;
        };
        if consts.is_const(Some(n)) {
            continue;
        }
        let net = &nl.nets[n.0 as usize];
        let has_other_endpoint = net.driver.as_ref().is_some_and(|d| d.cell != cell)
            || net.users.iter().any(|u| u.cell != cell);
        if has_other_endpoint {
            return Err(PackError::Failed(format!(
                "DSP `{}` has active cascade port `{pname}` on net `{}` (DSP cascades are not yet supported)",
                c.hier_name, net.hier_name
            )));
        }
    }
    Ok(())
}

/// Pack a Gowin `RAM16SDP4` distributed SSRAM cell onto its Apycula BEL pinout:
/// strips brackets on `DI`/`WAD`/`DO`, fans each `RAD[k]` bit onto `RAD{k}_0..3`
/// (broadcasting read address bit `k` to all 4 LUTs), and defaults `INIT_0..3`.
fn pack_ram16_cell(nl: &mut Netlist, cell: CellId) -> Result<(), PackError> {
    strip_port_brackets(nl, cell);
    for k in 0..4 {
        let pname = format!("RAD{k}");
        if let Some(net) = port_net(nl, cell, &pname) {
            disconnect_port(nl, cell, &pname);
            for lut in 0..4 {
                nl.connect(cell, &format!("RAD{k}_{lut}"), PortDir::Input, net)
                    .map_err(|e| PackError::Failed(e.to_string()))?;
            }
        }
    }
    let params = &mut nl.cells[cell.0 as usize].params;
    for i in 0..4 {
        params
            .entry(format!("INIT_{i}"))
            .or_insert_with(|| "0000000000000000".to_owned());
    }
    Ok(())
}

/// Pack a Gowin DSP cell (`MULT9X9`, `MULT18X18`, `MULTALU18X18`) onto its Apycula
/// BEL pinout and set the attributes/parameters required by `gowin_pack`.
fn pack_dsp_cell(nl: &mut Netlist, consts: &mut ConstNets, cell: CellId) -> Result<(), PackError> {
    let kind = nl
        .interner
        .resolve(nl.cells[cell.0 as usize].kind)
        .to_owned();
    let cell_name = nl.cells[cell.0 as usize].hier_name.clone();
    match kind.as_str() {
        "MULT9X9" | "MULT18X18" => {
            set_dsp_net_type_attr(nl, consts, cell, "ASEL");
            set_dsp_net_type_attr(nl, consts, cell, "BSEL");
            strip_port_brackets(nl, cell);
            bind_dsp_control_channel0(nl, cell);
            reject_connected_dsp_cascade_ports(nl, consts, cell, &["SIA", "SIB", "SOA", "SOB"])?;
            disconnect_port_prefixes(nl, cell, &["SIA", "SIB", "SOA", "SOB"]);
            Ok(())
        }
        "MULTALU18X18" => {
            let mode = {
                let params = &mut nl.cells[cell.0 as usize].params;
                let val = if let Some(raw) = params.get("MULTALU18X18_MODE") {
                    parse_int_param(raw).ok_or_else(|| {
                        PackError::Failed(format!(
                            "MULTALU18X18 `{cell_name}` has malformed MULTALU18X18_MODE `{raw}`"
                        ))
                    })?
                } else {
                    0
                };
                if val > 2 {
                    return Err(PackError::Failed(format!(
                        "MULTALU18X18 `{cell_name}` MULTALU18X18_MODE={val} must be 0, 1, or 2"
                    )));
                }
                params.insert("MULTALU18X18_MODE".into(), format!("{val:032b}"));
                val
            };
            let ab_sfx = if mode == 2 { '0' } else { '1' };
            for i in 0..18 {
                if !rename_cell_port(nl, cell, &format!("A[{i}]"), &format!("A{i}{ab_sfx}")) {
                    rename_cell_port(nl, cell, &format!("A{i}"), &format!("A{i}{ab_sfx}"));
                }
                if !rename_cell_port(nl, cell, &format!("B[{i}]"), &format!("B{i}{ab_sfx}")) {
                    rename_cell_port(nl, cell, &format!("B{i}"), &format!("B{i}{ab_sfx}"));
                }
            }
            strip_port_brackets(nl, cell);
            match mode {
                0 => {
                    for i in 0..54 {
                        disconnect_port(nl, cell, &format!("D{i}"));
                    }
                }
                1 => {
                    for i in 0..54 {
                        disconnect_port(nl, cell, &format!("C{i}"));
                        disconnect_port(nl, cell, &format!("D{i}"));
                    }
                }
                _ => {
                    for i in 0..54 {
                        disconnect_port(nl, cell, &format!("C{i}"));
                    }
                }
            }
            let gnd = consts.get_or_create(nl, false)?;
            if mode != 2 {
                rename_cell_port(nl, cell, "ASIGN", "ASIGN1");
                rename_cell_port(nl, cell, "BSIGN", "BSIGN1");
                rewire_port(nl, cell, "ASIGN0", PortDir::Input, gnd)?;
                rewire_port(nl, cell, "BSIGN0", PortDir::Input, gnd)?;
                disconnect_port(nl, cell, "DSIGN");
            } else {
                rename_cell_port(nl, cell, "ASIGN", "ASIGN0");
                rename_cell_port(nl, cell, "BSIGN", "BSIGN0");
                rewire_port(nl, cell, "ASIGN1", PortDir::Input, gnd)?;
            }
            set_dsp_net_type_attr(nl, consts, cell, "ACCLOAD");
            if rename_cell_port(nl, cell, "ACCLOAD", "ACCLOAD0") {
                copy_cell_port(nl, cell, "ACCLOAD0", "ACCLOAD1")?;
            }
            bind_dsp_control_channel0(nl, cell);
            reject_connected_dsp_cascade_ports(nl, consts, cell, &["CASI", "CASO"])?;
            disconnect_port_prefixes(nl, cell, &["CASI", "CASO"]);
            Ok(())
        }
        other => Err(PackError::UnsupportedPrimitive(
            other.to_owned(),
            "gowin".into(),
        )),
    }
}

impl Packer for GowinPacker<'_> {
    fn family(&self) -> &str {
        "gowin"
    }

    fn pack(&self, netlist: &Netlist, _db: &dyn DeviceView) -> Result<PackedDesign, PackError> {
        let mut packed_nl = netlist.clone();
        let mut consts = normalize_constants(&mut packed_nl)?;
        let mut fixed_bels: BTreeMap<CellId, BelId> = BTreeMap::new();
        let mut clusters: Vec<RelativeCluster> = Vec::new();
        let mut matched_cst: FxHashSet<String> = FxHashSet::default();

        // Map top-port net -> (top-port name, direction) for matching IBUF/OBUF to CST IO_LOC.
        let mut port_net_to_info: FxHashMap<NetId, (String, PortDir)> = FxHashMap::default();
        for tp in &packed_nl.top_ports {
            for (bit_idx, sig) in tp.bits.iter().enumerate() {
                if let Signal::Net(nid) = *sig {
                    let pname = if tp.bits.len() == 1 {
                        tp.name.clone()
                    } else {
                        format!("{}[{bit_idx}]", tp.name)
                    };
                    port_net_to_info.insert(nid, (pname, tp.dir));
                }
            }
        }

        let mut dff_cells: Vec<CellId> = Vec::new();
        let mut alu_cells: Vec<CellId> = Vec::new();
        let mut bsram_cells: Vec<CellId> = Vec::new();
        let mut pll_cells: Vec<CellId> = Vec::new();
        let mut osc_cells: Vec<CellId> = Vec::new();
        let mut dsp_cells: Vec<CellId> = Vec::new();
        let mut ram16_cells: Vec<CellId> = Vec::new();
        let mut has_gsr = false;
        let mut has_pincfg = false;

        for ci in 0..packed_nl.cells.len() {
            let cell = &packed_nl.cells[ci];
            let cell_id = cell.id;
            let kind = packed_nl.interner.resolve(cell.kind).to_owned();
            // Fail closed on literal constants outside supported primitives (lowered in `normalize_constants`).
            for p in &cell.ports {
                if let Signal::Const(cb) = p.signal {
                    return Err(PackError::Failed(format!(
                        "unsupported constant {cb:?} on {kind} `{}` port `{}`",
                        cell.hier_name,
                        packed_nl.interner.resolve(p.port)
                    )));
                }
            }
            match kind.as_str() {
                "LUT1" | "LUT2" | "LUT3" | "LUT4" => {}
                "BUFG" => {}
                k if gowin_mux_level(k).is_some() => {}
                "ALU" => alu_cells.push(cell_id),
                "SP" | "SPX9" | "SDP" | "SDPB" | "SDPX9B" | "DP" | "DPB" | "DPX9B" => {
                    bsram_cells.push(cell_id)
                }
                "rPLL" | "PLLVR" | "PLLA" => pll_cells.push(cell_id),
                k if is_gowin_osc(k) => osc_cells.push(cell_id),
                k if is_gowin_dsp(k) => dsp_cells.push(cell_id),
                "RAM16SDP4" => ram16_cells.push(cell_id),
                "PINCFG" => {
                    has_pincfg = true;
                    if let Some(bel) = (0..self.device.num_bels())
                        .map(|i| BelId(i as u32))
                        .find(|&b| self.device.bel_kind(b) == Some("PINCFG"))
                    {
                        fixed_bels.insert(cell_id, bel);
                    }
                }
                "GSR" => {
                    has_gsr = true;
                    if let Some(bel) = (0..self.device.num_bels())
                        .map(|i| BelId(i as u32))
                        .find(|&b| self.device.bel_kind(b) == Some("GSR"))
                    {
                        fixed_bels.insert(cell_id, bel);
                    }
                }
                "VCC" | "GND" => {
                    let bel = self.const_bel(&kind)?;
                    fixed_bels.insert(cell_id, bel);
                }
                k if is_gowin_dff(k) => {
                    dff_cells.push(cell_id);
                }
                "IBUF" | "OBUF" | "IOBUF" | "TBUF" => {
                    let (pad_port, expected_dir, pad_is_user) = match kind.as_str() {
                        "IBUF" => ("I", PortDir::Input, true),
                        "OBUF" => ("O", PortDir::Output, false),
                        "TBUF" => ("O", PortDir::Output, false),
                        "IOBUF" => ("IO", PortDir::Inout, true),
                        _ => unreachable!(),
                    };
                    let pad_net = cell
                        .ports
                        .iter()
                        .find(|p| packed_nl.interner.resolve(p.port) == pad_port)
                        .and_then(|p| match p.signal {
                            Signal::Net(n) => Some(n),
                            _ => None,
                        })
                        .ok_or_else(|| {
                            PackError::Failed(format!(
                                "{kind} `{}` missing pad net on port `{pad_port}`",
                                cell.hier_name
                            ))
                        })?;
                    // Validate that the pad net has ONLY this buffer terminal before excluding it.
                    let ninfo = &packed_nl.nets[pad_net.0 as usize];
                    let valid_pad_net = if pad_is_user {
                        ninfo.driver.is_none()
                            && ninfo.users.len() == 1
                            && ninfo.users[0].cell == cell_id
                    } else {
                        ninfo.users.is_empty()
                            && ninfo.driver.as_ref().is_some_and(|d| d.cell == cell_id)
                    };
                    if !valid_pad_net {
                        return Err(PackError::Failed(format!(
                            "pad net `{}` on {kind} `{}` has unexpected extra fabric connections",
                            ninfo.hier_name, cell.hier_name
                        )));
                    }

                    let (port_name, port_dir) =
                        port_net_to_info.get(&pad_net).ok_or_else(|| {
                            PackError::Failed(format!(
                                "{kind} `{}` pad net {:?} is not a top-level port",
                                cell.hier_name, pad_net
                            ))
                        })?;
                    if *port_dir != expected_dir {
                        return Err(PackError::Failed(format!(
                            "{kind} `{}` connected to top port `{port_name}` with direction {:?} (expected {:?})",
                            cell.hier_name, port_dir, expected_dir
                        )));
                    }
                    let port_name = port_name.clone();
                    let pin = self.cst.port_to_pin.get(&port_name).ok_or_else(|| {
                        PackError::Failed(format!("missing CST IO_LOC for port `{port_name}`"))
                    })?;
                    matched_cst.insert(port_name.clone());
                    let bel = self
                        .device
                        .pin_bel(pin)
                        .map_err(|e| PackError::Failed(e.to_string()))?;
                    fixed_bels.insert(cell_id, bel);

                    if let Some(io_attrs) = self.cst.port_attrs.get(&port_name) {
                        let cell_attrs = &mut packed_nl.cells[ci].attrs;
                        for (k, v) in io_attrs {
                            cell_attrs.insert(k.clone(), v.clone());
                        }
                    }

                    packed_nl.nets[pad_net.0 as usize].driver = None;
                    packed_nl.nets[pad_net.0 as usize].users.clear();
                }
                other => {
                    return Err(PackError::UnsupportedPrimitive(
                        other.to_owned(),
                        "gowin".into(),
                    ));
                }
            }
        }

        // Pack BSRAM (`SP`/`SDP`), `rPLL`, `OSC*`, and DSP cells (may create `$PACKER_VCC`/`$PACKER_GND`).
        for bsram in bsram_cells {
            pack_bsram_cell(
                &mut packed_nl,
                &mut consts,
                bsram,
                self.device.family_code(),
            )?;
        }
        for pll in pll_cells {
            pack_pll_cell(&mut packed_nl, pll)?;
        }
        for osc in osc_cells {
            pack_osc_cell(&mut packed_nl, osc)?;
        }
        for dsp in dsp_cells {
            pack_dsp_cell(&mut packed_nl, &mut consts, dsp)?;
        }
        for ram16 in ram16_cells {
            pack_ram16_cell(&mut packed_nl, ram16)?;
        }

        // Infer hardwired `MUX2_LUT5..7` from 2:1 mux LUTs before wide-LUT packing.
        infer_gowin_wide_muxes(&mut packed_nl)?;
        promote_small_luts_to_fast_pins(&mut packed_nl)?;
        // Wide-LUT `MUX2_LUT5..8` trees (rooted at the widest mux, LUT4 leaves).
        let wide_pos = pack_wide_luts(&packed_nl, &mut clusters)?;

        // ALU carry chains (may create `$PACKER_VCC` and carry-in/out/dummy ALUs).
        let alu_pos = pack_alu_chains(&mut packed_nl, &mut consts, &alu_cells, &mut clusters)?;

        // Gowin requires a placed & routed GSR cell (`GSRMODE = ACTIVE_LOW`): without GSR,
        // `gowin_pack` leaves GOE disabled; without routing `$PACKER_VCC` to `GSR.GSRI`, the
        // chip stays held in active-low global reset on real silicon.
        if !has_gsr
            && let Some(gsr_bel) = (0..self.device.num_bels())
                .map(|i| BelId(i as u32))
                .find(|&b| self.device.bel_kind(b) == Some("GSR"))
        {
            let vcc = consts.get_or_create(&mut packed_nl, true)?;
            let gsr_name = if packed_nl.cells.iter().any(|c| c.hier_name == "GSR") {
                "$PACKER_GSR"
            } else {
                "GSR"
            };
            let gsr_cell = packed_nl.add_cell(gsr_name, "GSR");
            packed_nl
                .connect(gsr_cell, "GSRI", PortDir::Input, vcc)
                .map_err(|e| PackError::Failed(e.to_string()))?;
            fixed_bels.insert(gsr_cell, gsr_bel);
        }

        // GW5A requires a placed & routed PINCFG cell: all UNK*_VCC pins must be
        // tied to VCC, and I2C/SSPI are tied to VCC + marked in params when released as GPIO.
        if !has_pincfg
            && let Some(pincfg_bel) = (0..self.device.num_bels())
                .map(|i| BelId(i as u32))
                .find(|&b| self.device.bel_kind(b) == Some("PINCFG"))
        {
            let vcc = consts.get_or_create(&mut packed_nl, true)?;
            let pincfg_cell = packed_nl.add_cell("PINCFG", "PINCFG");
            for unk in ["UNK0_VCC", "UNK1_VCC", "UNK2_VCC", "UNK3_VCC", "UNK4_VCC"] {
                if self.device.bel_pin_wire(pincfg_bel, unk).is_some() {
                    packed_nl
                        .connect(pincfg_cell, unk, PortDir::Input, vcc)
                        .map_err(|e| PackError::Failed(e.to_string()))?;
                }
            }
            if self.cst.i2c_as_gpio && self.device.bel_pin_wire(pincfg_bel, "I2C").is_some() {
                packed_nl
                    .connect(pincfg_cell, "I2C", PortDir::Input, vcc)
                    .map_err(|e| PackError::Failed(e.to_string()))?;
                packed_nl.cells[pincfg_cell.0 as usize]
                    .params
                    .insert("I2C".into(), "00000000000000000000000000000001".into());
            }
            if self.cst.sspi_as_gpio && self.device.bel_pin_wire(pincfg_bel, "SSPI").is_some() {
                packed_nl
                    .connect(pincfg_cell, "SSPI", PortDir::Input, vcc)
                    .map_err(|e| PackError::Failed(e.to_string()))?;
                packed_nl.cells[pincfg_cell.0 as usize]
                    .params
                    .insert("SSPI".into(), "00000000000000000000000000000001".into());
            }
            fixed_bels.insert(pincfg_cell, pincfg_bel);
        }

        for (kind, net) in [("VCC", consts.vcc), ("GND", consts.gnd)] {
            let drv = net.and_then(|n| packed_nl.nets[n.0 as usize].driver.as_ref());
            if let Some(drv) = drv
                && let std::collections::btree_map::Entry::Vacant(e) = fixed_bels.entry(drv.cell)
            {
                e.insert(self.const_bel(kind)?);
            }
        }

        // Pair DFFs fed by a chained `ALU.SUM` into that ALU's slice (`SUM=F{i} -> XD{i}`),
        // as long as both DFFs of the CLS share kind/CLK/CE/LSR.
        let mut alu_paired: FxHashSet<CellId> = FxHashSet::default();
        let mut cls_sigs: FxHashMap<(usize, usize, usize), DffSig> = FxHashMap::default();
        let mut remaining_dffs = Vec::with_capacity(dff_cells.len());
        for dff_id in dff_cells {
            let alu = port_net(&packed_nl, dff_id, "D")
                .and_then(|d| net_driven_by(&packed_nl, d, "ALU", "SUM"))
                .filter(|a| !alu_paired.contains(a));
            let Some((alu, p)) = alu.and_then(|a| alu_pos.get(&a).map(|p| (a, *p))) else {
                remaining_dffs.push(dff_id);
                continue;
            };
            let slice = p.k % ALUS_PER_TILE;
            let dx = p.k / ALUS_PER_TILE;
            let sig = dff_sig(&packed_nl, &packed_nl.cells[dff_id.0 as usize]);
            let key = (p.cluster, dx, slice / 2);
            if cls_sigs.get(&key).is_some_and(|prev| prev != &sig) {
                remaining_dffs.push(dff_id);
                continue;
            }
            cls_sigs.insert(key, sig);
            alu_paired.insert(alu);
            clusters[p.cluster].members.push((
                dff_id,
                dx as i16,
                0,
                (2 * slice + 1) as i16 - ALU0_Z as i16,
            ));
        }

        // Pair every remaining DFF with its driving LUT at (dx=0, dy=0, dz=+1) so `F{i} -> XD{i}`
        // connects directly in silicon. Insert a pass-through LUT1 (`INIT="10"`) when
        // `DFF.D` is not driven by an unpaired LUT1..4.
        // A DFF fed by a wide-LUT leaf joins that leaf's cluster (`dz + 1`) when its
        // slice has a DFF and the CLS shares kind/CLK/CE/LSR; otherwise it falls back
        // to a pass-through LUT1 (as does a DFF fed by a mux `O`, which has no `XD` path).
        let mut paired_luts: FxHashSet<CellId> = FxHashSet::default();
        let mut wide_cls_sigs: FxHashMap<(usize, i16, i16), DffSig> = FxHashMap::default();
        for dff_id in remaining_dffs {
            let wide = port_net(&packed_nl, dff_id, "D")
                .and_then(|d| packed_nl.nets[d.0 as usize].driver.as_ref())
                .filter(|drv| packed_nl.interner.resolve(drv.port) == "F")
                .and_then(|drv| wide_pos.get(&drv.cell).map(|p| (drv.cell, *p)))
                .filter(|(lut, p)| !paired_luts.contains(lut) && p.canon_z / 2 < 6);
            if let Some((lut, p)) = wide {
                let sig = dff_sig(&packed_nl, &packed_nl.cells[dff_id.0 as usize]);
                let key = (p.cluster, p.dx, p.canon_z / 4);
                if wide_cls_sigs.get(&key).is_none_or(|prev| prev == &sig) {
                    wide_cls_sigs.insert(key, sig);
                    paired_luts.insert(lut);
                    clusters[p.cluster]
                        .members
                        .push((dff_id, p.dx, 0, p.dz + 1));
                    continue;
                }
            }
            let (dff_name, d_net) = {
                let dff = &packed_nl.cells[dff_id.0 as usize];
                let d_net = port_net(&packed_nl, dff_id, "D").ok_or_else(|| {
                    PackError::Failed(format!("DFF `{}` missing net on port `D`", dff.hier_name))
                })?;
                (dff.hier_name.clone(), d_net)
            };

            let direct_lut = packed_nl.nets[d_net.0 as usize]
                .driver
                .as_ref()
                .and_then(|drv| {
                    let drv_cell = &packed_nl.cells[drv.cell.0 as usize];
                    let dk = packed_nl.interner.resolve(drv_cell.kind);
                    let dp = packed_nl.interner.resolve(drv.port);
                    if is_gowin_lut(dk)
                        && dp == "F"
                        && !paired_luts.contains(&drv.cell)
                        && !wide_pos.contains_key(&drv.cell)
                    {
                        Some(drv.cell)
                    } else {
                        None
                    }
                });

            let root_lut = if let Some(lut_id) = direct_lut {
                paired_luts.insert(lut_id);
                lut_id
            } else if self.cst.ff_d_from_sel {
                // Leave DFF unpaired so the router uses the tile-local `SEL{i} -> XD{i}` bypass.
                continue;
            } else {
                // Insert pass-through LUT4 on the fastest input pin (`F = I3`, INIT = 0xFF00)
                // instead of `I0` (`a_f` is ~400 ps slower than `d_f`).
                let pass_lut = packed_nl.add_cell(format!("{dff_name}$pass_lut"), "LUT4");
                packed_nl.cells[pass_lut.0 as usize]
                    .params
                    .insert("INIT".into(), "1111111100000000".into());
                let pass_net = packed_nl.add_net(format!("{dff_name}$pass_d"));
                rewire_port(&mut packed_nl, dff_id, "D", PortDir::Input, pass_net)?;
                packed_nl
                    .connect(pass_lut, "I3", PortDir::Input, d_net)
                    .map_err(|e| PackError::Failed(e.to_string()))?;
                packed_nl
                    .connect(pass_lut, "F", PortDir::Output, pass_net)
                    .map_err(|e| PackError::Failed(e.to_string()))?;

                paired_luts.insert(pass_lut);
                pass_lut
            };

            clusters.push(RelativeCluster {
                root: root_lut,
                members: vec![(dff_id, 0, 0, 1)],
                require_root_z: None,
            });
        }

        for cst_port in self.cst.port_to_pin.keys() {
            if !matched_cst.contains(cst_port) {
                return Err(PackError::Failed(format!(
                    "CST IO_LOC references unknown port `{cst_port}`"
                )));
            }
        }
        for cst_port in self.cst.port_attrs.keys() {
            if !matched_cst.contains(cst_port) {
                return Err(PackError::Failed(format!(
                    "CST IO_PORT references unknown port `{cst_port}`"
                )));
            }
        }

        // Auto-BUFG promotion stays opt-in (`--auto-bufg` / `promote_global_clocks`)
        // because Gowin clock-capable IOBs already drive global clock spines directly
        // and forcing a quadrant BUFG can detour clock routing.
        let mut pd = PackedDesign::from_netlist(packed_nl);
        pd.fixed_bels = fixed_bels;
        pd.clusters = clusters;
        Ok(pd)
    }
}

/// Opt-in automatic insertion of `BUFG` cells on high-fanout clock nets
/// (`>= 4` clock-pin users) when spare `BUFG` BELs exist on the device, skipping
/// nets already driven by or feeding a `BUFG` (matching `nextpnr-himbaechel`).
pub fn promote_global_clocks(device: &dyn GowinDb, nl: &mut Netlist) -> Result<usize, PackError> {
    const MIN_CLOCK_FANOUT: usize = 4;
    let total_bufg_bels = (0..device.num_bels())
        .filter(|&i| device.bel_kind(BelId(i as u32)) == Some("BUFG"))
        .count();
    let existing_bufgs = nl
        .cells
        .iter()
        .filter(|c| nl.interner.resolve(c.kind) == "BUFG")
        .count();
    let mut spare_bufgs = total_bufg_bels.saturating_sub(existing_bufgs);
    if spare_bufgs == 0 {
        return Ok(0);
    }

    let arch = GowinArch::default();
    let mut candidates: Vec<(usize, NetId)> = Vec::new();
    for net in &nl.nets {
        let Some(drv) = &net.driver else {
            continue;
        };
        let drv_kind = nl.interner.resolve(nl.cells[drv.cell.0 as usize].kind);
        if matches!(drv_kind, "BUFG" | "GSR" | "VCC" | "GND") {
            continue;
        }
        // Never double-buffer a net that already feeds an explicit `BUFG`.
        if net
            .users
            .iter()
            .any(|u| nl.interner.resolve(nl.cells[u.cell.0 as usize].kind) == "BUFG")
        {
            continue;
        }
        let clk_users = net
            .users
            .iter()
            .filter(|u| {
                let uk = nl.interner.resolve(nl.cells[u.cell.0 as usize].kind);
                let up = nl.interner.resolve(u.port);
                arch.is_clock_port(uk, up)
            })
            .count();
        if clk_users >= MIN_CLOCK_FANOUT {
            candidates.push((clk_users, net.id));
        }
    }
    candidates.sort_by_key(|&(cnt, nid)| (std::cmp::Reverse(cnt), nid));

    let mut promoted = 0usize;
    for (idx, (_, clk_net)) in candidates.into_iter().enumerate() {
        if spare_bufgs == 0 {
            break;
        }
        let orig_name = nl.nets[clk_net.0 as usize].hier_name.clone();
        let bufg_name = format!("$PACKER_BUFG_{idx}_{orig_name}");
        let gclk_name = format!("{bufg_name}_O");
        let bufg_cell = nl.add_cell(bufg_name, "BUFG");
        let gclk_net = nl.add_net(gclk_name);
        nl.nets[gclk_net.0 as usize].is_clock = true;
        nl.connect(bufg_cell, "I", PortDir::Input, clk_net)
            .map_err(|e| PackError::Failed(e.to_string()))?;
        nl.connect(bufg_cell, "O", PortDir::Output, gclk_net)
            .map_err(|e| PackError::Failed(e.to_string()))?;

        // Rewire all clock-pin users of `clk_net` onto `gclk_net`.
        let clk_pins: Vec<(CellId, String)> = nl.nets[clk_net.0 as usize]
            .users
            .iter()
            .filter_map(|u| {
                let uk = nl.interner.resolve(nl.cells[u.cell.0 as usize].kind);
                let up = nl.interner.resolve(u.port);
                arch.is_clock_port(uk, up).then(|| (u.cell, up.to_owned()))
            })
            .collect();
        for (cid, pname) in clk_pins {
            rewire_port(nl, cid, &pname, PortDir::Input, gclk_net)?;
        }
        spare_bufgs -= 1;
        promoted += 1;
    }
    Ok(promoted)
}
