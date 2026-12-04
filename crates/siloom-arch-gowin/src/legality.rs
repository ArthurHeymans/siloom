//! Unified Gowin tile legality checks (CLS shared-control, ALU/LUT slice
//! compatibility, dedicated carry continuity, and DSP sub-slot overlap/width/control).
//!
//! Both whole-design [`check_gowin_cls_legality`] / [`check_gowin_slice_legality`] /
//! [`check_gowin_dsp_legality`] and incremental [`check_gowin_move_legality`] share
//! the same per-tile validation core so they can never drift apart.

use crate::pack::net_driven_by;
use crate::{ALU0_Z, DSP_BASE_Z};
use siloom_ir::{Cell, CellId, NetId, Netlist, PortDir, Signal};
use siloom_physdb::{BelId, DeviceView, PackedDesign, TileBelIndex};
use std::collections::BTreeMap;

pub(crate) type DffSig = (String, Option<NetId>, Option<NetId>, Option<NetId>);

pub(crate) fn dff_sig(nl: &Netlist, cell: &Cell) -> DffSig {
    let net_of = |names: &[&str]| -> Option<NetId> {
        cell.ports.iter().find_map(|p| {
            if p.dir == PortDir::Input && names.contains(&nl.interner.resolve(p.port)) {
                match p.signal {
                    Signal::Net(n) => Some(n),
                    _ => None,
                }
            } else {
                None
            }
        })
    };
    (
        nl.interner.resolve(cell.kind).to_owned(),
        net_of(&["CLK"]),
        net_of(&["CE"]),
        net_of(&["SET", "RESET", "PRESET", "CLEAR"]),
    )
}

#[derive(Debug, Default, Clone, Copy)]
struct SliceOcc {
    lut: Option<CellId>,
    ff: Option<CellId>,
    alu: Option<CellId>,
}

/// 8-bit sub-slot mask for DSP BEL overlap checks within a DSP tile
/// (2 macros x 4 `MULT9X9` slots = 8 bits).
pub(crate) fn dsp_subblock_mask(kind: &str, z: u16) -> u8 {
    if z < DSP_BASE_Z {
        return 0;
    }
    let rel = z - DSP_BASE_Z;
    let mac = rel / 32;
    let local = rel % 32;
    if mac >= 2 {
        return 0;
    }
    match kind {
        "MULT9X9" => {
            let pair = local / 4;
            let sub = local % 4;
            if pair < 2 && (sub == 1 || sub == 2) {
                1u8 << (mac * 4 + pair * 2 + (sub - 1))
            } else {
                0
            }
        }
        "MULT18X18" => {
            let idx = local / 4;
            if idx < 2 && local.is_multiple_of(4) {
                0b11u8 << (mac * 4 + idx * 2)
            } else {
                0
            }
        }
        "MULTALU18X18" if local == 8 => 0b1111u8 << (mac * 4),
        _ => 0,
    }
}

/// True if a Gowin DSP cell has at least one pipeline/input/output register enabled.
pub(crate) fn is_registered_dsp(cell: &Cell) -> bool {
    [
        "AREG", "BREG", "CREG", "DREG", "PIPE_REG", "OUT_REG", "PREG",
    ]
    .iter()
    .any(|k| {
        cell.params
            .get(*k)
            .and_then(|v| siloom_ir::param::parse_int(v))
            .unwrap_or(0)
            != 0
    })
}

fn check_single_tile(
    db: &dyn DeviceView,
    nl: &Netlist,
    x: u16,
    y: u16,
    occupants: impl Iterator<Item = (CellId, BelId)>,
) -> Result<(), String> {
    let mut slices = [SliceOcc::default(); 8];
    let mut cls_dffs: [Option<CellId>; 4] = [None; 4];
    let mut ram16_cell: Option<CellId> = None;
    let mut has_cfu_cell = false;
    let mut mux_sel_mask: u8 = 0;
    let mut dsp_mask: u8 = 0;
    let mut dsp_macro_kind: [Option<&'static str>; 2] = [None; 2];
    let mut pair9_sig: [Option<[Option<NetId>; 7]>; 4] = [None; 4];

    for (cid, bid) in occupants {
        let (Some(kind), Some(z)) = (db.bel_kind(bid), db.bel_z(bid)) else {
            continue;
        };
        let dm = dsp_subblock_mask(kind, z);
        if dm != 0 {
            if (dsp_mask & dm) != 0 {
                return Err(format!(
                    "overlapping DSP primitive `{}` ({kind}) on tile X{x}Y{y}",
                    nl.cells[cid].hier_name
                ));
            }
            dsp_mask |= dm;
            let mac = ((z - DSP_BASE_Z) / 32) as usize;
            let width_cls = if kind == "MULT9X9" { "9" } else { "18" };
            if let Some(prev) = dsp_macro_kind[mac]
                && prev != width_cls
            {
                return Err(format!(
                    "cannot mix 9-bit and 18-bit DSP primitives in macro {mac} on tile X{x}Y{y}"
                ));
            }
            dsp_macro_kind[mac] = Some(width_cls);
            if kind == "MULT9X9" {
                let local = (z - DSP_BASE_Z) % 32;
                let pair = mac * 2 + (local / 4) as usize;
                let sig = [
                    nl.port_net(cid, "CLK0"),
                    nl.port_net(cid, "CE0"),
                    nl.port_net(cid, "RESET0"),
                    nl.port_net(cid, "ASIGN"),
                    nl.port_net(cid, "BSIGN"),
                    nl.port_net(cid, "ASEL"),
                    nl.port_net(cid, "BSEL"),
                ];
                if let Some(prev) = pair9_sig[pair]
                    && prev != sig
                {
                    return Err(format!(
                        "paired MULT9X9 `{}` on tile X{x}Y{y} has incompatible CLK/CE/RESET/SIGN/SEL nets",
                        nl.cells[cid].hier_name
                    ));
                }
                pair9_sig[pair] = Some(sig);
            }
            continue;
        }
        match kind {
            "RAM16SDP4" => {
                if let Some(prev) = ram16_cell {
                    return Err(format!(
                        "multiple RAM16SDP4 cells (`{}` and `{}`) on tile X{x}Y{y}",
                        nl.cells[prev].hier_name, nl.cells[cid].hier_name
                    ));
                }
                ram16_cell = Some(cid);
            }
            "LUT4" => {
                has_cfu_cell = true;
                let si = (z / 2) as usize;
                if si < 8 {
                    slices[si].lut = Some(cid);
                }
            }
            "DFF" => {
                has_cfu_cell = true;
                let si = (z / 2) as usize;
                if si < 8 {
                    slices[si].ff = Some(cid);
                }
                // On GW5A-25A/138C, DFF6/DFF7 share the CLK2/CE2/LSR2 control wires with DFF4/DFF5.
                let cls_idx = ((z / 2) / 2).min(2) as usize;
                if cls_idx < 4 {
                    if let Some(prev_cid) = cls_dffs[cls_idx] {
                        if dff_sig(nl, &nl.cells[prev_cid]) != dff_sig(nl, &nl.cells[cid]) {
                            return Err(format!(
                                "incompatible DFFs in Gowin CLS X{x}Y{y}/CLS{cls_idx}"
                            ));
                        }
                    } else {
                        cls_dffs[cls_idx] = Some(cid);
                    }
                }
            }
            "ALU" if z >= ALU0_Z => {
                has_cfu_cell = true;
                let si = (z - ALU0_Z) as usize;
                if si < 8 {
                    slices[si].alu = Some(cid);
                }
            }
            "MUX2_LUT5" | "MUX2_LUT6" | "MUX2_LUT7" | "MUX2_LUT8" => {
                has_cfu_cell = true;
                let sel_bit = match z {
                    16 => Some(0),
                    18 => Some(1),
                    20 => Some(2),
                    22 => Some(3),
                    24 => Some(4),
                    26 => Some(5),
                    28 => Some(6),
                    29 => Some(7),
                    _ => None,
                };
                if let Some(bit) = sel_bit {
                    mux_sel_mask |= 1 << bit;
                }
            }
            _ => {}
        }
    }

    if let Some(rc) = ram16_cell
        && has_cfu_cell
    {
        return Err(format!(
            "RAM16SDP4 `{}` cannot share logic tile X{x}Y{y} with LUT/DFF/ALU/MUX cells",
            nl.cells[rc].hier_name
        ));
    }

    let name = |c: CellId| nl.cells[c].hier_name.as_str();
    let mut odd_standalone_dffs = 0u8;
    for i in 0..8 {
        let occ = slices[i];
        if let (Some(alu), Some(lut)) = (occ.alu, occ.lut) {
            return Err(format!(
                "ALU `{}` and LUT `{}` share Gowin slice X{x}Y{y}/{i}",
                name(alu),
                name(lut)
            ));
        }
        if let Some(alu) = occ.alu {
            let adj = slices[i ^ 1];
            if let Some(lut) = adj.lut {
                return Err(format!(
                    "LUT `{}` in ALU-mode CLS X{x}Y{y}/{} (ALU `{}`)",
                    name(lut),
                    i ^ 1,
                    name(alu)
                ));
            }
            if adj.ff.is_some() && adj.alu.is_none() {
                return Err(format!(
                    "DFF without ALU in ALU-mode CLS X{x}Y{y}/{} (ALU `{}`)",
                    i ^ 1,
                    name(alu)
                ));
            }
        }
        if let Some(ff) = occ.ff {
            let d = nl.port_net(ff, "D");
            let (src, src_port) = match (occ.alu, occ.lut) {
                (Some(alu), _) => (alu, "SUM"),
                (None, Some(lut)) => (lut, "F"),
                (None, None) => {
                    // Standalone DFF routes `D` through `SEL{i} -> XD{i}`.
                    // Reject `SEL{i}` collision with a wide-LUT mux on the same tile,
                    // and cap per-parity standalone DFFs at 2 so the shared `SEL`
                    // routing muxes (8 non-VCC wires per parity) remain routable.
                    if (mux_sel_mask & (1 << i)) != 0 {
                        return Err(format!(
                            "standalone DFF `{}` at X{x}Y{y}/DFF{i} conflicts with MUX2_LUT* on SEL{i}",
                            name(ff)
                        ));
                    }
                    if i % 2 == 0 {
                        // Even `SEL0/2/4/6` share `X05..X08` with `CE0..2`/`LSR0..2`;
                        // restrict standalone `SEL->XD` DFFs to odd slices (`SEL1/3/5/7`)
                        // which use `X01..X04` and never contend with `CE`/`LSR`.
                        return Err(format!(
                            "even standalone SEL->XD DFF `{}` on tile X{x}Y{y}/DFF{i} contends with CE/LSR",
                            name(ff)
                        ));
                    } else {
                        odd_standalone_dffs += 1;
                        if odd_standalone_dffs > 4 {
                            return Err(format!(
                                "too many odd standalone SEL->XD DFFs on tile X{x}Y{y}"
                            ));
                        }
                    }
                    continue;
                }
            };
            if d.is_none() || d != nl.port_net(src, src_port) {
                return Err(format!(
                    "DFF `{}` at X{x}Y{y}/DFF{i} is not fed by `{}`.{src_port}",
                    name(ff),
                    name(src)
                ));
            }
        }
    }
    Ok(())
}

/// Check dedicated ALU carry continuity for one ALU cell (`cid` at `bid`).
fn check_alu_carry(
    db: &dyn DeviceView,
    nl: &Netlist,
    cid: CellId,
    bid: BelId,
    bel_of: impl Fn(CellId) -> Option<BelId>,
) -> Result<(), String> {
    if db.bel_kind(bid) != Some("ALU") {
        return Ok(());
    }
    if let Some(cin) = nl.port_net(cid, "CIN")
        && let Some(drv) = net_driven_by(nl, cin, "ALU", "COUT")
        && let Some(drv_bel) = bel_of(drv)
    {
        let w_cin = db.bel_pin_wire(bid, "CIN");
        if w_cin.is_none() || w_cin != db.bel_pin_wire(drv_bel, "COUT") {
            return Err(format!(
                "ALU `{}` CIN is not on the dedicated carry wire of `{}`.COUT",
                nl.cells[cid].hier_name, nl.cells[drv].hier_name
            ));
        }
    }
    if let Some(cout) = nl.port_net(cid, "COUT") {
        for u in &nl.nets[cout].users {
            if nl.cell_kind(u.cell) == "ALU"
                && nl.interner.resolve(u.port) == "CIN"
                && let Some(u_bel) = bel_of(u.cell)
            {
                let w_cout = db.bel_pin_wire(bid, "COUT");
                if w_cout.is_none() || w_cout != db.bel_pin_wire(u_bel, "CIN") {
                    return Err("ALU COUT is not on the dedicated carry wire".into());
                }
            }
        }
    }
    Ok(())
}

/// Check whole-design Gowin placement legality (CLS, slice, ALU carry, DSP).
pub fn check_gowin_placement_legality(
    db: &dyn DeviceView,
    nl: &Netlist,
    cell_to_bel: &BTreeMap<CellId, BelId>,
) -> Result<(), String> {
    let mut by_tile: BTreeMap<(u16, u16), Vec<(CellId, BelId)>> = BTreeMap::new();
    for (&cid, &bid) in cell_to_bel {
        let coord = db
            .bel_coord(bid)
            .ok_or_else(|| format!("unknown BEL {:?}", bid))?;
        by_tile
            .entry((coord.x, coord.y))
            .or_default()
            .push((cid, bid));
        check_alu_carry(db, nl, cid, bid, |c| cell_to_bel.get(&c).copied())?;
    }
    for ((x, y), occ) in by_tile {
        check_single_tile(db, nl, x, y, occ.into_iter())?;
    }
    Ok(())
}

/// Check Gowin CLS shared-control legality (kept as a public entrypoint).
pub fn check_gowin_cls_legality(
    db: &dyn DeviceView,
    nl: &Netlist,
    cell_to_bel: &BTreeMap<CellId, BelId>,
) -> Result<(), String> {
    check_gowin_placement_legality(db, nl, cell_to_bel)
}

/// Check Gowin slice legality (kept as a public entrypoint).
pub fn check_gowin_slice_legality(
    db: &dyn DeviceView,
    nl: &Netlist,
    cell_to_bel: &BTreeMap<CellId, BelId>,
) -> Result<(), String> {
    check_gowin_placement_legality(db, nl, cell_to_bel)
}

/// Check Gowin DSP legality (kept as a public entrypoint).
pub fn check_gowin_dsp_legality(
    db: &dyn DeviceView,
    nl: &Netlist,
    cell_to_bel: &BTreeMap<CellId, BelId>,
) -> Result<(), String> {
    check_gowin_placement_legality(db, nl, cell_to_bel)
}

/// O(1) incremental per-tile move legality check using the same unified core.
pub(crate) fn check_gowin_move_legality(
    db: &dyn DeviceView,
    packed: &PackedDesign,
    cell_to_bel: &[Option<BelId>],
    bel_to_cell: &[Option<CellId>],
    tile_bels: &TileBelIndex,
    moved: &[CellId],
) -> Result<(), String> {
    let nl = &packed.netlist;
    let mut touched: Vec<(u16, u16)> = Vec::with_capacity(moved.len().min(8));
    for &cid in moved {
        if let Some(bid) = cell_to_bel[cid.0 as usize] {
            if let Some(coord) = db.bel_coord(bid) {
                let t = (coord.x, coord.y);
                if !touched.contains(&t) {
                    touched.push(t);
                }
            }
            check_alu_carry(db, nl, cid, bid, |c| cell_to_bel[c.0 as usize])?;
        }
    }
    for (x, y) in touched {
        let occupants = tile_bels
            .tile_bels(x, y)
            .iter()
            .filter_map(|&bid| bel_to_cell[bid.0 as usize].map(|cid| (cid, bid)));
        check_single_tile(db, nl, x, y, occupants)?;
    }
    Ok(())
}
