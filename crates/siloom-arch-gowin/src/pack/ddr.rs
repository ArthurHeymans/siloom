//! Gowin DDR3 PHY (`DLL`, `DQS`, `OSER8*`, `IDES8*`), `rPLL`/`OSC*`, differential IO, and `INS_LOC` packing.

use super::{ConstNets, iob_net_class, rewire_port, strip_port_brackets};
use crate::arch::{GowinArch, is_gowin_dff, is_gowin_lut};
use crate::device::{GowinDb, GowinFamily};
use rustc_hash::{FxHashMap, FxHashSet};
use siloom_ir::{CellId, NetId, Netlist, PortDir, Signal};
use siloom_pack::PackError;
use siloom_physdb::{Arch, BelId};
use std::collections::BTreeMap;

/// Pack a PLL cell: strip bus brackets and disconnect an unused constant `CLKFB`
/// when `CLKFB_SEL` is `"internal"`.
pub(super) fn pack_pll_cell(
    nl: &mut Netlist,
    consts: &ConstNets,
    cell: CellId,
) -> Result<(), PackError> {
    strip_port_brackets(nl, cell);
    let internal_fb = nl.cells[cell]
        .params
        .get("CLKFB_SEL")
        .is_none_or(|v| v.eq_ignore_ascii_case("internal"));
    if internal_fb
        && let Some(fb_net) = nl.port_net(cell, "CLKFB")
        && (consts.is_gnd(Some(fb_net)) || consts.is_vcc(Some(fb_net)))
    {
        nl.disconnect_port(cell, "CLKFB");
    }
    Ok(())
}

/// Disconnect an IO buffer port that IOLOGIC drives or reads over a dedicated
/// path, keeping the `NET_<port>` class `gowin_pack` reads (nextpnr runs
/// `make_iob_nets` before `disconnectPort`).
fn disconnect_iob_port(nl: &mut Netlist, iob: CellId, port: &str) {
    if let Some(sig) = nl.port_signal(iob, port) {
        let class = iob_net_class(nl, sig);
        nl.cells[iob]
            .params
            .insert(format!("NET_{port}"), class.into());
        nl.disconnect_port(iob, port);
    }
}

fn lut_pin_index(kind: &str, port: &str) -> Option<usize> {
    let arity: usize = match kind {
        "LUT1" => 1,
        "LUT2" => 2,
        "LUT3" => 3,
        "LUT4" => 4,
        _ => return None,
    };
    let idx: usize = port.strip_prefix('I')?.parse().ok()?;
    (idx < arity).then_some(idx)
}

fn lut_is_identity_of(kind: &str, init: &str, pin_idx: usize) -> bool {
    let arity: usize = match kind {
        "LUT1" => 1,
        "LUT2" => 2,
        "LUT3" => 3,
        "LUT4" => 4,
        _ => return false,
    };
    let n = 1usize << arity;
    let bytes = init.as_bytes();
    if bytes.len() != n || !bytes.iter().all(|&b| b == b'0' || b == b'1') {
        return false;
    }
    (0..n).all(|row| {
        let bit = bytes[n - 1 - row] == b'1';
        let expected = ((row >> pin_idx) & 1) != 0;
        bit == expected
    })
}

/// Pack a Gowin `DLL` cell: strip bus brackets (`STEP[0]` -> `STEP0`), validate
/// `CODESCAL` and `DLL_CLKSEL`, and reject GW5A until Arora V DDR DLL support is implemented.
pub(super) fn pack_dll_cell(
    nl: &mut Netlist,
    cell: CellId,
    device: &dyn GowinDb,
) -> Result<(), PackError> {
    let cell_name = nl.cells[cell].hier_name.clone();
    if device.family() == GowinFamily::Gw5a {
        return Err(PackError::Failed(format!(
            "DLL `{cell_name}` is not yet supported on GW5A family `{}`",
            device.family_code()
        )));
    }
    strip_port_brackets(nl, cell);
    let c = &nl.cells[cell];
    if let Some(cs) = c.params.get("CODESCAL") {
        let cs = cs.trim();
        if !matches!(
            cs,
            "000" | "001" | "010" | "011" | "100" | "101" | "110" | "111"
        ) {
            return Err(PackError::Failed(format!(
                "DLL `{cell_name}` has unsupported CODESCAL=`{cs}`"
            )));
        }
    }
    if let Some(clksel) = c.attrs.get("DLL_CLKSEL")
        && clksel != "SYSCLK"
    {
        return Err(PackError::Failed(format!(
            "DLL `{cell_name}` has unsupported DLL_CLKSEL=`{clksel}` (only `SYSCLK` is modeled)"
        )));
    }
    Ok(())
}

/// Lock each `DLL` cell that drives `DQS.DLLSTEP` to the matching corner/quadrant `DLL` BEL.
pub(super) fn lock_dll_for_dqs_lanes(
    nl: &Netlist,
    device: &dyn GowinDb,
    dll_to_dqs_coords: &FxHashMap<CellId, Vec<siloom_physdb::TileCoord>>,
    fixed_bels: &mut BTreeMap<CellId, BelId>,
) -> Result<(), PackError> {
    let dll_bels: Vec<(BelId, siloom_physdb::TileCoord)> = (0..device.num_bels())
        .map(|i| BelId(i as u32))
        .filter(|&b| device.bel_kind(b) == Some("DLL"))
        .filter_map(|b| Some((b, device.bel_coord(b)?)))
        .collect();
    if dll_bels.is_empty() {
        return Ok(());
    }
    let bottom_y = dll_bels.iter().map(|&(_, c)| c.y).max().unwrap_or(0);
    let bottom_right_dll = dll_bels
        .iter()
        .copied()
        .filter(|&(_, c)| c.y == bottom_y && bottom_y > 0)
        .max_by_key(|&(b, c)| (c.x, b.0))
        .map(|(b, _)| b);

    for (&dll_cid, dqs_coords) in dll_to_dqs_coords {
        if dqs_coords.is_empty() {
            continue;
        }
        // All DQS lanes driven by a single DLL must lie on the same chip edge
        // (same row `y` or same column `x`); reject perpendicular edges (e.g. left + top)
        // even when they share a nearest corner.
        let first = dqs_coords[0];
        let same_row = dqs_coords.iter().all(|c| c.y == first.y);
        let same_col = dqs_coords.iter().all(|c| c.x == first.x);
        if !(same_row || same_col) {
            return Err(PackError::Failed(format!(
                "DLL `{}` drives DQS lanes on different chip edges / different DLL corners (first at ({},{}))",
                nl.cells[dll_cid].hier_name, first.x, first.y
            )));
        }
        // Compute the legal DLL candidate set for each DQS lane and intersect them.
        // - Every DQS lane requires a corner DLL on the SAME chip edge (same `y` or same `x`).
        // - On GW2A-18C's verified bottom edge (`y == bottom_y > 0`), the bottom-right corner
        //   DLL (`R55C56`) legally drives both halves via the left-half DLLSTEP bridge, so a
        //   bottom-edge lane accepts both its nearest bottom-edge corner and `bottom_right_dll`.
        // - Other edges (top/left/right) only allow the single nearest corner on that same edge
        //   until cross-half bridges on those edges are verified against vendor bitstreams.
        let mut common: Option<Vec<BelId>> = None;
        let mut unanimous_nearest: Option<BelId> = None;
        let mut split_nearest = false;
        for &dc in dqs_coords {
            let same_edge_dlls: Vec<(BelId, siloom_physdb::TileCoord)> = dll_bels
                .iter()
                .copied()
                .filter(|&(_, c)| c.y == dc.y || c.x == dc.x)
                .collect();
            let Some(&(nearest, _)) = same_edge_dlls.iter().min_by_key(|&&(b, c)| {
                let dist = c.x.abs_diff(dc.x) as u32 + c.y.abs_diff(dc.y) as u32;
                (dist, c.y, c.x, b.0)
            }) else {
                return Err(PackError::Failed(format!(
                    "DLL `{}` drives DQS lane at ({},{}) with no corner DLL on the same edge",
                    nl.cells[dll_cid].hier_name, dc.x, dc.y
                )));
            };
            match unanimous_nearest {
                None => unanimous_nearest = Some(nearest),
                Some(prev) if prev != nearest => split_nearest = true,
                _ => {}
            }
            let mut lane_candidates = vec![nearest];
            if dc.y == bottom_y
                && bottom_y > 0
                && let Some(br) = bottom_right_dll
                && !lane_candidates.contains(&br)
            {
                lane_candidates.push(br);
            }
            common = Some(match common {
                None => lane_candidates,
                Some(prev) => prev
                    .into_iter()
                    .filter(|b| lane_candidates.contains(b))
                    .collect(),
            });
        }
        let candidates = common.unwrap_or_default();
        if candidates.is_empty() {
            return Err(PackError::Failed(format!(
                "DLL `{}` drives DQS lanes belonging to different DLL corners/edges with no common legal DLL",
                nl.cells[dll_cid].hier_name
            )));
        }

        if let Some(&existing) = fixed_bels.get(&dll_cid) {
            if !candidates.contains(&existing) {
                return Err(PackError::Failed(format!(
                    "DLL `{}` locked to {:?}, which is not a legal DLL corner for its DQS lanes",
                    nl.cells[dll_cid].hier_name,
                    device.bel_coord(existing)
                )));
            }
        } else {
            // Prefer unanimous nearest corner when all lanes agree, otherwise prefer
            // bottom-right (`R55C56`); fall back to any other legal unoccupied candidate.
            let preferred = if !split_nearest {
                unanimous_nearest
            } else {
                bottom_right_dll
            };
            let ordered: Vec<BelId> = preferred
                .into_iter()
                .filter(|b| candidates.contains(b))
                .chain(candidates.iter().copied().filter(|&b| Some(b) != preferred))
                .collect();
            let Some(target_bel) = ordered
                .into_iter()
                .find(|b| !fixed_bels.values().any(|used| used == b))
            else {
                return Err(PackError::Failed(format!(
                    "DLL `{}` has no unoccupied legal corner BEL",
                    nl.cells[dll_cid].hier_name
                )));
            };
            fixed_bels.insert(dll_cid, target_bel);
        }
    }
    Ok(())
}

/// Phase 1 of Gowin `DQS` packing: strip bus brackets, verify `DQSIN` comes from
/// a legal strobe pad (`DQS*`, not `DQ*`), lock to the exact byte-lane `DQS` BEL
/// from chipdb metadata (no nearest-free fallback), validate `DLLSTEP[0..7]`
/// connections against `DLL.STEP[0..7]`, and buffer constant-0 control pins.
///
/// Dedicated DQS-to-IOLOGIC nets (`DQSW0`, `DQSW270`, `DQSR90`, `WPOINT*`,
/// `RPOINT*`) are intentionally NOT detached until Phase 2 after every
/// `OSER8_MEM`/`IDES8_MEM` consumer has been validated against `dqs_cell_group`.
pub(super) struct DiffNCompanion {
    pub(super) hier_name: String,
    pub(super) kind: String,
    pub(super) bel_n: BelId,
    pub(super) diff_type: String,
    pub(super) attrs: BTreeMap<String, String>,
}

#[expect(
    clippy::too_many_arguments,
    reason = "existing signature; bundle into a struct if touched further"
)]
pub(super) fn pack_dqs_cell_place_and_validate(
    nl: &mut Netlist,
    consts: &ConstNets,
    cell: CellId,
    pad_bel: Option<BelId>,
    device: &dyn GowinDb,
    fixed_bels: &mut BTreeMap<CellId, BelId>,
    used_dqs_bels: &mut FxHashSet<BelId>,
    dll_to_dqs_coords: &mut FxHashMap<CellId, Vec<siloom_physdb::TileCoord>>,
) -> Result<(u32, NetId), PackError> {
    let cell_name = nl.cells[cell].hier_name.clone();
    if device.family() == GowinFamily::Gw5a {
        return Err(PackError::Failed(format!(
            "DQS `{cell_name}` is not yet supported on GW5A family `{}`",
            device.family_code()
        )));
    }
    if !device.has_dqs_metadata() {
        return Err(PackError::Failed(format!(
            "DQS `{cell_name}` cannot be placed: device `{}` has no DQS byte-lane metadata",
            device.family_code()
        )));
    }
    strip_port_brackets(nl, cell);

    // Validate DQS_MODE, RD_PNTR, and FIFO_MODE_SEL early (matching gowin_pack.py).
    let dqs_mode = nl.cells[cell]
        .params
        .get("DQS_MODE")
        .map_or("X1", String::as_str);
    if !dqs_mode.eq_ignore_ascii_case("X4") {
        return Err(PackError::Failed(format!(
            "DQS `{cell_name}` has unsupported DQS_MODE=`{dqs_mode}` (only `X4` is supported)"
        )));
    }
    if let Some(rd_pntr) = nl.cells[cell].params.get("RD_PNTR") {
        let s = rd_pntr.trim();
        let non_zero = if !s.is_empty() && s.bytes().all(|b| b == b'0' || b == b'1') {
            s.bytes().any(|b| b == b'1')
        } else {
            s.parse::<u32>().is_ok_and(|v| v != 0)
        };
        if non_zero {
            return Err(PackError::Failed(format!(
                "DQS `{cell_name}` has unsupported non-zero RD_PNTR=`{s}`"
            )));
        }
    }
    if let Some(fifo_sel) = nl.cells[cell].params.get("FIFO_MODE_SEL") {
        let s = fifo_sel.trim();
        let non_zero = if !s.is_empty() && s.bytes().all(|b| b == b'0' || b == b'1') {
            s.bytes().any(|b| b == b'1')
        } else {
            s.parse::<u32>().is_ok_and(|v| v != 0)
        };
        if non_zero {
            return Err(PackError::Failed(format!(
                "DQS `{cell_name}` has unsupported non-zero FIFO_MODE_SEL=`{s}`"
            )));
        }
    }
    let Some(dqs_fclk) = nl.port_net(cell, "FCLK") else {
        return Err(PackError::Failed(format!(
            "DQS `{cell_name}`.FCLK must be connected to a fast clock net"
        )));
    };
    if consts.is_const(Some(dqs_fclk)) {
        return Err(PackError::Failed(format!(
            "DQS `{cell_name}`.FCLK cannot be tied to a constant"
        )));
    }

    // Resolve the exact strobe IOB pad feeding DQSIN.
    let resolved_pad_bel = pad_bel.or_else(|| {
        nl.port_net(cell, "DQSIN").and_then(|nid| {
            nl.nets[nid].driver.as_ref().and_then(|d| {
                let dk = nl.cell_kind(d.cell);
                let dp = nl.interner.resolve(d.port);
                (matches!(dk, "IBUF" | "IOBUF") && dp == "O")
                    .then(|| fixed_bels.get(&d.cell).copied())
                    .flatten()
            })
        })
    });
    let Some(strobe_bel) = resolved_pad_bel else {
        return Err(PackError::Failed(format!(
            "DQS `{cell_name}` DQSIN must be driven by a constrained IBUF/IOBUF strobe pad"
        )));
    };
    let Some((group_id, is_strobe)) = device.dqs_pad_info(strobe_bel) else {
        return Err(PackError::Failed(format!(
            "DQS `{cell_name}` DQSIN pad `{}` at {:?} is not in any DQS byte lane",
            device.bel_name(strobe_bel),
            device.bel_coord(strobe_bel)
        )));
    };
    if !is_strobe {
        return Err(PackError::Failed(format!(
            "DQS `{cell_name}` DQSIN pad `{}` at {:?} is a DQ{group_id} data pad, not a DQS{group_id} strobe pad",
            device.bel_name(strobe_bel),
            device.bel_coord(strobe_bel)
        )));
    }
    let Some(target_coord) = device.dqs_group_tile(group_id) else {
        return Err(PackError::Failed(format!(
            "DQS `{cell_name}` byte lane DQS{group_id} has no DQS BEL tile on `{}`",
            device.family_code()
        )));
    };
    let Some(chosen) = (0..device.num_bels())
        .map(|i| BelId(i as u32))
        .find(|&b| device.bel_kind(b) == Some("DQS") && device.bel_coord(b) == Some(target_coord))
    else {
        return Err(PackError::Failed(format!(
            "DQS `{cell_name}` expected DQS BEL at {:?} for lane DQS{group_id}, but none exists",
            target_coord
        )));
    };
    if let Some(&existing) = fixed_bels.get(&cell) {
        if existing != chosen {
            return Err(PackError::Failed(format!(
                "DQS `{cell_name}` locked to {:?}, which contradicts strobe lane DQS{group_id} BEL {:?}",
                device.bel_coord(existing),
                target_coord
            )));
        }
    } else if !used_dqs_bels.insert(chosen) {
        return Err(PackError::Failed(format!(
            "duplicate DQS `{cell_name}` targeting byte lane DQS{group_id} at {:?}",
            target_coord
        )));
    } else {
        fixed_bels.insert(cell, chosen);
    }

    // Validate all 8 DLLSTEP[0..7] connections against a single DLL.STEP[0..7] before detaching.
    let mut step_dll_cell: Option<CellId> = None;
    for bit in 0..8usize {
        let pname = format!("DLLSTEP{bit}");
        let Some(nid) = nl.port_net(cell, &pname) else {
            return Err(PackError::Failed(format!(
                "DQS `{cell_name}`.{pname} must be connected to DLL.STEP{bit}"
            )));
        };
        if consts.is_const(Some(nid)) {
            return Err(PackError::Failed(format!(
                "DQS `{cell_name}`.{pname} cannot be tied to a constant (must be driven by DLL.STEP{bit})"
            )));
        }
        let Some(drv) = nl.nets[nid].driver.as_ref() else {
            return Err(PackError::Failed(format!(
                "DQS `{cell_name}`.{pname} has no driver"
            )));
        };
        let dk = nl.cell_kind(drv.cell);
        let dp = nl.interner.resolve(drv.port);
        let expected = format!("STEP{bit}");
        if dk != "DLL" || dp != expected {
            return Err(PackError::Failed(format!(
                "DQS `{cell_name}`.{pname} must be driven by DLL.{expected}, got {dk}.{dp}"
            )));
        }
        if let Some(prev_dll) = step_dll_cell {
            if prev_dll != drv.cell {
                return Err(PackError::Failed(format!(
                    "DQS `{cell_name}`.{pname} is driven by a different DLL (`{}`) than DLLSTEP0 (`{}`)",
                    nl.cells[drv.cell].hier_name, nl.cells[prev_dll].hier_name
                )));
            }
        } else {
            step_dll_cell = Some(drv.cell);
        }
        let entry = dll_to_dqs_coords.entry(drv.cell).or_default();
        if !entry.contains(&target_coord) {
            entry.push(target_coord);
        }
    }

    // `CLK2`/`LSR2`/`CE1`/`CE2`/`LSR0` have no direct PIP from `VSS`, so if any of
    // `WSTEP4..7` or `RESET` is tied to `$PACKER_GND`, route it through a fabric `LUT1`
    // when the target device has LUT4 BELs.
    let has_lut4 = (0..device.num_bels()).any(|i| device.bel_kind(BelId(i as u32)) == Some("LUT4"));
    let gnd_ctrl_ports: Vec<String> = if has_lut4 {
        ["WSTEP4", "WSTEP5", "WSTEP6", "WSTEP7", "RESET"]
            .into_iter()
            .filter(|&p| consts.is_gnd(nl.port_net(cell, p)))
            .map(str::to_owned)
            .collect()
    } else {
        Vec::new()
    };
    if !gnd_ctrl_ports.is_empty()
        && let Some(gnd_net) = consts.gnd
    {
        let lut_name = format!("{cell_name}$gnd_ctrl");
        let lut_out = nl.add_net(format!("{lut_name}$f"));
        let lut = nl.add_cell(lut_name, "LUT1");
        nl.cells[lut].params.insert("INIT".into(), "00".into());
        nl.connect(lut, "I0", PortDir::Input, gnd_net)?;
        nl.connect(lut, "F", PortDir::Output, lut_out)?;
        for pname in &gnd_ctrl_ports {
            rewire_port(nl, cell, pname, PortDir::Input, lut_out)?;
        }
    }
    Ok((group_id, dqs_fclk))
}

/// Phase 2 of Gowin `DQS` packing: disconnect validated dedicated non-fabric DQS pins.
pub(super) fn disconnect_dqs_dedicated_ports(nl: &mut Netlist, cell: CellId) {
    for p in [
        "DQSIN", "FCLK", "DQSR90", "DQSW0", "DQSW270", "DLLSTEP0", "DLLSTEP1", "DLLSTEP2",
        "DLLSTEP3", "DLLSTEP4", "DLLSTEP5", "DLLSTEP6", "DLLSTEP7", "WPOINT0", "WPOINT1",
        "WPOINT2", "RPOINT0", "RPOINT1", "RPOINT2",
    ] {
        nl.disconnect_port(cell, p);
    }
}

/// Pack a Gowin IOLOGIC cell (`OSER8`, `IDES8`, `OSER8_MEM`, `IDES8_MEM`):
/// - Validate exact `Q0 -> IOB.I`, optional `Q1 -> IOB.OEN` (preserving polarity and
///   rejecting independent fabric `OEN` or mismatched inverters), and `IOB.O -> D`.
/// - Require exact co-located `IOLOGIC{A,B}{O,I}` BEL on the parent `IOB` tile.
/// - For 8-bit modes, require slot A (`IOBA`) and reserve the companion B-slot
///   (`IOLOGICBO`/`IOLOGICBI`) with an `IOLOGIC_DUMMY` cell (rejecting non-diff `IOBB`).
/// - For `_MEM` modes, validate every `DQS` clock/pointer input comes from the `DQS`
///   serving this pad's exact byte lane.
/// - Remap `IDES8`/`IDES8_MEM` logical `Q0..Q7` to physical BEL pins `Q2..Q9`
///   (`Q8..Q15` on GW5A).
pub(super) fn pack_iologic_cell(
    nl: &mut Netlist,
    consts: &mut ConstNets,
    cell: CellId,
    device: &dyn GowinDb,
    fixed_bels: &mut BTreeMap<CellId, BelId>,
    dqs_cell_info: &FxHashMap<CellId, (u32, NetId)>,
    absorbed_luts: &mut FxHashSet<CellId>,
) -> Result<(), PackError> {
    strip_port_brackets(nl, cell);
    let cell_name = nl.cells[cell].hier_name.clone();
    let kind = nl.cell_kind(cell).to_owned();
    let is_out = matches!(kind.as_str(), "OSER8" | "OSER8_MEM");
    let is_mem = matches!(kind.as_str(), "OSER8_MEM" | "IDES8_MEM");
    if device.family() == GowinFamily::Gw5a {
        return Err(PackError::Failed(format!(
            "{kind} `{cell_name}` is not yet supported on GW5A family `{}`",
            device.family_code()
        )));
    }
    let Some(iol_fclk) = nl.port_net(cell, "FCLK") else {
        return Err(PackError::Failed(format!(
            "{kind} `{cell_name}`.FCLK must be connected to a fast clock net"
        )));
    };
    if consts.is_const(Some(iol_fclk)) {
        return Err(PackError::Failed(format!(
            "{kind} `{cell_name}`.FCLK cannot be tied to a constant"
        )));
    }
    {
        let params = &mut nl.cells[cell].params;
        match kind.as_str() {
            "OSER8" => {
                params
                    .entry("OUTMODE".into())
                    .or_insert_with(|| "ODDRX4".into());
            }
            "OSER8_MEM" => {
                params
                    .entry("OUTMODE".into())
                    .or_insert_with(|| "MODDRX4".into());
            }
            "IDES8" => {
                params
                    .entry("INMODE".into())
                    .or_insert_with(|| "IDDRX4".into());
            }
            "IDES8_MEM" => {
                params
                    .entry("INMODE".into())
                    .or_insert_with(|| "MIDDRX4".into());
            }
            _ => {}
        }
    }

    // 1. Strictly match parent IOB cell via Q0 -> IOB.I (OSER8*) or IOB.O -> D (IDES8*).
    let iob_cid = if is_out {
        let Some(q0_net) = nl.port_net(cell, "Q0") else {
            return Err(PackError::Failed(format!(
                "{kind} `{cell_name}`.Q0 must drive an OBUF/IOBUF/TBUF.I pin"
            )));
        };
        let users = &nl.nets[q0_net].users;
        if users.len() != 1 {
            return Err(PackError::Failed(format!(
                "{kind} `{cell_name}`.Q0 must have exact fanout 1 to IOB.I (found {} users)",
                users.len()
            )));
        }
        let u = &users[0];
        let uk = nl.cell_kind(u.cell);
        let up = nl.interner.resolve(u.port);
        if !matches!(uk, "OBUF" | "IOBUF" | "TBUF") || up != "I" {
            return Err(PackError::Failed(format!(
                "{kind} `{cell_name}`.Q0 must drive OBUF/IOBUF/TBUF.I, got {uk}.{up}"
            )));
        }
        u.cell
    } else {
        let Some(d_net) = nl.port_net(cell, "D") else {
            return Err(PackError::Failed(format!(
                "{kind} `{cell_name}`.D must be driven by an IBUF/IOBUF.O pin"
            )));
        };
        let Some(drv) = nl.nets[d_net].driver.as_ref() else {
            return Err(PackError::Failed(format!(
                "{kind} `{cell_name}`.D has no driver"
            )));
        };
        let dk = nl.cell_kind(drv.cell);
        let dp = nl.interner.resolve(drv.port);
        if !matches!(dk, "IBUF" | "IOBUF") || dp != "O" {
            return Err(PackError::Failed(format!(
                "{kind} `{cell_name}`.D must be driven by IBUF/IOBUF.O, got {dk}.{dp}"
            )));
        }
        drv.cell
    };

    let Some(&iob_bel) = fixed_bels.get(&iob_cid) else {
        return Err(PackError::Failed(format!(
            "{kind} `{cell_name}` parent IOB `{}` is not constrained to a package pin",
            nl.cells[iob_cid].hier_name
        )));
    };
    let Some(coord) = device.bel_coord(iob_bel) else {
        return Err(PackError::Failed(format!(
            "{kind} `{cell_name}` parent IOB BEL {iob_bel:?} has no tile coordinate"
        )));
    };

    // GW1N bottom-edge DDR outputs require dedicated BOTTOM_IO_PORT_A/B straps (D6=VCC, C6=VSS).
    if is_out && device.has_bottom_io_strap(coord) {
        return Err(PackError::Failed(format!(
            "{kind} `{cell_name}` on GW1N bottom-edge tile ({},{}) requires unmodeled BOTTOM_IO_PORT DDR straps",
            coord.x, coord.y
        )));
    }

    // 2. Require exact slot-A co-located IOLOGIC BEL and reserve companion B-slot.
    let iob_name = device.bel_name(iob_bel);
    if !iob_name.ends_with('A') {
        return Err(PackError::Failed(format!(
            "{kind} `{cell_name}` is an 8-bit IOLOGIC and must be placed on IOBA (got `{iob_name}` at ({},{}))",
            coord.x, coord.y
        )));
    }
    let primary_name = if is_out { "IOLOGICAO" } else { "IOLOGICAI" };
    let aux_name = if is_out { "IOLOGICBO" } else { "IOLOGICBI" };
    let Some(primary_bel) = (0..device.num_bels())
        .map(|i| BelId(i as u32))
        .find(|&b| device.bel_coord(b) == Some(coord) && device.bel_name(b) == primary_name)
    else {
        return Err(PackError::Failed(format!(
            "{kind} `{cell_name}` requires `{primary_name}` at ({},{}), which does not exist",
            coord.x, coord.y
        )));
    };
    let Some(aux_bel) = (0..device.num_bels())
        .map(|i| BelId(i as u32))
        .find(|&b| device.bel_coord(b) == Some(coord) && device.bel_name(b) == aux_name)
    else {
        return Err(PackError::Failed(format!(
            "{kind} `{cell_name}` requires companion `{aux_name}` at ({},{}), which does not exist",
            coord.x, coord.y
        )));
    };

    // Ensure companion IOBB does not conflict in the same I/O direction as the
    // `IOLOGIC_DUMMY` half: `OSER8*` (`IOLOGICBO`) only conflicts with an output-capable
    // non-diff `IOBB` (`OBUF`/`TBUF`/`IOBUF`), while `IDES8*` (`IOLOGICBI`) only
    // conflicts with an input-capable non-diff `IOBB` (`IBUF`/`IOBUF`).
    if let Some((&other_cid, _)) = fixed_bels.iter().find(|&(&cid, &b)| {
        cid != iob_cid && device.bel_coord(b) == Some(coord) && device.bel_name(b) == "IOBB"
    }) {
        let is_diff_n = nl.cells[other_cid]
            .params
            .get("DIFF")
            .is_some_and(|v| v == "N");
        let other_kind = nl.cell_kind(other_cid);
        let direction_conflict = if is_out {
            matches!(other_kind, "OBUF" | "TBUF" | "IOBUF")
        } else {
            matches!(other_kind, "IBUF" | "IOBUF")
        };
        if !is_diff_n && direction_conflict {
            return Err(PackError::Failed(format!(
                "{kind} `{cell_name}` at ({},{}) conflicts with non-differential IOBB cell `{}`",
                coord.x, coord.y, nl.cells[other_cid].hier_name
            )));
        }
    }
    if fixed_bels
        .iter()
        .any(|(&cid, &b)| cid != cell && b == primary_bel)
    {
        return Err(PackError::Failed(format!(
            "{kind} `{cell_name}` primary slot `{primary_name}` at ({},{}) is already occupied",
            coord.x, coord.y
        )));
    }
    if fixed_bels.values().any(|&b| b == aux_bel) {
        return Err(PackError::Failed(format!(
            "{kind} `{cell_name}` companion slot `{aux_name}` at ({},{}) is already occupied",
            coord.x, coord.y
        )));
    }
    fixed_bels.insert(cell, primary_bel);

    // If the opposite-direction IOLOGIC half (`IOLOGICAO` <-> `IOLOGICAI`) is already
    // placed on this tile, compare all connected input ports by their resolved physical
    // wire (`LSR0`, `CLK0`, `FCLKA`, etc.) — catching pin aliases such as `RESET` vs `SET`
    // or `CLEAR` on `LSR0` so the router never spins on an unresolvable wire short.
    let mate_name = if is_out { "IOLOGICAI" } else { "IOLOGICAO" };
    if let Some((&mate_cid, &mate_bel)) = fixed_bels.iter().find(|&(&cid, &b)| {
        cid != cell && device.bel_coord(b) == Some(coord) && device.bel_name(b) == mate_name
    }) {
        let cell_inputs: Vec<(String, siloom_physdb::WireId, NetId)> = nl.cells[cell]
            .ports
            .iter()
            .filter(|p| p.dir == PortDir::Input)
            .filter_map(|p| {
                let Signal::Net(nid) = p.signal else {
                    return None;
                };
                let pname = nl.interner.resolve(p.port).to_owned();
                let wire = device.bel_pin_wire(primary_bel, &pname)?;
                Some((pname, wire, nid))
            })
            .collect();
        let mate_inputs: Vec<(String, siloom_physdb::WireId, NetId)> = nl.cells[mate_cid]
            .ports
            .iter()
            .filter(|p| p.dir == PortDir::Input)
            .filter_map(|p| {
                let Signal::Net(nid) = p.signal else {
                    return None;
                };
                let pname = nl.interner.resolve(p.port).to_owned();
                let wire = device.bel_pin_wire(mate_bel, &pname)?;
                Some((pname, wire, nid))
            })
            .collect();
        for (p1, w1, n1) in &cell_inputs {
            for (p2, w2, n2) in &mate_inputs {
                if w1 == w2 && n1 != n2 {
                    return Err(PackError::Failed(format!(
                        "{kind} `{cell_name}`.{p1} and {} `{}`.{p2} on ({},{}) share physical wire {:?} but are driven by different nets (`{}` vs `{}`)",
                        nl.cell_kind(mate_cid),
                        nl.cells[mate_cid].hier_name,
                        coord.x,
                        coord.y,
                        w1,
                        nl.nets[*n1].hier_name,
                        nl.nets[*n2].hier_name
                    )));
                }
            }
        }
    }

    // Non-GW2A families (e.g. GW1N-9C) expose `DAADJ0`/`DAADJ1` on IOLOGIC BELs;
    // tie them to `$PACKER_GND` / `$PACKER_VCC` (matching nextpnr `pack_iologic.cc:23-34`).
    if device.bel_pin_wire(primary_bel, "DAADJ0").is_some() && nl.port_net(cell, "DAADJ0").is_none()
    {
        let gnd = consts.get_or_create(nl, false)?;
        nl.connect(cell, "DAADJ0", PortDir::Input, gnd)?;
    }
    if device.bel_pin_wire(primary_bel, "DAADJ1").is_some() && nl.port_net(cell, "DAADJ1").is_none()
    {
        let vcc = consts.get_or_create(nl, true)?;
        nl.connect(cell, "DAADJ1", PortDir::Input, vcc)?;
    }

    // Create companion IOLOGIC_DUMMY on IOLOGICBO/IOLOGICBI with PCLK, RESET, DDRENABLE, MAIN_CELL.
    let lsren = nl.cells[cell].params.get("LSREN").cloned();
    let gsren = nl.cells[cell].params.get("GSREN").cloned();
    let dummy_hier = format!("{cell_name}$aux");
    let dummy_id = nl.add_cell(dummy_hier, "IOLOGIC_DUMMY");
    {
        let mode_key = if is_out { "OUTMODE" } else { "INMODE" };
        let dummy = &mut nl.cells[dummy_id];
        dummy.params.insert(mode_key.into(), "DDRENABLE".into());
        dummy.attrs.insert("IOLOGIC_TYPE".into(), "DUMMY".into());
        dummy.attrs.insert("MAIN_CELL".into(), cell_name.clone());
        if let Some(v) = lsren {
            dummy.params.insert("LSREN".into(), v);
        }
        if let Some(v) = gsren {
            dummy.params.insert("GSREN".into(), v);
        }
    }
    for shared_pin in ["PCLK", "RESET"] {
        if let Some(nid) = nl.port_net(cell, shared_pin) {
            nl.connect(dummy_id, shared_pin, PortDir::Input, nid)?;
        }
    }
    fixed_bels.insert(dummy_id, aux_bel);

    // 3. Validate DQS byte-lane membership for _MEM primitives BEFORE detaching.
    if is_mem {
        let Some((pad_group, _)) = device.dqs_pad_info(iob_bel) else {
            return Err(PackError::Failed(format!(
                "{kind} `{cell_name}` pad `{iob_name}` at ({},{}) does not belong to any DQS byte lane",
                coord.x, coord.y
            )));
        };
        let check_dqs_pin = |nl: &Netlist,
                             pin: &str,
                             expected_dqs_ports: &[&str]|
         -> Result<(), PackError> {
            let Some(nid) = nl.port_net(cell, pin) else {
                return Err(PackError::Failed(format!(
                    "{kind} `{cell_name}`.{pin} must be connected to DQS.{expected_dqs_ports:?}"
                )));
            };
            let Some(drv) = nl.nets[nid].driver.as_ref() else {
                return Err(PackError::Failed(format!(
                    "{kind} `{cell_name}`.{pin} has no driver"
                )));
            };
            let dk = nl.cell_kind(drv.cell);
            let dp = nl.interner.resolve(drv.port);
            if dk != "DQS" || !expected_dqs_ports.contains(&dp) {
                return Err(PackError::Failed(format!(
                    "{kind} `{cell_name}`.{pin} must be driven by DQS.{expected_dqs_ports:?}, got {dk}.{dp}"
                )));
            }
            let Some(&(dqs_group, dqs_fclk)) = dqs_cell_info.get(&drv.cell) else {
                return Err(PackError::Failed(format!(
                    "{kind} `{cell_name}`.{pin} driver DQS `{}` has no assigned byte lane",
                    nl.cells[drv.cell].hier_name
                )));
            };
            if dqs_group != pad_group {
                return Err(PackError::Failed(format!(
                    "cross-lane DQS violation: {kind} `{cell_name}`.{pin} is on pad lane DQ{pad_group} but driven by DQS{dqs_group} (`{}`)",
                    nl.cells[drv.cell].hier_name
                )));
            }
            if dqs_fclk != iol_fclk {
                return Err(PackError::Failed(format!(
                    "{kind} `{cell_name}`.FCLK net `{}` does not match DQS `{}`.FCLK net `{}`",
                    nl.nets[iol_fclk].hier_name,
                    nl.cells[drv.cell].hier_name,
                    nl.nets[dqs_fclk].hier_name
                )));
            }
            Ok(())
        };
        if is_out {
            let tclk_src = nl.cells[cell]
                .params
                .get("TCLK_SOURCE")
                .map_or("DQSW0", String::as_str);
            let expected: &[&str] = match tclk_src {
                "DQSW270" => &["DQSW270"],
                "DQSW0" | "DQSW" => &["DQSW0", "DQSW"],
                other => {
                    return Err(PackError::Failed(format!(
                        "{kind} `{cell_name}` has unsupported TCLK_SOURCE=`{other}` (expected `DQSW0`, `DQSW`, or `DQSW270`)"
                    )));
                }
            };
            check_dqs_pin(nl, "TCLK", expected)?;
        } else {
            check_dqs_pin(nl, "ICLK", &["DQSR90"])?;
            for bit in 0..3usize {
                let wp = format!("WPOINT{bit}");
                let rp = format!("RPOINT{bit}");
                check_dqs_pin(nl, &format!("WADDR{bit}"), &[wp.as_str()])?;
                check_dqs_pin(nl, &format!("RADDR{bit}"), &[rp.as_str()])?;
            }
        }
    }

    // 4. Validate Q1 -> IOB.OEN polarity/fanout and detach ONLY validated dedicated edges.
    // nextpnr has no OSER8_MEM. Its Q1 stays connected when it drives the IOB's OEN,
    // as the driver of a net left without sinks: `gowin_pack`'s `get_OSER8_MEM_fuses`
    // sets `TRI_MUX=TMDDR` only when `connections["Q1"]` is non-empty. Plain OSER8
    // disconnects Q1 like nextpnr.
    if is_out {
        nl.disconnect_port(cell, "Q0");
        disconnect_iob_port(nl, iob_cid, "I");

        let q1_net = nl.port_net(cell, "Q1");
        let iob_oen_net = nl.port_net(iob_cid, "OEN");
        let q1_has_users = q1_net.is_some_and(|n| !nl.nets[n].users.is_empty());

        if let Some(q1_nid) = q1_net
            && q1_has_users
        {
            let users = nl.nets[q1_nid].users.clone();
            if users.len() != 1 {
                return Err(PackError::Failed(format!(
                    "{kind} `{cell_name}`.Q1 must have exact fanout 1 to its parent IOB.OEN (found {} users)",
                    users.len()
                )));
            }
            let u = &users[0];
            let up = nl.interner.resolve(u.port).to_owned();
            if u.cell == iob_cid && up == "OEN" {
                if !is_mem {
                    nl.disconnect_port(cell, "Q1");
                }
                disconnect_iob_port(nl, iob_cid, "OEN");
            } else {
                // Only allow an exact identity buffer LUT (`F == <pin>`), rejecting inverters
                // or non-identity logic so polarity inversions are never silently discarded.
                let uk = nl.cell_kind(u.cell).to_owned();
                let is_id_buf = lut_pin_index(&uk, &up).is_some_and(|pin_idx| {
                    nl.cells[u.cell]
                        .params
                        .get("INIT")
                        .is_some_and(|init| lut_is_identity_of(&uk, init, pin_idx))
                });
                let buf_f = is_id_buf.then(|| nl.port_net(u.cell, "F")).flatten();
                let drives_iob_oen = buf_f.is_some_and(|f_nid| {
                    let fu = &nl.nets[f_nid].users;
                    fu.len() == 1
                        && fu[0].cell == iob_cid
                        && nl.interner.resolve(fu[0].port) == "OEN"
                });
                if drives_iob_oen {
                    if fixed_bels.contains_key(&u.cell) {
                        return Err(PackError::Failed(format!(
                            "{kind} `{cell_name}`.Q1 OEN buffer LUT `{}` is locked by INS_LOC and cannot be absorbed",
                            nl.cells[u.cell].hier_name
                        )));
                    }
                    if !is_mem {
                        nl.disconnect_port(cell, "Q1");
                    }
                    nl.disconnect_port(u.cell, &up);
                    nl.disconnect_port(u.cell, "F");
                    disconnect_iob_port(nl, iob_cid, "OEN");
                    absorbed_luts.insert(u.cell);
                } else {
                    return Err(PackError::Failed(format!(
                        "{kind} `{cell_name}`.Q1 drives {uk}.{up} instead of parent IOB.OEN (polarity-inverting or unrelated OEN logic cannot be absorbed)"
                    )));
                }
            }
        } else {
            if q1_net.is_some() {
                nl.disconnect_port(cell, "Q1");
            }
            // Never silently detach an independent fabric OEN when Q1 is not driving it.
            let iob_kind = nl.cell_kind(iob_cid);
            if matches!(iob_kind, "IOBUF" | "TBUF") && iob_oen_net.is_some() {
                return Err(PackError::Failed(format!(
                    "{iob_kind} `{}` co-located with {kind} `{cell_name}` has an independent OEN net not driven by {kind}.Q1",
                    nl.cells[iob_cid].hier_name
                )));
            }
        }
        if is_mem {
            nl.disconnect_port(cell, "TCLK");
        }
    } else {
        nl.disconnect_port(cell, "D");
        if is_mem {
            for p in [
                "ICLK", "WADDR0", "WADDR1", "WADDR2", "RADDR0", "RADDR1", "RADDR2",
            ] {
                nl.disconnect_port(cell, p);
            }
        }
        // 5. Remap IDES8 / IDES8_MEM logical Q0..Q7 -> physical Q2..Q9 (Q8..Q15 on GW5A),
        // matching nextpnr `pack_iologic.cc:reconnect_ides_outs`.
        let offset: usize = if device.family() == GowinFamily::Gw5a {
            8
        } else {
            2
        };
        for bit in (0..8usize).rev() {
            let old_name = format!("Q{bit}");
            let new_name = format!("Q{}", bit + offset);
            let new_sym = nl.interner.intern(&new_name);
            let mut remapped_net = None;
            for p in &mut nl.cells[cell].ports {
                if nl.interner.resolve(p.port) == old_name {
                    p.port = new_sym;
                    if let Signal::Net(nid) = p.signal {
                        remapped_net = Some(nid);
                    }
                }
            }
            if let Some(nid) = remapped_net
                && let Some(drv) = nl.nets[nid].driver.as_mut()
                && drv.cell == cell
            {
                drv.port = new_sym;
            }
        }
    }
    Ok(())
}

/// Resolve a Gowin `INS_LOC` target site (e.g. `PLL_L[0]`, `PLL_R[0]`, `R55C11`) to a `BelId`.
pub(super) fn resolve_ins_loc_bel(
    device: &dyn GowinDb,
    cell_kind: &str,
    site: &str,
) -> Option<BelId> {
    let arch = GowinArch::default();
    if let Some(rest) = site.strip_prefix("PLL_L[")
        && let Some(idx_s) = rest.strip_suffix(']')
        && let Ok(idx) = idx_s.parse::<usize>()
    {
        if !matches!(cell_kind, "rPLL" | "PLLVR" | "PLLA") {
            return None;
        }
        let mid_x = device.meta().width / 2;
        let mut plls: Vec<(std::cmp::Reverse<u16>, u16, BelId)> = (0..device.num_bels())
            .map(|i| BelId(i as u32))
            .filter(|&b| {
                device
                    .bel_kind(b)
                    .is_some_and(|bk| arch.bel_accepts_cell(bk, cell_kind))
            })
            .filter_map(|b| {
                let c = device.bel_coord(b)?;
                (c.x < mid_x).then_some((std::cmp::Reverse(c.y), c.x, b))
            })
            .collect();
        plls.sort();
        return plls.get(idx).map(|&(_, _, b)| b);
    }
    if let Some(rest) = site.strip_prefix("PLL_R[")
        && let Some(idx_s) = rest.strip_suffix(']')
        && let Ok(idx) = idx_s.parse::<usize>()
    {
        if !matches!(cell_kind, "rPLL" | "PLLVR" | "PLLA") {
            return None;
        }
        let mid_x = device.meta().width / 2;
        let mut plls: Vec<(std::cmp::Reverse<u16>, u16, BelId)> = (0..device.num_bels())
            .map(|i| BelId(i as u32))
            .filter(|&b| {
                device
                    .bel_kind(b)
                    .is_some_and(|bk| arch.bel_accepts_cell(bk, cell_kind))
            })
            .filter_map(|b| {
                let c = device.bel_coord(b)?;
                (c.x >= mid_x).then_some((std::cmp::Reverse(c.y), c.x, b))
            })
            .collect();
        plls.sort();
        return plls.get(idx).map(|&(_, _, b)| b);
    }
    if let Some(rest) = site.strip_prefix('R')
        && let Some((r_s, c_rest)) = rest.split_once('C')
        && let Ok(r) = r_s.parse::<u16>()
        && r > 0
    {
        // Optional slice/BEL suffix `R<r>C<c>[<slice>][<A|B>]` (matches nextpnr `cst.cc`).
        if let Some((c_s, bracket_rest)) = c_rest.split_once('[') {
            let Ok(c) = c_s.parse::<u16>() else {
                return None;
            };
            if c == 0 {
                return None;
            }
            let (slice_s, ab_rest) = bracket_rest.split_once("][")?;
            let ab_s = ab_rest.strip_suffix(']')?;
            let slice: usize = slice_s.parse().ok()?;
            let ab: usize = match ab_s {
                "A" => 0,
                "B" => 1,
                _ => return None,
            };
            if slice >= 4 {
                return None;
            }
            let idx = slice * 2 + ab;
            let expected_name = if is_gowin_lut(cell_kind) {
                format!("LUT{idx}")
            } else if is_gowin_dff(cell_kind) {
                format!("DFF{idx}")
            } else if cell_kind == "ALU" {
                format!("ALU{idx}")
            } else {
                return None;
            };
            let target = siloom_physdb::TileCoord { x: c - 1, y: r - 1 };
            return (0..device.num_bels()).map(|i| BelId(i as u32)).find(|&b| {
                device.bel_coord(b) == Some(target) && device.bel_name(b) == expected_name
            });
        }
        if let Ok(c) = c_rest.parse::<u16>()
            && c > 0
        {
            let target = siloom_physdb::TileCoord { x: c - 1, y: r - 1 };
            let mut matches = (0..device.num_bels())
                .map(|i| BelId(i as u32))
                .filter(|&b| {
                    device.bel_coord(b) == Some(target)
                        && device
                            .bel_kind(b)
                            .is_some_and(|bk| arch.bel_accepts_cell(bk, cell_kind))
                });
            let first = matches.next()?;
            // Fail closed if bare `R<r>C<c>` is ambiguous across multiple BELs on the tile.
            if matches.next().is_some() {
                return None;
            }
            return Some(first);
        }
    }
    None
}

/// True if `io_type` is a Gowin true-LVDS differential standard (`TLVDS_*`),
/// rather than an emulated differential standard (`ELVDS_*`, e.g. `SSTL15D`, `LVCMOS*D`).
pub(super) fn is_true_lvds_io_type(io_type: &str) -> bool {
    matches!(
        io_type.trim().to_ascii_uppercase().as_str(),
        "LVDS25" | "LVDS" | "RSDS" | "RSDS25" | "MINILVDS" | "SUBLVDS" | "PPDS" | "MLVDS25"
    )
}

/// Pack a Gowin internal oscillator (`OSC`/`OSCZ`/`OSCH`/`OSCF`/`OSCW`/`OSCO`/`OSCA`):
/// normalize `FREQ_DIV` to a binary string and reject odd divisors (required by `gowin_pack`).
pub(super) fn pack_osc_cell(nl: &mut Netlist, cell: CellId) -> Result<(), PackError> {
    let cell_name = nl.cells[cell].hier_name.clone();
    let kind = nl.cell_kind(cell).to_owned();
    if let Some(raw) = nl.cells[cell].params.get("FREQ_DIV").cloned() {
        let val = siloom_ir::param::parse_int(&raw).ok_or_else(|| {
            PackError::Failed(format!(
                "{kind} `{cell_name}` has malformed FREQ_DIV `{raw}`"
            ))
        })?;
        if val == 0 || val % 2 != 0 {
            return Err(PackError::Failed(format!(
                "{kind} `{cell_name}` FREQ_DIV={val} must be a positive even integer"
            )));
        }
        // Rewrite anything that is not already a clean binary string.
        if raw.is_empty() || !raw.bytes().all(|b| matches!(b, b'0' | b'1')) {
            nl.cells[cell]
                .params
                .insert("FREQ_DIV".into(), format!("{val:032b}"));
        }
    }
    Ok(())
}
