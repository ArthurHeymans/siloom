//! Automatic global clock/reset/CE promotion to `SB_GB` buffers.

use crate::device::Ice40Device;
use rustc_hash::FxHashSet;
use siloom_ir::{CellId, NetId, Netlist, PortDir, Signal};
use siloom_pack::PackError;
use siloom_physdb::{BelId, DeviceView};
use std::collections::BTreeMap;

/// Automatically promote high-fanout clock, reset, and clock-enable nets onto
/// dedicated iCE40 `SB_GB` global buffers (`glb_netwk_0..7`), mirroring
/// `nextpnr-ice40`'s `promote_globals`.
///
/// Respects iCE40's hardware parity constraints:
/// - `CLK`/`RCLK`/`WCLK` can use any `glb_netwk_0..7`.
/// - `SR` (`lutff_global/s_r`) can only use even `glb_netwk_{0,2,4,6}`.
/// - `CEN` (`lutff_global/cen`) can only use odd `glb_netwk_{1,3,5,7}`.
///
/// Only the matching global control sinks are rewired onto `$glb`; any regular
/// fabric/LUT sinks remain on the original net.
pub(super) fn promote_ice40_globals(
    out: &mut Netlist,
    device: &Ice40Device,
    fixed_bels: &mut BTreeMap<CellId, BelId>,
    reserved_globals: &mut FxHashSet<u8>,
) -> Result<(), PackError> {
    #[derive(Clone, Copy, PartialEq, Eq)]
    enum PromoKind {
        Clk,
        Sr,
        Cen,
    }

    let total_gb_bels = device.gb_bel_by_net.iter().filter(|b| b.is_some()).count();
    if total_gb_bels == 0 {
        return Ok(());
    }
    let existing_gbs = out.cells_of_kind("SB_GB").count();
    let used_gbs = existing_gbs.max(reserved_globals.len());
    let budget = total_gb_bels.saturating_sub(used_gbs).min(4);
    if budget == 0 {
        return Ok(());
    }

    // Score candidate nets: clocks (tier 0) first, then high-fanout SR/CEN (tier 1).
    let mut candidates: Vec<(u8, usize, PromoKind, NetId)> = Vec::new();
    for net in &out.nets {
        let Some(drv) = &net.driver else {
            continue;
        };
        let drv_kind = out.cell_kind(drv.cell);
        if drv_kind == "SB_GB" {
            continue;
        }
        let mut clk_sinks = 0usize;
        let mut sr_sinks = 0usize;
        let mut ce_sinks = 0usize;
        for u in &net.users {
            match out.interner.resolve(u.port) {
                "CLK" | "RCLK" | "WCLK" => clk_sinks += 1,
                "SR" => sr_sinks += 1,
                "CEN" => ce_sinks += 1,
                _ => {}
            }
        }
        if clk_sinks >= 4 {
            candidates.push((0, clk_sinks, PromoKind::Clk, net.id));
        } else if sr_sinks >= 16 && sr_sinks >= ce_sinks {
            candidates.push((1, sr_sinks, PromoKind::Sr, net.id));
        } else if ce_sinks >= 16 {
            candidates.push((1, ce_sinks, PromoKind::Cen, net.id));
        }
    }
    if candidates.is_empty() {
        return Ok(());
    }
    candidates.sort_by(|a, b| {
        a.0.cmp(&b.0)
            .then_with(|| b.1.cmp(&a.1))
            .then_with(|| a.3.0.cmp(&b.3.0))
    });

    let mut promoted = 0usize;
    for &(_, _, pkind, orig_net) in &candidates {
        if promoted >= budget {
            break;
        }
        let allowed_glbs: &[u8] = match pkind {
            PromoKind::Clk => &[0, 1, 2, 3, 4, 5, 6, 7],
            PromoKind::Sr => &[0, 2, 4, 6],
            PromoKind::Cen => &[1, 3, 5, 7],
        };
        // If `orig_net` is driven by a bare `SB_IO` sitting on a dedicated
        // `.gbufpin` pad, prefer its hardwired global buffer (`FOR_PAD_IN=1`)
        // when no non-global fabric sinks remain on `orig_net`.
        let drv_info = out.nets[orig_net].driver.as_ref().map(|d| {
            (
                d.cell,
                out.cell_kind(d.cell) == "SB_IO",
                out.interner.resolve(d.port) == "D_IN_0",
            )
        });
        let pad_gbuf = drv_info.and_then(|(drv_cid, is_io, is_din0)| {
            if !is_io || !is_din0 {
                return None;
            }
            let &io_bel = fixed_bels.get(&drv_cid)?;
            let coord = device.bel_coord(io_bel)?;
            let z = u8::try_from(device.bel_z(io_bel)?).ok()?;
            let &g = device.gbufpin.get(&(coord.x, coord.y, z))?;
            if !allowed_glbs.contains(&g) || reserved_globals.contains(&g) {
                return None;
            }
            let gb_bel = device.gb_bel_by_net[g as usize]?;
            Some((drv_cid, g, gb_bel))
        });

        let is_target_port = |pname: &str| match pkind {
            PromoKind::Clk => matches!(pname, "CLK" | "RCLK" | "WCLK"),
            PromoKind::Sr => pname == "SR",
            PromoKind::Cen => pname == "CEN",
        };

        let orig_name = out.nets[orig_net].hier_name.clone();
        let all_users = std::mem::take(&mut out.nets[orig_net].users);
        let mut kept_users = Vec::new();
        let mut moved_users = Vec::new();
        for u in all_users {
            if is_target_port(out.interner.resolve(u.port)) {
                moved_users.push(u);
            } else {
                kept_users.push(u);
            }
        }
        if moved_users.is_empty() {
            out.nets[orig_net].users = kept_users;
            continue;
        }
        out.nets[orig_net].users = kept_users;

        let use_pad_in = out.nets[orig_net].users.is_empty() && pad_gbuf.is_some();
        let (glb, gb_bel) = if use_pad_in {
            let (_, g, bel) = pad_gbuf.unwrap();
            (g, bel)
        } else {
            let Some(found) = allowed_glbs.iter().copied().find_map(|g| {
                if reserved_globals.contains(&g) {
                    return None;
                }
                device.gb_bel_by_net[g as usize].map(|bel| (g, bel))
            }) else {
                out.nets[orig_net].users.extend(moved_users);
                continue;
            };
            found
        };

        let glb_net = out.add_net(format!("{orig_name}$glb"));
        out.nets[glb_net].is_clock = true;

        for u in &moved_users {
            let cell = &mut out.cells[u.cell];
            for p in &mut cell.ports {
                if p.dir == PortDir::Input && p.port == u.port && p.signal == Signal::Net(orig_net)
                {
                    p.signal = Signal::Net(glb_net);
                }
            }
        }
        out.nets[glb_net].users = moved_users;

        let gb_cid = out.add_cell(format!("$auto_gb_{}", orig_net.0), "SB_GB");
        if use_pad_in {
            let (drv_cid, _, _) = pad_gbuf.unwrap();
            out.cells[drv_cid]
                .ports
                .retain(|p| p.signal != Signal::Net(orig_net));
            out.cells[drv_cid]
                .params
                .insert("FORCE_IE".into(), "1".into());
            out.nets[orig_net].driver = None;
            out.cells[gb_cid]
                .params
                .insert("FOR_PAD_IN".into(), "1".into());
            out.connect(gb_cid, "PACKAGE_PIN", PortDir::Output, orig_net)?;
        } else {
            out.connect(
                gb_cid,
                "USER_SIGNAL_TO_GLOBAL_BUFFER",
                PortDir::Input,
                orig_net,
            )?;
        }
        out.connect(gb_cid, "GLOBAL_BUFFER_OUTPUT", PortDir::Output, glb_net)?;
        fixed_bels.insert(gb_cid, gb_bel);
        reserved_globals.insert(glb);
        promoted += 1;
    }

    Ok(())
}
