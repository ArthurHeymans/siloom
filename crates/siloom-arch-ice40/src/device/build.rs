//! Build BELs, package maps, and final [`Ice40Device`] from [`ParsedChipdb`].

use super::chipdb_parse::ParsedChipdb;
use super::wire_class::{extra_cell_bel_kind, format_part_name, is_config_bit_target};
use super::{ExtraCellMeta, Ice40Bel, Ice40Device, Ice40Error, TileKind};
use crate::timing::Ice40SpeedGrade;
use rustc_hash::FxHashMap;
use siloom_physdb::{BelId, DeviceMeta, TileCoord, WireId};
use std::collections::BTreeMap;

pub(super) fn build_device(
    parsed: ParsedChipdb,
    package: &str,
    speed_override: Option<Ice40SpeedGrade>,
) -> Result<Ice40Device, Ice40Error> {
    let ParsedChipdb {
        device_code,
        width,
        height,
        tiles,
        tile_bits,
        packages,
        ieren,
        gbufin,
        gbufpin,
        colbuf,
        extra_bits,
        raw_extra_cells,
        wire_coords,
        wire_downhill,
        pips,
        named_tile_wires,
        tile_ram_wires,
        glb_wires,
    } = parsed;
    if !packages.contains_key(package) {
        return Err(Ice40Error::UnknownPackage(package.to_owned()));
    }

    let mut bels: Vec<Ice40Bel> = Vec::new();
    let mut io_bel_at: FxHashMap<(u16, u16, u8), BelId> = FxHashMap::default();
    let mut gb_bel_by_net: [Option<BelId>; 8] = [None; 8];
    let mut gb_net_by_bel: FxHashMap<BelId, u8> = FxHashMap::default();
    let mut ram_write_in_ramb: FxHashMap<BelId, bool> = FxHashMap::default();
    let mut extra_cell_meta: FxHashMap<BelId, ExtraCellMeta> = FxHashMap::default();

    // 1. Tile-resident BELs: ICESTORM_LC, SB_IO, ICESTORM_RAM.
    for y in 0..height {
        for x in 0..width {
            let kind = tiles[y as usize * width as usize + x as usize];
            let coord = TileCoord { x, y };
            match kind {
                TileKind::Logic => {
                    for z in 0..8u8 {
                        let mut pins = BTreeMap::new();
                        for (p_logical, w_suffix) in [
                            ("I0", format!("lutff_{z}/in_0")),
                            ("I1", format!("lutff_{z}/in_1")),
                            ("I2", format!("lutff_{z}/in_2")),
                            ("I3", format!("lutff_{z}/in_3")),
                            ("O", format!("lutff_{z}/out")),
                            ("LO", format!("lutff_{z}/lout")),
                            ("COUT", format!("lutff_{z}/cout")),
                            ("CLK", "lutff_global/clk".to_owned()),
                            ("CEN", "lutff_global/cen".to_owned()),
                            ("SR", "lutff_global/s_r".to_owned()),
                        ] {
                            if let Some(&w) = named_tile_wires.get(&(x, y, w_suffix)) {
                                pins.insert(p_logical.to_owned(), w);
                            }
                        }
                        let id = BelId(bels.len() as u32);
                        bels.push(Ice40Bel {
                            id,
                            kind: "ICESTORM_LC".into(),
                            coord,
                            z,
                            pins,
                        });
                    }
                }
                TileKind::Io => {
                    for z in 0..2u8 {
                        let mut pins = BTreeMap::new();
                        for (p_logical, w_suffix) in [
                            ("D_IN_0", format!("io_{z}/D_IN_0")),
                            ("D_IN_1", format!("io_{z}/D_IN_1")),
                            ("D_OUT_0", format!("io_{z}/D_OUT_0")),
                            ("D_OUT_1", format!("io_{z}/D_OUT_1")),
                            ("OUTPUT_ENABLE", format!("io_{z}/OUT_ENB")),
                            ("CLOCK_ENABLE", "io_global/cen".to_owned()),
                            ("INPUT_CLK", "io_global/inclk".to_owned()),
                            ("OUTPUT_CLK", "io_global/outclk".to_owned()),
                            ("LATCH_INPUT_VALUE", "io_global/latch".to_owned()),
                        ] {
                            if let Some(&w) = named_tile_wires.get(&(x, y, w_suffix)) {
                                pins.insert(p_logical.to_owned(), w);
                            }
                        }
                        let id = BelId(bels.len() as u32);
                        bels.push(Ice40Bel {
                            id,
                            kind: "SB_IO".into(),
                            coord,
                            z,
                            pins,
                        });
                        io_bel_at.insert((x, y, z), id);
                    }
                }
                TileKind::RamB
                    if y + 1 < height
                        && tiles[(y as usize + 1) * width as usize + x as usize]
                            == TileKind::RamT =>
                {
                    let mut pins = BTreeMap::new();
                    let mut write_in_ramb = false;
                    if let Some(bot_wires) = tile_ram_wires.get(&(x, y)) {
                        for (pname, wid) in bot_wires {
                            if matches!(pname.as_str(), "WE" | "WCLK") {
                                write_in_ramb = true;
                            }
                            pins.insert(pname.clone(), *wid);
                        }
                    }
                    if let Some(top_wires) = tile_ram_wires.get(&(x, y + 1)) {
                        for (pname, wid) in top_wires {
                            pins.insert(pname.clone(), *wid);
                        }
                    }
                    let id = BelId(bels.len() as u32);
                    bels.push(Ice40Bel {
                        id,
                        kind: "ICESTORM_RAM".into(),
                        coord,
                        z: 0,
                        pins,
                    });
                    ram_write_in_ramb.insert(id, write_in_ramb);
                }
                _ => {}
            }
        }
    }

    // 2. Global buffer BELs (`SB_GB`) from `.gbufin` (deterministic order by glb index).
    let mut gbufin_sorted: Vec<(u8, u16, u16)> =
        gbufin.iter().map(|(&(x, y), &g)| (g, x, y)).collect();
    gbufin_sorted.sort();
    for (glb, x, y) in gbufin_sorted {
        let mut pins = BTreeMap::new();
        if let Some(&w) = named_tile_wires.get(&(x, y, "fabout".to_owned())) {
            pins.insert("USER_SIGNAL_TO_GLOBAL_BUFFER".to_owned(), w);
        }
        if let Some(w) = glb_wires[glb as usize] {
            pins.insert("GLOBAL_BUFFER_OUTPUT".to_owned(), w);
            pins.insert("PACKAGE_PIN".to_owned(), w);
        }
        let id = BelId(bels.len() as u32);
        bels.push(Ice40Bel {
            id,
            kind: "SB_GB".into(),
            coord: TileCoord { x, y },
            z: 2,
            pins,
        });
        gb_bel_by_net[glb as usize] = Some(id);
        gb_net_by_bel.insert(id, glb);
    }

    // 3. Hard IP BELs from `.extra_cell` (`ICESTORM_PLL`, `SB_SPRAM256KA`, `SB_MAC16`, `SB_HFOSC`, ...).
    for ec in raw_extra_cells {
        if ec.locked_packages.iter().any(|p| p == package) {
            continue;
        }
        let bel_kind = extra_cell_bel_kind(&ec.cell_type);
        let mut pins = BTreeMap::new();
        let mut meta = ExtraCellMeta {
            config_bits: BTreeMap::new(),
            pllout_a: ec.pllout_a,
            pllout_b: ec.pllout_b,
        };

        for (name, ex, ey, target) in ec.entries {
            if let Some(&w) = named_tile_wires.get(&(ex, ey, target.clone())) {
                pins.insert(name, w);
            } else if is_config_bit_target(&target) {
                meta.config_bits.insert(name, (ex, ey, target));
            }
        }

        if bel_kind == "ICESTORM_PLL" {
            if let Some((ax, ay, az)) = ec.pllout_a {
                if let Some(&w) = named_tile_wires.get(&(ax, ay, format!("io_{az}/D_IN_0"))) {
                    pins.insert("PLLOUT_A".to_owned(), w);
                    pins.insert("PACKAGEPIN".to_owned(), w);
                }
                if let Some(&g) = gbufpin.get(&(ax, ay, az))
                    && let Some(gw) = glb_wires[g as usize]
                {
                    pins.insert("PLLOUT_A_GLOBAL".to_owned(), gw);
                }
            }
            if let Some((bx, by, bz)) = ec.pllout_b {
                if let Some(&w) = named_tile_wires.get(&(bx, by, format!("io_{bz}/D_IN_0"))) {
                    pins.insert("PLLOUT_B".to_owned(), w);
                }
                if let Some(&g) = gbufpin.get(&(bx, by, bz))
                    && let Some(gw) = glb_wires[g as usize]
                {
                    pins.insert("PLLOUT_B_GLOBAL".to_owned(), gw);
                }
            }
        }

        let id = BelId(bels.len() as u32);
        bels.push(Ice40Bel {
            id,
            kind: bel_kind,
            coord: TileCoord { x: ec.x, y: ec.y },
            z: ec.z,
            pins,
        });
        extra_cell_meta.insert(id, meta);
    }

    let glb_wire_to_net: FxHashMap<WireId, u8> = glb_wires
        .iter()
        .enumerate()
        .filter_map(|(g, w)| w.map(|wid| (wid, g as u8)))
        .collect();
    let resolved_speed =
        speed_override.unwrap_or_else(|| Ice40SpeedGrade::from_device_code(&device_code));
    let speed_grade_str = match resolved_speed {
        Ice40SpeedGrade::Hx => "hx",
        Ice40SpeedGrade::Lp => "lp",
        Ice40SpeedGrade::Up5k => "up5k",
    };

    Ok(Ice40Device {
        meta: DeviceMeta {
            family: "ice40".into(),
            part: format_part_name(&device_code),
            package: package.to_owned(),
            speed_grade: speed_grade_str.into(),
            source_version: "icestorm-chipdb".into(),
            width,
            height,
        },
        device_code,
        tiles,
        tile_bits,
        bels,
        io_bel_at,
        gb_bel_by_net,
        gb_net_by_bel,
        glb_wire_to_net,
        ram_write_in_ramb,
        extra_cell_meta,
        packages,
        ieren,
        gbufin,
        gbufpin,
        colbuf,
        extra_bits,
        wire_coords,
        wire_downhill,
        pips,
    })
}
