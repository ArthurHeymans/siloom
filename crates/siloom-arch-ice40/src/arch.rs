//! Lattice iCE40 `Arch` legality, timing, and technology library definitions.

use rustc_hash::FxHashMap;
use siloom_ir::{CellId, NetId, Netlist, Signal};
use siloom_physdb::{Arch, BelId, DelayPair, DelayPs, DeviceView, PackedDesign, TileCoord};
use std::collections::BTreeMap;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct TileControlSet {
    clk: Option<NetId>,
    cen: Option<NetId>,
    sr: Option<NetId>,
    neg_clk: bool,
}

/// Technology library descriptor for Lattice iCE40 primitives (`SB_LUT4`,
/// `SB_DFF*`, `SB_CARRY`) so `siloom-synth` stays architecture-agnostic.
pub fn ice40_tech_library() -> siloom_synth::TechLibrary {
    let mut lib = siloom_synth::TechLibrary::generic();
    lib.luts.push(siloom_synth::LutSpec {
        kind: "SB_LUT4",
        arity: 4,
        output_port: "O",
        init_param: "LUT_INIT",
        family: "sb_lut4",
    });
    lib.flops.push(siloom_synth::FlopSchema {
        kind_prefix: "SB_DFF",
        suffixes: &["", "E", "R", "S", "SR", "SS", "ER", "ES", "ESR", "ESS"],
        allow_neg_prefix: true,
        clk_port: "C",
    });
    lib.comb_cells.push(siloom_synth::CombCellSpec {
        kind: "SB_CARRY",
        inputs: &["I0", "I1", "CI"],
        output: "CO",
        table: 0xe8,
    });
    lib
}

#[derive(Debug, Default)]
pub struct Ice40Arch;

impl Arch for Ice40Arch {
    fn name(&self) -> &str {
        "ice40"
    }
    fn is_timing_endpoint(&self, netlist: &Netlist, cell: &siloom_ir::Cell) -> bool {
        let kind = netlist.interner.resolve(cell.kind);
        kind == "SB_IO"
            || (kind == "ICESTORM_LC" && cell.params.get("DFF_ENABLE").is_some_and(|v| v == "1"))
    }
    fn is_io_endpoint(&self, netlist: &Netlist, cell: &siloom_ir::Cell) -> bool {
        netlist.interner.resolve(cell.kind) == "SB_IO"
    }
    fn is_clock_port(&self, _cell_kind: &str, port: &str) -> bool {
        matches!(port, "CLK" | "C")
    }
    fn clock_buffer_ports(&self, cell_kind: &str) -> Option<(&'static str, &'static str)> {
        match cell_kind {
            "SB_GB" => Some(("USER_SIGNAL_TO_GLOBAL_BUFFER", "GLOBAL_BUFFER_OUTPUT")),
            "SB_GB_IO" => Some(("PACKAGE_PIN", "GLOBAL_BUFFER_OUTPUT")),
            _ => None,
        }
    }
    fn cell_delay(&self, cell_kind: &str, _in_port: &str, _out_port: &str) -> DelayPair {
        match cell_kind {
            "ICESTORM_LC" => DelayPair {
                min: DelayPs(350),
                max: DelayPs(450),
            },
            "SB_IO" => DelayPair {
                min: DelayPs(800),
                max: DelayPs(1100),
            },
            _ => DelayPair::uniform(400),
        }
    }
    fn bel_accepts_cell(&self, bel_kind: &str, cell_kind: &str) -> bool {
        bel_kind == cell_kind
    }

    fn check_placement_legality(
        &self,
        db: &dyn DeviceView,
        packed: &PackedDesign,
        cell_to_bel: &BTreeMap<CellId, BelId>,
    ) -> Result<(), String> {
        let netlist = &packed.netlist;
        let mut tile_ctrl: FxHashMap<TileCoord, TileControlSet> = FxHashMap::default();

        for (&cid, &bid) in cell_to_bel {
            let cell = &netlist.cells[cid.0 as usize];
            if netlist.interner.resolve(cell.kind) != "ICESTORM_LC" {
                continue;
            }
            if cell.params.get("CIN_CONST").is_some_and(|v| v == "1") {
                let z = db
                    .bel_z(bid)
                    .ok_or_else(|| format!("out-of-range BEL {bid:?}"))?;
                if z != 0 {
                    return Err(format!(
                        "cell {cid:?} has CIN_CONST=1 but is placed at z={z} (must be z=0)"
                    ));
                }
            }
            let dff_en = cell.params.get("DFF_ENABLE").is_some_and(|v| v == "1");
            if !dff_en {
                continue;
            }
            let coord = db
                .bel_coord(bid)
                .ok_or_else(|| format!("out-of-range BEL {bid:?}"))?;
            let mut clk = None;
            let mut cen = None;
            let mut sr = None;
            for p in &cell.ports {
                if let Signal::Net(nid) = p.signal {
                    match netlist.interner.resolve(p.port) {
                        "CLK" => clk = Some(nid),
                        "CEN" => cen = Some(nid),
                        "SR" => sr = Some(nid),
                        _ => {}
                    }
                }
            }
            let neg_clk = cell.params.get("NEG_CLK").is_some_and(|v| v == "1");
            let ctrl = TileControlSet {
                clk,
                cen,
                sr,
                neg_clk,
            };
            if let Some(&prev) = tile_ctrl.get(&coord) {
                if prev != ctrl {
                    return Err(format!(
                        "logic tile ({}, {}) has incompatible DFF control sets: {:?} vs {:?}",
                        coord.x, coord.y, prev, ctrl
                    ));
                }
            } else {
                tile_ctrl.insert(coord, ctrl);
            }
        }
        Ok(())
    }
}
