//! FPGA Interchange architecture timing and legality rules (`InterchangeArch`).

use rustc_hash::FxHashMap;
use siloom_ir::{Cell, CellId, NetId, Netlist, Signal};
use siloom_physdb::{
    Arc, ArcStart, Arch, BelId, CellRole, DelayPair, DelayPs, DeviceView, PackedDesign, PinSwaps,
    TileBelIndex,
};
use std::collections::BTreeMap;

pub fn is_interchange_lut(kind: &str) -> bool {
    matches!(kind, "LUT1" | "LUT2" | "LUT3" | "LUT4" | "LUT5" | "LUT6")
}

pub fn is_interchange_ff(kind: &str) -> bool {
    matches!(kind, "FDRE" | "FDSE" | "FDCE" | "FDPE")
}

pub fn is_interchange_io(kind: &str) -> bool {
    matches!(kind, "IBUF" | "OBUF" | "IOBUF")
}

pub fn is_interchange_bufg(kind: &str) -> bool {
    matches!(kind, "BUFG" | "BUFGCE")
}

pub fn is_interchange_carry(kind: &str) -> bool {
    matches!(kind, "CARRY4" | "CARRY8")
}

pub fn is_interchange_ram(kind: &str) -> bool {
    matches!(kind, "RAMB36E2" | "URAM288")
}

pub fn is_supported_primitive(kind: &str) -> bool {
    is_interchange_lut(kind)
        || is_interchange_ff(kind)
        || is_interchange_io(kind)
        || is_interchange_bufg(kind)
        || is_interchange_carry(kind)
        || is_interchange_ram(kind)
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum SrMode {
    Sync,
    Async,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct SliceControlSet {
    clk: Option<NetId>,
    sr: Option<NetId>,
    sr_mode: SrMode,
}

fn port_net(nl: &Netlist, cell: CellId, port: &str) -> Option<NetId> {
    let sym = nl.interner.get(port)?;
    nl.cells[cell.0 as usize]
        .ports
        .iter()
        .find(|p| p.port == sym)
        .and_then(|p| match p.signal {
            Signal::Net(n) => Some(n),
            Signal::Const(_) => None,
        })
}

fn ff_control_set(nl: &Netlist, cell: CellId) -> SliceControlSet {
    let kind = nl.interner.resolve(nl.cells[cell.0 as usize].kind);
    let clk = port_net(nl, cell, "C").or_else(|| port_net(nl, cell, "CLK"));
    let (sr_mode, sr) = match kind {
        "FDRE" => (SrMode::Sync, port_net(nl, cell, "R")),
        "FDSE" => (SrMode::Sync, port_net(nl, cell, "S")),
        "FDCE" => (SrMode::Async, port_net(nl, cell, "CLR")),
        "FDPE" => (SrMode::Async, port_net(nl, cell, "PRE")),
        _ => (SrMode::Sync, None),
    };
    SliceControlSet { clk, sr, sr_mode }
}

/// FPGA Interchange architecture implementation (Xilinx 7-series / UltraScale+ / Versal).
#[derive(Debug, Default, Clone, Copy)]
pub struct InterchangeArch;

impl InterchangeArch {
    /// Timing arc delay: `Ok` when the arc is listed (all Interchange values
    /// are estimates), otherwise `Err` with the fallback [`Arch::cell_delay`]
    /// has always used.
    fn arc_delay(
        &self,
        cell_kind: &str,
        in_port: &str,
        out_port: &str,
    ) -> Result<DelayPair, DelayPair> {
        Ok(match cell_kind {
            k if is_interchange_lut(k) => match in_port {
                "I0" => DelayPair {
                    min: DelayPs(95),
                    max: DelayPs(140),
                },
                "I1" => DelayPair {
                    min: DelayPs(90),
                    max: DelayPs(135),
                },
                "I2" => DelayPair {
                    min: DelayPs(85),
                    max: DelayPs(128),
                },
                "I3" => DelayPair {
                    min: DelayPs(78),
                    max: DelayPs(118),
                },
                "I4" => DelayPair {
                    min: DelayPs(70),
                    max: DelayPs(108),
                },
                "I5" => DelayPair {
                    min: DelayPs(62),
                    max: DelayPs(95),
                },
                _ => {
                    return Err(DelayPair {
                        min: DelayPs(80),
                        max: DelayPs(120),
                    });
                }
            },
            k if is_interchange_ff(k) => DelayPair {
                min: DelayPs(115),
                max: DelayPs(165),
            },
            k if is_interchange_bufg(k) => DelayPair {
                min: DelayPs(65),
                max: DelayPs(95),
            },
            k if is_interchange_io(k) => DelayPair {
                min: DelayPs(340),
                max: DelayPs(490),
            },
            k if is_interchange_carry(k) => match (in_port, out_port) {
                ("CI", "CO") => DelayPair {
                    min: DelayPs(22),
                    max: DelayPs(36),
                },
                ("CI", _) => DelayPair {
                    min: DelayPs(105),
                    max: DelayPs(150),
                },
                // Select (`S*`) and data (`DI*`) inputs.
                (p, _) if p.starts_with('S') || p.starts_with("DI") => DelayPair {
                    min: DelayPs(120),
                    max: DelayPs(175),
                },
                _ => {
                    return Err(DelayPair {
                        min: DelayPs(120),
                        max: DelayPs(175),
                    });
                }
            },
            "RAMB36E2" => DelayPair {
                min: DelayPs(420),
                max: DelayPs(620),
            },
            "URAM288" => DelayPair {
                min: DelayPs(480),
                max: DelayPs(710),
            },
            _ => return Err(DelayPair::uniform(150)),
        })
    }

    /// Setup time (ps) required at a flip-flop capture pin.
    pub fn dff_setup_ps(&self, cell_kind: &str, port: &str) -> DelayPs {
        if is_interchange_ff(cell_kind) {
            match port {
                "D" => DelayPs(65),
                "CE" | "R" | "S" | "CLR" | "PRE" => DelayPs(80),
                _ => DelayPs(0),
            }
        } else if is_interchange_ram(cell_kind) {
            DelayPs(120)
        } else {
            DelayPs(0)
        }
    }
}

impl Arch for InterchangeArch {
    fn name(&self) -> &str {
        "interchange"
    }

    fn cell_role(&self, netlist: &Netlist, cell: &Cell) -> CellRole {
        match netlist.interner.resolve(cell.kind) {
            k if is_interchange_ff(k) => CellRole::Register,
            k if is_interchange_io(k) => CellRole::Io,
            k if is_interchange_ram(k) => CellRole::Block,
            _ => CellRole::Logic,
        }
    }

    fn pin_swaps(&self, _cell: &siloom_ir::Cell, _cell_kind: &str) -> PinSwaps {
        PinSwaps::Always
    }

    fn arc(&self, kind: &str, start: ArcStart<'_>, out_port: &str) -> Arc {
        match self.arc_delay(kind, start.table_pin(), out_port) {
            Ok(delay) => Arc::Characterized(delay),
            Err(guess) => Arc::Unlisted(guess),
        }
    }

    fn io_pad_port(&self, cell_kind: &str) -> Option<&'static str> {
        match cell_kind {
            "IBUF" => Some("I"),
            "OBUF" => Some("O"),
            "IOBUF" => Some("IO"),
            _ => None,
        }
    }

    fn is_clock_port(&self, cell_kind: &str, port: &str) -> bool {
        if is_interchange_ff(cell_kind) {
            matches!(port, "C" | "CLK")
        } else if is_interchange_ram(cell_kind) {
            matches!(port, "CLKARDCLK" | "CLKBWRCLK" | "CLK")
        } else {
            false
        }
    }

    fn pin_clock_port(
        &self,
        _cell: &siloom_ir::Cell,
        cell_kind: &str,
        pin_name: &str,
    ) -> Option<&'static str> {
        if !is_interchange_ram(cell_kind) {
            return None;
        }
        if pin_name.starts_with("ADDRA")
            || pin_name.starts_with("DOA")
            || pin_name.starts_with("DOUTA")
            || pin_name.starts_with("DOPA")
            || pin_name.starts_with("DIA")
            || pin_name.starts_with("DINA")
            || pin_name.starts_with("DIPA")
            || pin_name.starts_with("WEA")
            || matches!(
                pin_name,
                "ENARDEN" | "REGCEAREGCE" | "RSTRAMARSTRAM" | "RSTREGARSTREG"
            )
        {
            Some("CLKARDCLK")
        } else if pin_name.starts_with("ADDRB")
            || pin_name.starts_with("DOB")
            || pin_name.starts_with("DOUTB")
            || pin_name.starts_with("DOPB")
            || pin_name.starts_with("DIB")
            || pin_name.starts_with("DINB")
            || pin_name.starts_with("DIPB")
            || pin_name.starts_with("WEB")
            || matches!(pin_name, "ENBWREN" | "REGCEB" | "RSTRAMB" | "RSTREGB")
        {
            Some("CLKBWRCLK")
        } else {
            None
        }
    }

    fn clock_buffer_ports(&self, cell_kind: &str) -> Option<(&'static str, &'static str)> {
        if is_interchange_bufg(cell_kind) || cell_kind == "IBUF" {
            Some(("I", "O"))
        } else {
            None
        }
    }

    fn setup_time(&self, cell_kind: &str, port: &str) -> DelayPs {
        self.dff_setup_ps(cell_kind, port)
    }

    fn bel_accepts_cell(&self, bel_kind: &str, cell_kind: &str) -> bool {
        match bel_kind {
            "LUT6" => is_interchange_lut(cell_kind),
            "FDRE" => is_interchange_ff(cell_kind),
            "BUFGCE" | "BUFG" => is_interchange_bufg(cell_kind),
            "IOB" => is_interchange_io(cell_kind),
            "CARRY8" | "CARRY4" => is_interchange_carry(cell_kind),
            "RAMB36E2" => cell_kind == "RAMB36E2",
            "URAM288" => cell_kind == "URAM288",
            _ => false,
        }
    }

    fn check_placement_legality(
        &self,
        db: &dyn DeviceView,
        packed: &PackedDesign,
        cell_to_bel: &BTreeMap<CellId, BelId>,
    ) -> Result<(), String> {
        let nl = &packed.netlist;
        let mut tile_cs: FxHashMap<(u16, u16), SliceControlSet> = FxHashMap::default();

        for (&cid, &bid) in cell_to_bel {
            let kind = nl.interner.resolve(nl.cells[cid.0 as usize].kind);
            if !is_interchange_ff(kind) {
                continue;
            }
            let Some(coord) = db.bel_coord(bid) else {
                continue;
            };
            let cs = ff_control_set(nl, cid);
            if let Some(&prev) = tile_cs.get(&(coord.x, coord.y)) {
                if prev != cs {
                    return Err(format!(
                        "slice control-set conflict at tile ({},{}): {:?} vs {:?}",
                        coord.x, coord.y, prev, cs
                    ));
                }
            } else {
                tile_cs.insert((coord.x, coord.y), cs);
            }
        }
        Ok(())
    }

    fn check_move_legality(
        &self,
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
            if let Some(bid) = cell_to_bel[cid.0 as usize]
                && let Some(coord) = db.bel_coord(bid)
            {
                let key = (coord.x, coord.y);
                if !touched.contains(&key) {
                    touched.push(key);
                }
            }
        }

        for (x, y) in touched {
            let mut tile_cs: Option<SliceControlSet> = None;
            for &bid in tile_bels.tile_bels(x, y) {
                let Some(cid) = bel_to_cell[bid.0 as usize] else {
                    continue;
                };
                let kind = nl.interner.resolve(nl.cells[cid.0 as usize].kind);
                if !is_interchange_ff(kind) {
                    continue;
                }
                let cs = ff_control_set(nl, cid);
                if let Some(prev) = tile_cs {
                    if prev != cs {
                        return Err(format!(
                            "slice control-set conflict at tile ({x},{y}): {prev:?} vs {cs:?}"
                        ));
                    }
                } else {
                    tile_cs = Some(cs);
                }
            }
        }

        Ok(())
    }
}
