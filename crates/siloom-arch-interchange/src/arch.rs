//! FPGA Interchange architecture timing and legality rules (`InterchangeArch` and `XilinxArch`).
//!
//! Supports Xilinx 7-series (`SLICEL`/`SLICEM`, `CARRY4`, `BUFG`/`BUFGCTRL`,
//! `RAMB36E1`/`RAMB18E1`, `DSP48E1`, `MMCME2_ADV`, `PLLE2_ADV`) and UltraScale+ / Versal
//! (`CARRY8`, `BUFGCE`, `RAMB36E2`/`RAMB18E2`/`URAM288`, `DSP48E2`) primitives, plus
//! `VCC`/`GND` tie-offs, realistic slice / half-slice control-set legality (CLK, CE, SR,
//! Sync/Async mode), BRAM 36K/18K overlap legality, and MMCM/PLL generated clocks.

use crate::device::InterchangeDevice;
use rustc_hash::FxHashMap;
use siloom_ir::{Cell, CellId, ConstBit, NetId, Netlist, Signal};
use siloom_physdb::{Arch, BelId, DelayPair, DelayPs, DeviceView, PackedDesign, TileBelIndex};
use std::collections::BTreeMap;
use std::sync::Arc;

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
    matches!(kind, "BUFG" | "BUFGCE" | "BUFGCTRL")
}

pub fn is_interchange_carry(kind: &str) -> bool {
    matches!(kind, "CARRY4" | "CARRY8")
}

pub fn is_interchange_ram(kind: &str) -> bool {
    matches!(
        kind,
        "RAMB36E1" | "RAMB18E1" | "RAMB36E2" | "RAMB18E2" | "URAM288"
    )
}

pub fn is_interchange_dsp(kind: &str) -> bool {
    matches!(kind, "DSP48E1" | "DSP48E2")
}

pub fn is_interchange_pll(kind: &str) -> bool {
    matches!(
        kind,
        "MMCME2_ADV" | "PLLE2_ADV" | "MMCME3_ADV" | "MMCME4_ADV" | "PLLE3_ADV" | "PLLE4_ADV"
    )
}

pub fn is_interchange_tie(kind: &str) -> bool {
    matches!(kind, "VCC" | "GND")
}

pub fn is_supported_primitive(kind: &str) -> bool {
    is_interchange_lut(kind)
        || is_interchange_ff(kind)
        || is_interchange_io(kind)
        || is_interchange_bufg(kind)
        || is_interchange_carry(kind)
        || is_interchange_ram(kind)
        || is_interchange_dsp(kind)
        || is_interchange_pll(kind)
        || is_interchange_tie(kind)
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum SrMode {
    Sync,
    Async,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum ControlSig {
    Unconnected,
    Const(ConstBit),
    Net(NetId),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct SliceControlSet {
    clk: ControlSig,
    ce: ControlSig,
    sr: ControlSig,
    sr_mode: SrMode,
    /// `IS_C_INVERTED`: the clock inverter is shared like the clock.
    clk_inverted: bool,
    /// `IS_{R,S,CLR,PRE}_INVERTED`.
    sr_inverted: bool,
    /// `IS_CE_INVERTED`.
    ce_inverted: bool,
}

impl SliceControlSet {
    /// Returns `true` if `self` and `other` share a legal CLK + SR + Sync/Async control group.
    fn clk_sr_compatible(self, other: Self) -> bool {
        if self.clk != other.clk || self.clk_inverted != other.clk_inverted {
            return false;
        }
        let self_sr_used = !matches!(
            self.sr,
            ControlSig::Unconnected | ControlSig::Const(ConstBit::Zero)
        );
        let other_sr_used = !matches!(
            other.sr,
            ControlSig::Unconnected | ControlSig::Const(ConstBit::Zero)
        );
        if self_sr_used && other_sr_used {
            self.sr == other.sr
                && self.sr_mode == other.sr_mode
                && self.sr_inverted == other.sr_inverted
        } else {
            self.sr == other.sr
        }
    }

    /// Returns `true` if `self` and `other` share a legal CE control group.
    fn ce_compatible(self, other: Self) -> bool {
        self.ce == other.ce && self.ce_inverted == other.ce_inverted
    }
}

fn port_signal(nl: &Netlist, cell: CellId, port: &str) -> Option<ControlSig> {
    let sym = nl.interner.get(port)?;
    nl.cells[cell.0 as usize]
        .ports
        .iter()
        .find(|p| p.port == sym)
        .map(|p| match p.signal {
            Signal::Net(n) => ControlSig::Net(n),
            Signal::Const(v) => ControlSig::Const(v),
        })
}

fn ff_control_set(nl: &Netlist, cell: CellId) -> SliceControlSet {
    let kind = nl.interner.resolve(nl.cells[cell.0 as usize].kind);
    let clk = port_signal(nl, cell, "C")
        .or_else(|| port_signal(nl, cell, "CLK"))
        .or_else(|| port_signal(nl, cell, "CK"))
        .unwrap_or(ControlSig::Unconnected);
    let ce = port_signal(nl, cell, "CE").unwrap_or(ControlSig::Unconnected);
    let (sr_mode, sr_port) = match kind {
        "FDRE" => (SrMode::Sync, Some("R")),
        "FDSE" => (SrMode::Sync, Some("S")),
        "FDCE" => (SrMode::Async, Some("CLR")),
        "FDPE" => (SrMode::Async, Some("PRE")),
        _ => (SrMode::Sync, None),
    };
    let sr = sr_port
        .and_then(|port| port_signal(nl, cell, port))
        .unwrap_or(ControlSig::Unconnected);
    let params = &nl.cells[cell.0 as usize].params;
    let inverted = |pin: &str| siloom_ir::param::get_flag(params, &format!("IS_{pin}_INVERTED"));
    SliceControlSet {
        clk,
        ce,
        sr,
        sr_mode,
        clk_inverted: inverted("C"),
        sr_inverted: sr_port.is_some_and(inverted),
        ce_inverted: inverted("CE"),
    }
}

/// Returns `true` if two FFs in the same 7-series slice have compatible control sets.
pub fn ffs_slice_compatible(nl: &Netlist, a: CellId, b: CellId) -> bool {
    let ca = ff_control_set(nl, a);
    let cb = ff_control_set(nl, b);
    ca.clk_sr_compatible(cb) && ca.ce_compatible(cb)
}

/// Parse a positive integer or fixed-point (e.g. `"10.0"`, `"12.5"`) parameter scaled by 1000.
fn parse_scaled_1000(s: &str) -> Option<u64> {
    let trimmed = s.trim();
    if trimmed.is_empty() {
        return None;
    }
    if let Some((int_part, frac_part)) = trimmed.split_once('.') {
        let int_v: u64 = if int_part.is_empty() {
            0
        } else {
            int_part.parse().ok()?
        };
        let mut frac_v = 0u64;
        let mut scale = 100u64;
        for ch in frac_part.chars().take(3) {
            let d = ch.to_digit(10)? as u64;
            frac_v += d * scale;
            scale /= 10;
        }
        int_v.checked_mul(1000)?.checked_add(frac_v)
    } else {
        trimmed.parse::<u64>().ok()?.checked_mul(1000)
    }
}

fn cmt_generated_clocks(
    cell_kind: &str,
    params: &BTreeMap<String, String>,
) -> Vec<(&'static str, &'static str, u64, u64)> {
    if !is_interchange_pll(cell_kind) {
        return Vec::new();
    }
    let is_mmcm = cell_kind.starts_with("MMCM");
    let default_mult = 5_000u64; // Xilinx MMCM/PLL default CLKFBOUT_MULT(_F) = 5.0
    let mult_scaled = if is_mmcm {
        params
            .get("CLKFBOUT_MULT_F")
            .or_else(|| params.get("CLKFBOUT_MULT"))
            .and_then(|s| parse_scaled_1000(s))
            .filter(|&v| v > 0)
            .unwrap_or(default_mult)
    } else {
        params
            .get("CLKFBOUT_MULT")
            .or_else(|| params.get("CLKFBOUT_MULT_F"))
            .and_then(|s| parse_scaled_1000(s))
            .filter(|&v| v > 0)
            .unwrap_or(default_mult)
    };
    let divclk = params
        .get("DIVCLK_DIVIDE")
        .and_then(|s| s.trim().parse::<u64>().ok())
        .filter(|&v| v > 0)
        .unwrap_or(1);

    let in_ports: &[&str] = if matches!(cell_kind, "PLLE3_ADV" | "PLLE4_ADV") {
        &["CLKIN"]
    } else {
        let inverted = matches!(
            params.get("IS_CLKINSEL_INVERTED").map(|s| s.trim()),
            Some("1" | "TRUE" | "true" | "1'b1" | "1'h1")
        );
        match params
            .get("__SILOOM_CLKINSEL")
            .or_else(|| params.get("CLKINSEL"))
            .map(|s| s.trim())
        {
            Some("0" | "FALSE" | "false" | "1'b0") => {
                if inverted {
                    &["CLKIN1"]
                } else {
                    &["CLKIN2"]
                }
            }
            Some("1" | "TRUE" | "true" | "1'b1") => {
                if inverted {
                    &["CLKIN2"]
                } else {
                    &["CLKIN1"]
                }
            }
            _ if params.contains_key("CLKIN2_PERIOD") => &["CLKIN1", "CLKIN2"],
            _ => &["CLKIN1"],
        }
    };

    const OUT_SPECS: [(&str, &str, &str); 7] = [
        ("CLKOUT0", "CLKOUT0_DIVIDE_F", "CLKOUT0_DIVIDE"),
        ("CLKOUT1", "CLKOUT1_DIVIDE", "CLKOUT1_DIVIDE"),
        ("CLKOUT2", "CLKOUT2_DIVIDE", "CLKOUT2_DIVIDE"),
        ("CLKOUT3", "CLKOUT3_DIVIDE", "CLKOUT3_DIVIDE"),
        ("CLKOUT4", "CLKOUT4_DIVIDE", "CLKOUT4_DIVIDE"),
        ("CLKOUT5", "CLKOUT5_DIVIDE", "CLKOUT5_DIVIDE"),
        ("CLKOUT6", "CLKOUT6_DIVIDE", "CLKOUT6_DIVIDE"),
    ];
    let max_outputs = match cell_kind {
        "PLLE3_ADV" | "PLLE4_ADV" => 2,
        "PLLE2_ADV" => 6,
        _ => 7,
    };

    let mut out = Vec::new();
    for &in_port in in_ports {
        for &(port, p_primary, p_alt) in OUT_SPECS.iter().take(max_outputs) {
            let explicit = params
                .get(p_primary)
                .or_else(|| params.get(p_alt))
                .and_then(|s| parse_scaled_1000(s))
                .filter(|&v| v > 0);
            // Apply primitive default divider (1.0) for CLKOUT0 when omitted; emit CLKOUT1..n when configured.
            let div_scaled = if let Some(d) = explicit {
                Some(d)
            } else if port == "CLKOUT0" {
                Some(1_000)
            } else {
                None
            };
            if let Some(div_s) = div_scaled {
                let den = divclk.saturating_mul(div_s);
                if mult_scaled > 0 && den > 0 {
                    out.push((in_port, port, mult_scaled, den));
                }
            }
        }
    }
    out
}

/// Timing arc delay shared by both architectures: `Ok` when the arc is listed
/// (all Interchange values are estimates), otherwise `Err` with the fallback
/// [`Arch::cell_delay`] has always used.
fn shared_arc_delay(
    cell_kind: &str,
    in_port: &str,
    out_port: &str,
) -> Result<DelayPair, DelayPair> {
    let in_base = in_port.split('$').next().unwrap_or(in_port);
    let out_base = out_port.split('$').next().unwrap_or(out_port);
    Ok(match cell_kind {
        k if is_interchange_lut(k) => match in_base {
            "I0" | "A1" => DelayPair {
                min: DelayPs(95),
                max: DelayPs(140),
            },
            "I1" | "A2" => DelayPair {
                min: DelayPs(90),
                max: DelayPs(135),
            },
            "I2" | "A3" => DelayPair {
                min: DelayPs(85),
                max: DelayPs(128),
            },
            "I3" | "A4" => DelayPair {
                min: DelayPs(78),
                max: DelayPs(118),
            },
            "I4" | "A5" => DelayPair {
                min: DelayPs(70),
                max: DelayPs(108),
            },
            "I5" | "A6" => DelayPair {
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
        k if is_interchange_carry(k) => match (in_base, out_base) {
            ("CI" | "CIN", "CO" | "CO3" | "CO[3]" | "CO7" | "CO[7]") => DelayPair {
                min: DelayPs(22),
                max: DelayPs(36),
            },
            ("CI" | "CIN", _) => DelayPair {
                min: DelayPs(105),
                max: DelayPs(150),
            },
            // Select (`S*`), data (`DI*`) and chain-start (`CYINIT`) inputs.
            (p, _) if p.starts_with('S') || p.starts_with("DI") || p == "CYINIT" => DelayPair {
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
        "RAMB36E1" | "RAMB36E2" => DelayPair {
            min: DelayPs(420),
            max: DelayPs(620),
        },
        "RAMB18E1" | "RAMB18E2" => DelayPair {
            min: DelayPs(380),
            max: DelayPs(560),
        },
        "URAM288" => DelayPair {
            min: DelayPs(480),
            max: DelayPs(710),
        },
        "DSP48E1" | "DSP48E2" => DelayPair {
            min: DelayPs(520),
            max: DelayPs(780),
        },
        k if is_interchange_pll(k) => DelayPair {
            min: DelayPs(100),
            max: DelayPs(150),
        },
        "VCC" | "GND" => DelayPair::uniform(0),
        _ => return Err(DelayPair::uniform(150)),
    })
}

fn shared_setup_ps(cell_kind: &str, port: &str) -> DelayPs {
    let base = port.split('$').next().unwrap_or(port);
    if is_interchange_ff(cell_kind) {
        match base {
            "D" => DelayPs(65),
            "CE" | "R" | "S" | "CLR" | "PRE" | "SR" => DelayPs(80),
            _ => DelayPs(0),
        }
    } else if is_interchange_ram(cell_kind) {
        DelayPs(120)
    } else if is_interchange_dsp(cell_kind) {
        DelayPs(140)
    } else {
        DelayPs(0)
    }
}

fn shared_bel_accepts_cell(bel_kind: &str, cell_kind: &str) -> bool {
    match bel_kind {
        "LUT6" => is_interchange_lut(cell_kind),
        "LUT5" => matches!(cell_kind, "LUT1" | "LUT2" | "LUT3" | "LUT4" | "LUT5"),
        "FDRE" | "FF_INIT" => is_interchange_ff(cell_kind),
        "BUFGCE" | "BUFG" | "BUFGCTRL" | "BUFCE" => is_interchange_bufg(cell_kind),
        "IOB" => is_interchange_io(cell_kind),
        "INBUF_EN" => cell_kind == "IBUF",
        "OUTBUF" => cell_kind == "OBUF",
        "CARRY4" => cell_kind == "CARRY4",
        "CARRY8" => cell_kind == "CARRY8",
        "RAMB36E1" => cell_kind == "RAMB36E1",
        "RAMB18E1" => cell_kind == "RAMB18E1",
        "RAMB36E2" => cell_kind == "RAMB36E2",
        "RAMB18E2" => cell_kind == "RAMB18E2",
        "URAM288" => cell_kind == "URAM288",
        "DSP48E1" => cell_kind == "DSP48E1",
        "DSP48E2" => cell_kind == "DSP48E2",
        "MMCME2_ADV" => cell_kind == "MMCME2_ADV",
        "PLLE2_ADV" => cell_kind == "PLLE2_ADV",
        "MMCME3_ADV" => cell_kind == "MMCME3_ADV",
        "MMCME4_ADV" => cell_kind == "MMCME4_ADV",
        "PLLE3_ADV" => cell_kind == "PLLE3_ADV",
        "PLLE4_ADV" => cell_kind == "PLLE4_ADV",
        "VCC" => cell_kind == "VCC",
        "GND" => cell_kind == "GND",
        _ => false,
    }
}

fn is_bram36(kind: &str) -> bool {
    matches!(kind, "RAMB36E1" | "RAMB36E2")
}

fn is_bram18(kind: &str) -> bool {
    matches!(kind, "RAMB18E1" | "RAMB18E2")
}

/// FPGA Interchange architecture implementation (Xilinx 7-series / UltraScale+ / Versal).
///
/// Works directly against any [`DeviceView`] (including zero-copy `rkyv` `LoadedArchive`).
/// Enforces per-slice CLK/CE/SR/Sync-Async control-set legality (keyed by `(x, y, z / 16)`)
/// and BRAM 36K vs 18K tile-footprint exclusivity.
#[derive(Debug, Default, Clone, Copy)]
pub struct InterchangeArch;

impl InterchangeArch {
    /// Setup time (ps) required at a flip-flop/RAM/DSP capture pin.
    pub fn dff_setup_ps(&self, cell_kind: &str, port: &str) -> DelayPs {
        shared_setup_ps(cell_kind, port)
    }
}

impl Arch for InterchangeArch {
    fn name(&self) -> &str {
        "interchange"
    }

    fn is_timing_endpoint(&self, netlist: &Netlist, cell: &Cell) -> bool {
        let kind = netlist.interner.resolve(cell.kind);
        is_interchange_ff(kind)
            || is_interchange_io(kind)
            || is_interchange_ram(kind)
            || is_interchange_dsp(kind)
            || is_interchange_pll(kind)
    }

    fn is_io_endpoint(&self, netlist: &Netlist, cell: &Cell) -> bool {
        is_interchange_io(netlist.interner.resolve(cell.kind))
    }

    fn is_clock_port(&self, cell_kind: &str, port: &str) -> bool {
        let base = port.split('$').next().unwrap_or(port);
        if is_interchange_ff(cell_kind) {
            matches!(base, "C" | "CLK" | "CK")
        } else if is_interchange_ram(cell_kind) {
            matches!(base, "CLKARDCLK" | "CLKBWRCLK" | "CLK")
        } else if is_interchange_dsp(cell_kind) {
            base == "CLK"
        } else if is_interchange_pll(cell_kind) {
            matches!(base, "CLKIN" | "CLKIN1" | "CLKIN2" | "CLKFBIN")
        } else {
            false
        }
    }

    fn pin_clock_port(&self, cell_kind: &str, pin_name: &str) -> Option<&'static str> {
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
        if cell_kind == "BUFGCTRL" {
            Some(("I0", "O"))
        } else if is_interchange_bufg(cell_kind) || cell_kind == "IBUF" {
            Some(("I", "O"))
        } else {
            None
        }
    }

    fn generated_clocks(
        &self,
        cell_kind: &str,
        params: &BTreeMap<String, String>,
    ) -> Vec<(&'static str, &'static str, u64, u64)> {
        cmt_generated_clocks(cell_kind, params)
    }

    fn cell_delay(&self, cell_kind: &str, in_port: &str, out_port: &str) -> DelayPair {
        shared_arc_delay(cell_kind, in_port, out_port).unwrap_or_else(|guess| guess)
    }

    fn timing_arc(&self, cell_kind: &str, in_port: &str, out_port: &str) -> Option<DelayPair> {
        shared_arc_delay(cell_kind, in_port, out_port).ok()
    }

    fn setup_time(&self, cell_kind: &str, port: &str) -> DelayPs {
        self.dff_setup_ps(cell_kind, port)
    }

    fn bel_accepts_cell(&self, bel_kind: &str, cell_kind: &str) -> bool {
        shared_bel_accepts_cell(bel_kind, cell_kind)
    }

    fn check_placement_legality(
        &self,
        db: &dyn DeviceView,
        packed: &PackedDesign,
        cell_to_bel: &BTreeMap<CellId, BelId>,
    ) -> Result<(), String> {
        let nl = &packed.netlist;
        // Key by (tile_x, tile_y, slice_group = z / 16).
        let mut slice_cs: FxHashMap<(u16, u16, u16), SliceControlSet> = FxHashMap::default();
        let mut tile_bram36: FxHashMap<(u16, u16), bool> = FxHashMap::default();
        let mut tile_bram18: FxHashMap<(u16, u16), bool> = FxHashMap::default();

        for (&cid, &bid) in cell_to_bel {
            let kind = nl.interner.resolve(nl.cells[cid.0 as usize].kind);
            let Some(coord) = db.bel_coord(bid) else {
                continue;
            };
            if is_interchange_ff(kind) {
                let slice_group = db.bel_z(bid).unwrap_or(0) / 16;
                let cs = ff_control_set(nl, cid);
                let key = (coord.x, coord.y, slice_group);
                if let Some(&prev) = slice_cs.get(&key) {
                    if !prev.clk_sr_compatible(cs) || !prev.ce_compatible(cs) {
                        return Err(format!(
                            "slice control-set conflict at tile ({},{}) slice {slice_group}: {prev:?} vs {cs:?}",
                            coord.x, coord.y
                        ));
                    }
                } else {
                    slice_cs.insert(key, cs);
                }
            } else if is_bram36(kind) {
                tile_bram36.insert((coord.x, coord.y), true);
            } else if is_bram18(kind) {
                tile_bram18.insert((coord.x, coord.y), true);
            }
        }

        for &(x, y) in tile_bram36.keys() {
            if tile_bram18.contains_key(&(x, y)) {
                return Err(format!(
                    "BRAM footprint conflict at tile ({x},{y}): RAMB36 overlaps RAMB18"
                ));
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
            let mut slice_cs: FxHashMap<u16, SliceControlSet> = FxHashMap::default();
            let mut has_bram36 = false;
            let mut has_bram18 = false;
            for &bid in tile_bels.tile_bels(x, y) {
                let Some(cid) = bel_to_cell[bid.0 as usize] else {
                    continue;
                };
                let kind = nl.interner.resolve(nl.cells[cid.0 as usize].kind);
                if is_interchange_ff(kind) {
                    let slice_group = db.bel_z(bid).unwrap_or(0) / 16;
                    let cs = ff_control_set(nl, cid);
                    if let Some(&prev) = slice_cs.get(&slice_group) {
                        if !prev.clk_sr_compatible(cs) || !prev.ce_compatible(cs) {
                            return Err(format!(
                                "slice control-set conflict at tile ({x},{y}) slice {slice_group}: {prev:?} vs {cs:?}"
                            ));
                        }
                    } else {
                        slice_cs.insert(slice_group, cs);
                    }
                } else if is_bram36(kind) {
                    has_bram36 = true;
                } else if is_bram18(kind) {
                    has_bram18 = true;
                }
            }
            if has_bram36 && has_bram18 {
                return Err(format!(
                    "BRAM footprint conflict at tile ({x},{y}): RAMB36 overlaps RAMB18"
                ));
            }
        }

        Ok(())
    }
}

/// Per-BEL control-group descriptor for device-aware [`XilinxArch`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct BelControlGroup {
    /// Unique site identifier across the device.
    site_id: u32,
    /// CLK/SR group within the site (0 for 7-series full slice; 0 for A-D / 1 for E-H on US+).
    clk_sr_half: u8,
    /// CE group within the site (0 for 7-series; 0..3 for US+ [A-D]FF, [A-D]FF2, [E-H]FF, [E-H]FF2).
    ce_group: u8,
}

/// Device-aware Xilinx 7-series / UltraScale+ architecture legality evaluator.
///
/// Uses exact site identity and BEL names from [`InterchangeDevice`] so:
/// - 7-series `SLICEL`/`SLICEM` sites enforce one shared `(CLK, CE, SR, Sync/Async)` per site.
/// - UltraScale+ slices (`[A-H]FF`, `[A-H]FF2`) enforce separate CLK/SR per half-slice
///   (A–D vs E–H) and separate CE per primary/secondary FF group (`FF` vs `FF2`).
#[derive(Debug, Clone)]
pub struct XilinxArch {
    bel_groups: Arc<[BelControlGroup]>,
}

impl XilinxArch {
    /// Build a device-aware [`XilinxArch`] from an [`InterchangeDevice`].
    pub fn from_device(dev: &InterchangeDevice) -> Self {
        let mut site_ids: FxHashMap<&str, u32> = FxHashMap::default();
        let mut next_site_id = 0u32;
        let mut groups = Vec::with_capacity(dev.bels.len());

        for bel in &dev.bels {
            let site_id = *site_ids.entry(bel.site_name.as_str()).or_insert_with(|| {
                let id = next_site_id;
                next_site_id += 1;
                id
            });
            let first = bel.bel_name.as_bytes().first().copied().unwrap_or(b'A');
            let is_upper_half = matches!(first, b'E'..=b'H');
            let is_secondary_ff = bel.bel_name.ends_with("FF2");
            let clk_sr_half = u8::from(is_upper_half);
            let ce_group = if is_upper_half || is_secondary_ff {
                (clk_sr_half << 1) | u8::from(is_secondary_ff)
            } else {
                0
            };
            groups.push(BelControlGroup {
                site_id,
                clk_sr_half,
                ce_group,
            });
        }

        Self {
            bel_groups: Arc::from(groups),
        }
    }
}

impl Arch for XilinxArch {
    fn name(&self) -> &str {
        "interchange"
    }

    fn is_timing_endpoint(&self, netlist: &Netlist, cell: &Cell) -> bool {
        InterchangeArch.is_timing_endpoint(netlist, cell)
    }

    fn is_io_endpoint(&self, netlist: &Netlist, cell: &Cell) -> bool {
        InterchangeArch.is_io_endpoint(netlist, cell)
    }

    fn is_clock_port(&self, cell_kind: &str, port: &str) -> bool {
        InterchangeArch.is_clock_port(cell_kind, port)
    }

    fn pin_clock_port(&self, cell_kind: &str, pin_name: &str) -> Option<&'static str> {
        InterchangeArch.pin_clock_port(cell_kind, pin_name)
    }

    fn clock_buffer_ports(&self, cell_kind: &str) -> Option<(&'static str, &'static str)> {
        InterchangeArch.clock_buffer_ports(cell_kind)
    }

    fn generated_clocks(
        &self,
        cell_kind: &str,
        params: &BTreeMap<String, String>,
    ) -> Vec<(&'static str, &'static str, u64, u64)> {
        cmt_generated_clocks(cell_kind, params)
    }

    fn cell_delay(&self, cell_kind: &str, in_port: &str, out_port: &str) -> DelayPair {
        shared_arc_delay(cell_kind, in_port, out_port).unwrap_or_else(|guess| guess)
    }

    fn timing_arc(&self, cell_kind: &str, in_port: &str, out_port: &str) -> Option<DelayPair> {
        shared_arc_delay(cell_kind, in_port, out_port).ok()
    }

    fn setup_time(&self, cell_kind: &str, port: &str) -> DelayPs {
        shared_setup_ps(cell_kind, port)
    }

    fn bel_accepts_cell(&self, bel_kind: &str, cell_kind: &str) -> bool {
        shared_bel_accepts_cell(bel_kind, cell_kind)
    }

    fn check_placement_legality(
        &self,
        db: &dyn DeviceView,
        packed: &PackedDesign,
        cell_to_bel: &BTreeMap<CellId, BelId>,
    ) -> Result<(), String> {
        let nl = &packed.netlist;
        let mut clk_sr_map: FxHashMap<(u32, u8), SliceControlSet> = FxHashMap::default();
        let mut ce_map: FxHashMap<(u32, u8), SliceControlSet> = FxHashMap::default();
        let mut tile_bram36: FxHashMap<(u16, u16), bool> = FxHashMap::default();
        let mut tile_bram18: FxHashMap<(u16, u16), bool> = FxHashMap::default();

        for (&cid, &bid) in cell_to_bel {
            let kind = nl.interner.resolve(nl.cells[cid.0 as usize].kind);
            if is_interchange_ff(kind) {
                let grp = self
                    .bel_groups
                    .get(bid.0 as usize)
                    .copied()
                    .unwrap_or(BelControlGroup {
                        site_id: 0,
                        clk_sr_half: 0,
                        ce_group: 0,
                    });
                let cs = ff_control_set(nl, cid);
                let clk_key = (grp.site_id, grp.clk_sr_half);
                if let Some(&prev) = clk_sr_map.get(&clk_key) {
                    if !prev.clk_sr_compatible(cs) {
                        return Err(format!(
                            "site {} half {} CLK/SR control-set conflict: {prev:?} vs {cs:?}",
                            grp.site_id, grp.clk_sr_half
                        ));
                    }
                } else {
                    clk_sr_map.insert(clk_key, cs);
                }
                let ce_key = (grp.site_id, grp.ce_group);
                if let Some(&prev) = ce_map.get(&ce_key) {
                    if !prev.ce_compatible(cs) {
                        return Err(format!(
                            "site {} CE group {} conflict: {prev:?} vs {cs:?}",
                            grp.site_id, grp.ce_group
                        ));
                    }
                } else {
                    ce_map.insert(ce_key, cs);
                }
            } else if let Some(coord) = db.bel_coord(bid) {
                if is_bram36(kind) {
                    tile_bram36.insert((coord.x, coord.y), true);
                } else if is_bram18(kind) {
                    tile_bram18.insert((coord.x, coord.y), true);
                }
            }
        }

        for &(x, y) in tile_bram36.keys() {
            if tile_bram18.contains_key(&(x, y)) {
                return Err(format!(
                    "BRAM footprint conflict at tile ({x},{y}): RAMB36 overlaps RAMB18"
                ));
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
            let mut clk_sr_map: FxHashMap<(u32, u8), SliceControlSet> = FxHashMap::default();
            let mut ce_map: FxHashMap<(u32, u8), SliceControlSet> = FxHashMap::default();
            let mut has_bram36 = false;
            let mut has_bram18 = false;

            for &bid in tile_bels.tile_bels(x, y) {
                let Some(cid) = bel_to_cell[bid.0 as usize] else {
                    continue;
                };
                let kind = nl.interner.resolve(nl.cells[cid.0 as usize].kind);
                if is_interchange_ff(kind) {
                    let grp =
                        self.bel_groups
                            .get(bid.0 as usize)
                            .copied()
                            .unwrap_or(BelControlGroup {
                                site_id: 0,
                                clk_sr_half: 0,
                                ce_group: 0,
                            });
                    let cs = ff_control_set(nl, cid);
                    let clk_key = (grp.site_id, grp.clk_sr_half);
                    if let Some(&prev) = clk_sr_map.get(&clk_key) {
                        if !prev.clk_sr_compatible(cs) {
                            return Err(format!(
                                "site {} half {} CLK/SR control-set conflict: {prev:?} vs {cs:?}",
                                grp.site_id, grp.clk_sr_half
                            ));
                        }
                    } else {
                        clk_sr_map.insert(clk_key, cs);
                    }
                    let ce_key = (grp.site_id, grp.ce_group);
                    if let Some(&prev) = ce_map.get(&ce_key) {
                        if !prev.ce_compatible(cs) {
                            return Err(format!(
                                "site {} CE group {} conflict: {prev:?} vs {cs:?}",
                                grp.site_id, grp.ce_group
                            ));
                        }
                    } else {
                        ce_map.insert(ce_key, cs);
                    }
                } else if is_bram36(kind) {
                    has_bram36 = true;
                } else if is_bram18(kind) {
                    has_bram18 = true;
                }
            }
            if has_bram36 && has_bram18 {
                return Err(format!(
                    "BRAM footprint conflict at tile ({x},{y}): RAMB36 overlaps RAMB18"
                ));
            }
        }
        Ok(())
    }
}
