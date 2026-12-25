//! Gowin packer: wide-LUT trees, ALU carry chains, BSRAM, PLL/OSC/DSP, DDR3 PHY, and global clocks.

mod bsram;
mod clb;
mod dcs;
mod ddr;
mod dsp;
mod dsp5a;
mod gearbox;

use bsram::{pack_bsram_cell, pack_ram16_cell};
pub(crate) use clb::promote_small_luts_to_fast_pins;
use clb::{AluPos, WideLutPos, infer_gowin_wide_muxes, pack_alu_chains, pack_wide_luts};
use ddr::{
    DiffNCompanion, disconnect_dqs_dedicated_ports, is_true_lvds_io_type, lock_dll_for_dqs_lanes,
    pack_dll_cell, pack_dqs_cell_place_and_validate, pack_iologic_cell, pack_osc_cell,
    pack_pll_cell, resolve_ins_loc_bel,
};
use dsp::pack_dsp_cell;
pub(crate) use gearbox::is_input as gearbox_is_input;

use crate::arch::{
    ALU0_Z, ALUS_PER_TILE, GowinArch, clkdiv_ratio, gowin_mux_level, is_gowin_bsram, is_gowin_dff,
    is_gowin_dsp, is_gowin_dsp5a, is_gowin_iologic, is_gowin_lut, is_gowin_osc,
};
use crate::cst::GowinCst;
use crate::device::{GowinDb, GowinFamily};
use crate::legality::{DffSig, dff_sig};
use rustc_hash::{FxHashMap, FxHashSet};
use siloom_ir::{CellId, NetId, Netlist, PortDir, Signal};
use siloom_pack::{PackError, Packer};
use siloom_physdb::{Arch, BelId, DeviceView, PackedDesign, RelativeCluster, TileCoord, WireId};
use std::collections::BTreeMap;

/// The BEL with this name in a tile.
fn tile_bel(device: &dyn GowinDb, tile: TileCoord, name: &str) -> Option<BelId> {
    (0..device.num_bels())
        .map(|i| BelId(i as u32))
        .find(|&b| device.bel_coord(b) == Some(tile) && device.bel_name(b) == name)
}

/// Is `net` driven by `kind.port`?
pub(crate) fn net_driven_by(nl: &Netlist, net: NetId, kind: &str, port: &str) -> Option<CellId> {
    let drv = nl.nets[net].driver.as_ref()?;
    let dk = nl.cell_kind(drv.cell);
    (dk == kind && nl.interner.resolve(drv.port) == port).then_some(drv.cell)
}

/// `gowin_pack`'s `NET_<port>` class of the signal on an IO buffer port
/// (nextpnr `make_iob_nets`).
pub(crate) fn iob_net_class(nl: &Netlist, sig: Signal) -> &'static str {
    match sig {
        Signal::Net(n) if nl.nets[n].hier_name == "$PACKER_VCC" => "VCC",
        Signal::Net(n) if nl.nets[n].hier_name == "$PACKER_GND" => "GND",
        _ => "NET",
    }
}

pub(crate) fn rewire_port(
    nl: &mut Netlist,
    cell: CellId,
    port: &str,
    dir: PortDir,
    net: NetId,
) -> Result<(), PackError> {
    nl.disconnect_port(cell, port);
    Ok(nl.connect(cell, port, dir, net)?)
}

/// Copy an input port's net on `cell` to a second port name `dst_port`.
fn copy_cell_port(
    nl: &mut Netlist,
    cell: CellId,
    src_port: &str,
    dst_port: &str,
) -> Result<(), PackError> {
    if let Some(n) = nl.port_net(cell, src_port) {
        rewire_port(nl, cell, dst_port, PortDir::Input, n)?;
    }
    Ok(())
}

/// Remove `[` and `]` from all port names on `cell` (mirrors nextpnr `remove_brackets`).
fn strip_port_brackets(nl: &mut Netlist, cell: CellId) {
    let renames: Vec<(String, String)> = nl.cells[cell]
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
        nl.rename_port(cell, &old, &new);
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
        nl.connect(c, port, PortDir::Output, n)?;
        *slot = Some(n);
        Ok(n)
    }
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
                nl.nets[n].hier_name = canon_name.into();
            }
            Some(canon) => {
                let users = std::mem::take(&mut nl.nets[n].users);
                for u in users {
                    for p in &mut nl.cells[u.cell].ports {
                        if p.port == u.port && p.signal == Signal::Net(n) {
                            p.signal = Signal::Net(canon);
                        }
                    }
                    nl.nets[canon].users.push(u);
                }
                for tp in &mut nl.top_ports {
                    for b in &mut tp.bits {
                        if *b == Signal::Net(n) {
                            *b = Signal::Net(canon);
                        }
                    }
                }
                nl.nets[n].driver = None;
                remove.insert(cid);
            }
        }
    }
    if !remove.is_empty() {
        nl.remove_cells(|c| remove.contains(&c.id));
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
                | "DHCEN"
                | "CLKDIV"
                | "ADC"
                | "DCS"
                | "RAM16SDP4"
                | "rPLL"
                | "PLLVR"
                | "PLLA"
                | "DLL"
                | "DQS"
                | "PINCFG"
                | "GSR"
        ) && !is_gowin_bsram(kind.as_str())
            && !is_gowin_osc(kind.as_str())
            && !is_gowin_dsp(kind.as_str())
            && !is_gowin_iologic(kind.as_str())
        {
            continue;
        }
        let is_bsram = is_gowin_bsram(kind.as_str());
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
            nl.nets[n].users.push(siloom_ir::PinRef {
                cell: CellId(ci as u32),
                port: p.port,
            });
        }
    }
    Ok(consts)
}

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

/// Lower vendor-neutral hard-block macros emitted by `siloom-frontend`
/// (`$siloom_sdp_ram`, `$siloom_dist_ram`, `$siloom_mul`) into Gowin physical primitives
/// (`SDPB`/`SDPX9B`, `RAM16SDP4`, `MULT9X9`/`MULT18X18`).
fn lower_generic_hard_blocks(nl: &mut Netlist) -> Result<(), PackError> {
    use siloom_synth::generic::{GENERIC_DIST_RAM, GENERIC_MUL, GENERIC_SDP_RAM};

    for ci in 0..nl.cells.len() {
        let cid = CellId(ci as u32);
        let kind = nl.interner.resolve(nl.cells[cid].kind).to_owned();
        match kind.as_str() {
            GENERIC_SDP_RAM => {
                let is_x9 = nl.cells[cid]
                    .params
                    .remove("IS_X9")
                    .is_some_and(|v| v == "1");
                let bw = nl.cells[cid]
                    .params
                    .remove("BIT_WIDTH")
                    .unwrap_or_else(|| "1".into());
                let gowin_kind = if is_x9 { "SDPX9B" } else { "SDPB" };
                let sym = nl.interner.intern(gowin_kind);
                let cell = &mut nl.cells[cid];
                cell.kind = sym;
                cell.params.insert("BIT_WIDTH_0".into(), bw.clone());
                cell.params.insert("BIT_WIDTH_1".into(), bw);
                cell.params
                    .entry("READ_MODE".into())
                    .or_insert_with(|| "0".into());
                cell.params
                    .entry("BLK_SEL_0".into())
                    .or_insert_with(|| "000".into());
                cell.params
                    .entry("BLK_SEL_1".into())
                    .or_insert_with(|| "000".into());
                cell.params
                    .entry("RESET_MODE".into())
                    .or_insert_with(|| "SYNC".into());
            }
            GENERIC_DIST_RAM => {
                let sym = nl.interner.intern("RAM16SDP4");
                nl.cells[cid].kind = sym;
            }
            GENERIC_MUL => {
                let a_w: usize = nl.cells[cid]
                    .params
                    .remove("A_WIDTH")
                    .and_then(|v| v.parse().ok())
                    .unwrap_or(18);
                let b_w: usize = nl.cells[cid]
                    .params
                    .remove("B_WIDTH")
                    .and_then(|v| v.parse().ok())
                    .unwrap_or(18);
                nl.cells[cid].params.remove("OUT_WIDTH");
                let gowin_kind = if a_w <= 9 && b_w <= 9 {
                    "MULT9X9"
                } else {
                    "MULT18X18"
                };
                let sym = nl.interner.intern(gowin_kind);
                {
                    let cell = &mut nl.cells[cid];
                    cell.kind = sym;
                    for reg_p in [
                        "AREG",
                        "BREG",
                        "OUT_REG",
                        "PIPE_REG",
                        "ASIGN_REG",
                        "BSIGN_REG",
                        "ASEL_REG",
                        "BSEL_REG",
                    ] {
                        cell.params
                            .entry(reg_p.into())
                            .or_insert_with(|| "0".into());
                    }
                    cell.params
                        .entry("MULT_RESET_MODE".into())
                        .or_insert_with(|| "SYNC".into());
                }
                let zero = Signal::Const(siloom_ir::ConstBit::Zero);
                for ctrl in ["ASIGN", "BSIGN", "ASEL", "BSEL", "CLK", "CE", "RESET"] {
                    let has_port = nl.cells[cid]
                        .ports
                        .iter()
                        .any(|p| nl.interner.resolve(p.port) == ctrl);
                    if !has_port {
                        nl.connect_signal(cid, ctrl, PortDir::Input, zero)
                            .map_err(|e| PackError::Failed(e.to_string()))?;
                    }
                }
            }
            _ => {}
        }
    }
    Ok(())
}

/// Lower primitives that are another primitive in disguise: a `ROM16` is a
/// LUT, and a latch is a flip-flop with a mode bit.
///
/// Timing treats a latch as a flip-flop that captures when the gate opens. That
/// is safe for setup, but hold is not checked at the closing edge.
fn lower_aliases(nl: &mut Netlist) -> Result<(), PackError> {
    for ci in 0..nl.cells.len() {
        let cell = CellId(ci as u32);
        let kind = nl.cell_kind(cell).to_owned();
        if kind == "ROM16" {
            let params = &mut nl.cells[cell].params;
            let init = params.remove("INIT_0").unwrap_or_else(|| "0".repeat(16));
            params.insert("INIT".into(), init);
            for i in 0..4 {
                nl.rename_port(cell, &format!("AD[{i}]"), &format!("I{i}"));
            }
            nl.rename_port(cell, "DO", "F");
            nl.cells[cell].kind = nl.interner.intern("LUT4");
        } else if let Some(suffix) = kind.strip_prefix("DL")
            && is_gowin_dff(&format!("DFF{suffix}"))
            && !suffix.contains(['R', 'S'])
        {
            // Older libraries name the gate `G`.
            nl.rename_port(cell, "G", "CLK");
            nl.cells[cell].attrs.insert("LATCH".into(), "1".into());
            nl.cells[cell].kind = nl.interner.intern(&format!("DFF{suffix}"));
        }
    }
    nl.check_consistency()?;
    Ok(())
}

/// Mutable state threaded through the [`GowinPacker::pack`] phases.
struct PackState {
    nl: Netlist,
    consts: ConstNets,
    fixed_bels: BTreeMap<CellId, BelId>,
    clusters: Vec<RelativeCluster>,
    /// CST ports matched by a top-level port, for [`GowinPacker::check_cst_coverage`].
    matched_cst: FxHashSet<String>,
}

/// Cells sorted by kind in [`GowinPacker::classify_cells`] for the later phases.
#[derive(Default)]
struct CellsByKind {
    dff: Vec<CellId>,
    alu: Vec<CellId>,
    bsram: Vec<CellId>,
    pll: Vec<CellId>,
    osc: Vec<CellId>,
    dsp: Vec<CellId>,
    ram16: Vec<CellId>,
    dll: Vec<CellId>,
    dqs: Vec<CellId>,
    dhcen: Vec<CellId>,
    dcs: Vec<CellId>,
    iologic: Vec<CellId>,
    /// IO pad BEL of each `DQS` whose `DQSIN` taps a pad net.
    dqs_pad_bel: FxHashMap<CellId, BelId>,
    diff_n_companions: Vec<DiffNCompanion>,
    has_gsr: bool,
    has_pincfg: bool,
}

/// Packing phases, in the order [`GowinPacker::pack`] runs them.
impl GowinPacker<'_> {
    /// Route unpaired DFF `D` inputs via `SEL{i} -> XD{i}` (`--ff-d-from-sel`;
    /// GW5A only).
    fn use_ff_d_from_sel(&self) -> bool {
        self.cst.ff_d_from_sel && self.device.family() == GowinFamily::Gw5a
    }

    /// Cells named by `INS_LOC`, using the same hierarchical suffix / slash-to-dot
    /// matcher as [`Self::apply_ins_locs`].
    fn ins_loc_cells(&self, nl: &Netlist) -> FxHashSet<CellId> {
        self.cst
            .ins_locs
            .keys()
            .flat_map(|inst| {
                let dot_inst = inst.replace('/', ".");
                let slash_suffix = format!("/{inst}");
                let dot_suffix = format!(".{dot_inst}");
                nl.cells
                    .iter()
                    .filter(move |c| {
                        c.hier_name == *inst
                            || c.hier_name == dot_inst
                            || c.hier_name.ends_with(&slash_suffix)
                            || c.hier_name.ends_with(&dot_suffix)
                    })
                    .map(|c| c.id)
            })
            .collect()
    }

    /// Sort cells into per-kind buckets for the later phases, failing closed on
    /// unsupported primitives and constants, and lock IO buffers, `GSR`, `PINCFG`
    /// and constant drivers to their BELs.
    fn classify_cells(&self, st: &mut PackState) -> Result<CellsByKind, PackError> {
        // Map top-port net -> (top-port name, direction) for matching IBUF/OBUF to CST IO_LOC.
        let mut port_net_to_info: FxHashMap<NetId, (String, PortDir)> = FxHashMap::default();
        for tp in &st.nl.top_ports {
            for (bit_idx, sig) in tp.bits.iter().enumerate() {
                if let Signal::Net(nid) = *sig {
                    port_net_to_info.insert(nid, (tp.bit_name(bit_idx), tp.dir));
                }
            }
        }

        let mut cells = CellsByKind::default();
        for ci in 0..st.nl.cells.len() {
            let cell = &st.nl.cells[ci];
            let cell_id = cell.id;
            let kind = st.nl.interner.resolve(cell.kind).to_owned();
            // Fail closed on literal constants outside supported primitives (lowered in `normalize_constants`).
            for p in &cell.ports {
                if let Signal::Const(cb) = p.signal {
                    return Err(PackError::Failed(format!(
                        "unsupported constant {cb:?} on {kind} `{}` port `{}`",
                        cell.hier_name,
                        st.nl.interner.resolve(p.port)
                    )));
                }
            }
            match kind.as_str() {
                "LUT1" | "LUT2" | "LUT3" | "LUT4" => {}
                "BUFG" => {}
                k if gowin_mux_level(k).is_some() => {}
                "ALU" => cells.alu.push(cell_id),
                k if is_gowin_bsram(k) => cells.bsram.push(cell_id),
                "rPLL" | "PLLVR" | "PLLA" => cells.pll.push(cell_id),
                "CLKDIV" => {
                    if clkdiv_ratio(&cell.params).is_none() {
                        return Err(PackError::Failed(format!(
                            "CLKDIV `{}` has an unsupported DIV_MODE",
                            cell.hier_name
                        )));
                    }
                }
                "DCS" => cells.dcs.push(cell_id),
                "ADC" => self.pack_adc(st, cell_id)?,
                "DLL" => cells.dll.push(cell_id),
                "DQS" => cells.dqs.push(cell_id),
                "DHCEN" => cells.dhcen.push(cell_id),
                k if is_gowin_iologic(k) => cells.iologic.push(cell_id),
                k if is_gowin_osc(k) => cells.osc.push(cell_id),
                k if is_gowin_dsp(k) => cells.dsp.push(cell_id),
                "RAM16SDP4" => cells.ram16.push(cell_id),
                "PINCFG" => {
                    cells.has_pincfg = true;
                    if let Some(bel) = (0..self.device.num_bels())
                        .map(|i| BelId(i as u32))
                        .find(|&b| self.device.bel_kind(b) == Some("PINCFG"))
                    {
                        st.fixed_bels.insert(cell_id, bel);
                    }
                }
                "GSR" => {
                    cells.has_gsr = true;
                    if let Some(bel) = (0..self.device.num_bels())
                        .map(|i| BelId(i as u32))
                        .find(|&b| self.device.bel_kind(b) == Some("GSR"))
                    {
                        st.fixed_bels.insert(cell_id, bel);
                    }
                }
                "VCC" | "GND" => {
                    let bel = self.const_bel(&kind)?;
                    st.fixed_bels.insert(cell_id, bel);
                }
                k if is_gowin_dff(k) => {
                    cells.dff.push(cell_id);
                }
                "IBUF" | "OBUF" | "IOBUF" | "TBUF" | "ELVDS_IBUF" | "ELVDS_OBUF" | "ELVDS_TBUF"
                | "TLVDS_IBUF" | "TLVDS_IBUF_ADC" | "TLVDS_OBUF" | "TLVDS_TBUF" => {
                    self.lock_io_buffer(st, ci, &kind, &port_net_to_info, &mut cells)?;
                }
                other => {
                    return Err(PackError::UnsupportedPrimitive(
                        other.to_owned(),
                        "gowin".into(),
                    ));
                }
            }
        }

        Ok(cells)
    }

    /// Name the pins of the ADC and record the analog inputs that the
    /// constraints select. No net connects the two.
    fn pack_adc(&self, st: &mut PackState, cell: CellId) -> Result<(), PackError> {
        strip_port_brackets(&mut st.nl, cell);
        for (i, (bus, pair)) in self.cst.adc_sources.iter().enumerate() {
            let pad = self.device.pin_bel(&format!("{pair}A"))?;
            let at = self.device.bel_coord(pad).ok_or_else(|| {
                PackError::Failed(format!("USE_ADC_SRC {pair} is not a pad pair"))
            })?;
            st.nl.cells[cell]
                .attrs
                .insert(format!("ADC_IO_{i}"), format!("{bus}/X{}Y{}", at.x, at.y));
        }
        Ok(())
    }

    /// Lock an IO buffer (`IBUF`/`OBUF`/`IOBUF`/`TBUF`, plus explicit `ELVDS_*`/`TLVDS_*`)
    /// to its `IO_LOC` pin, validate its pad nets, set up differential pairs, and
    /// detach the pads from fabric routing.
    fn lock_io_buffer(
        &self,
        st: &mut PackState,
        ci: usize,
        kind: &str,
        port_net_to_info: &FxHashMap<NetId, (String, PortDir)>,
        cells: &mut CellsByKind,
    ) -> Result<(), PackError> {
        let cell = &st.nl.cells[ci];
        let cell_id = cell.id;
        let (base_kind, explicit_diff_type, pad_port, pad_n_port, expected_dir, pad_is_user) =
            match kind {
                "IBUF" => ("IBUF", None, "I", None, PortDir::Input, true),
                "OBUF" => ("OBUF", None, "O", None, PortDir::Output, false),
                "TBUF" => ("TBUF", None, "O", None, PortDir::Output, false),
                "IOBUF" => ("IOBUF", None, "IO", None, PortDir::Inout, true),
                "ELVDS_IBUF" | "TLVDS_IBUF" | "TLVDS_IBUF_ADC" => {
                    ("IBUF", Some(kind), "I", Some("IB"), PortDir::Input, true)
                }
                "ELVDS_OBUF" | "TLVDS_OBUF" => {
                    ("OBUF", Some(kind), "O", Some("OB"), PortDir::Output, false)
                }
                "ELVDS_TBUF" | "TLVDS_TBUF" => {
                    ("TBUF", Some(kind), "O", Some("OB"), PortDir::Output, false)
                }
                _ => unreachable!(),
            };
        let pad_net = cell
            .ports
            .iter()
            .find(|p| st.nl.interner.resolve(p.port) == pad_port)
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
        let pad_n_net = if let Some(n_port) = pad_n_port {
            let net = cell
                .ports
                .iter()
                .find(|p| st.nl.interner.resolve(p.port) == n_port)
                .and_then(|p| match p.signal {
                    Signal::Net(n) => Some(n),
                    _ => None,
                })
                .ok_or_else(|| {
                    PackError::Failed(format!(
                        "{kind} `{}` missing negative pad net on port `{n_port}`",
                        cell.hier_name
                    ))
                })?;
            Some((n_port, net))
        } else {
            None
        };
        // Validate that the pad net has ONLY this buffer terminal (plus optional
        // hardwired `DQS.DQSIN` taps) before excluding it from fabric routing.
        let ninfo = &st.nl.nets[pad_net];
        let mut dqs_taps: Vec<CellId> = Vec::new();
        let valid_pad_net = if pad_is_user {
            let mut saw_self = false;
            let mut all_ok = ninfo.driver.is_none();
            for u in &ninfo.users {
                if u.cell == cell_id {
                    saw_self = true;
                } else if st.nl.cell_kind(u.cell) == "DQS"
                    && st.nl.interner.resolve(u.port) == "DQSIN"
                {
                    dqs_taps.push(u.cell);
                } else {
                    all_ok = false;
                }
            }
            all_ok && saw_self
        } else {
            ninfo.users.is_empty() && ninfo.driver.as_ref().is_some_and(|d| d.cell == cell_id)
        };
        if !valid_pad_net {
            return Err(PackError::Failed(format!(
                "pad net `{}` on {kind} `{}` has unexpected extra fabric connections",
                ninfo.hier_name, cell.hier_name
            )));
        }

        let (port_name, port_dir) = port_net_to_info.get(&pad_net).ok_or_else(|| {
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
        st.matched_cst.insert(port_name.clone());
        let bel = self.device.pin_bel(pin)?;
        if st.fixed_bels.values().any(|&b| b == bel) {
            return Err(PackError::Failed(format!(
                "duplicate IO_LOC pin `{pin}` for port `{port_name}`"
            )));
        }
        st.fixed_bels.insert(cell_id, bel);
        for dqs_cid in dqs_taps {
            cells.dqs_pad_bel.insert(dqs_cid, bel);
        }

        if let Some(io_attrs) = self.cst.port_attrs.get(&port_name) {
            let cell_attrs = &mut st.nl.cells[ci].attrs;
            for (k, v) in io_attrs {
                cell_attrs.insert(k.clone(), v.clone());
            }
        }

        // For explicit `ELVDS_*`/`TLVDS_*` primitives, always validate that the
        // negative pad net has exclusive ownership and is a top-level port with the
        // expected direction before resolving CST pins or detaching it.
        let explicit_n_port_name: Option<String> = if let Some((n_port, n_net)) = pad_n_net {
            let n_ninfo = &st.nl.nets[n_net];
            let valid_n_pad = if pad_is_user {
                n_ninfo.driver.is_none()
                    && n_ninfo.users.len() == 1
                    && n_ninfo.users[0].cell == cell_id
                    && st.nl.interner.resolve(n_ninfo.users[0].port) == n_port
            } else {
                n_ninfo.users.is_empty()
                    && n_ninfo.driver.as_ref().is_some_and(|d| {
                        d.cell == cell_id && st.nl.interner.resolve(d.port) == n_port
                    })
            };
            if !valid_n_pad {
                return Err(PackError::Failed(format!(
                    "negative pad net `{}` on {kind} `{}` has unexpected extra fabric connections",
                    n_ninfo.hier_name, st.nl.cells[ci].hier_name
                )));
            }
            let (n_port_name, n_port_dir) = port_net_to_info.get(&n_net).ok_or_else(|| {
                PackError::Failed(format!(
                    "{kind} `{}` negative pad net {:?} is not a top-level port",
                    st.nl.cells[ci].hier_name, n_net
                ))
            })?;
            if *n_port_dir != expected_dir {
                return Err(PackError::Failed(format!(
                    "{kind} `{}` negative top port `{n_port_name}` has direction {:?} (expected {:?})",
                    st.nl.cells[ci].hier_name, n_port_dir, expected_dir
                )));
            }
            Some(n_port_name.clone())
        } else {
            None
        };

        // Resolve differential N pin either from `IO_LOC "<p>" P,N;` or from the
        // explicit `IB`/`OB`/`IOB` top port on `ELVDS_*`/`TLVDS_*` primitives.
        let resolved_pin_n: Option<String> = if let Some(pin_n) =
            self.cst.port_to_pin_n.get(&port_name)
        {
            if let Some(ref n_port_name) = explicit_n_port_name
                && let Some(separate_n_pin) = self.cst.port_to_pin.get(n_port_name)
            {
                if separate_n_pin != pin_n {
                    return Err(PackError::Failed(format!(
                        "{kind} `{}` conflicting CST N pins: `{pin_n}` (from `{port_name}`) vs `{separate_n_pin}` (from `{n_port_name}`)",
                        st.nl.cells[ci].hier_name
                    )));
                }
                st.matched_cst.insert(n_port_name.clone());
            }
            Some(pin_n.clone())
        } else if let Some(ref n_port_name) = explicit_n_port_name {
            let n_pin = self.cst.port_to_pin.get(n_port_name).ok_or_else(|| {
                PackError::Failed(format!(
                    "missing CST IO_LOC for negative port `{n_port_name}`"
                ))
            })?;
            st.matched_cst.insert(n_port_name.clone());
            Some(n_pin.clone())
        } else {
            None
        };

        if let Some(pin_n) = resolved_pin_n {
            let companion = self.make_diff_pair(
                st,
                ci,
                (bel, pin, &pin_n),
                &port_name,
                (base_kind, explicit_diff_type),
            )?;
            cells.diff_n_companions.push(companion);
        }

        if let Some((n_port, _)) = pad_n_net {
            st.nl.disconnect_port(cell_id, n_port);
        }
        // The P pad port stays on its top-port net (`Arch::is_pad_pin`), so the net
        // keeps the matching terminal. The router skips nets without a driver or users.
        Ok(())
    }

    /// Turn IO buffer `ci` locked at `bel` into the `P` side of a differential
    /// pair on pins `(pin, pin_n)`, validating the `IOBA`/`IOBB` mate pair and the
    /// `ELVDS`/`TLVDS` flavor, and return the `N`-side companion cell to place.
    fn make_diff_pair(
        &self,
        st: &mut PackState,
        ci: usize,
        (bel, pin, pin_n): (BelId, &str, &str),
        port_name: &str,
        (base_kind, explicit_diff_type): (&str, Option<&str>),
    ) -> Result<DiffNCompanion, PackError> {
        let bel_n = self.device.pin_bel(pin_n)?;
        let coord_p = self.device.bel_coord(bel);
        let coord_n = self.device.bel_coord(bel_n);
        let name_p = self.device.bel_name(bel);
        let name_n = self.device.bel_name(bel_n);
        if coord_p != coord_n || name_p != "IOBA" || name_n != "IOBB" {
            return Err(PackError::Failed(format!(
                "differential IO_LOC `{pin},{pin_n}` for port `{port_name}` is not a valid IOBA/IOBB mate pair (got `{name_p}` at {coord_p:?} and `{name_n}` at {coord_n:?})"
            )));
        }
        if st.fixed_bels.values().any(|&b| b == bel_n) {
            return Err(PackError::Failed(format!(
                "differential N pin `{pin_n}` for port `{port_name}` is already occupied"
            )));
        }
        let use_tlvds = if let Some(is_true_lvds) = self.device.iob_diff_is_true_lvds(bel) {
            is_true_lvds
        } else if self.device.has_diff_iob_metadata() {
            return Err(PackError::Failed(format!(
                "differential IO_LOC `{pin},{pin_n}` for port `{port_name}` is not a differential-capable IOB pair"
            )));
        } else {
            st.nl.cells[ci]
                .attrs
                .get("IO_TYPE")
                .is_some_and(|t| is_true_lvds_io_type(t))
        };
        let diff_type = if let Some(explicit) = explicit_diff_type {
            if let Some(is_true_lvds) = self.device.iob_diff_is_true_lvds(bel) {
                let explicit_is_tlvds = explicit.starts_with("TLVDS_");
                if explicit_is_tlvds != is_true_lvds {
                    return Err(PackError::Failed(format!(
                        "{explicit} `{}` on pin `{pin}` contradicts physical IOB diff capability (is_true_lvds={is_true_lvds})",
                        st.nl.cells[ci].hier_name
                    )));
                }
            }
            explicit
        } else {
            match (base_kind, use_tlvds) {
                ("OBUF", true) => "TLVDS_OBUF",
                ("IOBUF", true) => "TLVDS_IOBUF",
                ("TBUF", true) => "TLVDS_TBUF",
                ("IBUF", true) => "TLVDS_IBUF",
                ("OBUF", false) => "ELVDS_OBUF",
                ("IOBUF", false) => "ELVDS_IOBUF",
                ("TBUF", false) => "ELVDS_TBUF",
                ("IBUF", false) => "ELVDS_IBUF",
                _ => unreachable!(),
            }
        };
        if explicit_diff_type.is_some() {
            let base_sym = st.nl.interner.intern(base_kind);
            st.nl.cells[ci].kind = base_sym;
        }
        st.nl.cells[ci].params.insert("DIFF".into(), "P".into());
        st.nl.cells[ci]
            .params
            .insert("DIFF_TYPE".into(), diff_type.into());
        let n_hier = format!("{}$diff_n", st.nl.cells[ci].hier_name);
        let n_attrs = st.nl.cells[ci].attrs.clone();
        Ok(DiffNCompanion {
            hier_name: n_hier,
            kind: base_kind.to_owned(),
            bel_n,
            diff_type: diff_type.to_owned(),
            attrs: n_attrs,
        })
    }

    /// Materialize and lock companion N-side `IOBB` cells for differential `IO_LOC` pairs.
    fn place_diff_companions(
        &self,
        st: &mut PackState,
        diff_n_companions: Vec<DiffNCompanion>,
    ) -> Result<(), PackError> {
        for comp in diff_n_companions {
            if st.fixed_bels.values().any(|&b| b == comp.bel_n) {
                return Err(PackError::Failed(format!(
                    "differential companion BEL for `{}` is already occupied",
                    comp.hier_name
                )));
            }
            let n_cid = st.nl.add_cell(comp.hier_name, &comp.kind);
            let n_cell = &mut st.nl.cells[n_cid];
            n_cell.params.insert("DIFF".into(), "N".into());
            n_cell.params.insert("DIFF_TYPE".into(), comp.diff_type);
            n_cell.attrs = comp.attrs;
            st.fixed_bels.insert(n_cid, comp.bel_n);
        }

        Ok(())
    }

    /// Apply `INS_LOC` instance placement constraints strictly (exactly one match, a
    /// legal site, no conflict with `IO_LOC` or other placement locks).
    fn apply_ins_locs(&self, st: &mut PackState) -> Result<(), PackError> {
        for (inst, site) in &self.cst.ins_locs {
            let dot_inst = inst.replace('/', ".");
            let matches: Vec<CellId> = st
                .nl
                .cells
                .iter()
                .filter(|c| {
                    c.hier_name == *inst
                        || c.hier_name == dot_inst
                        || c.hier_name.ends_with(&format!("/{inst}"))
                        || c.hier_name.ends_with(&format!(".{dot_inst}"))
                })
                .map(|c| c.id)
                .collect();
            let cid = match matches.as_slice() {
                [] => {
                    return Err(PackError::Failed(format!(
                        "INS_LOC `{inst}` -> `{site}` matched no cell in netlist"
                    )));
                }
                [only] => *only,
                many => {
                    return Err(PackError::Failed(format!(
                        "INS_LOC `{inst}` -> `{site}` is ambiguous ({} matching cells)",
                        many.len()
                    )));
                }
            };
            let kind = st.nl.interner.resolve(st.nl.cells[cid].kind).to_owned();
            let bel = resolve_ins_loc_bel(self.device, &kind, site).ok_or_else(|| {
                PackError::Failed(format!(
                    "INS_LOC `{inst}` ({kind}) cannot be placed at `{site}`"
                ))
            })?;
            if let Some(&existing) = st.fixed_bels.get(&cid) {
                if existing != bel {
                    return Err(PackError::Failed(format!(
                        "INS_LOC `{inst}` -> `{site}` conflicts with existing placement lock"
                    )));
                }
            } else if st.fixed_bels.values().any(|&b| b == bel) {
                return Err(PackError::Failed(format!(
                    "INS_LOC `{inst}` -> `{site}` targets an already occupied BEL"
                )));
            } else {
                st.fixed_bels.insert(cid, bel);
            }
        }

        Ok(())
    }

    /// Pack BSRAM, PLL, oscillator, DSP, RAM16, DLL, DQS and IOLOGIC cells (may create
    /// `$PACKER_VCC`/`$PACKER_GND`), lock `DHCEN`s, and drop LUTs absorbed into IOLOGIC.
    fn pack_hard_blocks(
        &self,
        st: &mut PackState,
        cells: &mut CellsByKind,
    ) -> Result<(), PackError> {
        // Pack BSRAM (`SP`/`SDP`), `rPLL`, `OSC*`, and DSP cells (may create `$PACKER_VCC`/`$PACKER_GND`).
        for bsram in std::mem::take(&mut cells.bsram) {
            pack_bsram_cell(&mut st.nl, &mut st.consts, bsram, self.device)?;
        }
        for pll in std::mem::take(&mut cells.pll) {
            pack_pll_cell(&mut st.nl, &st.consts, pll)?;
        }
        for osc in std::mem::take(&mut cells.osc) {
            pack_osc_cell(&mut st.nl, osc)?;
        }
        let mut dsp5a = Vec::new();
        for dsp in std::mem::take(&mut cells.dsp) {
            if is_gowin_dsp5a(st.nl.cell_kind(dsp)) {
                dsp5a.push(dsp);
            } else {
                pack_dsp_cell(&mut st.nl, &mut st.consts, dsp)?;
            }
        }
        dsp5a::pack(
            &mut st.nl,
            &st.consts,
            dsp5a,
            self.device,
            &mut st.fixed_bels,
            &mut st.clusters,
        )?;
        for ram16 in std::mem::take(&mut cells.ram16) {
            pack_ram16_cell(&mut st.nl, ram16)?;
        }
        for dll in std::mem::take(&mut cells.dll) {
            pack_dll_cell(&mut st.nl, dll, self.device)?;
        }
        let mut used_dqs_bels: FxHashSet<BelId> = FxHashSet::default();
        let mut dqs_cell_info: FxHashMap<CellId, (u32, NetId)> = FxHashMap::default();
        let mut dll_to_dqs_coords: FxHashMap<CellId, Vec<siloom_physdb::TileCoord>> =
            FxHashMap::default();
        for &dqs in &cells.dqs {
            let info = pack_dqs_cell_place_and_validate(
                &mut st.nl,
                &st.consts,
                dqs,
                cells.dqs_pad_bel.get(&dqs).copied(),
                self.device,
                &mut st.fixed_bels,
                &mut used_dqs_bels,
                &mut dll_to_dqs_coords,
            )?;
            dqs_cell_info.insert(dqs, info);
        }
        lock_dll_for_dqs_lanes(&st.nl, self.device, &dll_to_dqs_coords, &mut st.fixed_bels)?;
        let mut absorbed_luts: FxHashSet<CellId> = FxHashSet::default();
        for iol in std::mem::take(&mut cells.iologic) {
            if self.device.family() == GowinFamily::Gw5a {
                gearbox::pack(
                    &mut st.nl,
                    &mut st.consts,
                    iol,
                    self.device,
                    &mut st.fixed_bels,
                )?;
                continue;
            }
            pack_iologic_cell(
                &mut st.nl,
                &mut st.consts,
                iol,
                self.device,
                &mut st.fixed_bels,
                &dqs_cell_info,
                &mut absorbed_luts,
            )?;
        }
        for &dqs in &cells.dqs {
            disconnect_dqs_dedicated_ports(&mut st.nl, dqs);
        }
        self.lock_dhcens(st, std::mem::take(&mut cells.dhcen))?;
        let selectors = std::mem::take(&mut cells.dcs);
        dcs::pack(
            &mut st.nl,
            &st.consts,
            self.device,
            selectors,
            &mut st.fixed_bels,
        )?;
        if !absorbed_luts.is_empty() {
            let remap = st.nl.remove_cells(|c| absorbed_luts.contains(&c.id));
            st.fixed_bels = std::mem::take(&mut st.fixed_bels)
                .into_iter()
                .filter_map(|(c, b)| Some((remap[c.0 as usize]?, b)))
                .collect();
            cells.alu = std::mem::take(&mut cells.alu)
                .into_iter()
                .filter_map(|c| remap[c.0 as usize])
                .collect();
            cells.dff = std::mem::take(&mut cells.dff)
                .into_iter()
                .filter_map(|c| remap[c.0 as usize])
                .collect();
        }
        Ok(())
    }

    /// Lock each `DHCEN` cell to an unused `DHCEN` BEL whose `CLKOUT` wire can reach
    /// all of its already-locked HCLK sinks (and whose `CLKIN` is reachable from any
    /// locked `CLKIN` driver such as an `rPLL`).
    ///
    /// Per Gowin UG286 Table 4-1, `DHCEN.CE` is active-low (CE=0 passes CLKIN,
    /// CE=1 stops HCLK), matching the hardware `HCLKCIBSTOP*` polarity directly; no
    /// polarity inversion is needed.
    fn lock_dhcens(&self, st: &mut PackState, dhcen_cells: Vec<CellId>) -> Result<(), PackError> {
        if dhcen_cells.is_empty() {
            return Ok(());
        }
        const DHCEN_OUT_MAX_HOPS: usize = 6;
        const DHCEN_IN_MAX_HOPS: usize = 4;

        let mut used_dhcen: FxHashSet<BelId> = st.fixed_bels.values().copied().collect();
        let all_dhcen: Vec<BelId> = (0..self.device.num_bels())
            .map(|i| BelId(i as u32))
            .filter(|&b| self.device.bel_kind(b) == Some("DHCEN"))
            .collect();
        let reachable =
            |start: WireId, targets: &[WireId], max_hops: usize, clock_only: bool| -> bool {
                if targets.is_empty() {
                    return true;
                }
                let mut seen: FxHashSet<WireId> = FxHashSet::default();
                let mut q = std::collections::VecDeque::new();
                seen.insert(start);
                q.push_back((start, 0usize));
                while let Some((w, d)) = q.pop_front() {
                    if d >= max_hops {
                        continue;
                    }
                    if let Some(pips) = self.device.wire_downhill_pips(w) {
                        for &pid in pips {
                            if clock_only && !self.device.pip_is_clock(pid) {
                                continue;
                            }
                            if let Some(nw) = self.device.pip_dst(pid)
                                && seen.insert(nw)
                            {
                                q.push_back((nw, d + 1));
                            }
                        }
                    }
                }
                targets.iter().all(|t| seen.contains(t))
            };

        // Compute compatible candidate BELs for each unlocked DHCEN and assign
        // most-constrained cells first so a constrained DHCEN is not starved.
        let mut pending: Vec<(CellId, Vec<BelId>)> = Vec::new();
        for dhcen in dhcen_cells {
            if st.fixed_bels.contains_key(&dhcen) {
                continue;
            }
            let sink_wires: Vec<WireId> = st
                .nl
                .port_net(dhcen, "CLKOUT")
                .map(|net_id| {
                    st.nl.nets[net_id]
                        .users
                        .iter()
                        .filter_map(|u| {
                            let b = *st.fixed_bels.get(&u.cell)?;
                            let pname = st.nl.interner.resolve(u.port);
                            self.device.bel_pin_wire(b, pname)
                        })
                        .collect()
                })
                .unwrap_or_default();
            let drv_wire: Option<WireId> = st
                .nl
                .port_net(dhcen, "CLKIN")
                .and_then(|net_id| st.nl.nets[net_id].driver.as_ref())
                .and_then(|d| {
                    let b = *st.fixed_bels.get(&d.cell)?;
                    let pname = st.nl.interner.resolve(d.port);
                    self.device.bel_pin_wire(b, pname)
                });
            let find_cands = |clock_only: bool| -> Vec<BelId> {
                all_dhcen
                    .iter()
                    .copied()
                    .filter(|&b| {
                        let Some(w_out) = self.device.bel_pin_wire(b, "CLKOUT") else {
                            return false;
                        };
                        if !reachable(w_out, &sink_wires, DHCEN_OUT_MAX_HOPS, clock_only) {
                            return false;
                        }
                        if let Some(dw) = drv_wire {
                            let Some(w_in) = self.device.bel_pin_wire(b, "CLKIN") else {
                                return false;
                            };
                            if !reachable(dw, &[w_in], DHCEN_IN_MAX_HOPS, clock_only) {
                                return false;
                            }
                        }
                        true
                    })
                    .collect()
            };
            let mut cands = find_cands(true);
            if cands.is_empty() {
                cands = find_cands(false);
            }
            pending.push((dhcen, cands));
        }
        pending.sort_by_key(|(cid, cands)| (cands.len(), *cid));
        for (dhcen, cands) in pending {
            let chosen = cands
                .into_iter()
                .find(|b| !used_dhcen.contains(b))
                .ok_or_else(|| {
                    PackError::Failed(format!(
                        "no compatible DHCEN BEL found for `{}`",
                        st.nl.cells[dhcen].hier_name
                    ))
                })?;
            used_dhcen.insert(chosen);
            st.fixed_bels.insert(dhcen, chosen);
        }
        Ok(())
    }

    /// Add the device-wide cells Gowin requires (`GSR`, `PINCFG`) when the design
    /// has none, and lock the `VCC`/`GND` drivers.
    fn add_required_cells(
        &self,
        st: &mut PackState,
        has_gsr: bool,
        has_pincfg: bool,
    ) -> Result<(), PackError> {
        // Gowin requires a placed & routed GSR cell (`GSRMODE = ACTIVE_LOW`): without GSR,
        // `gowin_pack` leaves GOE disabled; without routing `$PACKER_VCC` to `GSR.GSRI`, the
        // chip stays held in active-low global reset on real silicon.
        if !has_gsr
            && let Some(gsr_bel) = (0..self.device.num_bels())
                .map(|i| BelId(i as u32))
                .find(|&b| self.device.bel_kind(b) == Some("GSR"))
        {
            let vcc = st.consts.get_or_create(&mut st.nl, true)?;
            let gsr_name = if st.nl.cells.iter().any(|c| c.hier_name == "GSR") {
                "$PACKER_GSR"
            } else {
                "GSR"
            };
            let gsr_cell = st.nl.add_cell(gsr_name, "GSR");
            st.nl.connect(gsr_cell, "GSRI", PortDir::Input, vcc)?;
            st.fixed_bels.insert(gsr_cell, gsr_bel);
        }

        // GW5A requires a placed & routed PINCFG cell: all UNK*_VCC pins must be
        // tied to VCC, and I2C/SSPI are tied to VCC + marked in params when released as GPIO.
        if !has_pincfg
            && let Some(pincfg_bel) = (0..self.device.num_bels())
                .map(|i| BelId(i as u32))
                .find(|&b| self.device.bel_kind(b) == Some("PINCFG"))
        {
            let vcc = st.consts.get_or_create(&mut st.nl, true)?;
            let pincfg_cell = st.nl.add_cell("PINCFG", "PINCFG");
            for unk in ["UNK0_VCC", "UNK1_VCC", "UNK2_VCC", "UNK3_VCC", "UNK4_VCC"] {
                if self.device.bel_pin_wire(pincfg_bel, unk).is_some() {
                    st.nl.connect(pincfg_cell, unk, PortDir::Input, vcc)?;
                }
            }
            if self.cst.i2c_as_gpio && self.device.bel_pin_wire(pincfg_bel, "I2C").is_some() {
                st.nl.connect(pincfg_cell, "I2C", PortDir::Input, vcc)?;
                st.nl.cells[pincfg_cell]
                    .params
                    .insert("I2C".into(), "00000000000000000000000000000001".into());
            }
            if self.cst.sspi_as_gpio && self.device.bel_pin_wire(pincfg_bel, "SSPI").is_some() {
                st.nl.connect(pincfg_cell, "SSPI", PortDir::Input, vcc)?;
                st.nl.cells[pincfg_cell]
                    .params
                    .insert("SSPI".into(), "00000000000000000000000000000001".into());
            }
            st.fixed_bels.insert(pincfg_cell, pincfg_bel);
        }

        for (kind, net) in [("VCC", st.consts.vcc), ("GND", st.consts.gnd)] {
            let drv = net.and_then(|n| st.nl.nets[n].driver.as_ref());
            if let Some(drv) = drv
                && let std::collections::btree_map::Entry::Vacant(e) = st.fixed_bels.entry(drv.cell)
            {
                e.insert(self.const_bel(kind)?);
            }
        }

        Ok(())
    }

    /// Pair each remaining DFF with a LUT or mux at (dx=0, dy=0) so it is fed
    /// directly in silicon:
    /// - on GW1N/GW2A, a DFF fed by a `MUX2_LUT5/6/7` root `O` joins the mux's
    ///   cluster at `dz = -15` through the hardware `OF{i} -> DI{i} -> XD{i}` path;
    /// - a DFF fed by a wide-LUT leaf joins that leaf's cluster (`dz + 1`) when the
    ///   CLS shares kind/CLK/CE/LSR;
    /// - otherwise it pairs with its driving LUT1..4 at `dz = +1` if that LUT is
    ///   still unpaired;
    /// - with `ff_d_from_sel` (GW5A), a DFF not driven by `GND` and not
    ///   `INS_LOC`-locked is left unpaired so routing uses `SEL{i} -> XD{i}`;
    /// - otherwise its driving LUT is cloned into the DFF's slot, or, if `D` is not
    ///   driven by a LUT (e.g. a mux `O` without an `OF -> DI` path), a
    ///   pass-through `LUT4` (`F = I3`, `INIT = 0xFF00`) is inserted.
    fn pair_dffs_with_luts(
        &self,
        st: &mut PackState,
        dff_cells: Vec<CellId>,
        wide_pos: &FxHashMap<CellId, WideLutPos>,
        wide_mux_roots: &FxHashMap<CellId, (usize, u8)>,
    ) -> Result<(), PackError> {
        let use_ff_d_from_sel = self.use_ff_d_from_sel();
        let has_of_to_di = self.device.has_of_to_di();
        let mut paired_luts: FxHashSet<CellId> = FxHashSet::default();
        let mut wide_cls_sigs: FxHashMap<(usize, i16, i16), DffSig> = FxHashMap::default();
        let mut wide_dff_slots: FxHashSet<(usize, i16, i16)> = FxHashSet::default();
        for dff_id in dff_cells {
            // On GW1N/GW2A, a DFF fed directly by a `MUX2_LUT5/6/7` root `O` can pair
            // at `(dx=0, dy=0, dz=-15)` using the hardware `OF{i} -> DI{i} -> XD{i}` path
            // (`REG{i%2}_SD = 0`), avoiding a pass-through LUT1.
            if has_of_to_di
                && let Some((mux_id, cluster_idx, lvl)) = st
                    .nl
                    .port_net(dff_id, "D")
                    .and_then(|d| st.nl.nets[d].driver.as_ref())
                    .filter(|drv| st.nl.interner.resolve(drv.port) == "O")
                    .and_then(|drv| {
                        wide_mux_roots
                            .get(&drv.cell)
                            .map(|&(c, l)| (drv.cell, c, l))
                    })
                    .filter(|(m, _, _)| !paired_luts.contains(m))
            {
                let dff_dz = -15i16;
                let canon_dff_z = match lvl {
                    5 => 1i16,
                    6 => 3i16,
                    _ => 7i16,
                };
                let sig = dff_sig(&st.nl, &st.nl.cells[dff_id]);
                let cls_key = (cluster_idx, 0i16, canon_dff_z / 4);
                let slot_key = (cluster_idx, 0i16, dff_dz);
                if !wide_dff_slots.contains(&slot_key)
                    && wide_cls_sigs.get(&cls_key).is_none_or(|prev| prev == &sig)
                {
                    wide_cls_sigs.insert(cls_key, sig);
                    wide_dff_slots.insert(slot_key);
                    paired_luts.insert(mux_id);
                    st.clusters[cluster_idx]
                        .members
                        .push((dff_id, 0, 0, dff_dz));
                    continue;
                }
            }
            let wide = st
                .nl
                .port_net(dff_id, "D")
                .and_then(|d| st.nl.nets[d].driver.as_ref())
                .filter(|drv| st.nl.interner.resolve(drv.port) == "F")
                .and_then(|drv| wide_pos.get(&drv.cell).map(|p| (drv.cell, *p)))
                .filter(|(lut, p)| !paired_luts.contains(lut) && p.canon_z / 2 < 6);
            if let Some((lut, p)) = wide {
                let sig = dff_sig(&st.nl, &st.nl.cells[dff_id]);
                let key = (p.cluster, p.dx, p.canon_z / 4);
                let slot_key = (p.cluster, p.dx, p.dz + 1);
                if !wide_dff_slots.contains(&slot_key)
                    && wide_cls_sigs.get(&key).is_none_or(|prev| prev == &sig)
                {
                    wide_cls_sigs.insert(key, sig);
                    wide_dff_slots.insert(slot_key);
                    paired_luts.insert(lut);
                    st.clusters[p.cluster]
                        .members
                        .push((dff_id, p.dx, 0, p.dz + 1));
                    continue;
                }
            }
            let (dff_name, d_net) = {
                let dff = &st.nl.cells[dff_id];
                let d_net = st.nl.port_net(dff_id, "D").ok_or_else(|| {
                    PackError::Failed(format!("DFF `{}` missing net on port `D`", dff.hier_name))
                })?;
                (dff.hier_name.clone(), d_net)
            };

            let direct_lut = st.nl.nets[d_net].driver.as_ref().and_then(|drv| {
                let drv_cell = &st.nl.cells[drv.cell];
                let dk = st.nl.interner.resolve(drv_cell.kind);
                let dp = st.nl.interner.resolve(drv.port);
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
            } else if use_ff_d_from_sel
                && Some(d_net) != st.consts.gnd
                && !st.fixed_bels.contains_key(&dff_id)
            {
                // Leave DFF unpaired so the router uses the tile-local `SEL{i} -> XD{i}` bypass.
                // (`SEL{i}` has a `VCC` tie-off in GW5A silicon but no `GND` tie-off, so GND
                // and `INS_LOC`-locked DFFs still use a passthrough LUT.)
                continue;
            } else if let Some((clone_kind, clone_init, clone_inputs)) =
                st.nl.nets[d_net].driver.as_ref().and_then(|drv| {
                    let drv_cell = &st.nl.cells[drv.cell];
                    let dk = st.nl.interner.resolve(drv_cell.kind);
                    let dp = st.nl.interner.resolve(drv.port);
                    if !is_gowin_lut(dk) || dp != "F" {
                        return None;
                    }
                    let init = drv_cell.params.get("INIT")?.clone();
                    let mut inputs: Vec<(String, NetId)> = Vec::new();
                    for p in &drv_cell.ports {
                        if p.dir == PortDir::Input {
                            let Signal::Net(nid) = p.signal else {
                                return None;
                            };
                            inputs.push((st.nl.interner.resolve(p.port).to_owned(), nid));
                        }
                    }
                    Some((dk.to_owned(), init, inputs))
                })
            {
                // Clone the driving LUT into the DFF's own slot instead of inserting
                // a passthrough buffer: same 1-LUT site cost, one fewer logic level
                // and one fewer routing hop on the DFF input.
                let clone_lut = st.nl.add_cell(format!("{dff_name}$clone_lut"), &clone_kind);
                st.nl.cells[clone_lut]
                    .params
                    .insert("INIT".into(), clone_init);
                for (pname, nid) in clone_inputs {
                    st.nl.connect(clone_lut, &pname, PortDir::Input, nid)?;
                }
                let clone_net = st.nl.add_net(format!("{dff_name}$clone_d"));
                rewire_port(&mut st.nl, dff_id, "D", PortDir::Input, clone_net)?;
                st.nl.connect(clone_lut, "F", PortDir::Output, clone_net)?;
                paired_luts.insert(clone_lut);
                clone_lut
            } else {
                // Insert pass-through LUT4 on the fastest input pin (`F = I3`, INIT = 0xFF00)
                // instead of `I0` (`a_f` is ~400 ps slower than `d_f`).
                let pass_lut = st.nl.add_cell(format!("{dff_name}$pass_lut"), "LUT4");
                st.nl.cells[pass_lut]
                    .params
                    .insert("INIT".into(), "1111111100000000".into());
                let pass_net = st.nl.add_net(format!("{dff_name}$pass_d"));
                rewire_port(&mut st.nl, dff_id, "D", PortDir::Input, pass_net)?;
                st.nl.connect(pass_lut, "I3", PortDir::Input, d_net)?;
                st.nl.connect(pass_lut, "F", PortDir::Output, pass_net)?;

                paired_luts.insert(pass_lut);
                pass_lut
            };

            st.clusters.push(RelativeCluster {
                root: root_lut,
                members: vec![(dff_id, 0, 0, 1)],
                require_root_z: None,
            });
        }

        Ok(())
    }

    /// Fail on `IO_LOC`/`IO_PORT` constraints that matched no top-level port.
    fn check_cst_coverage(&self, matched_cst: &FxHashSet<String>) -> Result<(), PackError> {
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

        Ok(())
    }
}

/// Pair DFFs fed by a chained `ALU.SUM` into that ALU's slice (`SUM=F{i} -> XD{i}`) when
/// both DFFs of the CLS share kind/CLK/CE/LSR. Returns the DFFs left unpaired.
fn pair_dffs_with_alus(
    st: &mut PackState,
    dff_cells: Vec<CellId>,
    alu_pos: &FxHashMap<CellId, AluPos>,
) -> Vec<CellId> {
    let mut alu_paired: FxHashSet<CellId> = FxHashSet::default();
    let mut cls_sigs: FxHashMap<(usize, usize, usize), DffSig> = FxHashMap::default();
    let mut remaining_dffs = Vec::with_capacity(dff_cells.len());
    for dff_id in dff_cells {
        let alu = st
            .nl
            .port_net(dff_id, "D")
            .and_then(|d| net_driven_by(&st.nl, d, "ALU", "SUM"))
            .filter(|a| !alu_paired.contains(a));
        let Some((alu, p)) = alu.and_then(|a| alu_pos.get(&a).map(|p| (a, *p))) else {
            remaining_dffs.push(dff_id);
            continue;
        };
        let slice = p.k % ALUS_PER_TILE;
        let dx = p.k / ALUS_PER_TILE;
        let sig = dff_sig(&st.nl, &st.nl.cells[dff_id]);
        let key = (p.cluster, dx, slice / 2);
        if cls_sigs.get(&key).is_some_and(|prev| prev != &sig) {
            remaining_dffs.push(dff_id);
            continue;
        }
        cls_sigs.insert(key, sig);
        alu_paired.insert(alu);
        st.clusters[p.cluster].members.push((
            dff_id,
            dx as i16,
            0,
            (2 * slice + 1) as i16 - ALU0_Z as i16,
        ));
    }

    remaining_dffs
}

impl Packer for GowinPacker<'_> {
    fn family(&self) -> &str {
        "gowin"
    }

    fn pack(&self, netlist: &Netlist, _db: &dyn DeviceView) -> Result<PackedDesign, PackError> {
        let mut nl = netlist.clone();
        lower_generic_hard_blocks(&mut nl)?;
        lower_aliases(&mut nl)?;
        gearbox::unwrap_differential_pads(&mut nl)?;
        let consts = normalize_constants(&mut nl)?;

        // Collect `INS_LOC`-locked cells BEFORE wide-mux / Shannon inference so
        // locked LUTs (including internal cone cells) are never rewritten or absorbed.
        let locked_cells = self.ins_loc_cells(&nl);
        // Infer hardwired `MUX2_LUT5..7` from 2:1 mux LUTs and Shannon-decomposable
        // cones BEFORE collecting CellIds so dead-cell compaction preserves indices.
        infer_gowin_wide_muxes(
            &mut nl,
            &locked_cells,
            self.use_ff_d_from_sel() || self.device.has_of_to_di(),
        )?;
        promote_small_luts_to_fast_pins(&mut nl)?;

        let mut st = PackState {
            nl,
            consts,
            fixed_bels: BTreeMap::new(),
            clusters: Vec::new(),
            matched_cst: FxHashSet::default(),
        };
        let mut cells = self.classify_cells(&mut st)?;
        self.place_diff_companions(&mut st, std::mem::take(&mut cells.diff_n_companions))?;
        self.apply_ins_locs(&mut st)?;
        if self.device.family() == GowinFamily::Gw5a {
            gearbox::pack_registers(&mut st.nl, self.device, &mut st.fixed_bels, &mut cells.dff)?;
        }
        self.pack_hard_blocks(&mut st, &mut cells)?;

        // Wide-LUT `MUX2_LUT5..8` trees (rooted at the widest mux, LUT4 leaves).
        let (wide_pos, wide_mux_roots) = pack_wide_luts(&st.nl, &mut st.clusters)?;
        // ALU carry chains (may create `$PACKER_VCC` and carry-in/out/dummy ALUs).
        let alu_pos = pack_alu_chains(&mut st.nl, &mut st.consts, &cells.alu, &mut st.clusters)?;

        self.add_required_cells(&mut st, cells.has_gsr, cells.has_pincfg)?;
        let unpaired = pair_dffs_with_alus(&mut st, std::mem::take(&mut cells.dff), &alu_pos);
        self.pair_dffs_with_luts(&mut st, unpaired, &wide_pos, &wide_mux_roots)?;
        self.check_cst_coverage(&st.matched_cst)?;
        // Every later stage indexes nets by their driver and users; fail here in
        // every build profile rather than at a debug assert downstream.
        st.nl.check_consistency()?;

        let mut pd = PackedDesign::from_netlist(st.nl);
        pd.fixed_bels = st.fixed_bels;
        pd.clusters = st.clusters;
        Ok(pd)
    }
}

/// Build a candidate with `BUFG` cells on high-fanout clock nets
/// (`>= 4` clock-pin users) when spare `BUFG` BELs exist on the device, skipping
/// nets already driven by a dedicated global clock source (`BUFG`, `DHCEN`, `DCS`,
/// `CLKDIV`, or PLL `CLKOUT*`) or feeding a `BUFG` (matching `nextpnr-himbaechel`).
pub fn promote_global_clocks(device: &dyn GowinDb, nl: &mut Netlist) -> Result<usize, PackError> {
    const MIN_CLOCK_FANOUT: usize = 4;
    let total_bufg_bels = (0..device.num_bels())
        .filter(|&i| device.bel_kind(BelId(i as u32)) == Some("BUFG"))
        .count();
    let existing_bufgs = nl.cells_of_kind("BUFG").count();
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
        let drv_kind = nl.cell_kind(drv.cell);
        let drv_port = nl.interner.resolve(drv.port);
        if matches!(
            drv_kind,
            "BUFG" | "DHCEN" | "DCS" | "CLKDIV" | "GSR" | "VCC" | "GND"
        ) || (matches!(drv_kind, "rPLL" | "PLLVR" | "PLLA") && drv_port.starts_with("CLKOUT"))
        {
            continue;
        }
        // Never double-buffer a net that already feeds an explicit `BUFG`.
        if net.users.iter().any(|u| nl.cell_kind(u.cell) == "BUFG") {
            continue;
        }
        let clk_users = net
            .users
            .iter()
            .filter(|u| {
                let uk = nl.cell_kind(u.cell);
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
        let orig_name = nl.nets[clk_net].hier_name.clone();
        let bufg_name = format!("$PACKER_BUFG_{idx}_{orig_name}");
        let gclk_name = format!("{bufg_name}_O");
        let bufg_cell = nl.add_cell(bufg_name, "BUFG");
        let gclk_net = nl.add_net(gclk_name);
        nl.nets[gclk_net].is_clock = true;
        nl.connect(bufg_cell, "I", PortDir::Input, clk_net)?;
        nl.connect(bufg_cell, "O", PortDir::Output, gclk_net)?;

        // Rewire all clock-pin users of `clk_net` onto `gclk_net`.
        let clk_pins: Vec<(CellId, String)> = nl.nets[clk_net]
            .users
            .iter()
            .filter_map(|u| {
                let uk = nl.cell_kind(u.cell);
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

#[cfg(test)]
mod generic_lowering_tests {
    use super::*;
    use siloom_synth::generic::{GENERIC_DIST_RAM, GENERIC_MUL, GENERIC_SDP_RAM};

    #[test]
    fn lowers_siloom_macros_and_leaves_yosys_mul_untouched() {
        let mut nl = Netlist::new("macro_lower");
        let sdp = nl.add_cell("u_sdp", GENERIC_SDP_RAM);
        nl.cells[sdp].params.insert("BIT_WIDTH".into(), "9".into());
        nl.cells[sdp].params.insert("IS_X9".into(), "1".into());

        let dist = nl.add_cell("u_dist", GENERIC_DIST_RAM);

        let mul = nl.add_cell("u_mul", GENERIC_MUL);
        nl.cells[mul].params.insert("A_WIDTH".into(), "9".into());
        nl.cells[mul].params.insert("B_WIDTH".into(), "9".into());
        nl.cells[mul].params.insert("OUT_WIDTH".into(), "18".into());

        let yosys_mul = nl.add_cell("u_ymul", "$mul");
        nl.cells[yosys_mul]
            .params
            .insert("A_SIGNED".into(), "1".into());

        lower_generic_hard_blocks(&mut nl).unwrap();

        assert_eq!(nl.interner.resolve(nl.cells[sdp].kind), "SDPX9B");
        assert_eq!(nl.cells[sdp].params["BIT_WIDTH_0"], "9");
        assert_eq!(nl.cells[sdp].params["BIT_WIDTH_1"], "9");
        assert_eq!(nl.cells[sdp].params["RESET_MODE"], "SYNC");

        assert_eq!(nl.interner.resolve(nl.cells[dist].kind), "RAM16SDP4");

        assert_eq!(nl.interner.resolve(nl.cells[mul].kind), "MULT9X9");
        assert_eq!(nl.cells[mul].params["MULT_RESET_MODE"], "SYNC");
        assert!(
            nl.cells[mul]
                .ports
                .iter()
                .any(|p| nl.interner.resolve(p.port) == "ASIGN")
        );

        // Coarse Yosys `$mul` must NOT be silently rewritten into a Gowin DSP.
        assert_eq!(nl.interner.resolve(nl.cells[yosys_mul].kind), "$mul");
    }
}
