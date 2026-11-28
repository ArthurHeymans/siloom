//! Gowin FPGA architecture support (Track B smoke: `GW1N-9C` / Tang Nano 9K):
//! - Strict `.gwdb` device graph parser (exported from Apycula) implementing [`DeviceView`].
//! - Strict `.cst` constraint parser (`IO_LOC "port" pin;`).
//! - `GowinArch`, `GowinPacker` (`LUT1..4`, `IBUF`, `OBUF`), and `GowinEmitter`
//!   emitting `gowin_pack`-compatible PNR JSON (`NEXTPNR_BEL` + `ROUTING`).

use serde_json::{Map, Value, json};
use siloom_ir::{CellId, NetId, Netlist, PortDir, Signal};
use siloom_pack::{BitstreamEmitter, EmitError, PackError, Packer};
use siloom_physdb::{
    Arch, BelId, DelayPair, DelayPs, DeviceMeta, DeviceView, PackedDesign, PipId, PlacedRouted,
    RelativeCluster, TileCoord, WireId,
};
use std::collections::{BTreeMap, HashMap, HashSet};
use thiserror::Error;

#[derive(Debug, Error)]
pub enum GowinError {
    #[error("malformed gwdb line {line}: {msg}")]
    DbParse { line: usize, msg: String },
    #[error("CST parse error on line {line}: {msg}")]
    CstParse { line: usize, msg: String },
    #[error("pin `{pin}` not found in package `{pkg}`")]
    UnknownPin { pin: String, pkg: String },
}

#[derive(Debug, Clone)]
pub struct GowinBel {
    pub id: BelId,
    pub kind: String,
    pub name: String, // e.g. "LUT0", "IOBA"
    pub coord: TileCoord,
    pub z: u16,
    pub pins: BTreeMap<String, WireId>,
}

#[derive(Debug, Clone)]
pub struct GowinPip {
    pub src: WireId,
    pub dst: WireId,
    pub tile: TileCoord,
    pub dst_local: String,
    pub src_local: String,
    pub delay: DelayPair,
}

#[derive(Debug, Clone)]
pub struct GowinDevice {
    pub meta: DeviceMeta,
    pub family_code: String,
    pub bels: Vec<GowinBel>,
    pub bel_by_loc_name: HashMap<(u16, u16, String), BelId>,
    pub pin_to_bel: HashMap<String, BelId>,
    pub wire_coords: Vec<TileCoord>,
    pub wire_names: Vec<String>,
    pub wire_downhill: Vec<Vec<PipId>>,
    pub pips: Vec<GowinPip>,
}

impl GowinDevice {
    pub fn from_gwdb(src: &str) -> Result<Self, GowinError> {
        let mut family_code = String::new();
        let mut part = String::new();
        let mut package = String::new();
        let mut speed_grade = String::new();
        let mut width: u16 = 0;
        let mut height: u16 = 0;
        let mut expected_nw: Option<usize> = None;
        let mut expected_nb: Option<usize> = None;
        let mut expected_np: Option<usize> = None;

        let mut wire_coords: Vec<TileCoord> = Vec::new();
        let mut wire_names: Vec<String> = Vec::new();
        let mut wire_downhill: Vec<Vec<PipId>> = Vec::new();
        let mut bels: Vec<GowinBel> = Vec::new();
        let mut bel_by_loc_name: HashMap<(u16, u16, String), BelId> = HashMap::new();
        let mut pin_to_bel: HashMap<String, BelId> = HashMap::new();
        let mut pips: Vec<GowinPip> = Vec::new();

        for (idx, raw) in src.lines().enumerate() {
            let line_no = idx + 1;
            let line = raw.trim();
            if line.is_empty() || line.starts_with('#') {
                continue;
            }
            let toks: Vec<&str> = line.split_whitespace().collect();
            match toks[0] {
                "DEVICE" => {
                    if expected_nw.is_some() {
                        return Err(GowinError::DbParse {
                            line: line_no,
                            msg: "duplicate DEVICE header".into(),
                        });
                    }
                    if toks.len() != 10 {
                        return Err(GowinError::DbParse {
                            line: line_no,
                            msg: "expected DEVICE <fam> <part> <pkg> <speed> <w> <h> <nw> <nb> <np>"
                                .into(),
                        });
                    }
                    family_code = toks[1].to_owned();
                    part = toks[2].to_owned();
                    package = toks[3].to_owned();
                    speed_grade = toks[4].to_owned();
                    width = toks[5].parse().map_err(|_| GowinError::DbParse {
                        line: line_no,
                        msg: "bad width".into(),
                    })?;
                    height = toks[6].parse().map_err(|_| GowinError::DbParse {
                        line: line_no,
                        msg: "bad height".into(),
                    })?;
                    let nw: usize = toks[7].parse().map_err(|_| GowinError::DbParse {
                        line: line_no,
                        msg: "bad num_wires".into(),
                    })?;
                    let nb: usize = toks[8].parse().map_err(|_| GowinError::DbParse {
                        line: line_no,
                        msg: "bad num_bels".into(),
                    })?;
                    let np: usize = toks[9].parse().map_err(|_| GowinError::DbParse {
                        line: line_no,
                        msg: "bad num_pips".into(),
                    })?;
                    expected_nw = Some(nw);
                    expected_nb = Some(nb);
                    expected_np = Some(np);
                    // Cap preallocation to avoid capacity-overflow panics on untrusted headers.
                    let cap_nw = nw.min(1 << 20);
                    let cap_nb = nb.min(1 << 18);
                    let cap_np = np.min(1 << 22);
                    wire_coords.reserve(cap_nw);
                    wire_names.reserve(cap_nw);
                    wire_downhill.reserve(cap_nw);
                    bels.reserve(cap_nb);
                    pips.reserve(cap_np);
                }
                "W" => {
                    if toks.len() != 4 {
                        return Err(GowinError::DbParse {
                            line: line_no,
                            msg: "expected W <x> <y> <name>".into(),
                        });
                    }
                    let x: u16 = toks[1].parse().map_err(|_| GowinError::DbParse {
                        line: line_no,
                        msg: "bad wire x".into(),
                    })?;
                    let y: u16 = toks[2].parse().map_err(|_| GowinError::DbParse {
                        line: line_no,
                        msg: "bad wire y".into(),
                    })?;
                    if x >= width || y >= height {
                        return Err(GowinError::DbParse {
                            line: line_no,
                            msg: format!("wire coord ({x},{y}) out of bounds ({width}x{height})"),
                        });
                    }
                    wire_coords.push(TileCoord { x, y });
                    wire_names.push(toks[3].to_owned());
                    wire_downhill.push(Vec::new());
                }
                "B" => {
                    if toks.len() < 6 {
                        return Err(GowinError::DbParse {
                            line: line_no,
                            msg: "expected B <x> <y> <z> <kind> <name> [pin=wid...]".into(),
                        });
                    }
                    let x: u16 = toks[1].parse().map_err(|_| GowinError::DbParse {
                        line: line_no,
                        msg: "bad bel x".into(),
                    })?;
                    let y: u16 = toks[2].parse().map_err(|_| GowinError::DbParse {
                        line: line_no,
                        msg: "bad bel y".into(),
                    })?;
                    let z: u16 = toks[3].parse().map_err(|_| GowinError::DbParse {
                        line: line_no,
                        msg: "bad bel z".into(),
                    })?;
                    if x >= width || y >= height {
                        return Err(GowinError::DbParse {
                            line: line_no,
                            msg: format!("bel coord ({x},{y}) out of bounds ({width}x{height})"),
                        });
                    }
                    let kind = toks[4].to_owned();
                    let name = toks[5].to_owned();
                    let mut pins = BTreeMap::new();
                    for &pt in &toks[6..] {
                        let (pn, ws) = pt.split_once('=').ok_or_else(|| GowinError::DbParse {
                            line: line_no,
                            msg: format!("bad pin spec `{pt}`"),
                        })?;
                        let wid: u32 = ws.parse().map_err(|_| GowinError::DbParse {
                            line: line_no,
                            msg: format!("bad wire id `{ws}`"),
                        })?;
                        if (wid as usize) >= wire_coords.len() {
                            return Err(GowinError::DbParse {
                                line: line_no,
                                msg: format!("bel pin `{pn}` wire id {wid} out of bounds"),
                            });
                        }
                        if pins.insert(pn.to_owned(), WireId(wid)).is_some() {
                            return Err(GowinError::DbParse {
                                line: line_no,
                                msg: format!("duplicate BEL pin `{pn}` on X{x}Y{y}/{name}"),
                            });
                        }
                    }
                    let id = BelId(bels.len() as u32);
                    if bel_by_loc_name
                        .insert((x, y, name.clone()), id)
                        .is_some()
                    {
                        return Err(GowinError::DbParse {
                            line: line_no,
                            msg: format!("duplicate BEL X{x}Y{y}/{name}"),
                        });
                    }
                    bels.push(GowinBel {
                        id,
                        kind,
                        name,
                        coord: TileCoord { x, y },
                        z,
                        pins,
                    });
                }
                "PIN" => {
                    if toks.len() != 5 {
                        return Err(GowinError::DbParse {
                            line: line_no,
                            msg: "expected PIN <num> <x> <y> <bel_name>".into(),
                        });
                    }
                    let pin = toks[1].to_owned();
                    let x: u16 = toks[2].parse().map_err(|_| GowinError::DbParse {
                        line: line_no,
                        msg: "bad pin x".into(),
                    })?;
                    let y: u16 = toks[3].parse().map_err(|_| GowinError::DbParse {
                        line: line_no,
                        msg: "bad pin y".into(),
                    })?;
                    let bname = toks[4].to_owned();
                    let &bid = bel_by_loc_name.get(&(x, y, bname.clone())).ok_or_else(|| {
                        GowinError::DbParse {
                            line: line_no,
                            msg: format!("PIN `{pin}` references unknown BEL X{x}Y{y}/{bname}"),
                        }
                    })?;
                    if pin_to_bel.insert(pin.clone(), bid).is_some() {
                        return Err(GowinError::DbParse {
                            line: line_no,
                            msg: format!("duplicate PIN `{pin}`"),
                        });
                    }
                }
                "P" => {
                    if toks.len() != 7 {
                        return Err(GowinError::DbParse {
                            line: line_no,
                            msg: "expected P <src> <dst> <x> <y> <dst_local> <src_local>".into(),
                        });
                    }
                    let src = WireId(toks[1].parse().map_err(|_| GowinError::DbParse {
                        line: line_no,
                        msg: "bad pip src".into(),
                    })?);
                    let dst = WireId(toks[2].parse().map_err(|_| GowinError::DbParse {
                        line: line_no,
                        msg: "bad pip dst".into(),
                    })?);
                    let x: u16 = toks[3].parse().map_err(|_| GowinError::DbParse {
                        line: line_no,
                        msg: "bad pip x".into(),
                    })?;
                    let y: u16 = toks[4].parse().map_err(|_| GowinError::DbParse {
                        line: line_no,
                        msg: "bad pip y".into(),
                    })?;
                    if (src.0 as usize) >= wire_coords.len()
                        || (dst.0 as usize) >= wire_coords.len()
                    {
                        return Err(GowinError::DbParse {
                            line: line_no,
                            msg: format!("pip wire id out of bounds ({src:?} -> {dst:?})"),
                        });
                    }
                    if x >= width || y >= height {
                        return Err(GowinError::DbParse {
                            line: line_no,
                            msg: format!("pip coord ({x},{y}) out of bounds ({width}x{height})"),
                        });
                    }
                    let pid = PipId(pips.len() as u32);
                    pips.push(GowinPip {
                        src,
                        dst,
                        tile: TileCoord { x, y },
                        dst_local: toks[5].to_owned(),
                        src_local: toks[6].to_owned(),
                        delay: DelayPair {
                            min: DelayPs(200),
                            max: DelayPs(300),
                        },
                    });
                    wire_downhill[src.0 as usize].push(pid);
                }
                other => {
                    return Err(GowinError::DbParse {
                        line: line_no,
                        msg: format!("unexpected gwdb record `{other}`"),
                    });
                }
            }
        }

        let nw = expected_nw.ok_or_else(|| GowinError::DbParse {
            line: 1,
            msg: "missing DEVICE header".into(),
        })?;
        let nb = expected_nb.unwrap();
        let np = expected_np.unwrap();
        if wire_coords.len() != nw || bels.len() != nb || pips.len() != np {
            return Err(GowinError::DbParse {
                line: 1,
                msg: format!(
                    "header count mismatch: got ({},{},{}) expected ({nw},{nb},{np})",
                    wire_coords.len(),
                    bels.len(),
                    pips.len()
                ),
            });
        }

        Ok(Self {
            meta: DeviceMeta {
                family: "gowin".into(),
                part,
                package,
                speed_grade,
                source_version: format!("apycula-{family_code}"),
                width,
                height,
            },
            family_code,
            bels,
            bel_by_loc_name,
            pin_to_bel,
            wire_coords,
            wire_names,
            wire_downhill,
            pips,
        })
    }

    pub fn pin_bel(&self, pin: &str) -> Result<BelId, GowinError> {
        self.pin_to_bel
            .get(pin)
            .copied()
            .ok_or_else(|| GowinError::UnknownPin {
                pin: pin.to_owned(),
                pkg: self.meta.package.clone(),
            })
    }
}

impl DeviceView for GowinDevice {
    fn meta(&self) -> &DeviceMeta {
        &self.meta
    }
    fn num_bels(&self) -> usize {
        self.bels.len()
    }
    fn num_wires(&self) -> usize {
        self.wire_coords.len()
    }
    fn num_pips(&self) -> usize {
        self.pips.len()
    }
    fn bel_kind(&self, bel: BelId) -> Option<&str> {
        self.bels.get(bel.0 as usize).map(|b| b.kind.as_str())
    }
    fn bel_coord(&self, bel: BelId) -> Option<TileCoord> {
        self.bels.get(bel.0 as usize).map(|b| b.coord)
    }
    fn bel_z(&self, bel: BelId) -> Option<u16> {
        self.bels.get(bel.0 as usize).map(|b| b.z)
    }
    fn bel_pin_wire(&self, bel: BelId, pin: &str) -> Option<WireId> {
        self.bels
            .get(bel.0 as usize)
            .and_then(|b| b.pins.get(pin).copied())
    }
    fn bel_pins(&self, bel: BelId) -> Vec<(&str, WireId)> {
        self.bels
            .get(bel.0 as usize)
            .map(|b| b.pins.iter().map(|(k, &v)| (k.as_str(), v)).collect())
            .unwrap_or_default()
    }
    fn wire_coord(&self, wire: WireId) -> Option<TileCoord> {
        self.wire_coords.get(wire.0 as usize).copied()
    }
    fn wire_downhill_pips(&self, wire: WireId) -> Option<&[PipId]> {
        self.wire_downhill.get(wire.0 as usize).map(Vec::as_slice)
    }
    fn pip_src(&self, pip: PipId) -> Option<WireId> {
        self.pips.get(pip.0 as usize).map(|p| p.src)
    }
    fn pip_dst(&self, pip: PipId) -> Option<WireId> {
        self.pips.get(pip.0 as usize).map(|p| p.dst)
    }
    fn pip_delay(&self, pip: PipId) -> Option<DelayPair> {
        self.pips.get(pip.0 as usize).map(|p| p.delay)
    }
}

/// Strict Gowin `.cst` constraint parser (`IO_LOC "port" pin;`).
#[derive(Debug, Default, Clone)]
pub struct GowinCst {
    pub port_to_pin: BTreeMap<String, String>,
}

impl GowinCst {
    pub fn parse(src: &str) -> Result<Self, GowinError> {
        let mut out = Self::default();
        let mut used_pins: HashMap<String, String> = HashMap::new();
        for (idx, raw) in src.lines().enumerate() {
            let line_no = idx + 1;
            let line = raw
                .split("//")
                .next()
                .unwrap_or("")
                .trim()
                .trim_end_matches(';')
                .trim();
            if line.is_empty() {
                continue;
            }
            let toks: Vec<&str> = line.split_whitespace().collect();
            if toks[0] != "IO_LOC" || toks.len() != 3 {
                return Err(GowinError::CstParse {
                    line: line_no,
                    msg: format!("expected `IO_LOC \"<port>\" <pin>;`, got `{line}`"),
                });
            }
            let port = toks[1].trim_matches('"').to_owned();
            let pin = toks[2].trim_matches('"').to_owned();
            if out.port_to_pin.contains_key(&port) {
                return Err(GowinError::CstParse {
                    line: line_no,
                    msg: format!("duplicate IO_LOC for port `{port}`"),
                });
            }
            if let Some(prev) = used_pins.get(&pin) {
                return Err(GowinError::CstParse {
                    line: line_no,
                    msg: format!("duplicate IO_LOC for pin `{pin}` (already `{prev}`)"),
                });
            }
            used_pins.insert(pin.clone(), port.clone());
            out.port_to_pin.insert(port, pin);
        }
        Ok(out)
    }
}

pub fn is_gowin_dff(kind: &str) -> bool {
    matches!(
        kind,
        "DFF"
            | "DFFE"
            | "DFFR"
            | "DFFRE"
            | "DFFS"
            | "DFFSE"
            | "DFFC"
            | "DFFCE"
            | "DFFP"
            | "DFFPE"
            | "DFFN"
            | "DFFNE"
            | "DFFNR"
            | "DFFNRE"
            | "DFFNS"
            | "DFFNSE"
            | "DFFNC"
            | "DFFNCE"
            | "DFFNP"
            | "DFFNPE"
    )
}

/// Check Gowin CLS shared-control legality: two DFFs in the same `(x, y, cls_idx)`
/// must share the same DFF cell kind and identical `CLK`, `CE`, and `LSR` nets.
pub fn check_gowin_cls_legality(
    db: &dyn DeviceView,
    nl: &Netlist,
    cell_to_bel: &BTreeMap<CellId, BelId>,
) -> Result<(), String> {
    let mut cls_sig: HashMap<(u16, u16, u16), (String, Option<NetId>, Option<NetId>, Option<NetId>)> =
        HashMap::new();
    for (&cell_id, &bel_id) in cell_to_bel {
        let cell = &nl.cells[cell_id.0 as usize];
        let kind = nl.interner.resolve(cell.kind);
        if !is_gowin_dff(kind) {
            continue;
        }
        let coord = db
            .bel_coord(bel_id)
            .ok_or_else(|| format!("unknown BEL {:?}", bel_id))?;
        let z = db
            .bel_z(bel_id)
            .ok_or_else(|| format!("unknown BEL z {:?}", bel_id))?;
        let cls_idx = (z / 2) / 2;
        let net_of = |names: &[&str]| -> Option<NetId> {
            cell.ports.iter().find_map(|p| {
                let pn = nl.interner.resolve(p.port);
                if names.contains(&pn) {
                    match p.signal {
                        Signal::Net(n) => Some(n),
                        _ => None,
                    }
                } else {
                    None
                }
            })
        };
        let sig = (
            kind.to_owned(),
            net_of(&["CLK"]),
            net_of(&["CE"]),
            net_of(&["SET", "RESET", "PRESET", "CLEAR"]),
        );
        let key = (coord.x, coord.y, cls_idx);
        if let Some(prev) = cls_sig.get(&key) {
            if prev != &sig {
                return Err(format!(
                    "incompatible DFFs in Gowin CLS X{}Y{}/CLS{}: {:?} vs {:?}",
                    coord.x, coord.y, cls_idx, prev, sig
                ));
            }
        } else {
            cls_sig.insert(key, sig);
        }
    }
    Ok(())
}

#[derive(Debug, Default)]
pub struct GowinArch;

impl Arch for GowinArch {
    fn name(&self) -> &str {
        "gowin"
    }
    fn is_timing_endpoint(&self, netlist: &Netlist, cell: &siloom_ir::Cell) -> bool {
        let kind = netlist.interner.resolve(cell.kind);
        matches!(kind, "IBUF" | "OBUF") || is_gowin_dff(kind)
    }
    fn is_clock_port(&self, _cell_kind: &str, port: &str) -> bool {
        port == "CLK"
    }
    fn cell_delay(&self, cell_kind: &str, _in_port: &str, _out_port: &str) -> DelayPair {
        match cell_kind {
            "LUT1" | "LUT2" | "LUT3" | "LUT4" => DelayPair {
                min: DelayPs(250),
                max: DelayPs(380),
            },
            k if is_gowin_dff(k) => DelayPair {
                min: DelayPs(200),
                max: DelayPs(350),
            },
            "IBUF" | "OBUF" => DelayPair {
                min: DelayPs(700),
                max: DelayPs(1000),
            },
            _ => DelayPair::uniform(350),
        }
    }
    fn bel_accepts_cell(&self, bel_kind: &str, cell_kind: &str) -> bool {
        match (bel_kind, cell_kind) {
            ("LUT4", "LUT1" | "LUT2" | "LUT3" | "LUT4") => true,
            ("DFF", k) if is_gowin_dff(k) => true,
            ("IOB", "IBUF" | "OBUF") => true,
            _ => false,
        }
    }
    fn check_placement_legality(
        &self,
        db: &dyn DeviceView,
        packed: &PackedDesign,
        cell_to_bel: &BTreeMap<CellId, BelId>,
    ) -> Result<(), String> {
        check_gowin_cls_legality(db, &packed.netlist, cell_to_bel)
    }
}

/// Gate-1 Gowin packer (`LUT1..4`, `DFF*` with `LUT+DFF` slice pairing, `IBUF`, `OBUF`).
pub struct GowinPacker<'a> {
    pub device: &'a GowinDevice,
    pub cst: &'a GowinCst,
}

impl Packer for GowinPacker<'_> {
    fn family(&self) -> &str {
        "gowin"
    }

    fn pack(&self, netlist: &Netlist, _db: &dyn DeviceView) -> Result<PackedDesign, PackError> {
        let mut packed_nl = netlist.clone();
        let mut fixed_bels: BTreeMap<CellId, BelId> = BTreeMap::new();
        let mut clusters: Vec<RelativeCluster> = Vec::new();
        let mut matched_cst: HashSet<String> = HashSet::new();

        // Map top-port net -> (top-port name, direction) for matching IBUF/OBUF to CST IO_LOC.
        let mut port_net_to_info: HashMap<NetId, (String, PortDir)> = HashMap::new();
        for tp in &netlist.top_ports {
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

        for cell in &mut packed_nl.cells {
            let kind = netlist.interner.resolve(cell.kind);
            // Fail closed on constant inputs until $PACKER_GND/$PACKER_VCC routing or folding is implemented.
            for p in &cell.ports {
                if let Signal::Const(cb) = p.signal {
                    return Err(PackError::Failed(format!(
                        "unsupported constant {cb:?} on {kind} `{}` port `{}`",
                        cell.hier_name,
                        netlist.interner.resolve(p.port)
                    )));
                }
            }
            match kind {
                "LUT1" | "LUT2" | "LUT3" | "LUT4" => {}
                k if is_gowin_dff(k) => {
                    dff_cells.push(cell.id);
                }
                "IBUF" | "OBUF" => {
                    let pad_port = if kind == "IBUF" { "I" } else { "O" };
                    let pad_net = cell
                        .ports
                        .iter()
                        .find(|p| netlist.interner.resolve(p.port) == pad_port)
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
                    let valid_pad_net = if kind == "IBUF" {
                        ninfo.driver.is_none()
                            && ninfo.users.len() == 1
                            && ninfo.users[0].cell == cell.id
                    } else {
                        ninfo.users.is_empty()
                            && ninfo.driver.as_ref().is_some_and(|d| d.cell == cell.id)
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
                    let expected_dir = if kind == "IBUF" {
                        PortDir::Input
                    } else {
                        PortDir::Output
                    };
                    if *port_dir != expected_dir {
                        return Err(PackError::Failed(format!(
                            "{kind} `{}` connected to top port `{port_name}` with direction {:?} (expected {:?})",
                            cell.hier_name, port_dir, expected_dir
                        )));
                    }
                    let pin = self.cst.port_to_pin.get(port_name).ok_or_else(|| {
                        PackError::Failed(format!("missing CST IO_LOC for port `{port_name}`"))
                    })?;
                    matched_cst.insert(port_name.clone());
                    let bel = self
                        .device
                        .pin_bel(pin)
                        .map_err(|e| PackError::Failed(e.to_string()))?;
                    fixed_bels.insert(cell.id, bel);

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

        // Pair every DFF with its driving LUT at (dx=0, dy=0, dz=+1) so `F{i} -> XD{i}`
        // connects directly in silicon. Insert a pass-through LUT1 (`INIT="10"`) when
        // `DFF.D` is not driven by an unpaired LUT1..4.
        let mut paired_luts: HashSet<CellId> = HashSet::new();
        for dff_id in dff_cells {
            let (dff_name, d_net) = {
                let dff = &packed_nl.cells[dff_id.0 as usize];
                let d_net = dff
                    .ports
                    .iter()
                    .find(|p| packed_nl.interner.resolve(p.port) == "D")
                    .and_then(|p| match p.signal {
                        Signal::Net(n) => Some(n),
                        _ => None,
                    })
                    .ok_or_else(|| {
                        PackError::Failed(format!(
                            "DFF `{}` missing net on port `D`",
                            dff.hier_name
                        ))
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
                    if matches!(dk, "LUT1" | "LUT2" | "LUT3" | "LUT4")
                        && dp == "F"
                        && !paired_luts.contains(&drv.cell)
                    {
                        Some(drv.cell)
                    } else {
                        None
                    }
                });

            let root_lut = if let Some(lut_id) = direct_lut {
                paired_luts.insert(lut_id);
                lut_id
            } else {
                // Insert pass-through LUT1 (`F = I0`, INIT = "10").
                let pass_lut = packed_nl.add_cell(format!("{dff_name}$pass_lut"), "LUT1");
                packed_nl.cells[pass_lut.0 as usize]
                    .params
                    .insert("INIT".into(), "10".into());
                let pass_net = packed_nl.add_net(format!("{dff_name}$pass_d"));

                // Detach dff_id.D from d_net and reattach to pass_net.
                let d_port_sym = packed_nl.interner.intern("D");
                packed_nl.nets[d_net.0 as usize]
                    .users
                    .retain(|u| !(u.cell == dff_id && u.port == d_port_sym));
                if let Some(p) = packed_nl.cells[dff_id.0 as usize]
                    .ports
                    .iter_mut()
                    .find(|p| p.port == d_port_sym)
                {
                    p.signal = Signal::Net(pass_net);
                }
                packed_nl.nets[pass_net.0 as usize].users.push(siloom_ir::PinRef {
                    cell: dff_id,
                    port: d_port_sym,
                });

                packed_nl
                    .connect(pass_lut, "I0", PortDir::Input, d_net)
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

        let mut pd = PackedDesign::from_netlist(packed_nl);
        pd.fixed_bels = fixed_bels;
        pd.clusters = clusters;
        Ok(pd)
    }
}

/// Emits `gowin_pack`-compatible PNR JSON (`NEXTPNR_BEL` + `ROUTING`).
pub struct GowinEmitter<'a> {
    pub device: &'a GowinDevice,
}

impl BitstreamEmitter for GowinEmitter<'_> {
    fn emit_config(
        &self,
        _db: &dyn DeviceView,
        packed: &PackedDesign,
        pr: &PlacedRouted,
    ) -> Result<String, EmitError> {
        let nl = &packed.netlist;

        let mut ports_obj = Map::new();
        for tp in &nl.top_ports {
            let dir = match tp.dir {
                PortDir::Input => "input",
                PortDir::Output => "output",
                PortDir::Inout => "inout",
            };
            let bits: Vec<Value> = tp
                .bits
                .iter()
                .map(|s| match s {
                    Signal::Net(n) => json!(n.0 + 2),
                    Signal::Const(c) => json!(format!("{c:?}")),
                })
                .collect();
            ports_obj.insert(tp.name.clone(), json!({ "direction": dir, "bits": bits }));
        }

        // Defense-in-depth: verify CLS shared-control legality before emitting JSON.
        check_gowin_cls_legality(self.device, nl, &pr.cell_to_bel).map_err(EmitError::Failed)?;

        let mut cells_obj = Map::new();
        for cell in &nl.cells {
            let &bel_id = pr
                .cell_to_bel
                .get(&cell.id)
                .ok_or_else(|| EmitError::Failed(format!("unplaced cell {:?}", cell.id)))?;
            let bel = &self.device.bels[bel_id.0 as usize];
            let kind = nl.interner.resolve(cell.kind);
            let bel_str = format!("X{}Y{}/{}", bel.coord.x, bel.coord.y, bel.name);

            let mut attrs = Map::new();
            attrs.insert("NEXTPNR_BEL".into(), json!(bel_str));
            attrs.insert(
                "BEL_STRENGTH".into(),
                json!("00000000000000000000000000000001"),
            );
            let mut params = Map::new();
            for (k, v) in &cell.params {
                params.insert(k.clone(), json!(v));
            }
            if matches!(kind, "IBUF" | "OBUF") {
                params.insert("NET_I".into(), json!("NET"));
                params.insert("NET_O".into(), json!("NET"));
            }

            let mut pdirs = Map::new();
            let mut conns = Map::new();
            for p in &cell.ports {
                let pname = nl.interner.resolve(p.port);
                let dir = match p.dir {
                    PortDir::Input => "input",
                    PortDir::Output => "output",
                    PortDir::Inout => "inout",
                };
                let bval = match p.signal {
                    Signal::Net(n) => json!(n.0 + 2),
                    Signal::Const(siloom_ir::ConstBit::Zero) => json!("0"),
                    Signal::Const(siloom_ir::ConstBit::One) => json!("1"),
                    Signal::Const(siloom_ir::ConstBit::X) => json!("x"),
                    Signal::Const(siloom_ir::ConstBit::Z) => json!("z"),
                };
                pdirs.insert(pname.to_owned(), json!(dir));
                conns.insert(pname.to_owned(), json!([bval]));
            }

            cells_obj.insert(
                cell.hier_name.clone(),
                json!({
                    "type": kind,
                    "parameters": params,
                    "attributes": attrs,
                    "port_directions": pdirs,
                    "connections": conns,
                }),
            );
        }

        let mut netnames_obj = Map::new();
        for net in &nl.nets {
            let mut attrs = Map::new();
            if let Some(pips) = pr.net_pips.get(&net.id) {
                let mut parts: Vec<String> = Vec::new();
                if let Some(drv) = &net.driver {
                    if let Some(&drv_bel) = pr.cell_to_bel.get(&drv.cell) {
                        let drv_port = nl.interner.resolve(drv.port);
                        if let Some(drv_wire) = self.device.bel_pin_wire(drv_bel, drv_port) {
                            parts.push(format!("{};;1", self.device.wire_names[drv_wire.0 as usize]));
                        }
                    }
                }
                for &pip_id in pips {
                    let pip = &self.device.pips[pip_id.0 as usize];
                    let dst_name = &self.device.wire_names[pip.dst.0 as usize];
                    let pip_name = format!(
                        "X{}Y{}/{}/{}",
                        pip.tile.x, pip.tile.y, pip.dst_local, pip.src_local
                    );
                    parts.push(format!("{dst_name};{pip_name};1"));
                }
                attrs.insert("ROUTING".into(), json!(parts.join(";")));
            } else {
                attrs.insert("ROUTING".into(), json!(""));
            }
            netnames_obj.insert(
                net.hier_name.clone(),
                json!({
                    "bits": [net.id.0 + 2],
                    "attributes": attrs,
                }),
            );
        }

        // gowin_pack requires $PACKER_GND and $PACKER_VCC netnames to exist.
        netnames_obj
            .entry("$PACKER_GND")
            .or_insert_with(|| json!({ "bits": [0], "attributes": { "ROUTING": "" } }));
        netnames_obj
            .entry("$PACKER_VCC")
            .or_insert_with(|| json!({ "bits": [1], "attributes": { "ROUTING": "" } }));

        let doc = json!({
            "creator": "siloom",
            "modules": {
                nl.top_module.clone(): {
                    "attributes": { "top": "00000000000000000000000000000001" },
                    "settings": {
                        "packer.arch": "himbaechel/gowin",
                        "packer.chipdb": self.device.family_code,
                        "packer.partno": self.device.meta.part,
                    },
                    "ports": ports_obj,
                    "cells": cells_obj,
                    "netnames": netnames_obj,
                }
            }
        });

        serde_json::to_string_pretty(&doc).map_err(|e| EmitError::Failed(e.to_string()))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cst_parser_accepts_io_loc_and_rejects_duplicates() {
        let cst = GowinCst::parse("IO_LOC \"a\" 3;\nIO_LOC \"y\" 10; // comment").unwrap();
        assert_eq!(cst.port_to_pin["a"], "3");
        assert_eq!(cst.port_to_pin["y"], "10");
        assert!(GowinCst::parse("IO_LOC \"a\" 3;\nIO_LOC \"b\" 3;").is_err());
    }

    #[test]
    fn gwdb_parser_rejects_bad_counts_oob_wires_overflow_and_dup_pins() {
        let bad_count = "DEVICE GW1N-9C P QFN88P C6/I5 2 2 1 0 0\n";
        assert!(GowinDevice::from_gwdb(bad_count).is_err());
        let oob_pip = "DEVICE GW1N-9C P QFN88P C6/I5 2 2 1 0 1\nW 0 0 X0Y0/A\nP 0 99 0 0 B A\n";
        assert!(GowinDevice::from_gwdb(oob_pip).is_err());
        let huge_header = "DEVICE GW1N-9C P QFN88P C6/I5 2 2 9223372036854775807 0 0\n";
        assert!(GowinDevice::from_gwdb(huge_header).is_err());
        let dup_pin = "DEVICE GW1N-9C P QFN88P C6/I5 2 2 2 1 0\nW 0 0 X0Y0/A\nW 0 0 X0Y0/B\nB 0 0 0 IOB IOBA I=0 I=1\n";
        assert!(GowinDevice::from_gwdb(dup_pin).is_err());
    }

    #[test]
    fn packer_rejects_mismatched_top_port_direction() {
        let db = GowinDevice::from_gwdb(
            "DEVICE GW1N-9C P QFN88P C6/I5 2 2 2 1 0\nW 0 0 X0Y0/I\nW 0 0 X0Y0/O\nB 0 0 0 IOB IOBA I=0 O=1\nPIN 3 0 0 IOBA\n",
        )
        .unwrap();
        let cst = GowinCst::parse("IO_LOC \"a\" 3;").unwrap();
        let packer = GowinPacker {
            device: &db,
            cst: &cst,
        };
        let mut nl = Netlist::new("bad_dir");
        let n_pad = nl.add_net("a");
        let n_fab = nl.add_net("a_fab");
        // Declare `a` as Output while attaching an IBUF!
        nl.top_ports.push(siloom_ir::TopPort {
            name: "a".into(),
            dir: PortDir::Output,
            bits: vec![Signal::Net(n_pad)],
        });
        let ibuf = nl.add_cell("u_ibuf", "IBUF");
        nl.connect(ibuf, "I", PortDir::Input, n_pad).unwrap();
        nl.connect(ibuf, "O", PortDir::Output, n_fab).unwrap();
        let err = packer.pack(&nl, &db).unwrap_err();
        assert!(err.to_string().contains("expected Input"));
    }

    #[test]
    fn packer_pairs_lut_dff_and_inserts_passthrough_for_unpaired_dff() {
        let db = GowinDevice::from_gwdb(
            "DEVICE GW1N-9C P QFN88P C6/I5 2 2 6 3 1\n\
             W 0 0 X0Y0/I\nW 0 0 X0Y0/O\nW 1 1 X1Y1/F0\nW 1 1 X1Y1/XD0\nW 1 1 X1Y1/Q0\nW 1 1 X1Y1/CLK0\n\
             B 0 0 0 IOB IOBA I=0 O=1\n\
             B 1 1 0 LUT4 LUT0 F=2\n\
             B 1 1 1 DFF DFF0 D=3 Q=4 CLK=5\n\
             PIN 52 0 0 IOBA\n\
             P 2 3 1 1 XD0 F0\n",
        )
        .unwrap();
        let cst = GowinCst::parse("IO_LOC \"clk\" 52;").unwrap();
        let packer = GowinPacker {
            device: &db,
            cst: &cst,
        };
        let mut nl = Netlist::new("dff_pack_test");
        let n_clk_pad = nl.add_net("clk");
        let n_clk = nl.add_net("clk_i");
        let n_f = nl.add_net("f");
        let n_q0 = nl.add_net("q0");
        let n_q1 = nl.add_net("q1");
        nl.top_ports.push(siloom_ir::TopPort {
            name: "clk".into(),
            dir: PortDir::Input,
            bits: vec![Signal::Net(n_clk_pad)],
        });
        let ibuf = nl.add_cell("u_clk", "IBUF");
        nl.connect(ibuf, "I", PortDir::Input, n_clk_pad).unwrap();
        nl.connect(ibuf, "O", PortDir::Output, n_clk).unwrap();

        let lut = nl.add_cell("u_lut", "LUT1");
        nl.connect(lut, "I0", PortDir::Input, n_q0).unwrap();
        nl.connect(lut, "F", PortDir::Output, n_f).unwrap();

        // dff0 pairs directly with u_lut; dff1 also reads n_f so it must get a pass-through LUT1.
        let dff0 = nl.add_cell("u_dff0", "DFF");
        nl.connect(dff0, "CLK", PortDir::Input, n_clk).unwrap();
        nl.connect(dff0, "D", PortDir::Input, n_f).unwrap();
        nl.connect(dff0, "Q", PortDir::Output, n_q0).unwrap();

        let dff1 = nl.add_cell("u_dff1", "DFF");
        nl.connect(dff1, "CLK", PortDir::Input, n_clk).unwrap();
        nl.connect(dff1, "D", PortDir::Input, n_f).unwrap();
        nl.connect(dff1, "Q", PortDir::Output, n_q1).unwrap();

        let packed = packer.pack(&nl, &db).unwrap();
        assert_eq!(packed.clusters.len(), 2);
        assert_eq!(packed.clusters[0].root, lut);
        assert_eq!(packed.clusters[0].members, vec![(dff0, 0, 0, 1)]);
        // Second cluster has a newly synthesized LUT1 root with INIT="10".
        let pass_root = packed.clusters[1].root;
        assert_ne!(pass_root, lut);
        assert_eq!(packed.netlist.interner.resolve(packed.netlist.cells[pass_root.0 as usize].kind), "LUT1");
        assert_eq!(packed.netlist.cells[pass_root.0 as usize].params.get("INIT").map(String::as_str), Some("10"));
        assert_eq!(packed.clusters[1].members, vec![(dff1, 0, 0, 1)]);
    }

    #[test]
    fn emitter_rejects_incompatible_dffs_in_same_cls() {
        let db = GowinDevice::from_gwdb(
            "DEVICE GW1N-9C P QFN88P C6/I5 2 2 6 2 0\n\
             W 1 1 X1Y1/XD0\nW 1 1 X1Y1/Q0\nW 1 1 X1Y1/CLK0\n\
             W 1 1 X1Y1/XD1\nW 1 1 X1Y1/Q1\nW 1 1 X1Y1/LSR0\n\
             B 1 1 1 DFF DFF0 D=0 Q=1 CLK=2\n\
             B 1 1 3 DFF DFF1 D=3 Q=4 CLK=2 RESET=5\n",
        )
        .unwrap();
        let mut nl = Netlist::new("bad_cls");
        let clk = nl.add_net("clk");
        let d0 = nl.add_net("d0");
        let q0 = nl.add_net("q0");
        let d1 = nl.add_net("d1");
        let q1 = nl.add_net("q1");
        let rst = nl.add_net("rst");
        let c0 = nl.add_cell("u0", "DFF");
        nl.connect(c0, "CLK", PortDir::Input, clk).unwrap();
        nl.connect(c0, "D", PortDir::Input, d0).unwrap();
        nl.connect(c0, "Q", PortDir::Output, q0).unwrap();
        let c1 = nl.add_cell("u1", "DFFR");
        nl.connect(c1, "CLK", PortDir::Input, clk).unwrap();
        nl.connect(c1, "RESET", PortDir::Input, rst).unwrap();
        nl.connect(c1, "D", PortDir::Input, d1).unwrap();
        nl.connect(c1, "Q", PortDir::Output, q1).unwrap();

        let packed = PackedDesign::from_netlist(nl);
        let mut pr = PlacedRouted::default();
        pr.cell_to_bel.insert(c0, BelId(0));
        pr.cell_to_bel.insert(c1, BelId(1));

        let emitter = GowinEmitter { device: &db };
        let err = emitter.emit_config(&db, &packed, &pr).unwrap_err();
        assert!(err.to_string().contains("incompatible DFFs"));

        // GowinArch::check_placement_legality must also reject this placement during PnR.
        let arch = GowinArch;
        let arch_err = arch
            .check_placement_legality(&db, &packed, &pr.cell_to_bel)
            .unwrap_err();
        assert!(arch_err.contains("incompatible DFFs"));
    }
}
