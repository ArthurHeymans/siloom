//! Typed intermediate representations, interned symbols, stable hierarchical
//! identities, many-to-many source provenance, and lossless Yosys JSON import.

use rustc_hash::FxHashMap;
use serde::{Deserialize, Deserializer, Serialize};
use std::collections::BTreeMap;
use thiserror::Error;

mod id_vec;
pub mod param;

pub use id_vec::{DenseId, IdVec};

/// Interned string symbol.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
#[repr(transparent)]
pub struct SymId(pub u32);

/// Source file identifier.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
#[repr(transparent)]
pub struct FileId(pub u32);

/// Source span identifier inside [`ProvenanceTable`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
#[repr(transparent)]
pub struct SpanId(pub u32);

/// Dense per-revision cell handle. Not stable across re-synthesis; use
/// [`Cell::hier_name`] for cross-revision identity.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
#[repr(transparent)]
pub struct CellId(pub u32);

/// A cell pin: `(cell, interned port name)`.
///
/// The [`SymId`] is only meaningful together with the owning netlist's
/// [`StringInterner`]; use [`Netlist::pin_key`] to build one from a name.
/// Unlike `(CellId, String)`, building or looking up a `PinKey` never
/// allocates, so timing and routing maps keyed by it stay cheap.
pub type PinKey = (CellId, SymId);

/// Dense per-revision net handle.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
#[repr(transparent)]
pub struct NetId(pub u32);

impl DenseId for CellId {
    fn index(self) -> usize {
        self.0 as usize
    }
}

impl DenseId for NetId {
    fn index(self) -> usize {
        self.0 as usize
    }
}

/// Source code span in an HDL file.
#[derive(Debug, Clone, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub struct SourceSpan {
    pub file: FileId,
    pub start_line: u32,
    pub start_col: u32,
    pub end_line: u32,
    pub end_col: u32,
}

/// Deterministic string interner that rebuilds its reverse index on deserialization.
#[derive(Debug, Default, Clone, Serialize)]
pub struct StringInterner {
    strings: Vec<String>,
    #[serde(skip)]
    lookup: FxHashMap<String, SymId>,
}

impl<'de> Deserialize<'de> for StringInterner {
    fn deserialize<D: Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        #[derive(Deserialize)]
        struct Raw {
            strings: Vec<String>,
        }
        let raw = Raw::deserialize(deserializer)?;
        let mut lookup = FxHashMap::with_capacity_and_hasher(raw.strings.len(), Default::default());
        for (idx, s) in raw.strings.iter().enumerate() {
            lookup.insert(s.clone(), SymId(idx as u32));
        }
        Ok(Self {
            strings: raw.strings,
            lookup,
        })
    }
}

impl StringInterner {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn intern(&mut self, s: &str) -> SymId {
        if let Some(&id) = self.lookup.get(s) {
            return id;
        }
        let id = SymId(self.strings.len() as u32);
        self.strings.push(s.to_owned());
        self.lookup.insert(s.to_owned(), id);
        id
    }

    pub fn get(&self, s: &str) -> Option<SymId> {
        self.lookup.get(s).copied()
    }

    pub fn resolve(&self, id: SymId) -> &str {
        &self.strings[id.0 as usize]
    }

    pub fn len(&self) -> usize {
        self.strings.len()
    }

    pub fn is_empty(&self) -> bool {
        self.strings.is_empty()
    }
}

/// Many-to-many provenance side-table mapping netlist objects to HDL spans.
#[derive(Debug, Default, Clone, Serialize)]
pub struct ProvenanceTable {
    files: Vec<String>,
    #[serde(skip)]
    file_lookup: FxHashMap<String, FileId>,
    spans: Vec<SourceSpan>,
    cell_spans: BTreeMap<CellId, Vec<SpanId>>,
    net_spans: BTreeMap<NetId, Vec<SpanId>>,
}

impl<'de> Deserialize<'de> for ProvenanceTable {
    fn deserialize<D: Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        #[derive(Deserialize)]
        struct Raw {
            files: Vec<String>,
            spans: Vec<SourceSpan>,
            cell_spans: BTreeMap<CellId, Vec<SpanId>>,
            net_spans: BTreeMap<NetId, Vec<SpanId>>,
        }
        let raw = Raw::deserialize(deserializer)?;
        let mut file_lookup =
            FxHashMap::with_capacity_and_hasher(raw.files.len(), Default::default());
        for (idx, f) in raw.files.iter().enumerate() {
            file_lookup.insert(f.clone(), FileId(idx as u32));
        }
        Ok(Self {
            files: raw.files,
            file_lookup,
            spans: raw.spans,
            cell_spans: raw.cell_spans,
            net_spans: raw.net_spans,
        })
    }
}

impl ProvenanceTable {
    pub fn intern_file(&mut self, path: &str) -> FileId {
        if let Some(&id) = self.file_lookup.get(path) {
            return id;
        }
        let id = FileId(self.files.len() as u32);
        self.files.push(path.to_owned());
        self.file_lookup.insert(path.to_owned(), id);
        id
    }

    pub fn add_span(&mut self, span: SourceSpan) -> SpanId {
        let id = SpanId(self.spans.len() as u32);
        self.spans.push(span);
        id
    }

    pub fn attach_cell_span(&mut self, cell: CellId, span: SpanId) {
        let entry = self.cell_spans.entry(cell).or_default();
        if !entry.contains(&span) {
            entry.push(span);
        }
    }

    pub fn attach_net_span(&mut self, net: NetId, span: SpanId) {
        let entry = self.net_spans.entry(net).or_default();
        if !entry.contains(&span) {
            entry.push(span);
        }
    }

    /// Re-key cell spans after cells were renumbered (`map[old] = Some(new)`);
    /// spans of removed cells (`None`) are dropped.
    pub fn remap_cells(&mut self, map: &[Option<CellId>]) {
        self.cell_spans = std::mem::take(&mut self.cell_spans)
            .into_iter()
            .filter_map(|(old, spans)| Some((map.get(old.index()).copied().flatten()?, spans)))
            .collect();
    }

    pub fn cell_spans(&self, cell: CellId) -> &[SpanId] {
        self.cell_spans.get(&cell).map_or(&[], Vec::as_slice)
    }

    pub fn net_spans(&self, net: NetId) -> &[SpanId] {
        self.net_spans.get(&net).map_or(&[], Vec::as_slice)
    }

    pub fn span(&self, id: SpanId) -> &SourceSpan {
        &self.spans[id.0 as usize]
    }

    pub fn file_path(&self, id: FileId) -> &str {
        &self.files[id.0 as usize]
    }

    /// Parse a Yosys `src` attribute like `"top.v:12.3-12.18|alu.v:4.1-4.9"`.
    pub fn parse_yosys_src(&mut self, src: &str) -> Vec<SpanId> {
        let mut out = Vec::new();
        for part in src.split('|') {
            let Some((file_part, loc_part)) = part.rsplit_once(':') else {
                continue;
            };
            let (start_s, end_s) = loc_part.split_once('-').unwrap_or((loc_part, loc_part));
            let parse_lc = |s: &str| -> (u32, u32) {
                if let Some((l, c)) = s.split_once('.') {
                    (l.parse().unwrap_or(0), c.parse().unwrap_or(0))
                } else {
                    (s.parse().unwrap_or(0), 0)
                }
            };
            let (start_line, start_col) = parse_lc(start_s);
            let (end_line, end_col) = parse_lc(end_s);
            let file = self.intern_file(file_part);
            out.push(self.add_span(SourceSpan {
                file,
                start_line,
                start_col,
                end_line,
                end_col,
            }));
        }
        out
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum PortDir {
    Input,
    Output,
    Inout,
}

/// 4-state constant literal bit from Yosys JSON (`"0"`, `"1"`, `"x"`, `"z"`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub enum ConstBit {
    Zero,
    One,
    X,
    Z,
}

/// Signal attached to a cell pin or top-level module port.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub enum Signal {
    Net(NetId),
    Const(ConstBit),
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct TopPort {
    pub name: String,
    pub dir: PortDir,
    /// LSB first.
    pub bits: Vec<Signal>,
    pub range: PortRange,
}

impl TopPort {
    /// Name of `bits[bit]` in pin constraints: `name` for a 1-bit port at
    /// index 0, else `name[i]` with `i` the HDL index. This is the IO cell
    /// name nextpnr's JSON frontend gives the bit (`get_bit_name`).
    pub fn bit_name(&self, bit: usize) -> String {
        self.range.bit_name(&self.name, self.bits.len(), bit)
    }

    /// `(bit_name(bit), name, bit)` for each bit, LSB first: the port bits a
    /// pin constraint can name.
    pub fn bit_names(&self) -> impl Iterator<Item = (String, &str, usize)> {
        (0..self.bits.len()).map(|bit| (self.bit_name(bit), self.name.as_str(), bit))
    }
}

/// HDL index range of a top-level port, as Yosys `write_json` records it in
/// the port's `offset` and `upto`. The default is `[N-1:0]`.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct PortRange {
    /// Lowest index: `1` for `[4:1]`.
    pub offset: i64,
    /// Ascending, such as `[0:7]`: the LSB has the highest index.
    pub upto: bool,
}

impl PortRange {
    /// The range declared `[left:right]`.
    pub fn from_bounds(left: i64, right: i64) -> Self {
        Self {
            offset: left.min(right),
            upto: left < right,
        }
    }

    /// Name of bit `bit` (LSB first) of `width`-bit vector `name` with this
    /// range, as nextpnr's `get_bit_name`. Port bits and vector nets are both
    /// named this way, as in nextpnr, so SDC `get_ports`, `get_nets` and a
    /// bare name agree on which bit `name[i]` is.
    pub fn bit_name(self, name: &str, width: usize, bit: usize) -> String {
        if width == 1 && self.offset == 0 {
            return name.to_owned();
        }
        let from_lsb = if self.upto { width - 1 - bit } else { bit };
        format!("{name}[{}]", self.offset + from_lsb as i64)
    }
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct PortConn {
    pub port: SymId,
    pub dir: PortDir,
    pub signal: Signal,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct PinRef {
    pub cell: CellId,
    pub port: SymId,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct Cell {
    pub id: CellId,
    /// Stable hierarchical name (persists across incremental revisions).
    pub hier_name: String,
    pub kind: SymId,
    pub ports: Vec<PortConn>,
    pub params: BTreeMap<String, String>,
    pub attrs: BTreeMap<String, String>,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct Net {
    pub id: NetId,
    pub hier_name: String,
    /// Other Yosys net names for this same bit. SDC may refer to any of them.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub aliases: Vec<String>,
    pub driver: Option<PinRef>,
    pub users: Vec<PinRef>,
    pub is_clock: bool,
}

/// Tech-mapped logical netlist consumed by packing, STA, and PnR.
#[derive(Debug, Default, Clone, Serialize, Deserialize)]
pub struct Netlist {
    pub top_module: String,
    pub revision: u64,
    pub interner: StringInterner,
    pub provenance: ProvenanceTable,
    pub top_ports: Vec<TopPort>,
    pub cells: IdVec<CellId, Cell>,
    pub nets: IdVec<NetId, Net>,
}

#[derive(Debug, Error)]
pub enum IrError {
    #[error("failed to parse Yosys JSON: {0}")]
    Json(#[from] serde_json::Error),
    #[error("Yosys JSON contains no modules")]
    NoModules,
    #[error(
        "ambiguous top module (multiple modules without `top` attribute; specify `top` explicitly)"
    )]
    AmbiguousTop,
    #[error("top module `{0}` not found in Yosys JSON")]
    MissingTop(String),
    #[error("unsupported Yosys bit value: {0}")]
    InvalidBit(String),
    #[error("unsupported port direction `{0}`")]
    InvalidPortDir(String),
    #[error("net {net:?} already has driver {existing:?}; refusing to overwrite with {new:?}")]
    DuplicateDriver {
        net: NetId,
        existing: PinRef,
        new: PinRef,
    },
    #[error("inconsistent netlist: {0}")]
    Inconsistent(String),
}

fn json_scalar_to_string(v: &serde_json::Value) -> String {
    match v {
        serde_json::Value::String(s) => s.clone(),
        other => other.to_string(),
    }
}

fn parse_port_dir(s: &str) -> Result<PortDir, IrError> {
    match s {
        "input" => Ok(PortDir::Input),
        "output" => Ok(PortDir::Output),
        "inout" => Ok(PortDir::Inout),
        other => Err(IrError::InvalidPortDir(other.to_owned())),
    }
}

impl Netlist {
    pub fn new(top_module: impl Into<String>) -> Self {
        Self {
            top_module: top_module.into(),
            ..Self::default()
        }
    }

    /// [`PinKey`] for `cell`'s port `port`, or `None` if no port of that name
    /// has ever been interned in this netlist.
    pub fn pin_key(&self, cell: CellId, port: &str) -> Option<PinKey> {
        self.interner.get(port).map(|sym| (cell, sym))
    }

    pub fn add_net(&mut self, hier_name: impl Into<String>) -> NetId {
        let id = NetId(self.nets.len() as u32);
        self.nets.push(Net {
            id,
            hier_name: hier_name.into(),
            aliases: Vec::new(),
            driver: None,
            users: Vec::new(),
            is_clock: false,
        });
        id
    }

    pub fn add_cell(&mut self, hier_name: impl Into<String>, kind: &str) -> CellId {
        let kind_sym = self.interner.intern(kind);
        let id = CellId(self.cells.len() as u32);
        self.cells.push(Cell {
            id,
            hier_name: hier_name.into(),
            kind: kind_sym,
            ports: Vec::new(),
            params: BTreeMap::new(),
            attrs: BTreeMap::new(),
        });
        id
    }

    pub fn connect_signal(
        &mut self,
        cell: CellId,
        port: &str,
        dir: PortDir,
        signal: Signal,
    ) -> Result<(), IrError> {
        let port_sym = self.interner.intern(port);
        if let Signal::Net(net) = signal {
            let pin = PinRef {
                cell,
                port: port_sym,
            };
            let n = &mut self.nets[net];
            match dir {
                PortDir::Output => {
                    if let Some(existing) = &n.driver {
                        return Err(IrError::DuplicateDriver {
                            net,
                            existing: existing.clone(),
                            new: pin,
                        });
                    }
                    n.driver = Some(pin);
                }
                PortDir::Input | PortDir::Inout => n.users.push(pin),
            }
        }
        self.cells[cell].ports.push(PortConn {
            port: port_sym,
            dir,
            signal,
        });
        Ok(())
    }

    pub fn connect(
        &mut self,
        cell: CellId,
        port: &str,
        dir: PortDir,
        net: NetId,
    ) -> Result<(), IrError> {
        self.connect_signal(cell, port, dir, Signal::Net(net))
    }

    /// Primitive kind name of `cell` (e.g. `"LUT4"`).
    pub fn cell_kind(&self, cell: CellId) -> &str {
        self.interner.resolve(self.cells[cell].kind)
    }

    /// All cells whose primitive kind is exactly `kind`.
    pub fn cells_of_kind<'a>(&'a self, kind: &str) -> impl Iterator<Item = &'a Cell> + 'a {
        let sym = self.interner.get(kind);
        self.cells
            .iter()
            .filter(move |c| sym.is_some_and(|s| c.kind == s))
    }

    /// Signal connected to the first port named `port` on `cell`.
    pub fn port_signal(&self, cell: CellId, port: &str) -> Option<Signal> {
        let sym = self.interner.get(port)?;
        self.cells[cell]
            .ports
            .iter()
            .find(|p| p.port == sym)
            .map(|p| p.signal)
    }

    /// Net connected to the first port named `port` on `cell` (`None` for
    /// constants or a missing port).
    pub fn port_net(&self, cell: CellId, port: &str) -> Option<NetId> {
        match self.port_signal(cell, port)? {
            Signal::Net(n) => Some(n),
            Signal::Const(_) => None,
        }
    }

    /// Remove `cell.port` and detach it from its net's driver or user list.
    /// Returns the removed connection, if any.
    pub fn disconnect_port(&mut self, cell: CellId, port: &str) -> Option<PortConn> {
        let sym = self.interner.get(port)?;
        let c = &mut self.cells[cell];
        let pos = c.ports.iter().position(|p| p.port == sym)?;
        let pc = c.ports.remove(pos);
        if let Signal::Net(n) = pc.signal {
            let net = &mut self.nets[n];
            if net
                .driver
                .as_ref()
                .is_some_and(|d| d.cell == cell && d.port == sym)
            {
                net.driver = None;
            }
            net.users.retain(|u| !(u.cell == cell && u.port == sym));
        }
        Some(pc)
    }

    /// Rename `cell.old_port` to `new_port`, keeping the net's driver/user
    /// references in sync. Returns `false` if `old_port` does not exist.
    pub fn rename_port(&mut self, cell: CellId, old_port: &str, new_port: &str) -> bool {
        let Some(old_sym) = self.interner.get(old_port) else {
            return false;
        };
        let Some(pos) = self.cells[cell]
            .ports
            .iter()
            .position(|p| p.port == old_sym)
        else {
            return false;
        };
        let new_sym = self.interner.intern(new_port);
        if old_sym == new_sym {
            return true;
        }
        let pc = &mut self.cells[cell].ports[pos];
        pc.port = new_sym;
        if let Signal::Net(n) = pc.signal {
            let net = &mut self.nets[n];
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

    /// Remove every cell for which `remove` returns `true`, densely renumbering
    /// the remaining cells and updating net pin references and provenance.
    ///
    /// Returns the old-`CellId` -> new-`CellId` map (`None` for removed cells).
    pub fn remove_cells(&mut self, mut remove: impl FnMut(&Cell) -> bool) -> Vec<Option<CellId>> {
        let old_cells = std::mem::take(&mut self.cells);
        let mut map: Vec<Option<CellId>> = vec![None; old_cells.len()];
        for mut c in old_cells {
            if remove(&c) {
                continue;
            }
            let new_id = CellId(self.cells.len() as u32);
            map[c.id.index()] = Some(new_id);
            c.id = new_id;
            self.cells.push(c);
        }
        for net in &mut self.nets {
            net.driver = net.driver.take().and_then(|mut d| {
                d.cell = map[d.cell.index()]?;
                Some(d)
            });
            net.users.retain_mut(|u| match map[u.cell.index()] {
                Some(nc) => {
                    u.cell = nc;
                    true
                }
                None => false,
            });
        }
        self.provenance.remap_cells(&map);
        map
    }

    /// Import a flat/top-level Yosys JSON netlist, preserving top ports,
    /// constant literal bits, unquoted parameters, and `src` spans.
    pub fn from_yosys_json(json: &str, top: Option<&str>) -> Result<Self, IrError> {
        #[derive(Deserialize)]
        struct YosysFile {
            modules: BTreeMap<String, YosysModule>,
        }
        #[derive(Deserialize)]
        struct YosysModule {
            #[serde(default)]
            attributes: BTreeMap<String, serde_json::Value>,
            #[serde(default)]
            ports: BTreeMap<String, YosysPort>,
            #[serde(default)]
            cells: BTreeMap<String, YosysCell>,
            #[serde(default)]
            netnames: BTreeMap<String, YosysNetName>,
        }
        #[derive(Deserialize)]
        struct YosysPort {
            direction: String,
            bits: Vec<serde_json::Value>,
            #[serde(default)]
            offset: i64,
            #[serde(default)]
            upto: i64,
        }
        #[derive(Deserialize)]
        struct YosysCell {
            #[serde(rename = "type")]
            kind: String,
            #[serde(default)]
            parameters: BTreeMap<String, serde_json::Value>,
            #[serde(default)]
            attributes: BTreeMap<String, serde_json::Value>,
            #[serde(default)]
            port_directions: BTreeMap<String, String>,
            #[serde(default)]
            connections: BTreeMap<String, Vec<serde_json::Value>>,
        }
        #[derive(Deserialize)]
        struct YosysNetName {
            #[serde(default)]
            bits: Vec<serde_json::Value>,
            #[serde(default)]
            attributes: BTreeMap<String, serde_json::Value>,
            #[serde(default)]
            offset: i64,
            #[serde(default)]
            upto: i64,
        }

        let parsed: YosysFile = serde_json::from_str(json)?;
        let (mod_name, module) = match top {
            Some(name) => parsed
                .modules
                .get_key_value(name)
                .ok_or_else(|| IrError::MissingTop(name.to_owned()))?,
            None => {
                if parsed.modules.is_empty() {
                    return Err(IrError::NoModules);
                } else if parsed.modules.len() == 1 {
                    parsed.modules.iter().next().unwrap()
                } else {
                    let flagged: Vec<_> = parsed
                        .modules
                        .iter()
                        .filter(|(_, m)| {
                            m.attributes
                                .get("top")
                                .map(json_scalar_to_string)
                                .is_some_and(|v| v.contains('1'))
                        })
                        .collect();
                    if flagged.len() == 1 {
                        flagged[0]
                    } else {
                        return Err(IrError::AmbiguousTop);
                    }
                }
            }
        };

        let mut nl = Netlist::new(mod_name.clone());
        let mut bit_to_net: FxHashMap<u64, NetId> = FxHashMap::default();

        let resolve_bit = |bit_val: &serde_json::Value,
                           nl: &mut Netlist,
                           bit_to_net: &mut FxHashMap<u64, NetId>|
         -> Result<Signal, IrError> {
            if let Some(num) = bit_val.as_u64() {
                let nid = *bit_to_net
                    .entry(num)
                    .or_insert_with(|| nl.add_net(format!("$bit_{num}")));
                Ok(Signal::Net(nid))
            } else if let Some(s) = bit_val.as_str() {
                match s {
                    "0" => Ok(Signal::Const(ConstBit::Zero)),
                    "1" => Ok(Signal::Const(ConstBit::One)),
                    "x" | "X" => Ok(Signal::Const(ConstBit::X)),
                    "z" | "Z" => Ok(Signal::Const(ConstBit::Z)),
                    other => Err(IrError::InvalidBit(other.to_owned())),
                }
            } else {
                Err(IrError::InvalidBit(bit_val.to_string()))
            }
        };

        // 1. Register named nets first for readable names & provenance.
        for (net_name, info) in &module.netnames {
            let spans = info
                .attributes
                .get("src")
                .and_then(|v| v.as_str())
                .map(|s| nl.provenance.parse_yosys_src(s))
                .unwrap_or_default();
            let range = PortRange {
                offset: info.offset,
                upto: info.upto != 0,
            };
            for (bit_idx, bit_val) in info.bits.iter().enumerate() {
                if let Some(bit_num) = bit_val.as_u64() {
                    let name = range.bit_name(net_name, info.bits.len(), bit_idx);
                    let net_id = if let Some(&id) = bit_to_net.get(&bit_num) {
                        nl.nets[id].aliases.push(name);
                        id
                    } else {
                        let id = nl.add_net(name);
                        bit_to_net.insert(bit_num, id);
                        id
                    };
                    for &sp in &spans {
                        nl.provenance.attach_net_span(net_id, sp);
                    }
                }
            }
        }

        // 2. Register top-level module ports.
        for (port_name, yp) in &module.ports {
            let dir = parse_port_dir(&yp.direction)?;
            let mut bits = Vec::with_capacity(yp.bits.len());
            for bv in &yp.bits {
                bits.push(resolve_bit(bv, &mut nl, &mut bit_to_net)?);
            }
            nl.top_ports.push(TopPort {
                name: port_name.clone(),
                dir,
                bits,
                range: PortRange {
                    offset: yp.offset,
                    upto: yp.upto != 0,
                },
            });
        }

        // 3. Register cells and wire connections.
        for (cell_name, ycell) in &module.cells {
            if ycell.kind == "$scopeinfo" {
                continue;
            }
            let cid = nl.add_cell(cell_name.clone(), &ycell.kind);
            if let Some(src) = ycell.attributes.get("src").and_then(|v| v.as_str()) {
                for sp in nl.provenance.parse_yosys_src(src) {
                    nl.provenance.attach_cell_span(cid, sp);
                }
            }
            for (k, v) in &ycell.parameters {
                nl.cells[cid]
                    .params
                    .insert(k.clone(), json_scalar_to_string(v));
            }
            for (k, v) in &ycell.attributes {
                nl.cells[cid]
                    .attrs
                    .insert(k.clone(), json_scalar_to_string(v));
            }
            for (port_name, bits) in &ycell.connections {
                let dir_str = ycell
                    .port_directions
                    .get(port_name)
                    .ok_or_else(|| IrError::InvalidPortDir(format!("missing for {port_name}")))?;
                let dir = parse_port_dir(dir_str)?;
                for (bit_idx, bit_val) in bits.iter().enumerate() {
                    let sig = resolve_bit(bit_val, &mut nl, &mut bit_to_net)?;
                    let p_name = if bits.len() == 1 {
                        port_name.clone()
                    } else {
                        format!("{port_name}[{bit_idx}]")
                    };
                    nl.connect_signal(cid, &p_name, dir, sig)?;
                }
            }
        }

        Ok(nl)
    }

    /// Verify internal double-bookkeeping invariants between `cells`, `nets`,
    /// `top_ports`, and `interner`.
    pub fn check_consistency(&self) -> Result<(), IrError> {
        let num_syms = self.interner.len();
        let num_cells = self.cells.len();
        let num_nets = self.nets.len();

        let mut expected_drivers: Vec<Option<PinRef>> = vec![None; num_nets];
        let mut expected_users: Vec<BTreeMap<(CellId, SymId), usize>> =
            vec![BTreeMap::new(); num_nets];

        for (idx, cell) in self.cells.iter().enumerate() {
            if cell.id != CellId(idx as u32) {
                return Err(IrError::Inconsistent(format!(
                    "cell at index {idx} has mismatched id {:?}",
                    cell.id
                )));
            }
            if (cell.kind.0 as usize) >= num_syms {
                return Err(IrError::Inconsistent(format!(
                    "cell {:?} has out-of-range kind {:?}",
                    cell.id, cell.kind
                )));
            }
            for conn in &cell.ports {
                if (conn.port.0 as usize) >= num_syms {
                    return Err(IrError::Inconsistent(format!(
                        "cell {:?} has out-of-range port {:?}",
                        cell.id, conn.port
                    )));
                }
                let Signal::Net(nid) = conn.signal else {
                    continue;
                };
                if nid.index() >= num_nets {
                    return Err(IrError::Inconsistent(format!(
                        "cell {:?} port {:?} references out-of-range net {:?}",
                        cell.id, conn.port, nid
                    )));
                }
                let pin = PinRef {
                    cell: cell.id,
                    port: conn.port,
                };
                match conn.dir {
                    PortDir::Output => {
                        if let Some(prev) = &expected_drivers[nid.index()] {
                            return Err(IrError::Inconsistent(format!(
                                "net {:?} has multiple output cell ports: {:?} and {:?}",
                                nid, prev, pin
                            )));
                        }
                        expected_drivers[nid.index()] = Some(pin);
                    }
                    PortDir::Input | PortDir::Inout => {
                        *expected_users[nid.index()]
                            .entry((cell.id, conn.port))
                            .or_insert(0) += 1;
                    }
                }
            }
        }

        for (idx, net) in self.nets.iter().enumerate() {
            if net.id != NetId(idx as u32) {
                return Err(IrError::Inconsistent(format!(
                    "net at index {idx} has mismatched id {:?}",
                    net.id
                )));
            }
            if let Some(driver) = &net.driver {
                if driver.cell.index() >= num_cells {
                    return Err(IrError::Inconsistent(format!(
                        "net {:?} driver references out-of-range cell {:?}",
                        net.id, driver.cell
                    )));
                }
                if (driver.port.0 as usize) >= num_syms {
                    return Err(IrError::Inconsistent(format!(
                        "net {:?} driver references out-of-range port {:?}",
                        net.id, driver.port
                    )));
                }
            }
            if net.driver != expected_drivers[idx] {
                return Err(IrError::Inconsistent(format!(
                    "net {:?} driver {:?} disagrees with cell ports {:?}",
                    net.id, net.driver, expected_drivers[idx]
                )));
            }
            let mut actual_users: BTreeMap<(CellId, SymId), usize> = BTreeMap::new();
            for user in &net.users {
                if user.cell.index() >= num_cells {
                    return Err(IrError::Inconsistent(format!(
                        "net {:?} user references out-of-range cell {:?}",
                        net.id, user.cell
                    )));
                }
                if (user.port.0 as usize) >= num_syms {
                    return Err(IrError::Inconsistent(format!(
                        "net {:?} user references out-of-range port {:?}",
                        net.id, user.port
                    )));
                }
                *actual_users.entry((user.cell, user.port)).or_insert(0) += 1;
            }
            if actual_users != expected_users[idx] {
                return Err(IrError::Inconsistent(format!(
                    "net {:?} users {:?} disagree with cell ports {:?}",
                    net.id, actual_users, expected_users[idx]
                )));
            }
        }

        for tp in &self.top_ports {
            for &sig in &tp.bits {
                if let Signal::Net(nid) = sig
                    && nid.index() >= num_nets
                {
                    return Err(IrError::Inconsistent(format!(
                        "top port `{}` references out-of-range net {:?}",
                        tp.name, nid
                    )));
                }
            }
        }

        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn imports_yosys_json_losslessly_and_round_trips_serde() {
        let json = r#"{
          "modules": {
            "sub": {},
            "top": {
              "attributes": { "top": "00000000000000000000000000000001" },
              "ports": {
                "a": { "direction": "input", "bits": [2] },
                "y": { "direction": "output", "bits": [3] }
              },
              "netnames": {
                "a": { "bits": [2], "attributes": { "src": "top.v:2.10-2.11" } },
                "a_alias": { "bits": [2] },
                "y": { "bits": [3], "attributes": { "src": "top.v:3.10-3.11" } }
              },
              "cells": {
                "u_lut": {
                  "type": "LUT4",
                  "parameters": { "INIT": "1010101010101010" },
                  "attributes": { "src": "top.v:5.5-5.20" },
                  "port_directions": { "I0": "input", "I1": "input", "F": "output" },
                  "connections": { "I0": [2], "I1": ["1"], "F": [3] }
                }
              }
            }
          }
        }"#;

        let nl = Netlist::from_yosys_json(json, None).unwrap();
        assert_eq!(nl.top_module, "top");
        assert_eq!(nl.top_ports.len(), 2);
        assert_eq!(nl.cells[0].params["INIT"], "1010101010101010");
        assert!(
            nl.cells[0]
                .ports
                .iter()
                .any(|p| p.signal == Signal::Const(ConstBit::One))
        );

        // Verify deserialized interner & provenance rebuild lookup maps without duplicate IDs.
        let ser = serde_json::to_string(&nl).unwrap();
        // `IdVec` is `#[serde(transparent)]`: cells and nets stay bare arrays.
        let value: serde_json::Value = serde_json::from_str(&ser).unwrap();
        assert_eq!(value["cells"].as_array().map(Vec::len), Some(1));
        assert!(value["nets"].is_array());
        let mut de: Netlist = serde_json::from_str(&ser).unwrap();
        assert_eq!(de.nets[0].aliases, ["a_alias"]);
        let sym_before = de.cells[0].kind;
        assert_eq!(de.interner.intern("LUT4"), sym_before);
        let fid_before = de
            .provenance
            .span(de.provenance.cell_spans(CellId(0))[0])
            .file;
        assert_eq!(de.provenance.intern_file("top.v"), fid_before);
    }

    #[test]
    fn duplicate_driver_is_rejected() {
        let mut nl = Netlist::new("dup");
        let n = nl.add_net("n");
        let c0 = nl.add_cell("c0", "LUT4");
        let c1 = nl.add_cell("c1", "LUT4");
        nl.connect(c0, "F", PortDir::Output, n).unwrap();
        let err = nl.connect(c1, "F", PortDir::Output, n).unwrap_err();
        assert!(matches!(err, IrError::DuplicateDriver { .. }));
    }

    #[test]
    fn check_consistency_catches_double_bookkeeping_drift() {
        let mut nl = Netlist::new("top");
        let n0 = nl.add_net("n0");
        let n1 = nl.add_net("n1");
        let c0 = nl.add_cell("c0", "LUT4");
        let c1 = nl.add_cell("c1", "LUT4");
        nl.connect(c0, "F", PortDir::Output, n0).unwrap();
        nl.connect(c1, "I0", PortDir::Input, n0).unwrap();
        nl.connect(c1, "F", PortDir::Output, n1).unwrap();
        nl.check_consistency().unwrap();

        // Break net.users without updating cell.ports.
        let mut broken_users = nl.clone();
        broken_users.nets[n0].users.clear();
        assert!(matches!(
            broken_users.check_consistency(),
            Err(IrError::Inconsistent(_))
        ));

        // Break net.driver without updating cell.ports.
        let mut broken_driver = nl.clone();
        broken_driver.nets[n0].driver = None;
        assert!(matches!(
            broken_driver.check_consistency(),
            Err(IrError::Inconsistent(_))
        ));

        // Dangling net ID on a cell port.
        let mut broken_port = nl.clone();
        broken_port.cells[c1].ports[0].signal = Signal::Net(NetId(99));
        assert!(matches!(
            broken_port.check_consistency(),
            Err(IrError::Inconsistent(_))
        ));
    }
}
