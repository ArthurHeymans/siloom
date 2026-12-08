//! Siloom FPGA Interchange `PhysicalNetlist` binary Cap'n Proto (`.phys`)
//! encoder/decoder and JSON debug emitter (`InterchangeEmitter`).
//!
//! Binary `.phys` encoding follows the exact CHIPS Alliance `PhysicalNetlist.capnp`
//! schema (RapidWright default: gzipped unpacked Cap'n Proto stream,
//! `IS_GZIPPED = true, IS_PACKED = false`).

use crate::capnp_wire::{MessageBuilder, MessageReader, ReaderOptions, StructReader, StructSlot};
use crate::device::{InterchangeDevice, InterchangeError, PipKind};
use crate::schema::physical_netlist as pn;
use rustc_hash::{FxHashMap, FxHashSet};
use serde_json::{Value, json};
use siloom_pack::{BitstreamEmitter, EmitError};
use siloom_physdb::{DeviceView, PackedDesign, PipId, PlacedRouted, WireId};
use std::collections::BTreeMap;

/// Physical net type (`PhysicalNetlist.PhysNet.NetType`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PhysNetType {
    Signal,
    Gnd,
    Vcc,
}

impl PhysNetType {
    fn to_wire(self) -> u16 {
        match self {
            Self::Signal => pn::NET_TYPE_SIGNAL,
            Self::Gnd => pn::NET_TYPE_GND,
            Self::Vcc => pn::NET_TYPE_VCC,
        }
    }

    fn from_wire(v: u16) -> Result<Self, InterchangeError> {
        match v {
            pn::NET_TYPE_SIGNAL => Ok(Self::Signal),
            pn::NET_TYPE_GND => Ok(Self::Gnd),
            pn::NET_TYPE_VCC => Ok(Self::Vcc),
            other => Err(InterchangeError::InvalidDevice(format!(
                "unknown PhysNet.NetType enum value {other}"
            ))),
        }
    }
}

/// Physical-only cell type (`PhysicalNetlist.PhysCellType`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PhysCellType {
    Locked,
    Port,
    Gnd,
    Vcc,
}

impl PhysCellType {
    fn to_wire(self) -> u16 {
        match self {
            Self::Locked => pn::PHYS_CELL_TYPE_LOCKED,
            Self::Port => pn::PHYS_CELL_TYPE_PORT,
            Self::Gnd => pn::PHYS_CELL_TYPE_GND,
            Self::Vcc => pn::PHYS_CELL_TYPE_VCC,
        }
    }

    fn from_wire(v: u16) -> Result<Self, InterchangeError> {
        match v {
            pn::PHYS_CELL_TYPE_LOCKED => Ok(Self::Locked),
            pn::PHYS_CELL_TYPE_PORT => Ok(Self::Port),
            pn::PHYS_CELL_TYPE_GND => Ok(Self::Gnd),
            pn::PHYS_CELL_TYPE_VCC => Ok(Self::Vcc),
            other => Err(InterchangeError::InvalidDevice(format!(
                "unknown PhysCellType enum value {other}"
            ))),
        }
    }
}

/// Decoded/in-memory `PhysicalNetlist.PinMapping`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DecodedPinMapping {
    pub cell_pin: String,
    pub bel: String,
    pub bel_pin: String,
    pub is_fixed: bool,
    /// `Some((multi_cell, multi_type))` when the `otherCell` union arm is set, `None` for `multi`.
    pub other_cell: Option<(String, String)>,
}

/// Decoded/in-memory `PhysicalNetlist.CellPlacement`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DecodedCellPlacement {
    pub cell_name: String,
    pub cell_type: String,
    pub site: String,
    pub bel: String,
    pub pin_map: Vec<DecodedPinMapping>,
    pub other_bels: Vec<String>,
    pub is_bel_fixed: bool,
    pub is_site_fixed: bool,
    pub alt_site_type: String,
}

/// Decoded/in-memory `PhysicalNetlist.RouteBranch.routeSegment` union.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum DecodedRouteSegment {
    BelPin {
        site: String,
        bel: String,
        pin: String,
    },
    SitePin {
        site: String,
        pin: String,
    },
    Pip {
        tile: String,
        wire0: String,
        wire1: String,
        forward: bool,
        is_fixed: bool,
        site: Option<String>,
    },
    SitePip {
        site: String,
        bel: String,
        pin: String,
        is_fixed: bool,
        is_inverting: bool,
    },
}

/// Decoded/in-memory `PhysicalNetlist.RouteBranch` tree node.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DecodedRouteBranch {
    pub segment: DecodedRouteSegment,
    pub branches: Vec<DecodedRouteBranch>,
}

impl Drop for DecodedRouteBranch {
    fn drop(&mut self) {
        // Iteratively drain descendants so arbitrarily deep trees cannot overflow the stack on drop.
        let mut stack = std::mem::take(&mut self.branches);
        while let Some(mut node) = stack.pop() {
            stack.append(&mut node.branches);
        }
    }
}

/// Decoded/in-memory `PhysicalNetlist.PhysNode`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DecodedPhysNode {
    pub tile: String,
    pub wire: String,
    pub is_fixed: bool,
}

/// Decoded/in-memory `PhysicalNetlist.PhysNet`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DecodedPhysNet {
    pub name: String,
    pub net_type: PhysNetType,
    pub sources: Vec<DecodedRouteBranch>,
    pub stubs: Vec<DecodedRouteBranch>,
    pub stub_nodes: Vec<DecodedPhysNode>,
}

/// Decoded/in-memory `PhysicalNetlist.PhysCell`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DecodedPhysCell {
    pub cell_name: String,
    pub phys_type: PhysCellType,
}

/// Decoded/in-memory `PhysicalNetlist.SiteInstance`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DecodedSiteInstance {
    pub site: String,
    pub site_type: String,
}

/// Decoded/in-memory upstream CHIPS Alliance `PhysicalNetlist.capnp` message.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DecodedPhysNetlist {
    pub part: String,
    pub placements: Vec<DecodedCellPlacement>,
    pub phys_nets: Vec<DecodedPhysNet>,
    pub phys_cells: Vec<DecodedPhysCell>,
    pub site_insts: Vec<DecodedSiteInstance>,
    pub properties: Vec<(String, String)>,
    pub null_net: Option<DecodedPhysNet>,
}

/// Deterministic first-use string table interner for `PhysNetlist.strList`.
#[derive(Default)]
struct StrInterner {
    strings: Vec<String>,
    index: FxHashMap<String, u32>,
}

impl StrInterner {
    fn intern(&mut self, s: &str) -> u32 {
        if let Some(&id) = self.index.get(s) {
            return id;
        }
        let id = self.strings.len() as u32;
        self.strings.push(s.to_owned());
        self.index.insert(s.to_owned(), id);
        id
    }
}

/// Emits Siloom's FPGA Interchange `PhysicalNetlist` in both binary Cap'n Proto
/// (`.phys`, RapidWright-compatible) and debug JSON formats.
pub struct InterchangeEmitter<'a> {
    device: &'a InterchangeDevice,
}

impl<'a> InterchangeEmitter<'a> {
    pub fn new(device: &'a InterchangeDevice) -> Self {
        Self { device }
    }

    /// Build the structured `PhysicalNetlist` model from a placed & routed design.
    pub fn build_phys_netlist(
        &self,
        packed: &PackedDesign,
        pr: &PlacedRouted,
    ) -> Result<DecodedPhysNetlist, EmitError> {
        let nl = &packed.netlist;
        let mut placements = Vec::with_capacity(nl.cells.len());
        let mut site_types_used: BTreeMap<String, String> = BTreeMap::new();
        let phys_cells = Vec::new();

        for cell in &nl.cells {
            let cell_kind = nl.interner.resolve(cell.kind);
            let &bel_id = pr.cell_to_bel.get(&cell.id).ok_or_else(|| {
                EmitError::Failed(format!(
                    "cell `{}` ({:?}) is unplaced",
                    cell.hier_name, cell.id
                ))
            })?;
            let bel = self.device.bel_info(bel_id).ok_or_else(|| {
                EmitError::Failed(format!("BEL {bel_id:?} not found in InterchangeDevice"))
            })?;

            site_types_used
                .entry(bel.site_name.clone())
                .or_insert_with(|| bel.site_type.clone());

            let is_fixed = packed.fixed_bels.contains_key(&cell.id);
            let mut pin_map = Vec::with_capacity(cell.ports.len());
            for p in &cell.ports {
                let logical_port = nl.interner.resolve(p.port);
                let phys_pin = packed.physical_pin(cell.id, p.port);
                pin_map.push(DecodedPinMapping {
                    cell_pin: logical_port.to_owned(),
                    bel: bel.bel_name.clone(),
                    bel_pin: phys_pin.to_owned(),
                    is_fixed,
                    other_cell: None,
                });
            }

            placements.push(DecodedCellPlacement {
                cell_name: cell.hier_name.clone(),
                cell_type: cell_kind.to_owned(),
                site: bel.site_name.clone(),
                bel: bel.bel_name.clone(),
                pin_map,
                other_bels: Vec::new(),
                is_bel_fixed: is_fixed,
                is_site_fixed: is_fixed,
                alt_site_type: String::new(),
            });
        }

        let gnd_cell_type = if self.device.constants.gnd_cell_type.is_empty() {
            "GND"
        } else {
            self.device.constants.gnd_cell_type.as_str()
        };
        let vcc_cell_type = if self.device.constants.vcc_cell_type.is_empty() {
            "VCC"
        } else {
            self.device.constants.vcc_cell_type.as_str()
        };
        let gnd_net_name = self
            .device
            .constants
            .gnd_net_name
            .as_deref()
            .unwrap_or("GLOBAL_LOGIC0");
        let vcc_net_name = self
            .device
            .constants
            .vcc_net_name
            .as_deref()
            .unwrap_or("GLOBAL_LOGIC1");

        let mut phys_nets = Vec::with_capacity(nl.nets.len());
        for net in &nl.nets {
            let mut net_type = PhysNetType::Signal;
            if let Some(drv) = &net.driver {
                let dk = nl.interner.resolve(nl.cells[drv.cell.0 as usize].kind);
                if dk == gnd_cell_type || dk == "GND" {
                    net_type = PhysNetType::Gnd;
                } else if dk == vcc_cell_type || dk == "VCC" {
                    net_type = PhysNetType::Vcc;
                }
            } else if net.hier_name == gnd_net_name {
                net_type = PhysNetType::Gnd;
            } else if net.hier_name == vcc_net_name {
                net_type = PhysNetType::Vcc;
            }

            // Collect sink BEL pins keyed by their physical WireId.
            let mut sinks_by_wire: BTreeMap<WireId, Vec<DecodedRouteSegment>> = BTreeMap::new();
            for u in &net.users {
                let u_cell = &nl.cells[u.cell.0 as usize];
                let u_port = packed.physical_pin(u.cell, u.port);
                let bel_id = pr.cell_to_bel.get(&u.cell).copied().ok_or_else(|| {
                    EmitError::Failed(format!(
                        "sink cell `{}` of net `{}` is unplaced",
                        u_cell.hier_name, net.hier_name
                    ))
                })?;
                let bel = self.device.bel_info(bel_id).ok_or_else(|| {
                    EmitError::Failed(format!("BEL {bel_id:?} not found in InterchangeDevice"))
                })?;
                let &wire_id = bel.pins.get(u_port).ok_or_else(|| {
                    EmitError::Failed(format!(
                        "missing BEL pin `{u_port}` on `{}` ({bel_id:?}) for net `{}`",
                        bel.bel_name, net.hier_name
                    ))
                })?;
                sinks_by_wire
                    .entry(wire_id)
                    .or_default()
                    .push(DecodedRouteSegment::BelPin {
                        site: bel.site_name.clone(),
                        bel: bel.bel_name.clone(),
                        pin: u_port.to_owned(),
                    });
            }

            // Build directed adjacency from the net's routed PIPs.
            let mut adj: BTreeMap<WireId, Vec<PipId>> = BTreeMap::new();
            let net_pip_slice = pr.net_pips.get(&net.id).map(Vec::as_slice).unwrap_or(&[]);
            for &pid in net_pip_slice {
                let pip = self.device.pip_info(pid).ok_or_else(|| {
                    EmitError::Failed(format!("PIP {pid:?} not found in InterchangeDevice"))
                })?;
                adj.entry(pip.src).or_default().push(pid);
            }
            for list in adj.values_mut() {
                list.sort_by_key(|p| p.0);
                list.dedup();
            }

            let mut sources = Vec::new();
            let mut stubs = Vec::new();
            let mut used_pips: FxHashSet<PipId> = FxHashSet::default();

            if let Some(drv) = &net.driver {
                let drv_cell = &nl.cells[drv.cell.0 as usize];
                let drv_port = packed.physical_pin(drv.cell, drv.port);
                let bel_id = pr.cell_to_bel.get(&drv.cell).copied().ok_or_else(|| {
                    EmitError::Failed(format!(
                        "driver cell `{}` of net `{}` is unplaced",
                        drv_cell.hier_name, net.hier_name
                    ))
                })?;
                let bel = self.device.bel_info(bel_id).ok_or_else(|| {
                    EmitError::Failed(format!("BEL {bel_id:?} not found in InterchangeDevice"))
                })?;
                let &drv_wire = bel.pins.get(drv_port).ok_or_else(|| {
                    EmitError::Failed(format!(
                        "missing BEL pin `{drv_port}` on `{}` ({bel_id:?}) for net `{}`",
                        bel.bel_name, net.hier_name
                    ))
                })?;

                let root_seg = DecodedRouteSegment::BelPin {
                    site: bel.site_name.clone(),
                    bel: bel.bel_name.clone(),
                    pin: drv_port.to_owned(),
                };
                let root_branch = self.build_route_tree(
                    root_seg,
                    drv_wire,
                    &adj,
                    &sinks_by_wire,
                    &mut used_pips,
                )?;
                sources.push(root_branch);
            }

            // Without a driver there is no route tree to hang the sinks on;
            // keep them as stubs so the net still lists its pins.
            if net.driver.is_none() {
                for segment in sinks_by_wire.values().flatten() {
                    stubs.push(DecodedRouteBranch {
                        segment: segment.clone(),
                        branches: Vec::new(),
                    });
                }
            }

            // Any PIPs not reachable from the driver become stubs.
            for &pid in net_pip_slice {
                if !used_pips.contains(&pid) {
                    let pip = self.device.pip_info(pid).ok_or_else(|| {
                        EmitError::Failed(format!("PIP {pid:?} not found in InterchangeDevice"))
                    })?;
                    stubs.push(DecodedRouteBranch {
                        segment: pip_to_route_segment(pip),
                        branches: Vec::new(),
                    });
                }
            }

            phys_nets.push(DecodedPhysNet {
                name: net.hier_name.clone(),
                net_type,
                sources,
                stubs,
                stub_nodes: Vec::new(),
            });
        }

        let site_insts = site_types_used
            .into_iter()
            .map(|(site, site_type)| DecodedSiteInstance { site, site_type })
            .collect();

        let properties = vec![
            ("SILOOM_TOP_MODULE".to_owned(), nl.top_module.clone()),
            (
                "SILOOM_PACKAGE".to_owned(),
                self.device.meta.package.clone(),
            ),
            (
                "SILOOM_SPEED_GRADE".to_owned(),
                self.device.meta.speed_grade.clone(),
            ),
        ];

        let null_net = Some(DecodedPhysNet {
            name: String::new(),
            net_type: PhysNetType::Signal,
            sources: Vec::new(),
            stubs: Vec::new(),
            stub_nodes: Vec::new(),
        });

        Ok(DecodedPhysNetlist {
            part: self.device.meta.part.clone(),
            placements,
            phys_nets,
            phys_cells,
            site_insts,
            properties,
            null_net,
        })
    }

    /// Build a `DecodedRouteBranch` tree iteratively from `root_wire` through `adj` to sinks.
    fn build_route_tree(
        &self,
        root_seg: DecodedRouteSegment,
        root_wire: WireId,
        adj: &BTreeMap<WireId, Vec<PipId>>,
        sinks_by_wire: &BTreeMap<WireId, Vec<DecodedRouteSegment>>,
        used_pips: &mut FxHashSet<PipId>,
    ) -> Result<DecodedRouteBranch, EmitError> {
        // Build a flat arena of nodes via iterative BFS/DFS, then materialize bottom-up
        // so arbitrarily deep routing trees never overflow the call stack.
        struct ArenaNode {
            segment: DecodedRouteSegment,
            children: Vec<usize>,
        }

        let mut arena: Vec<ArenaNode> = vec![ArenaNode {
            segment: root_seg,
            children: Vec::new(),
        }];
        let mut visited_wires: FxHashSet<WireId> = FxHashSet::default();
        visited_wires.insert(root_wire);

        let mut stack: Vec<(usize, WireId)> = vec![(0, root_wire)];
        while let Some((node_idx, wire)) = stack.pop() {
            // Attach any sink BEL pins directly on this wire.
            if let Some(sinks) = sinks_by_wire.get(&wire) {
                for sink_seg in sinks {
                    let child_idx = arena.len();
                    arena.push(ArenaNode {
                        segment: sink_seg.clone(),
                        children: Vec::new(),
                    });
                    arena[node_idx].children.push(child_idx);
                }
            }
            // Traverse outgoing PIPs in deterministic order.
            if let Some(out_pips) = adj.get(&wire) {
                for &pid in out_pips {
                    let pip = self.device.pip_info(pid).ok_or_else(|| {
                        EmitError::Failed(format!("PIP {pid:?} not found in InterchangeDevice"))
                    })?;
                    if visited_wires.insert(pip.dst) {
                        used_pips.insert(pid);
                        let child_idx = arena.len();
                        arena.push(ArenaNode {
                            segment: pip_to_route_segment(pip),
                            children: Vec::new(),
                        });
                        arena[node_idx].children.push(child_idx);
                        stack.push((child_idx, pip.dst));
                    }
                }
            }
        }

        // Materialize arena into nested `DecodedRouteBranch` iteratively (reverse topological order).
        let mut built: Vec<Option<DecodedRouteBranch>> = vec![None; arena.len()];
        for idx in (0..arena.len()).rev() {
            let mut child_branches = Vec::with_capacity(arena[idx].children.len());
            for &cidx in &arena[idx].children {
                if let Some(cb) = built[cidx].take() {
                    child_branches.push(cb);
                }
            }
            built[idx] = Some(DecodedRouteBranch {
                segment: arena[idx].segment.clone(),
                branches: child_branches,
            });
        }

        Ok(built[0]
            .take()
            .expect("arena root node is always materialized"))
    }

    /// Encode a placed & routed design into an upstream CHIPS Alliance `PhysicalNetlist.capnp`
    /// binary `.phys` stream (gzipped unpacked Cap'n Proto when `gzip == true`, matching
    /// RapidWright's default `IS_GZIPPED = true, IS_PACKED = false`).
    pub fn emit_phys_capnp(
        &self,
        packed: &PackedDesign,
        pr: &PlacedRouted,
        gzip: bool,
    ) -> Result<Vec<u8>, EmitError> {
        let model = self.build_phys_netlist(packed, pr)?;
        Ok(encode_phys_netlist_capnp(&model, gzip))
    }

    /// Emit the human-readable JSON debug representation of the placed & routed design.
    pub fn emit_json(&self, packed: &PackedDesign, pr: &PlacedRouted) -> Result<String, EmitError> {
        let nl = &packed.netlist;

        let mut placements: Vec<Value> = Vec::with_capacity(nl.cells.len());
        for cell in &nl.cells {
            let &bel_id = pr.cell_to_bel.get(&cell.id).ok_or_else(|| {
                EmitError::Failed(format!(
                    "cell `{}` ({:?}) is unplaced",
                    cell.hier_name, cell.id
                ))
            })?;
            let bel = self.device.bel_info(bel_id).ok_or_else(|| {
                EmitError::Failed(format!("BEL {bel_id:?} not found in InterchangeDevice"))
            })?;
            let cell_kind = nl.interner.resolve(cell.kind);
            placements.push(json!({
                "cell": cell.hier_name,
                "type": cell_kind,
                "tile": bel.tile_name,
                "site": bel.site_name,
                "siteType": bel.site_type,
                "bel": bel.bel_name,
                "belKind": bel.kind,
                "coord": {
                    "x": bel.coord.x,
                    "y": bel.coord.y,
                    "z": bel.z,
                },
                "fixed": packed.fixed_bels.contains_key(&cell.id),
                "params": cell.params,
                "attrs": cell.attrs,
            }));
        }

        let mut phys_nets: Vec<Value> = Vec::with_capacity(nl.nets.len());
        for net in &nl.nets {
            let driver_val = if let Some(drv) = &net.driver {
                let drv_cell = &nl.cells[drv.cell.0 as usize];
                let drv_port = packed.physical_pin(drv.cell, drv.port);
                let bel_id = pr.cell_to_bel.get(&drv.cell).copied().ok_or_else(|| {
                    EmitError::Failed(format!(
                        "driver cell `{}` of net `{}` is unplaced",
                        drv_cell.hier_name, net.hier_name
                    ))
                })?;
                let bel = self.device.bel_info(bel_id).ok_or_else(|| {
                    EmitError::Failed(format!("BEL {bel_id:?} not found in InterchangeDevice"))
                })?;
                let wire_name = bel
                    .pins
                    .get(drv_port)
                    .and_then(|&w| self.device.node_info(w))
                    .map(|n| n.name.as_str())
                    .ok_or_else(|| {
                        EmitError::Failed(format!(
                            "missing BEL pin `{drv_port}` on `{}` ({bel_id:?}) for net `{}`",
                            bel.bel_name, net.hier_name
                        ))
                    })?;
                json!({
                    "cell": drv_cell.hier_name,
                    "port": drv_port,
                    "site": bel.site_name,
                    "bel": bel.bel_name,
                    "wire": wire_name,
                })
            } else {
                Value::Null
            };

            let mut sinks_val = Vec::with_capacity(net.users.len());
            for u in &net.users {
                let u_cell = &nl.cells[u.cell.0 as usize];
                let u_port = packed.physical_pin(u.cell, u.port);
                let bel_id = pr.cell_to_bel.get(&u.cell).copied().ok_or_else(|| {
                    EmitError::Failed(format!(
                        "sink cell `{}` of net `{}` is unplaced",
                        u_cell.hier_name, net.hier_name
                    ))
                })?;
                let bel = self.device.bel_info(bel_id).ok_or_else(|| {
                    EmitError::Failed(format!("BEL {bel_id:?} not found in InterchangeDevice"))
                })?;
                let wire_name = bel
                    .pins
                    .get(u_port)
                    .and_then(|&w| self.device.node_info(w))
                    .map(|n| n.name.as_str())
                    .ok_or_else(|| {
                        EmitError::Failed(format!(
                            "missing BEL pin `{u_port}` on `{}` ({bel_id:?}) for net `{}`",
                            bel.bel_name, net.hier_name
                        ))
                    })?;
                sinks_val.push(json!({
                    "cell": u_cell.hier_name,
                    "port": u_port,
                    "site": bel.site_name,
                    "bel": bel.bel_name,
                    "wire": wire_name,
                }));
            }

            let mut pips_val = Vec::new();
            if let Some(pips) = pr.net_pips.get(&net.id) {
                pips_val.reserve(pips.len());
                for &pid in pips {
                    let pip = self.device.pip_info(pid).ok_or_else(|| {
                        EmitError::Failed(format!("PIP {pid:?} not found in InterchangeDevice"))
                    })?;
                    pips_val.push(json!({
                        "tile": pip.tile_name,
                        "wire0": pip.src_wire_name,
                        "wire1": pip.dst_wire_name,
                        "directional": pip.directional,
                        "delayMinPs": pip.delay.min.0,
                        "delayMaxPs": pip.delay.max.0,
                    }));
                }
            }

            phys_nets.push(json!({
                "name": net.hier_name,
                "isClock": net.is_clock,
                "driver": driver_val,
                "sinks": sinks_val,
                "pips": pips_val,
            }));
        }

        let doc = json!({
            "format": "fpga-interchange-physical-netlist-json",
            "schemaVersion": 1,
            "part": self.device.meta.part,
            "family": self.device.meta.family,
            "package": self.device.meta.package,
            "speedGrade": self.device.meta.speed_grade,
            "topModule": nl.top_module,
            "placements": placements,
            "physNets": phys_nets,
        });

        serde_json::to_string_pretty(&doc).map_err(|e| EmitError::Failed(e.to_string()))
    }
}

impl BitstreamEmitter for InterchangeEmitter<'_> {
    fn emit_config(
        &self,
        _db: &dyn DeviceView,
        packed: &PackedDesign,
        pr: &PlacedRouted,
    ) -> Result<String, EmitError> {
        self.emit_json(packed, pr)
    }
}

fn pip_to_route_segment(pip: &crate::device::InterchangePip) -> DecodedRouteSegment {
    match &pip.kind {
        PipKind::TilePip { forward } => DecodedRouteSegment::Pip {
            tile: pip.tile_name.clone(),
            wire0: pip.src_wire_name.clone(),
            wire1: pip.dst_wire_name.clone(),
            forward: *forward,
            is_fixed: false,
            site: None,
        },
        PipKind::SitePin {
            site_name,
            pin_name,
        } => DecodedRouteSegment::SitePin {
            site: site_name.clone(),
            pin: pin_name.clone(),
        },
        PipKind::SitePip {
            site_name,
            bel_name,
            pin_name,
            is_inverting,
        } => DecodedRouteSegment::SitePip {
            site: site_name.clone(),
            bel: bel_name.clone(),
            pin: pin_name.clone(),
            is_fixed: false,
            is_inverting: *is_inverting,
        },
    }
}

/// Encode a [`DecodedPhysNetlist`] into a real upstream CHIPS Alliance `PhysicalNetlist.capnp`
/// binary stream (gzipped unpacked when `gzip == true`, raw unpacked when `gzip == false`).
pub fn encode_phys_netlist_capnp(model: &DecodedPhysNetlist, gzip: bool) -> Vec<u8> {
    let mut mb = MessageBuilder::new();
    let mut interner = StrInterner::default();
    let root = mb.init_root(pn::PHYS_NETLIST_DATA_WORDS, pn::PHYS_NETLIST_PTR_WORDS);

    // p0: part (Text)
    mb.set_text(0, root.ptr_word + pn::PHYS_NETLIST_PTR_PART, &model.part);

    // p1: placements List(CellPlacement)
    if !model.placements.is_empty() {
        let slots = mb.init_struct_list(
            0,
            root.ptr_word + pn::PHYS_NETLIST_PTR_PLACEMENTS,
            model.placements.len(),
            pn::CELL_PLACEMENT_DATA_WORDS,
            pn::CELL_PLACEMENT_PTR_WORDS,
        );
        for (slot, pl) in slots.into_iter().zip(&model.placements) {
            let cell_name = interner.intern(&pl.cell_name);
            let cell_type = interner.intern(&pl.cell_type);
            let site = interner.intern(&pl.site);
            let bel = interner.intern(&pl.bel);
            let alt_site_type = interner.intern(&pl.alt_site_type);
            mb.set_u32(slot, pn::CELL_PLACEMENT_U32_CELL_NAME, cell_name);
            mb.set_u32(slot, pn::CELL_PLACEMENT_U32_TYPE, cell_type);
            mb.set_u32(slot, pn::CELL_PLACEMENT_U32_SITE, site);
            mb.set_u32(slot, pn::CELL_PLACEMENT_U32_BEL, bel);
            mb.set_bool(slot, pn::CELL_PLACEMENT_BIT_IS_BEL_FIXED, pl.is_bel_fixed);
            mb.set_bool(slot, pn::CELL_PLACEMENT_BIT_IS_SITE_FIXED, pl.is_site_fixed);
            mb.set_u32(slot, pn::CELL_PLACEMENT_U32_ALT_SITE_TYPE, alt_site_type);

            if !pl.pin_map.is_empty() {
                let pm_slots = mb.init_struct_list(
                    0,
                    slot.ptr_word + pn::CELL_PLACEMENT_PTR_PIN_MAP,
                    pl.pin_map.len(),
                    pn::PIN_MAPPING_DATA_WORDS,
                    pn::PIN_MAPPING_PTR_WORDS,
                );
                for (pms, pm) in pm_slots.into_iter().zip(&pl.pin_map) {
                    let cp = interner.intern(&pm.cell_pin);
                    let b = interner.intern(&pm.bel);
                    let bp = interner.intern(&pm.bel_pin);
                    mb.set_u32(pms, pn::PIN_MAPPING_U32_CELL_PIN, cp);
                    mb.set_u32(pms, pn::PIN_MAPPING_U32_BEL, b);
                    mb.set_u32(pms, pn::PIN_MAPPING_U32_BEL_PIN, bp);
                    mb.set_bool(pms, pn::PIN_MAPPING_BIT_IS_FIXED, pm.is_fixed);
                    if let Some((mc, mt)) = &pm.other_cell {
                        mb.set_u16(
                            pms,
                            pn::PIN_MAPPING_U16_OTHER_CELL_TAG,
                            pn::PIN_MAPPING_TAG_OTHER_CELL,
                        );
                        let mslot = mb.init_struct(
                            0,
                            pms.ptr_word + pn::PIN_MAPPING_PTR_OTHER_CELL,
                            pn::MULTI_CELL_PIN_DATA_WORDS,
                            pn::MULTI_CELL_PIN_PTR_WORDS,
                        );
                        let mci = interner.intern(mc);
                        let mti = interner.intern(mt);
                        mb.set_u32(mslot, pn::MULTI_CELL_PIN_U32_MULTI_CELL, mci);
                        mb.set_u32(mslot, pn::MULTI_CELL_PIN_U32_MULTI_TYPE, mti);
                    } else {
                        mb.set_u16(
                            pms,
                            pn::PIN_MAPPING_U16_OTHER_CELL_TAG,
                            pn::PIN_MAPPING_TAG_MULTI,
                        );
                    }
                }
            }
            if !pl.other_bels.is_empty() {
                let ob: Vec<u32> = pl.other_bels.iter().map(|s| interner.intern(s)).collect();
                mb.set_u32_list(0, slot.ptr_word + pn::CELL_PLACEMENT_PTR_OTHER_BELS, &ob);
            }
        }
    }

    // p2: physNets List(PhysNet)
    if !model.phys_nets.is_empty() {
        let net_slots = mb.init_struct_list(
            0,
            root.ptr_word + pn::PHYS_NETLIST_PTR_PHYS_NETS,
            model.phys_nets.len(),
            pn::PHYS_NET_DATA_WORDS,
            pn::PHYS_NET_PTR_WORDS,
        );
        for (nslot, net) in net_slots.into_iter().zip(&model.phys_nets) {
            write_phys_net(&mut mb, &mut interner, nslot, net);
        }
    }

    // p3: physCells List(PhysCell)
    if !model.phys_cells.is_empty() {
        let cell_slots = mb.init_struct_list(
            0,
            root.ptr_word + pn::PHYS_NETLIST_PTR_PHYS_CELLS,
            model.phys_cells.len(),
            pn::PHYS_CELL_DATA_WORDS,
            pn::PHYS_CELL_PTR_WORDS,
        );
        for (cslot, pc) in cell_slots.into_iter().zip(&model.phys_cells) {
            let cname = interner.intern(&pc.cell_name);
            mb.set_u32(cslot, pn::PHYS_CELL_U32_CELL_NAME, cname);
            mb.set_u16(cslot, pn::PHYS_CELL_U16_PHYS_TYPE, pc.phys_type.to_wire());
        }
    }

    // p5: siteInsts List(SiteInstance)
    if !model.site_insts.is_empty() {
        let si_slots = mb.init_struct_list(
            0,
            root.ptr_word + pn::PHYS_NETLIST_PTR_SITE_INSTS,
            model.site_insts.len(),
            pn::SITE_INSTANCE_DATA_WORDS,
            pn::SITE_INSTANCE_PTR_WORDS,
        );
        for (slot, si) in si_slots.into_iter().zip(&model.site_insts) {
            let s = interner.intern(&si.site);
            let t = interner.intern(&si.site_type);
            mb.set_u32(slot, pn::SITE_INSTANCE_U32_SITE, s);
            mb.set_u32(slot, pn::SITE_INSTANCE_U32_TYPE, t);
        }
    }

    // p6: properties List(Property)
    if !model.properties.is_empty() {
        let prop_slots = mb.init_struct_list(
            0,
            root.ptr_word + pn::PHYS_NETLIST_PTR_PROPERTIES,
            model.properties.len(),
            pn::PROPERTY_DATA_WORDS,
            pn::PROPERTY_PTR_WORDS,
        );
        for (slot, (k, v)) in prop_slots.into_iter().zip(&model.properties) {
            let ki = interner.intern(k);
            let vi = interner.intern(v);
            mb.set_u32(slot, pn::PROPERTY_U32_KEY, ki);
            mb.set_u32(slot, pn::PROPERTY_U32_VALUE, vi);
        }
    }

    // p7: nullNet PhysNet
    if let Some(null_net) = &model.null_net {
        let nslot = mb.init_struct(
            0,
            root.ptr_word + pn::PHYS_NETLIST_PTR_NULL_NET,
            pn::PHYS_NET_DATA_WORDS,
            pn::PHYS_NET_PTR_WORDS,
        );
        write_phys_net(&mut mb, &mut interner, nslot, null_net);
    }

    // p4: strList List(Text) (written last so all interned strings are included).
    let str_refs: Vec<&str> = interner.strings.iter().map(String::as_str).collect();
    mb.set_text_list(0, root.ptr_word + pn::PHYS_NETLIST_PTR_STR_LIST, &str_refs);

    if gzip {
        mb.to_gzipped_unpacked_bytes()
    } else {
        mb.to_unpacked_bytes()
    }
}

fn write_phys_net(
    mb: &mut MessageBuilder,
    interner: &mut StrInterner,
    slot: StructSlot,
    net: &DecodedPhysNet,
) {
    let nname = interner.intern(&net.name);
    mb.set_u32(slot, pn::PHYS_NET_U32_NAME, nname);
    mb.set_u16(slot, pn::PHYS_NET_U16_TYPE, net.net_type.to_wire());

    if !net.sources.is_empty() {
        write_route_branch_list(
            mb,
            interner,
            slot.ptr_word + pn::PHYS_NET_PTR_SOURCES,
            &net.sources,
        );
    }
    if !net.stubs.is_empty() {
        write_route_branch_list(
            mb,
            interner,
            slot.ptr_word + pn::PHYS_NET_PTR_STUBS,
            &net.stubs,
        );
    }
    if !net.stub_nodes.is_empty() {
        let sn_slots = mb.init_struct_list(
            0,
            slot.ptr_word + pn::PHYS_NET_PTR_STUB_NODES,
            net.stub_nodes.len(),
            pn::PHYS_NODE_DATA_WORDS,
            pn::PHYS_NODE_PTR_WORDS,
        );
        for (sns, sn) in sn_slots.into_iter().zip(&net.stub_nodes) {
            let tile = interner.intern(&sn.tile);
            let wire = interner.intern(&sn.wire);
            mb.set_u32(sns, pn::PHYS_NODE_U32_TILE, tile);
            mb.set_u32(sns, pn::PHYS_NODE_U32_WIRE, wire);
            mb.set_bool(sns, pn::PHYS_NODE_BIT_IS_FIXED, sn.is_fixed);
        }
    }
}

/// Iteratively encode a `List(RouteBranch)` so deep route trees never overflow the call stack.
fn write_route_branch_list(
    mb: &mut MessageBuilder,
    interner: &mut StrInterner,
    root_ptr_word: usize,
    roots: &[DecodedRouteBranch],
) {
    let mut work: Vec<(usize, &[DecodedRouteBranch])> = vec![(root_ptr_word, roots)];
    while let Some((ptr_word, branches)) = work.pop() {
        let slots = mb.init_struct_list(
            0,
            ptr_word,
            branches.len(),
            pn::ROUTE_BRANCH_DATA_WORDS,
            pn::ROUTE_BRANCH_PTR_WORDS,
        );
        for (bslot, rb) in slots.into_iter().zip(branches) {
            match &rb.segment {
                DecodedRouteSegment::BelPin { site, bel, pin } => {
                    mb.set_u16(
                        bslot,
                        pn::ROUTE_BRANCH_U16_SEG_TAG,
                        pn::ROUTE_SEG_TAG_BEL_PIN,
                    );
                    let seg = mb.init_struct(
                        0,
                        bslot.ptr_word + pn::ROUTE_BRANCH_PTR_SEGMENT,
                        pn::PHYS_BEL_PIN_DATA_WORDS,
                        pn::PHYS_BEL_PIN_PTR_WORDS,
                    );
                    let s = interner.intern(site);
                    let b = interner.intern(bel);
                    let p = interner.intern(pin);
                    mb.set_u32(seg, pn::PHYS_BEL_PIN_U32_SITE, s);
                    mb.set_u32(seg, pn::PHYS_BEL_PIN_U32_BEL, b);
                    mb.set_u32(seg, pn::PHYS_BEL_PIN_U32_PIN, p);
                }
                DecodedRouteSegment::SitePin { site, pin } => {
                    mb.set_u16(
                        bslot,
                        pn::ROUTE_BRANCH_U16_SEG_TAG,
                        pn::ROUTE_SEG_TAG_SITE_PIN,
                    );
                    let seg = mb.init_struct(
                        0,
                        bslot.ptr_word + pn::ROUTE_BRANCH_PTR_SEGMENT,
                        pn::PHYS_SITE_PIN_DATA_WORDS,
                        pn::PHYS_SITE_PIN_PTR_WORDS,
                    );
                    let s = interner.intern(site);
                    let p = interner.intern(pin);
                    mb.set_u32(seg, pn::PHYS_SITE_PIN_U32_SITE, s);
                    mb.set_u32(seg, pn::PHYS_SITE_PIN_U32_PIN, p);
                }
                DecodedRouteSegment::Pip {
                    tile,
                    wire0,
                    wire1,
                    forward,
                    is_fixed,
                    site,
                } => {
                    mb.set_u16(bslot, pn::ROUTE_BRANCH_U16_SEG_TAG, pn::ROUTE_SEG_TAG_PIP);
                    let seg = mb.init_struct(
                        0,
                        bslot.ptr_word + pn::ROUTE_BRANCH_PTR_SEGMENT,
                        pn::PHYS_PIP_DATA_WORDS,
                        pn::PHYS_PIP_PTR_WORDS,
                    );
                    let t = interner.intern(tile);
                    let w0 = interner.intern(wire0);
                    let w1 = interner.intern(wire1);
                    mb.set_u32(seg, pn::PHYS_PIP_U32_TILE, t);
                    mb.set_u32(seg, pn::PHYS_PIP_U32_WIRE0, w0);
                    mb.set_u32(seg, pn::PHYS_PIP_U32_WIRE1, w1);
                    mb.set_bool(seg, pn::PHYS_PIP_BIT_FORWARD, *forward);
                    mb.set_bool(seg, pn::PHYS_PIP_BIT_IS_FIXED, *is_fixed);
                    if let Some(site_name) = site {
                        let si = interner.intern(site_name);
                        mb.set_u16(seg, pn::PHYS_PIP_U16_SITE_TAG, pn::PHYS_PIP_TAG_SITE);
                        mb.set_u32(seg, pn::PHYS_PIP_U32_SITE, si);
                    } else {
                        mb.set_u16(seg, pn::PHYS_PIP_U16_SITE_TAG, pn::PHYS_PIP_TAG_NO_SITE);
                    }
                }
                DecodedRouteSegment::SitePip {
                    site,
                    bel,
                    pin,
                    is_fixed,
                    is_inverting,
                } => {
                    mb.set_u16(
                        bslot,
                        pn::ROUTE_BRANCH_U16_SEG_TAG,
                        pn::ROUTE_SEG_TAG_SITE_PIP,
                    );
                    let seg = mb.init_struct(
                        0,
                        bslot.ptr_word + pn::ROUTE_BRANCH_PTR_SEGMENT,
                        pn::PHYS_SITE_PIP_DATA_WORDS,
                        pn::PHYS_SITE_PIP_PTR_WORDS,
                    );
                    let s = interner.intern(site);
                    let b = interner.intern(bel);
                    let p = interner.intern(pin);
                    mb.set_u32(seg, pn::PHYS_SITE_PIP_U32_SITE, s);
                    mb.set_u32(seg, pn::PHYS_SITE_PIP_U32_BEL, b);
                    mb.set_u32(seg, pn::PHYS_SITE_PIP_U32_PIN, p);
                    mb.set_bool(seg, pn::PHYS_SITE_PIP_BIT_IS_FIXED, *is_fixed);
                    mb.set_u16(
                        seg,
                        pn::PHYS_SITE_PIP_U16_INVERT_TAG,
                        pn::PHYS_SITE_PIP_TAG_IS_INVERTING,
                    );
                    mb.set_bool(seg, pn::PHYS_SITE_PIP_BIT_IS_INVERTING, *is_inverting);
                }
            }
            if !rb.branches.is_empty() {
                work.push((bslot.ptr_word + pn::ROUTE_BRANCH_PTR_BRANCHES, &rb.branches));
            }
        }
    }
}

/// Decode an upstream CHIPS Alliance `PhysicalNetlist.capnp` binary stream
/// (auto-detects gzip framing; unpacked or packed).
pub fn decode_phys_netlist_capnp(
    bytes: &[u8],
    packed: bool,
) -> Result<DecodedPhysNetlist, InterchangeError> {
    let msg = MessageReader::from_bytes_auto(bytes, packed, ReaderOptions::for_phys())?;
    let root = msg.root_struct()?;

    let part = root.get_text(pn::PHYS_NETLIST_PTR_PART)?;
    let mut str_list: Vec<String> = Vec::new();
    if let Some(sl) = root.get_list(pn::PHYS_NETLIST_PTR_STR_LIST)? {
        sl.expect_pointer_list()?;
        str_list.reserve(sl.len().min(65_536));
        for i in 0..sl.len() {
            str_list.push(sl.get_text(i)?);
        }
    }
    let get_str = |idx: u32, ctx: &str| -> Result<String, InterchangeError> {
        str_list.get(idx as usize).cloned().ok_or_else(|| {
            InterchangeError::InvalidDevice(format!(
                "{ctx}: PhysNetlist string index {idx} out of bounds (len {})",
                str_list.len()
            ))
        })
    };

    let mut placements = Vec::new();
    if let Some(pl) = root.get_list(pn::PHYS_NETLIST_PTR_PLACEMENTS)? {
        pl.expect_composite()?;
        placements.reserve(pl.len().min(65_536));
        for i in 0..pl.len() {
            let p = pl.get_struct(i)?;
            let cell_name = get_str(
                p.get_u32(pn::CELL_PLACEMENT_U32_CELL_NAME),
                "placement.cell",
            )?;
            let cell_type = get_str(p.get_u32(pn::CELL_PLACEMENT_U32_TYPE), "placement.type")?;
            let site = get_str(p.get_u32(pn::CELL_PLACEMENT_U32_SITE), "placement.site")?;
            let bel = get_str(p.get_u32(pn::CELL_PLACEMENT_U32_BEL), "placement.bel")?;
            let is_bel_fixed = p.get_bool(pn::CELL_PLACEMENT_BIT_IS_BEL_FIXED);
            let is_site_fixed = p.get_bool(pn::CELL_PLACEMENT_BIT_IS_SITE_FIXED);
            let alt_site_type = get_str(
                p.get_u32(pn::CELL_PLACEMENT_U32_ALT_SITE_TYPE),
                "placement.altSiteType",
            )?;

            let mut pin_map = Vec::new();
            if let Some(pml) = p.get_list(pn::CELL_PLACEMENT_PTR_PIN_MAP)? {
                pml.expect_composite()?;
                pin_map.reserve(pml.len().min(65_536));
                for k in 0..pml.len() {
                    let pm = pml.get_struct(k)?;
                    let other_cell = match pm.get_u16(pn::PIN_MAPPING_U16_OTHER_CELL_TAG) {
                        pn::PIN_MAPPING_TAG_MULTI => None,
                        pn::PIN_MAPPING_TAG_OTHER_CELL => {
                            let mc = pm.get_struct(pn::PIN_MAPPING_PTR_OTHER_CELL)?.ok_or_else(
                                || {
                                    InterchangeError::InvalidDevice(
                                        "PinMapping.otherCell variant has null MultiCellPinMapping"
                                            .into(),
                                    )
                                },
                            )?;
                            Some((
                                get_str(
                                    mc.get_u32(pn::MULTI_CELL_PIN_U32_MULTI_CELL),
                                    "multiCellPin.multiCell",
                                )?,
                                get_str(
                                    mc.get_u32(pn::MULTI_CELL_PIN_U32_MULTI_TYPE),
                                    "multiCellPin.multiType",
                                )?,
                            ))
                        }
                        other => {
                            return Err(InterchangeError::InvalidDevice(format!(
                                "unknown PinMapping union tag {other}"
                            )));
                        }
                    };
                    pin_map.push(DecodedPinMapping {
                        cell_pin: get_str(pm.get_u32(pn::PIN_MAPPING_U32_CELL_PIN), "pinMap.cell")?,
                        bel: get_str(pm.get_u32(pn::PIN_MAPPING_U32_BEL), "pinMap.bel")?,
                        bel_pin: get_str(pm.get_u32(pn::PIN_MAPPING_U32_BEL_PIN), "pinMap.belPin")?,
                        is_fixed: pm.get_bool(pn::PIN_MAPPING_BIT_IS_FIXED),
                        other_cell,
                    });
                }
            }
            let mut other_bels = Vec::new();
            if let Some(obl) = p.get_list(pn::CELL_PLACEMENT_PTR_OTHER_BELS)? {
                obl.expect_u32_list()?;
                other_bels.reserve(obl.len().min(65_536));
                for k in 0..obl.len() {
                    other_bels.push(get_str(obl.get_u32(k)?, "placement.otherBels")?);
                }
            }

            placements.push(DecodedCellPlacement {
                cell_name,
                cell_type,
                site,
                bel,
                pin_map,
                other_bels,
                is_bel_fixed,
                is_site_fixed,
                alt_site_type,
            });
        }
    }

    let mut phys_nets = Vec::new();
    if let Some(pnl) = root.get_list(pn::PHYS_NETLIST_PTR_PHYS_NETS)? {
        pnl.expect_composite()?;
        phys_nets.reserve(pnl.len().min(65_536));
        for i in 0..pnl.len() {
            phys_nets.push(decode_phys_net(pnl.get_struct(i)?, &str_list)?);
        }
    }

    let mut phys_cells = Vec::new();
    if let Some(pcl) = root.get_list(pn::PHYS_NETLIST_PTR_PHYS_CELLS)? {
        pcl.expect_composite()?;
        phys_cells.reserve(pcl.len().min(65_536));
        for i in 0..pcl.len() {
            let pc = pcl.get_struct(i)?;
            phys_cells.push(DecodedPhysCell {
                cell_name: get_str(pc.get_u32(pn::PHYS_CELL_U32_CELL_NAME), "physCell.name")?,
                phys_type: PhysCellType::from_wire(pc.get_u16(pn::PHYS_CELL_U16_PHYS_TYPE))?,
            });
        }
    }

    let mut site_insts = Vec::new();
    if let Some(sil) = root.get_list(pn::PHYS_NETLIST_PTR_SITE_INSTS)? {
        sil.expect_composite()?;
        site_insts.reserve(sil.len().min(65_536));
        for i in 0..sil.len() {
            let si = sil.get_struct(i)?;
            site_insts.push(DecodedSiteInstance {
                site: get_str(si.get_u32(pn::SITE_INSTANCE_U32_SITE), "siteInst.site")?,
                site_type: get_str(si.get_u32(pn::SITE_INSTANCE_U32_TYPE), "siteInst.type")?,
            });
        }
    }

    let mut properties = Vec::new();
    if let Some(prl) = root.get_list(pn::PHYS_NETLIST_PTR_PROPERTIES)? {
        prl.expect_composite()?;
        properties.reserve(prl.len().min(65_536));
        for i in 0..prl.len() {
            let pr = prl.get_struct(i)?;
            properties.push((
                get_str(pr.get_u32(pn::PROPERTY_U32_KEY), "property.key")?,
                get_str(pr.get_u32(pn::PROPERTY_U32_VALUE), "property.value")?,
            ));
        }
    }

    let null_net = root
        .get_struct(pn::PHYS_NETLIST_PTR_NULL_NET)?
        .map(|s| decode_phys_net(s, &str_list))
        .transpose()?;

    Ok(DecodedPhysNetlist {
        part,
        placements,
        phys_nets,
        phys_cells,
        site_insts,
        properties,
        null_net,
    })
}

fn decode_phys_net(
    s: StructReader<'_>,
    str_list: &[String],
) -> Result<DecodedPhysNet, InterchangeError> {
    let get_str = |idx: u32, ctx: &str| -> Result<String, InterchangeError> {
        str_list.get(idx as usize).cloned().ok_or_else(|| {
            InterchangeError::InvalidDevice(format!(
                "{ctx}: PhysNet string index {idx} out of bounds (len {})",
                str_list.len()
            ))
        })
    };

    let name = get_str(s.get_u32(pn::PHYS_NET_U32_NAME), "physNet.name")?;
    let net_type = PhysNetType::from_wire(s.get_u16(pn::PHYS_NET_U16_TYPE))?;

    let sources = if let Some(sl) = s.get_list(pn::PHYS_NET_PTR_SOURCES)? {
        decode_route_branch_list(sl, str_list)?
    } else {
        Vec::new()
    };
    let stubs = if let Some(sl) = s.get_list(pn::PHYS_NET_PTR_STUBS)? {
        decode_route_branch_list(sl, str_list)?
    } else {
        Vec::new()
    };
    let mut stub_nodes = Vec::new();
    if let Some(snl) = s.get_list(pn::PHYS_NET_PTR_STUB_NODES)? {
        snl.expect_composite()?;
        stub_nodes.reserve(snl.len().min(65_536));
        for i in 0..snl.len() {
            let sn = snl.get_struct(i)?;
            stub_nodes.push(DecodedPhysNode {
                tile: get_str(sn.get_u32(pn::PHYS_NODE_U32_TILE), "stubNode.tile")?,
                wire: get_str(sn.get_u32(pn::PHYS_NODE_U32_WIRE), "stubNode.wire")?,
                is_fixed: sn.get_bool(pn::PHYS_NODE_BIT_IS_FIXED),
            });
        }
    }

    Ok(DecodedPhysNet {
        name,
        net_type,
        sources,
        stubs,
        stub_nodes,
    })
}

/// Iteratively decode a `List(RouteBranch)` with explicit node-count and depth caps.
fn decode_route_branch_list(
    root_list: crate::capnp_wire::ListReader<'_>,
    str_list: &[String],
) -> Result<Vec<DecodedRouteBranch>, InterchangeError> {
    const MAX_ROUTE_BRANCH_NODES: usize = 1_048_576;
    const MAX_ROUTE_BRANCH_DEPTH: usize = 4096;

    root_list.expect_composite()?;

    let get_str = |idx: u32, ctx: &str| -> Result<String, InterchangeError> {
        str_list.get(idx as usize).cloned().ok_or_else(|| {
            InterchangeError::InvalidDevice(format!(
                "{ctx}: RouteBranch string index {idx} out of bounds (len {})",
                str_list.len()
            ))
        })
    };

    struct Frame<'a> {
        parent_idx: Option<usize>,
        depth: usize,
        reader: StructReader<'a>,
    }
    struct ArenaNode {
        segment: DecodedRouteSegment,
        children: Vec<usize>,
    }

    let mut arena: Vec<ArenaNode> = Vec::new();
    let mut root_indices: Vec<usize> = Vec::with_capacity(root_list.len().min(65_536));
    let mut stack: Vec<Frame<'_>> = Vec::with_capacity(root_list.len().min(65_536));
    for i in (0..root_list.len()).rev() {
        stack.push(Frame {
            parent_idx: None,
            depth: 0,
            reader: root_list.get_struct(i)?,
        });
    }

    while let Some(frame) = stack.pop() {
        if frame.depth > MAX_ROUTE_BRANCH_DEPTH {
            return Err(InterchangeError::InvalidDevice(format!(
                "RouteBranch nesting depth exceeds limit {MAX_ROUTE_BRANCH_DEPTH}"
            )));
        }
        if arena.len() >= MAX_ROUTE_BRANCH_NODES {
            return Err(InterchangeError::InvalidDevice(format!(
                "RouteBranch node count exceeds limit {MAX_ROUTE_BRANCH_NODES}"
            )));
        }
        let rb = frame.reader;
        let seg_struct = rb
            .get_struct(pn::ROUTE_BRANCH_PTR_SEGMENT)?
            .ok_or_else(|| {
                InterchangeError::InvalidDevice("RouteBranch has null routeSegment".into())
            })?;
        let segment = match rb.get_u16(pn::ROUTE_BRANCH_U16_SEG_TAG) {
            pn::ROUTE_SEG_TAG_BEL_PIN => DecodedRouteSegment::BelPin {
                site: get_str(seg_struct.get_u32(pn::PHYS_BEL_PIN_U32_SITE), "belPin.site")?,
                bel: get_str(seg_struct.get_u32(pn::PHYS_BEL_PIN_U32_BEL), "belPin.bel")?,
                pin: get_str(seg_struct.get_u32(pn::PHYS_BEL_PIN_U32_PIN), "belPin.pin")?,
            },
            pn::ROUTE_SEG_TAG_SITE_PIN => DecodedRouteSegment::SitePin {
                site: get_str(
                    seg_struct.get_u32(pn::PHYS_SITE_PIN_U32_SITE),
                    "sitePin.site",
                )?,
                pin: get_str(seg_struct.get_u32(pn::PHYS_SITE_PIN_U32_PIN), "sitePin.pin")?,
            },
            pn::ROUTE_SEG_TAG_PIP => {
                let site = match seg_struct.get_u16(pn::PHYS_PIP_U16_SITE_TAG) {
                    pn::PHYS_PIP_TAG_NO_SITE => None,
                    pn::PHYS_PIP_TAG_SITE => Some(get_str(
                        seg_struct.get_u32(pn::PHYS_PIP_U32_SITE),
                        "pip.site",
                    )?),
                    other => {
                        return Err(InterchangeError::InvalidDevice(format!(
                            "unknown PhysPIP site union tag {other}"
                        )));
                    }
                };
                DecodedRouteSegment::Pip {
                    tile: get_str(seg_struct.get_u32(pn::PHYS_PIP_U32_TILE), "pip.tile")?,
                    wire0: get_str(seg_struct.get_u32(pn::PHYS_PIP_U32_WIRE0), "pip.wire0")?,
                    wire1: get_str(seg_struct.get_u32(pn::PHYS_PIP_U32_WIRE1), "pip.wire1")?,
                    forward: seg_struct.get_bool(pn::PHYS_PIP_BIT_FORWARD),
                    is_fixed: seg_struct.get_bool(pn::PHYS_PIP_BIT_IS_FIXED),
                    site,
                }
            }
            pn::ROUTE_SEG_TAG_SITE_PIP => {
                let is_inverting = match seg_struct.get_u16(pn::PHYS_SITE_PIP_U16_INVERT_TAG) {
                    pn::PHYS_SITE_PIP_TAG_IS_INVERTING => {
                        seg_struct.get_bool(pn::PHYS_SITE_PIP_BIT_IS_INVERTING)
                    }
                    pn::PHYS_SITE_PIP_TAG_INVERTS => true,
                    other => {
                        return Err(InterchangeError::InvalidDevice(format!(
                            "unknown PhysSitePIP invert union tag {other}"
                        )));
                    }
                };
                DecodedRouteSegment::SitePip {
                    site: get_str(
                        seg_struct.get_u32(pn::PHYS_SITE_PIP_U32_SITE),
                        "sitePip.site",
                    )?,
                    bel: get_str(seg_struct.get_u32(pn::PHYS_SITE_PIP_U32_BEL), "sitePip.bel")?,
                    pin: get_str(seg_struct.get_u32(pn::PHYS_SITE_PIP_U32_PIN), "sitePip.pin")?,
                    is_fixed: seg_struct.get_bool(pn::PHYS_SITE_PIP_BIT_IS_FIXED),
                    is_inverting,
                }
            }
            other => {
                return Err(InterchangeError::InvalidDevice(format!(
                    "unknown RouteBranch.routeSegment tag {other}"
                )));
            }
        };

        let my_idx = arena.len();
        arena.push(ArenaNode {
            segment,
            children: Vec::new(),
        });
        if let Some(pidx) = frame.parent_idx {
            arena[pidx].children.push(my_idx);
        } else {
            root_indices.push(my_idx);
        }

        if let Some(children) = rb.get_list(pn::ROUTE_BRANCH_PTR_BRANCHES)? {
            children.expect_composite()?;
            for i in (0..children.len()).rev() {
                stack.push(Frame {
                    parent_idx: Some(my_idx),
                    depth: frame.depth + 1,
                    reader: children.get_struct(i)?,
                });
            }
        }
    }

    let mut built: Vec<Option<DecodedRouteBranch>> = vec![None; arena.len()];
    for idx in (0..arena.len()).rev() {
        let mut child_branches = Vec::with_capacity(arena[idx].children.len());
        for &cidx in &arena[idx].children {
            if let Some(cb) = built[cidx].take() {
                child_branches.push(cb);
            }
        }
        built[idx] = Some(DecodedRouteBranch {
            segment: arena[idx].segment.clone(),
            branches: child_branches,
        });
    }

    Ok(root_indices
        .into_iter()
        .filter_map(|i| built[i].take())
        .collect())
}
