//! FPGA Interchange packer (`InterchangePacker`): validates primitives and
//! XDC `PACKAGE_PIN` constraints, locks top-level I/O buffers to `IOB` BELs,
//! and packs `LUT` + `FDRE`/`FDSE`/`FDCE`/`FDPE` pairs into slice clusters.

use crate::arch::{
    is_interchange_ff, is_interchange_io, is_interchange_lut, is_supported_primitive,
};
use crate::device::InterchangeDevice;
use crate::xdc::InterchangeXdc;
use rustc_hash::{FxHashMap, FxHashSet};
use siloom_ir::{CellId, NetId, Netlist, Signal};
use siloom_pack::{PackError, Packer};
use siloom_physdb::{BelId, DeviceView, PackedDesign, RelativeCluster};

/// FPGA Interchange packer implementing [`Packer`].
pub struct InterchangePacker<'a> {
    device: &'a InterchangeDevice,
    xdc: InterchangeXdc,
}

impl<'a> InterchangePacker<'a> {
    pub fn new(device: &'a InterchangeDevice, xdc: InterchangeXdc) -> Self {
        Self { device, xdc }
    }
}

fn cell_port_net(nl: &Netlist, cell: CellId, port: &str) -> Option<NetId> {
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

impl Packer for InterchangePacker<'_> {
    fn family(&self) -> &str {
        "interchange"
    }

    fn pack(&self, netlist: &Netlist, db: &dyn DeviceView) -> Result<PackedDesign, PackError> {
        // 1. Fail closed on any unsupported primitive cell kind.
        for cell in &netlist.cells {
            let kind = netlist.interner.resolve(cell.kind);
            if !is_supported_primitive(kind) {
                return Err(PackError::UnsupportedPrimitive(
                    kind.to_owned(),
                    self.family().to_owned(),
                ));
            }
        }

        let mut packed = PackedDesign::from_netlist(netlist.clone());

        // 2. Build a lookup of top-level scalar port names -> signal net (if present).
        let mut top_port_nets: FxHashMap<String, Option<NetId>> = FxHashMap::default();
        for tp in &netlist.top_ports {
            if tp.bits.len() == 1 {
                let net = match tp.bits[0] {
                    Signal::Net(n) => Some(n),
                    Signal::Const(_) => None,
                };
                top_port_nets.insert(tp.name.clone(), net);
            } else {
                for (bit_idx, sig) in tp.bits.iter().enumerate() {
                    let net = match *sig {
                        Signal::Net(n) => Some(n),
                        Signal::Const(_) => None,
                    };
                    top_port_nets.insert(format!("{}[{bit_idx}]", tp.name), net);
                }
            }
        }

        // 3. Validate every XDC PACKAGE_PIN constraint and lock the corresponding IOB BEL.
        let mut bel_claimed: FxHashMap<BelId, CellId> = FxHashMap::default();
        for (port_name, pin_name) in &self.xdc.port_to_pin {
            let bel_id = self.device.pin_bel(pin_name).map_err(|e| {
                PackError::Failed(format!("constraint for port `{port_name}` failed: {e}"))
            })?;
            if db.bel_kind(bel_id) != Some("IOB") {
                return Err(PackError::Failed(format!(
                    "package pin `{pin_name}` BEL {bel_id:?} is not an IOB"
                )));
            }

            let io_cell = find_io_cell_for_port(netlist, &top_port_nets, port_name)?;
            if let Some(&prev_cell) = bel_claimed.get(&bel_id)
                && prev_cell != io_cell
            {
                return Err(PackError::Failed(format!(
                    "package pin `{pin_name}` (BEL {bel_id:?}) claimed by multiple cells ({prev_cell:?} and {io_cell:?})"
                )));
            }
            bel_claimed.insert(bel_id, io_cell);
            packed.fixed_bels.insert(io_cell, bel_id);
        }

        // Preserve any XDC electrical/pin properties (e.g. IOSTANDARD) on the packed I/O cell.
        for (port_name, props) in &self.xdc.port_properties {
            let io_cell = find_io_cell_for_port(&packed.netlist, &top_port_nets, port_name)?;
            let attrs = &mut packed.netlist.cells[io_cell.0 as usize].attrs;
            for (k, v) in props {
                attrs.insert(k.clone(), v.clone());
            }
        }

        // 4. Pack LUT1..6 + FDRE/FDSE/FDCE/FDPE pairs into slice clusters (dz = +1).
        let mut clustered: FxHashSet<CellId> = FxHashSet::default();
        for cell in &netlist.cells {
            let kind = netlist.interner.resolve(cell.kind);
            if !is_interchange_lut(kind) || clustered.contains(&cell.id) {
                continue;
            }
            let Some(out_net) = cell_port_net(netlist, cell.id, "O") else {
                continue;
            };
            let net = &netlist.nets[out_net.0 as usize];
            // Find the first eligible unpaired FD* sink whose `D` pin is driven by this LUT.
            let paired_ff = net.users.iter().find_map(|u| {
                if clustered.contains(&u.cell) || packed.fixed_bels.contains_key(&u.cell) {
                    return None;
                }
                let uk = netlist
                    .interner
                    .resolve(netlist.cells[u.cell.0 as usize].kind);
                let up = netlist.interner.resolve(u.port);
                (is_interchange_ff(uk) && up == "D").then_some(u.cell)
            });

            if let Some(ff_id) = paired_ff {
                clustered.insert(cell.id);
                clustered.insert(ff_id);
                packed.clusters.push(RelativeCluster {
                    root: cell.id,
                    require_root_z: None,
                    members: vec![(ff_id, 0, 0, 1)],
                });
            }
        }

        Ok(packed)
    }
}

fn find_io_cell_for_port(
    nl: &Netlist,
    top_port_nets: &FxHashMap<String, Option<NetId>>,
    port_name: &str,
) -> Result<CellId, PackError> {
    let Some(&maybe_net) = top_port_nets.get(port_name) else {
        return Err(PackError::Failed(format!(
            "XDC constraint references unknown top-level port `{port_name}`"
        )));
    };

    // Prefer an I/O cell directly attached to the top-level port's net.
    if let Some(net_id) = maybe_net {
        let net = &nl.nets[net_id.0 as usize];
        if let Some(drv) = &net.driver {
            let dk = nl.interner.resolve(nl.cells[drv.cell.0 as usize].kind);
            if is_interchange_io(dk) {
                return Ok(drv.cell);
            }
        }
        for u in &net.users {
            let uk = nl.interner.resolve(nl.cells[u.cell.0 as usize].kind);
            if is_interchange_io(uk) {
                return Ok(u.cell);
            }
        }
    }

    // Fallback: match an I/O cell whose hierarchical name matches the port name.
    if let Some(cell) = nl
        .cells
        .iter()
        .find(|c| is_interchange_io(nl.interner.resolve(c.kind)) && c.hier_name == port_name)
    {
        return Ok(cell.id);
    }

    Err(PackError::Failed(format!(
        "top-level port `{port_name}` is not connected to any IBUF/OBUF/IOBUF cell"
    )))
}
