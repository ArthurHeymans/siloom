//! Fail-closed iCE40 packer (`SB_LUT4`, `SB_DFF*`, `SB_CARRY`, `SB_IO`, `SB_GB`, `SB_RAM40_4K*`,
//! `SB_PLL40_*`, `SB_MAC16` -> `ICESTORM_LC`, `SB_IO`, `SB_GB`, `ICESTORM_RAM`, `ICESTORM_PLL`,
//! `SB_MAC16`).

mod carry;
mod cells;
mod globals;
mod hard_blocks;
mod normalize;
mod params;

#[cfg(test)]
pub(crate) use params::fold_lut4_const;
pub(crate) use params::{normalize_ram_init_hex, parse_exact_bin_param, parse_packed_u32};

use crate::device::Ice40Device;
use crate::pcf::Ice40Pcf;
use globals::promote_ice40_globals;
use normalize::normalize_generic_sv_cells;
use rustc_hash::{FxHashMap, FxHashSet};
use siloom_board::constraints::{Ice40IoBinding, bind_ice40_set_io, ice40_port_bit_name};
use siloom_ir::{CellId, NetId, Netlist, PortDir, Signal};
use siloom_pack::{PackError, Packer};
use siloom_physdb::{BelId, DeviceView, PackedDesign, RelativeCluster};
use std::collections::BTreeMap;

/// Fail-closed iCE40 packer (`SB_LUT4`, `SB_DFF*`, `SB_CARRY`, `SB_IO`, `SB_GB`, `SB_RAM40_4K*`,
/// `SB_PLL40_*`, `SB_MAC16` -> `ICESTORM_LC`, `SB_IO`, `SB_GB`, `ICESTORM_RAM`, `ICESTORM_PLL`,
/// `SB_MAC16`).
pub struct Ice40Packer<'a> {
    pub device: &'a Ice40Device,
    pub pcf: &'a Ice40Pcf,
}

pub(super) struct PackCtx<'a> {
    pub(super) device: &'a Ice40Device,
    /// PCF `set_io` lines bound to top-port bits, keyed by [`ice40_port_bit_name`].
    pub(super) pcf_pins: &'a BTreeMap<String, Ice40IoBinding>,
    pub(super) out: Netlist,
    const0_net: Option<NetId>,
    const1_net: Option<NetId>,
    pub(super) top_port_net_to_key: FxHashMap<NetId, String>,
    pub(super) fixed_bels: BTreeMap<CellId, BelId>,
    pub(super) clusters: Vec<RelativeCluster>,
    pub(super) consumed_cells: FxHashSet<CellId>,
    pub(super) handled_top_ports: FxHashSet<String>,
    pub(super) used_pad_bels: FxHashSet<BelId>,
    pub(super) reserved_globals: FxHashSet<u8>,
}

impl<'a> PackCtx<'a> {
    fn new(
        device: &'a Ice40Device,
        pcf_pins: &'a BTreeMap<String, Ice40IoBinding>,
        netlist: &Netlist,
    ) -> Self {
        let mut out = Netlist::new(netlist.top_module.clone());
        out.revision = netlist.revision;
        out.provenance = netlist.provenance.clone();
        out.top_ports = netlist.top_ports.clone();

        for n in &netlist.nets {
            let nid = out.add_net(n.hier_name.clone());
            out.nets[nid].is_clock = n.is_clock;
        }

        // Map every top-port net to its PCF port key so user-instantiated
        // `SB_IO`, `SB_GB_IO`, and `SB_PLL40_*PAD` cells consume their pads once.
        let mut top_port_net_to_key: FxHashMap<NetId, String> = FxHashMap::default();
        for tp in &netlist.top_ports {
            for (bit_idx, sig) in tp.bits.iter().enumerate() {
                if let Signal::Net(nid) = *sig {
                    let port_key = ice40_port_bit_name(&tp.name, tp.bits.len(), bit_idx);
                    top_port_net_to_key.insert(nid, port_key);
                }
            }
        }

        Self {
            device,
            pcf_pins,
            out,
            const0_net: None,
            const1_net: None,
            top_port_net_to_key,
            fixed_bels: BTreeMap::new(),
            clusters: Vec::new(),
            consumed_cells: FxHashSet::default(),
            handled_top_ports: FxHashSet::default(),
            used_pad_bels: FxHashSet::default(),
            reserved_globals: FxHashSet::default(),
        }
    }

    pub(super) fn has_bel_kind(&self, bel_kind: &str) -> bool {
        self.device.bels.iter().any(|b| b.kind == bel_kind)
    }

    pub(super) fn const_net(&mut self, val: bool) -> Result<NetId, PackError> {
        let slot = if val {
            &mut self.const1_net
        } else {
            &mut self.const0_net
        };
        if let Some(nid) = *slot {
            return Ok(nid);
        }
        let nid = self.out.add_net(if val { "$const_1" } else { "$const_0" });
        let cid = self.out.add_cell(
            if val { "$const_lc_1" } else { "$const_lc_0" },
            "ICESTORM_LC",
        );
        self.out.cells[cid].params.insert(
            "LUT_INIT".into(),
            if val {
                "1111111111111111".into()
            } else {
                "0000000000000000".into()
            },
        );
        self.out.connect(cid, "O", PortDir::Output, nid)?;
        if val {
            self.const1_net = Some(nid);
        } else {
            self.const0_net = Some(nid);
        }
        Ok(nid)
    }
}

impl Packer for Ice40Packer<'_> {
    fn family(&self) -> &str {
        "ice40"
    }

    fn pack(&self, netlist: &Netlist, _db: &dyn DeviceView) -> Result<PackedDesign, PackError> {
        let normalized = normalize_generic_sv_cells(netlist)?;
        let netlist = normalized.as_ref().unwrap_or(netlist);
        let pcf_pins = bind_ice40_set_io(
            &self.pcf.set_io,
            netlist
                .top_ports
                .iter()
                .map(|tp| (tp.name.as_str(), tp.bits.len())),
        )
        .map_err(|e| PackError::Failed(e.to_string()))?;
        let mut ctx = PackCtx::new(self.device, &pcf_pins, netlist);

        ctx.pack_carry_chains(netlist)?;
        ctx.pack_remaining_cells(netlist)?;
        ctx.pack_bare_top_ports()?;

        promote_ice40_globals(
            &mut ctx.out,
            self.device,
            &mut ctx.fixed_bels,
            &mut ctx.reserved_globals,
        )?;

        let mut pd = PackedDesign::from_netlist(ctx.out);
        pd.fixed_bels = ctx.fixed_bels;
        pd.clusters = ctx.clusters;
        Ok(pd)
    }
}
