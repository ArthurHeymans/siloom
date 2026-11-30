//! FPGA Interchange packer (`InterchangePacker`): validates primitives and
//! XDC `PACKAGE_PIN` constraints, locks top-level I/O buffers to `IOB` BELs,
//! builds device-verified logical-to-physical BEL pin maps, packs `CARRY4`/`CARRY8`
//! carry chains using device connectivity, and packs `LUT` + `FD*` pairs into
//! slice clusters when the device satisfies a uniform relative offset.

use crate::arch::{
    InterchangeArch, is_interchange_bufg, is_interchange_carry, is_interchange_dsp,
    is_interchange_ff, is_interchange_io, is_interchange_lut, is_interchange_pll,
    is_interchange_ram, is_supported_primitive,
};
use crate::device::{InterchangeDevice, PipKind};
use crate::xdc::InterchangeXdc;
use rustc_hash::{FxHashMap, FxHashSet};
use siloom_ir::{Cell, CellId, ConstBit, NetId, Netlist, Signal};
use siloom_pack::{PackError, Packer};
use siloom_physdb::{Arch, BelId, DeviceView, PackedDesign, RelativeCluster, WireId};
use std::collections::VecDeque;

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

/// Strip Verilog bus brackets (`S[0]` -> `S0`, `ADDRARDADDR[0]` -> `ADDRARDADDR0`).
fn flatten_bus_port(port: &str) -> Option<String> {
    let open = port.find('[')?;
    let close = port.strip_suffix(']')?;
    let idx = &close[open + 1..];
    if idx.is_empty() || !idx.bytes().all(|b| b.is_ascii_digit()) {
        return None;
    }
    Some(format!("{}{idx}", &port[..open]))
}

/// Collect all BELs in `db` that are eligible for `cell_kind`.
fn candidate_bels_for_cell(db: &dyn DeviceView, cell_kind: &str) -> Vec<BelId> {
    let mut out = Vec::new();
    for i in 0..db.num_bels() {
        let bid = BelId(i as u32);
        if let Some(bk) = db.bel_kind(bid)
            && InterchangeArch.bel_accepts_cell(bk, cell_kind)
        {
            out.push(bid);
        }
    }
    out
}

/// Map a logical cell port name to a physical BEL pin name on a specific candidate `bel`.
///
/// Fails closed if `DeviceResources.cellBelMap` specifies a one-to-many mapping (multiple
/// physical BEL pins for a single logical port), since `PackedDesign::pin_map` is 1-to-1.
fn map_logical_to_bel_pin_for_bel(
    device: &InterchangeDevice,
    db: &dyn DeviceView,
    bel: BelId,
    cell: &Cell,
    cell_kind: &str,
    logical_port: &str,
) -> Result<Option<String>, PackError> {
    // 1. Prefer explicit `DeviceResources.cellBelMap` matching this BEL's (site_type, bel_name)
    //    and any parameter qualifier on `cell.params`. Collect & deduplicate all matches at each
    //    precedence level so multiple conflicting records fail closed rather than depending on order.
    if let (Some(entries), Some(binfo)) =
        (device.cell_bel_maps.get(cell_kind), device.bel_info(bel))
    {
        for require_param in [true, false] {
            let mut matching: Vec<String> = Vec::new();
            for entry in entries {
                if require_param != entry.parameter.is_some() {
                    continue;
                }
                if entry.site_type != binfo.site_type || !entry.bels.contains(&binfo.bel_name) {
                    continue;
                }
                if let Some((pk, pv)) = &entry.parameter
                    && cell.params.get(pk) != Some(pv)
                {
                    continue;
                }
                if let Some(bel_pins) = entry.pin_map.get(logical_port) {
                    for mapped in bel_pins {
                        if db.bel_pin_wire(bel, mapped).is_some() && !matching.contains(mapped) {
                            matching.push(mapped.clone());
                        }
                    }
                }
            }
            if matching.len() > 1 {
                return Err(PackError::Failed(format!(
                    "cell `{}` (`{cell_kind}`) port `{logical_port}` maps to multiple BEL pins ({matching:?}) on `{}` ({bel:?}), which is unsupported by single-pin mapping",
                    cell.hier_name, binfo.bel_name
                )));
            }
            if let Some(single) = matching.into_iter().next() {
                return Ok(Some(single));
            }
        }
    }

    // 2. If the BEL already has the exact logical pin name, no remapping is needed.
    if db.bel_pin_wire(bel, logical_port).is_some() {
        return Ok(Some(logical_port.to_owned()));
    }

    // 3. Apply canonical Xilinx 7-series / UltraScale+ logical -> BEL pin translations.
    let candidate: Option<String> = if is_interchange_lut(cell_kind) {
        match logical_port {
            "I0" => Some("A1".into()),
            "I1" => Some("A2".into()),
            "I2" => Some("A3".into()),
            "I3" => Some("A4".into()),
            "I4" => Some("A5".into()),
            "I5" => Some("A6".into()),
            "O" => Some("O6".into()),
            _ => None,
        }
    } else if is_interchange_ff(cell_kind) {
        match logical_port {
            "C" | "CLK" => {
                if db.bel_pin_wire(bel, "CK").is_some() {
                    Some("CK".into())
                } else if db.bel_pin_wire(bel, "CLK").is_some() {
                    Some("CLK".into())
                } else {
                    None
                }
            }
            "R" | "S" | "CLR" | "PRE" => Some("SR".into()),
            _ => None,
        }
    } else if is_interchange_carry(cell_kind) {
        match logical_port {
            "CI" => Some("CIN".into()),
            _ => flatten_bus_port(logical_port),
        }
    } else if is_interchange_bufg(cell_kind) {
        match logical_port {
            "I" => Some("I0".into()),
            "CE" => Some("CE0".into()),
            _ => None,
        }
    } else if is_interchange_ram(cell_kind) || is_interchange_dsp(cell_kind) {
        flatten_bus_port(logical_port)
    } else {
        None
    };

    Ok(candidate.filter(|p| db.bel_pin_wire(bel, p).is_some()))
}

/// Verify whether every `LUT6` BEL in `device` has a paired `FDRE` BEL in the same tile
/// and same site at a uniform `dz` offset (O(N) via per-site index).
fn detect_uniform_lut_ff_dz(device: &InterchangeDevice) -> Option<i16> {
    let mut site_ffs: FxHashMap<(u16, u16, &str), Vec<&crate::device::InterchangeBel>> =
        FxHashMap::default();
    for bel in &device.bels {
        if bel.kind == "FDRE" {
            site_ffs
                .entry((bel.coord.x, bel.coord.y, bel.site_name.as_str()))
                .or_default()
                .push(bel);
        }
    }

    let mut uniform_dz: Option<i16> = None;
    let mut lut_count = 0usize;

    for bel in &device.bels {
        if bel.kind != "LUT6" {
            continue;
        }
        lut_count += 1;
        let ffs = site_ffs.get(&(bel.coord.x, bel.coord.y, bel.site_name.as_str()))?;
        let letter = bel.bel_name.as_bytes().first().copied();
        let paired = ffs
            .iter()
            .copied()
            .find(|other| other.bel_name.as_bytes().first().copied() == letter)
            .or_else(|| ffs.iter().copied().find(|other| other.z == bel.z + 1))?;
        let dz = (paired.z as i32) - (bel.z as i32);
        let dz16 = i16::try_from(dz).ok()?;
        match uniform_dz {
            None => uniform_dz = Some(dz16),
            Some(prev) if prev == dz16 => {}
            Some(_) => return None,
        }
    }

    (lut_count > 0).then_some(uniform_dz).flatten()
}

/// Derive a uniform `(dx, dy, dz)` carry-chain step from actual device `CO3/CO7/CO -> CIN/CI`
/// connectivity (supporting both direct tile PIPs and upstream multi-hop
/// `CO site wire -> SitePin -> shared tile node -> SitePin -> CI site wire` paths).
fn detect_carry_step_delta(
    device: &InterchangeDevice,
    carry_kind: &str,
) -> Option<(i16, i16, i16)> {
    const MAX_CARRY_HOPS: u8 = 3;

    let co_pins: &[&str] = if carry_kind == "CARRY4" {
        &["CO3", "CO[3]", "CO"]
    } else {
        &["CO7", "CO[7]", "CO"]
    };
    let ci_pins: &[&str] = &["CIN", "CI"];

    let mut ci_wire_to_bel: FxHashMap<WireId, &crate::device::InterchangeBel> =
        FxHashMap::default();
    for bel in &device.bels {
        if bel.kind == carry_kind {
            for &cp in ci_pins {
                if let Some(&w) = bel.pins.get(cp) {
                    ci_wire_to_bel.insert(w, bel);
                }
            }
        }
    }

    let mut uniform_delta: Option<(i16, i16, i16)> = None;
    for bel in &device.bels {
        if bel.kind != carry_kind {
            continue;
        }
        let Some(&co_w) = co_pins.iter().find_map(|&p| bel.pins.get(p)) else {
            continue;
        };

        // Bounded BFS from CO wire across dedicated carry edges (SitePin / SitePip / TilePip).
        let mut queue: VecDeque<(WireId, u8)> = VecDeque::new();
        let mut visited: FxHashSet<WireId> = FxHashSet::default();
        queue.push_back((co_w, 0));
        visited.insert(co_w);

        while let Some((cur_w, depth)) = queue.pop_front() {
            if depth >= MAX_CARRY_HOPS {
                continue;
            }
            let Some(node) = device.node_info(cur_w) else {
                continue;
            };
            for &pid in &node.downhill {
                let Some(pip) = device.pip_info(pid) else {
                    continue;
                };
                if let Some(&dst_bel) = ci_wire_to_bel.get(&pip.dst)
                    && dst_bel.id != bel.id
                {
                    let dx = i16::try_from(dst_bel.coord.x as i32 - bel.coord.x as i32).ok()?;
                    let dy = i16::try_from(dst_bel.coord.y as i32 - bel.coord.y as i32).ok()?;
                    let dz = i16::try_from(dst_bel.z as i32 - bel.z as i32).ok()?;
                    let delta = (dx, dy, dz);
                    match uniform_delta {
                        None => uniform_delta = Some(delta),
                        Some(prev) if prev == delta => {}
                        Some(_) => return None,
                    }
                    continue;
                }
                // Only continue multi-hop traversal through site-pin / site-pip boundaries
                // so general fabric routing meshes are not mistaken for dedicated carry links.
                if matches!(pip.kind, PipKind::SitePin { .. } | PipKind::SitePip { .. })
                    && visited.insert(pip.dst)
                {
                    queue.push_back((pip.dst, depth + 1));
                }
            }
        }
    }

    uniform_delta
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

        // 3. Validate every XDC PACKAGE_PIN constraint and lock the compatible placeable I/O BEL.
        let mut bel_claimed: FxHashMap<BelId, CellId> = FxHashMap::default();
        for (port_name, pin_name) in &self.xdc.port_to_pin {
            let io_cell = find_io_cell_for_port(netlist, &top_port_nets, port_name)?;
            let io_kind = netlist
                .interner
                .resolve(netlist.cells[io_cell.0 as usize].kind);
            let bel_id = self
                .device
                .pin_bel_for_cell(pin_name, io_kind)
                .map_err(|e| {
                    PackError::Failed(format!("constraint for port `{port_name}` failed: {e}"))
                })?;
            let bel_kind = db.bel_kind(bel_id).unwrap_or("UNKNOWN");
            if !InterchangeArch.bel_accepts_cell(bel_kind, io_kind) {
                return Err(PackError::Failed(format!(
                    "package pin `{pin_name}` BEL {bel_id:?} (`{bel_kind}`) cannot accept I/O cell `{io_kind}`"
                )));
            }

            if let Some(&prev_bel) = packed.fixed_bels.get(&io_cell)
                && prev_bel != bel_id
            {
                return Err(PackError::Failed(format!(
                    "I/O cell {io_cell:?} has conflicting PACKAGE_PIN locks ({prev_bel:?} vs {bel_id:?} for `{pin_name}`)"
                )));
            }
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

        // 3b. Propagate wired `CLKINSEL` input pin state (Const/GND/VCC) on dual-input CMTs
        //     into cell params so `Arch::generated_clocks` derives clocks from the selected input.
        if let Some(clkinsel_sym) = netlist.interner.get("CLKINSEL") {
            for cell in &netlist.cells {
                let kind = netlist.interner.resolve(cell.kind);
                if !is_interchange_pll(kind) || matches!(kind, "PLLE3_ADV" | "PLLE4_ADV") {
                    continue;
                }
                if let Some(pin) = cell.ports.iter().find(|p| p.port == clkinsel_sym) {
                    let sel_val =
                        match pin.signal {
                            Signal::Const(ConstBit::Zero) => Some("0"),
                            Signal::Const(ConstBit::One) => Some("1"),
                            Signal::Net(nid) => {
                                netlist.nets[nid.0 as usize].driver.as_ref().and_then(|d| {
                                    match netlist
                                        .interner
                                        .resolve(netlist.cells[d.cell.0 as usize].kind)
                                    {
                                        "GND" => Some("0"),
                                        "VCC" => Some("1"),
                                        _ => None,
                                    }
                                })
                            }
                            _ => None,
                        };
                    if let Some(v) = sel_val {
                        packed.netlist.cells[cell.id.0 as usize]
                            .params
                            .insert("__SILOOM_CLKINSEL".into(), v.to_owned());
                    }
                }
            }
        }

        // 4. Populate logical-port -> physical BEL pin mappings, verifying consistency
        //    across all eligible candidate BELs (cached per kind/port/fixed_bel/relevant_params).
        let mut candidate_cache: FxHashMap<&str, Vec<BelId>> = FxHashMap::default();
        let mut relevant_param_keys: FxHashMap<&str, Vec<&str>> = FxHashMap::default();
        type PinCacheKey<'k> = (&'k str, &'k str, Option<BelId>, Vec<Option<&'k str>>);
        let mut pin_map_cache: FxHashMap<PinCacheKey<'_>, String> = FxHashMap::default();
        for cell in &netlist.cells {
            let kind = netlist.interner.resolve(cell.kind);
            let fixed_bel = packed.fixed_bels.get(&cell.id).copied();
            let param_keys = relevant_param_keys.entry(kind).or_insert_with(|| {
                let mut keys: Vec<&str> = self
                    .device
                    .cell_bel_maps
                    .get(kind)
                    .into_iter()
                    .flatten()
                    .filter_map(|e| e.parameter.as_ref().map(|(k, _)| k.as_str()))
                    .collect();
                keys.sort_unstable();
                keys.dedup();
                keys
            });
            let param_vals: Vec<Option<&str>> = param_keys
                .iter()
                .map(|&k| cell.params.get(k).map(String::as_str))
                .collect();

            let fixed_slice;
            let candidates: &[BelId] = if let Some(fb) = fixed_bel {
                fixed_slice = [fb];
                &fixed_slice
            } else {
                candidate_cache
                    .entry(kind)
                    .or_insert_with(|| candidate_bels_for_cell(db, kind))
                    .as_slice()
            };
            if candidates.is_empty() {
                continue;
            }
            for port in &cell.ports {
                let logical_port = netlist.interner.resolve(port.port);
                let cache_key = (kind, logical_port, fixed_bel, param_vals.clone());
                if let Some(cached) = pin_map_cache.get(&cache_key) {
                    if cached != logical_port {
                        packed
                            .pin_map
                            .insert((cell.id, logical_port.to_owned()), cached.clone());
                    }
                    continue;
                }

                let mut resolved: Option<String> = None;
                for &cand_bel in candidates {
                    let Some(mapped) = map_logical_to_bel_pin_for_bel(
                        self.device,
                        db,
                        cand_bel,
                        cell,
                        kind,
                        logical_port,
                    )?
                    else {
                        return Err(PackError::Failed(format!(
                            "cell `{}` (`{kind}`) port `{logical_port}` has no valid pin mapping on eligible BEL {cand_bel:?}",
                            cell.hier_name
                        )));
                    };
                    if let Some(ref prev) = resolved {
                        if prev != &mapped {
                            return Err(PackError::Failed(format!(
                                "cell `{}` (`{kind}`) port `{logical_port}` has ambiguous pin mappings across eligible BELs (`{prev}` vs `{mapped}`)",
                                cell.hier_name
                            )));
                        }
                    } else {
                        resolved = Some(mapped);
                    }
                }
                if let Some(phys_pin) = resolved {
                    pin_map_cache.insert(cache_key, phys_pin.clone());
                    if phys_pin != logical_port {
                        packed
                            .pin_map
                            .insert((cell.id, logical_port.to_owned()), phys_pin);
                    }
                }
            }
        }

        let mut clustered: FxHashSet<CellId> = FxHashSet::default();

        // 5. Pack CARRY4 / CARRY8 carry chains using device-verified (dx, dy, dz) connectivity.
        let mut carry_next: FxHashMap<CellId, CellId> = FxHashMap::default();
        let mut carry_has_prev: FxHashSet<CellId> = FxHashSet::default();
        for cell in &netlist.cells {
            let kind = netlist.interner.resolve(cell.kind);
            if !is_interchange_carry(kind) {
                continue;
            }
            let co_net = if kind == "CARRY4" {
                cell_port_net(netlist, cell.id, "CO[3]")
                    .or_else(|| cell_port_net(netlist, cell.id, "CO3"))
                    .or_else(|| cell_port_net(netlist, cell.id, "CO"))
            } else {
                cell_port_net(netlist, cell.id, "CO[7]")
                    .or_else(|| cell_port_net(netlist, cell.id, "CO7"))
                    .or_else(|| cell_port_net(netlist, cell.id, "CO"))
            };
            let Some(co_net) = co_net else {
                continue;
            };
            let net = &netlist.nets[co_net.0 as usize];
            if let Some(succ) = net.users.iter().find_map(|u| {
                let uk = netlist
                    .interner
                    .resolve(netlist.cells[u.cell.0 as usize].kind);
                let up = netlist.interner.resolve(u.port);
                (uk == kind && matches!(up, "CI" | "CIN") && u.cell != cell.id).then_some(u.cell)
            }) {
                carry_next.insert(cell.id, succ);
                carry_has_prev.insert(succ);
            }
        }

        let carry4_delta = detect_carry_step_delta(self.device, "CARRY4");
        let carry8_delta = detect_carry_step_delta(self.device, "CARRY8");
        for cell in &netlist.cells {
            let kind = netlist.interner.resolve(cell.kind);
            if !is_interchange_carry(kind)
                || carry_has_prev.contains(&cell.id)
                || clustered.contains(&cell.id)
            {
                continue;
            }
            let step_delta = if kind == "CARRY4" {
                carry4_delta
            } else {
                carry8_delta
            };
            let Some((dx, dy, dz)) = step_delta else {
                continue;
            };
            let mut chain = vec![cell.id];
            let mut cur = cell.id;
            while let Some(&nxt) = carry_next.get(&cur) {
                if chain.contains(&nxt) || clustered.contains(&nxt) {
                    break;
                }
                chain.push(nxt);
                cur = nxt;
            }
            if chain.len() > 1 {
                let root = chain[0];
                clustered.insert(root);
                let mut members = Vec::with_capacity(chain.len() - 1);
                for (step, &cid) in chain.iter().enumerate().skip(1) {
                    let s = step as i16;
                    clustered.insert(cid);
                    members.push((
                        cid,
                        dx.saturating_mul(s),
                        dy.saturating_mul(s),
                        dz.saturating_mul(s),
                    ));
                }
                packed.clusters.push(RelativeCluster {
                    root,
                    require_root_z: None,
                    members,
                });
            }
        }

        // 6. Pack LUT1..6 + FDRE/FDSE/FDCE/FDPE pairs into slice clusters only when
        //    the device has a verified uniform relative `dz` offset.
        if let Some(lut_ff_dz) = detect_uniform_lut_ff_dz(self.device) {
            for cell in &netlist.cells {
                let kind = netlist.interner.resolve(cell.kind);
                if !is_interchange_lut(kind) || clustered.contains(&cell.id) {
                    continue;
                }
                let Some(out_net) = cell_port_net(netlist, cell.id, "O") else {
                    continue;
                };
                let net = &netlist.nets[out_net.0 as usize];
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
                        members: vec![(ff_id, 0, 0, lut_ff_dz)],
                    });
                }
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
