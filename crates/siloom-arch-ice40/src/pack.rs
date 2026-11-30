//! Lattice iCE40 packer (`SB_LUT4`, `SB_DFF*`, `SB_CARRY`, `SB_IO`).

use crate::device::Ice40Device;
use crate::pcf::Ice40Pcf;
use rustc_hash::{FxHashMap, FxHashSet};
use siloom_ir::{CellId, ConstBit, NetId, Netlist, PortDir, Signal};
use siloom_pack::{PackError, Packer};
use siloom_physdb::{BelId, DeviceView, PackedDesign, RelativeCluster};
use std::collections::BTreeMap;

pub(crate) fn parse_exact_bin_param(
    s: &str,
    max_bits: usize,
    name: &str,
) -> Result<u32, PackError> {
    let trimmed = s.trim();
    if trimmed.is_empty() || trimmed.len() > max_bits {
        return Err(PackError::Failed(format!(
            "parameter `{name}` value `{trimmed}` has invalid width (expected 1..={max_bits} bits)"
        )));
    }
    let mut val = 0u32;
    for ch in trimmed.chars() {
        val <<= 1;
        match ch {
            '0' => {}
            '1' => val |= 1,
            other => {
                return Err(PackError::Failed(format!(
                    "parameter `{name}` contains non-binary char `{other}` in `{trimmed}`"
                )));
            }
        }
    }
    Ok(val)
}

/// Fold a known constant bit (`0` or `1`) on LUT4 input `input_idx` (`0..=3`)
/// directly into the 16-bit `lut_init` truth table.
pub fn fold_lut4_const(mut lut_init: u16, input_idx: usize, val: bool) -> u16 {
    let mask = 1usize << input_idx;
    for idx in 0..16usize {
        let bit_set = (idx & mask) != 0;
        if bit_set != val {
            let src_idx = if val { idx | mask } else { idx & !mask };
            let src_bit = (lut_init >> src_idx) & 1;
            if src_bit != 0 {
                lut_init |= 1u16 << idx;
            } else {
                lut_init &= !(1u16 << idx);
            }
        }
    }
    lut_init
}

struct DffSpec {
    has_en: bool,
    has_sr: bool,
    set_noreset: bool,
    async_sr: bool,
    neg_clk: bool,
}

fn classify_sb_dff(kind: &str) -> Option<DffSpec> {
    let (base, neg_clk) = if let Some(rest) = kind.strip_prefix("SB_DFFN") {
        (rest, true)
    } else {
        let rest = kind.strip_prefix("SB_DFF")?;
        (rest, false)
    };
    let spec = match base {
        "" => (false, false, false, false),
        "E" => (true, false, false, false),
        "R" => (false, true, false, true),
        "S" => (false, true, true, true),
        "SR" => (false, true, false, false),
        "SS" => (false, true, true, false),
        "ER" => (true, true, false, true),
        "ES" => (true, true, true, true),
        "ESR" => (true, true, false, false),
        "ESS" => (true, true, true, false),
        _ => return None,
    };
    Some(DffSpec {
        has_en: spec.0,
        has_sr: spec.1,
        set_noreset: spec.2,
        async_sr: spec.3,
        neg_clk,
    })
}

fn cell_port_signal(netlist: &Netlist, cell: &siloom_ir::Cell, port_name: &str) -> Option<Signal> {
    cell.ports
        .iter()
        .find(|p| netlist.interner.resolve(p.port) == port_name)
        .map(|p| p.signal)
}

/// Gate-1 iCE40 packer:
/// - Packs `SB_CARRY` chains (+ fused `SB_LUT4`s) into vertical `RelativeCluster`s.
/// - Folds constant inputs into `SB_LUT4` `LUT_INIT` and lowers to `ICESTORM_LC`.
/// - Lowers `SB_DFF*` variants to `ICESTORM_LC` with `DFF_ENABLE=1`.
/// - Inserts locked `SB_IO` cells and rejects surplus/typo `.pcf` bindings.
pub struct Ice40Packer<'a> {
    pub device: &'a Ice40Device,
    pub pcf: &'a Ice40Pcf,
}

impl Packer for Ice40Packer<'_> {
    fn family(&self) -> &str {
        "ice40"
    }

    fn pack(&self, netlist: &Netlist, _db: &dyn DeviceView) -> Result<PackedDesign, PackError> {
        let mut out = Netlist::new(netlist.top_module.clone());
        out.revision = netlist.revision;
        out.provenance = netlist.provenance.clone();
        out.top_ports = netlist.top_ports.clone();

        for n in &netlist.nets {
            let nid = out.add_net(n.hier_name.clone());
            out.nets[nid.0 as usize].is_clock = n.is_clock;
        }

        let mut const0_net: Option<NetId> = None;
        let mut const1_net: Option<NetId> = None;
        let mut get_const_net = |out: &mut Netlist, val: bool| -> Result<NetId, PackError> {
            let slot = if val {
                &mut const1_net
            } else {
                &mut const0_net
            };
            if let Some(nid) = *slot {
                return Ok(nid);
            }
            let nid = out.add_net(if val { "$const_1" } else { "$const_0" });
            let cid = out.add_cell(
                if val { "$const_lc_1" } else { "$const_lc_0" },
                "ICESTORM_LC",
            );
            out.cells[cid.0 as usize].params.insert(
                "LUT_INIT".into(),
                if val {
                    "1111111111111111".into()
                } else {
                    "0000000000000000".into()
                },
            );
            out.connect(cid, "O", PortDir::Output, nid)
                .map_err(|e| PackError::Failed(e.to_string()))?;
            *slot = Some(nid);
            Ok(nid)
        };

        let mut fixed_bels: BTreeMap<CellId, BelId> = BTreeMap::new();
        let mut clusters: Vec<RelativeCluster> = Vec::new();
        let mut consumed_cells: FxHashSet<CellId> = FxHashSet::default();

        // 1. Identify and pack `SB_CARRY` chains (+ fused `SB_LUT4`s consuming CO on I3).
        let carry_cells: Vec<CellId> = netlist
            .cells
            .iter()
            .filter(|c| netlist.interner.resolve(c.kind) == "SB_CARRY")
            .map(|c| c.id)
            .collect();

        if !carry_cells.is_empty() {
            // Map `CO net -> SB_CARRY CellId` and `CI net -> Vec<SB_CARRY CellId>` (handles forks!).
            let mut co_driver: FxHashMap<NetId, CellId> = FxHashMap::default();
            let mut ci_consumers: FxHashMap<NetId, Vec<CellId>> = FxHashMap::default();
            for &cid in &carry_cells {
                let c = &netlist.cells[cid.0 as usize];
                if let Some(Signal::Net(co)) = cell_port_signal(netlist, c, "CO") {
                    co_driver.insert(co, cid);
                }
                if let Some(Signal::Net(ci)) = cell_port_signal(netlist, c, "CI") {
                    ci_consumers.entry(ci).or_default().push(cid);
                }
            }
            for v in ci_consumers.values_mut() {
                v.sort();
            }

            // Map `I3 net -> SB_LUT4 CellId` for carry-sum LUT fusion.
            let mut lut_by_i3: FxHashMap<NetId, Vec<CellId>> = FxHashMap::default();
            for c in &netlist.cells {
                if netlist.interner.resolve(c.kind) == "SB_LUT4"
                    && let Some(Signal::Net(i3)) = cell_port_signal(netlist, c, "I3")
                {
                    lut_by_i3.entry(i3).or_default().push(c.id);
                }
            }

            // Classify every SB_CARRY CO net: does it have any fabric (non-dedicated) sink?
            // A sink is dedicated ONLY if it is:
            //   (a) the single primary next SB_CARRY.CI (when no fork exists), OR
            //   (b) a single fusable SB_LUT4 whose I3 == co_net and I1/I2 match that next SB_CARRY
            //       (or a single tail SB_LUT4 on I3 when co_net has no SB_CARRY consumer).
            // Any other consumer (top-level output, DFF, forked SB_CARRY, non-I3 LUT pin, multiple LUTs)
            // forces a carry-to-fabric pass-out LC right after this carry stage, splitting the chain.
            let mut needs_passout: FxHashSet<CellId> = FxHashSet::default();
            for &cid in &carry_cells {
                let c = &netlist.cells[cid.0 as usize];
                let Some(Signal::Net(co_net)) = cell_port_signal(netlist, c, "CO") else {
                    continue;
                };
                let top_uses_co = netlist
                    .top_ports
                    .iter()
                    .any(|tp| tp.dir == PortDir::Output && tp.bits.contains(&Signal::Net(co_net)));
                let carry_users = ci_consumers.get(&co_net).map_or(&[][..], Vec::as_slice);
                if top_uses_co || carry_users.len() > 1 {
                    needs_passout.insert(cid);
                    continue;
                }
                let next_carry = carry_users.first().copied();
                let mut dedicated_lut_count = 0usize;
                for u in &netlist.nets[co_net.0 as usize].users {
                    let uc = &netlist.cells[u.cell.0 as usize];
                    let ukind = netlist.interner.resolve(uc.kind);
                    let uport = netlist.interner.resolve(u.port);
                    if Some(u.cell) == next_carry && uport == "CI" {
                        continue;
                    }
                    if ukind == "SB_LUT4" && uport == "I3" && dedicated_lut_count == 0 {
                        if let Some(nc) = next_carry {
                            let ncell = &netlist.cells[nc.0 as usize];
                            let ni0 = cell_port_signal(netlist, ncell, "I0")
                                .unwrap_or(Signal::Const(ConstBit::Zero));
                            let ni1 = cell_port_signal(netlist, ncell, "I1")
                                .unwrap_or(Signal::Const(ConstBit::Zero));
                            if cell_port_signal(netlist, uc, "I1") == Some(ni0)
                                && cell_port_signal(netlist, uc, "I2") == Some(ni1)
                            {
                                dedicated_lut_count += 1;
                                continue;
                            }
                        } else {
                            // Tail LUT consuming CO on I3 can sit right above the last carry LC.
                            dedicated_lut_count += 1;
                            continue;
                        }
                    }
                    // Anything else (DFF, non-I3 LUT pin, second LUT, non-matching LUT) needs fabric!
                    needs_passout.insert(cid);
                    break;
                }
            }

            // Build primary chain edges: stop chaining whenever a stage needs a fabric pass-out,
            // so all downstream SB_CARRY stages re-enter cleanly via carry-entry LCs!
            let mut primary_next: FxHashMap<CellId, CellId> = FxHashMap::default();
            let mut split_heads: FxHashSet<CellId> = FxHashSet::default();
            for (&co_net, &drv_cid) in &co_driver {
                if let Some(consumers) = ci_consumers.get(&co_net) {
                    if needs_passout.contains(&drv_cid) {
                        for &branch in consumers {
                            split_heads.insert(branch);
                        }
                    } else if let Some(&first) = consumers.first() {
                        primary_next.insert(drv_cid, first);
                    }
                }
            }

            let mut heads: Vec<CellId> = carry_cells
                .iter()
                .copied()
                .filter(|&cid| {
                    if split_heads.contains(&cid) {
                        return true;
                    }
                    let c = &netlist.cells[cid.0 as usize];
                    match cell_port_signal(netlist, c, "CI") {
                        Some(Signal::Net(ci)) => !co_driver.contains_key(&ci),
                        _ => true,
                    }
                })
                .collect();
            heads.sort();

            for head in heads {
                let mut chain = Vec::new();
                let mut cur = Some(head);
                while let Some(cid) = cur {
                    if !consumed_cells.insert(cid) {
                        return Err(PackError::Failed("cyclic SB_CARRY chain detected".into()));
                    }
                    chain.push(cid);
                    cur = primary_next.get(&cid).copied();
                }

                let mut chain_lcs: Vec<CellId> = Vec::new();
                let head_ci = cell_port_signal(netlist, &netlist.cells[head.0 as usize], "CI")
                    .ok_or_else(|| PackError::Failed("SB_CARRY missing CI port".into()))?;

                let mut initial_const_ci: Option<bool> = None;
                // Track the dedicated COUT net from the previous LC in the chain so
                // STA & archcheck see every inter-stage dedicated COUT -> I3 link.
                let mut prev_ded_cout: Option<NetId> = None;

                match head_ci {
                    Signal::Const(ConstBit::Zero) => initial_const_ci = Some(false),
                    Signal::Const(ConstBit::One) => initial_const_ci = Some(true),
                    Signal::Const(ConstBit::X | ConstBit::Z) => {
                        return Err(PackError::Failed("SB_CARRY CI cannot be X/Z".into()));
                    }
                    Signal::Net(ci_net) => {
                        let entry_lc =
                            out.add_cell(format!("$carry_entry_{}", head.0), "ICESTORM_LC");
                        out.cells[entry_lc.0 as usize]
                            .params
                            .insert("LUT_INIT".into(), "0000000000000000".into());
                        out.cells[entry_lc.0 as usize]
                            .params
                            .insert("CARRY_ENABLE".into(), "1".into());
                        out.cells[entry_lc.0 as usize]
                            .params
                            .insert("CIN_CONST".into(), "1".into());
                        out.cells[entry_lc.0 as usize]
                            .params
                            .insert("CIN_SET".into(), "0".into());
                        out.connect(entry_lc, "I1", PortDir::Input, ci_net)
                            .map_err(|e| PackError::Failed(e.to_string()))?;
                        out.connect(entry_lc, "I2", PortDir::Input, ci_net)
                            .map_err(|e| PackError::Failed(e.to_string()))?;
                        let entry_co = out.add_net(format!("$carry_entry_co_{}", head.0));
                        out.connect(entry_lc, "COUT", PortDir::Output, entry_co)
                            .map_err(|e| PackError::Failed(e.to_string()))?;
                        prev_ded_cout = Some(entry_co);
                        chain_lcs.push(entry_lc);
                    }
                }

                let mut last_co_net: Option<NetId> = None;
                for (step_idx, &carry_cid) in chain.iter().enumerate() {
                    let c = &netlist.cells[carry_cid.0 as usize];
                    let ci_sig = cell_port_signal(netlist, c, "CI");
                    let i0_sig =
                        cell_port_signal(netlist, c, "I0").unwrap_or(Signal::Const(ConstBit::Zero));
                    let i1_sig =
                        cell_port_signal(netlist, c, "I1").unwrap_or(Signal::Const(ConstBit::Zero));
                    let co_net = match cell_port_signal(netlist, c, "CO") {
                        Some(Signal::Net(n)) => Some(n),
                        _ => None,
                    };
                    last_co_net = co_net;

                    let fused_lut: Option<CellId> = match ci_sig {
                        Some(Signal::Net(ci_n)) => lut_by_i3.get(&ci_n).and_then(|cands| {
                            cands.iter().copied().find(|&lcid| {
                                if consumed_cells.contains(&lcid) {
                                    return false;
                                }
                                let lc = &netlist.cells[lcid.0 as usize];
                                cell_port_signal(netlist, lc, "I1") == Some(i0_sig)
                                    && cell_port_signal(netlist, lc, "I2") == Some(i1_sig)
                            })
                        }),
                        _ => None,
                    };

                    let lc_cid = out.add_cell(c.hier_name.clone(), "ICESTORM_LC");
                    out.cells[lc_cid.0 as usize]
                        .params
                        .insert("CARRY_ENABLE".into(), "1".into());
                    if step_idx == 0
                        && let Some(set_val) = initial_const_ci
                    {
                        out.cells[lc_cid.0 as usize]
                            .params
                            .insert("CIN_CONST".into(), "1".into());
                        out.cells[lc_cid.0 as usize]
                            .params
                            .insert("CIN_SET".into(), if set_val { "1" } else { "0" }.into());
                    }

                    let mut lut_init: u16 = 0;
                    if let Some(lcid) = fused_lut {
                        consumed_cells.insert(lcid);
                        let lcell = &netlist.cells[lcid.0 as usize];
                        let raw_init = lcell.params.get("LUT_INIT").ok_or_else(|| {
                            PackError::Failed(format!(
                                "SB_LUT4 `{}` missing LUT_INIT",
                                lcell.hier_name
                            ))
                        })?;
                        lut_init = parse_exact_bin_param(raw_init, 16, "LUT_INIT")? as u16;
                        if let Some(sig_i0) = cell_port_signal(netlist, lcell, "I0") {
                            match sig_i0 {
                                Signal::Net(n) => out
                                    .connect(lc_cid, "I0", PortDir::Input, n)
                                    .map_err(|e| PackError::Failed(e.to_string()))?,
                                Signal::Const(ConstBit::Zero) => {
                                    lut_init = fold_lut4_const(lut_init, 0, false);
                                }
                                Signal::Const(ConstBit::One) => {
                                    lut_init = fold_lut4_const(lut_init, 0, true);
                                }
                                Signal::Const(ConstBit::X | ConstBit::Z) => {
                                    return Err(PackError::Failed("X/Z on fused LUT I0".into()));
                                }
                            }
                        }
                        if let Some(Signal::Net(o_net)) = cell_port_signal(netlist, lcell, "O") {
                            out.connect(lc_cid, "O", PortDir::Output, o_net)
                                .map_err(|e| PackError::Failed(e.to_string()))?;
                        }
                        if let Some(ded_in) = prev_ded_cout {
                            out.connect(lc_cid, "I3", PortDir::Input, ded_in)
                                .map_err(|e| PackError::Failed(e.to_string()))?;
                        } else if let Some(Signal::Net(ci_n)) = ci_sig {
                            out.connect(lc_cid, "I3", PortDir::Input, ci_n)
                                .map_err(|e| PackError::Failed(e.to_string()))?;
                        }
                    } else if let Some(ded_in) = prev_ded_cout {
                        // Even without a fused sum LUT, connect dedicated COUT -> I3 so
                        // STA & archcheck observe the carry-chain timing arc explicitly!
                        out.connect(lc_cid, "I3", PortDir::Input, ded_in)
                            .map_err(|e| PackError::Failed(e.to_string()))?;
                    }

                    for (port_name, sig) in [("I1", i0_sig), ("I2", i1_sig)] {
                        let nid = match sig {
                            Signal::Net(n) => n,
                            Signal::Const(ConstBit::Zero) => get_const_net(&mut out, false)?,
                            Signal::Const(ConstBit::One) => get_const_net(&mut out, true)?,
                            Signal::Const(ConstBit::X | ConstBit::Z) => {
                                return Err(PackError::Failed(format!(
                                    "X/Z constant on SB_CARRY `{}` {port_name}",
                                    c.hier_name
                                )));
                            }
                        };
                        out.connect(lc_cid, port_name, PortDir::Input, nid)
                            .map_err(|e| PackError::Failed(e.to_string()))?;
                    }

                    out.cells[lc_cid.0 as usize]
                        .params
                        .insert("LUT_INIT".into(), format!("{lut_init:016b}"));

                    if let Some(co_n) = co_net {
                        if needs_passout.contains(&carry_cid) {
                            // Drive an internal dedicated COUT net into a pass-out LC at slot+1
                            // whose fabric output `O` drives `co_n`.
                            let ded_co = out.add_net(format!("$carry_ded_co_{}", carry_cid.0));
                            out.connect(lc_cid, "COUT", PortDir::Output, ded_co)
                                .map_err(|e| PackError::Failed(e.to_string()))?;
                            prev_ded_cout = Some(ded_co);
                            chain_lcs.push(lc_cid);

                            let passout = out
                                .add_cell(format!("$carry_passout_{}", carry_cid.0), "ICESTORM_LC");
                            // O = I3 -> 0xFF00
                            out.cells[passout.0 as usize]
                                .params
                                .insert("LUT_INIT".into(), "1111111100000000".into());
                            out.connect(passout, "I3", PortDir::Input, ded_co)
                                .map_err(|e| PackError::Failed(e.to_string()))?;
                            out.connect(passout, "O", PortDir::Output, co_n)
                                .map_err(|e| PackError::Failed(e.to_string()))?;
                            chain_lcs.push(passout);
                            last_co_net = None;
                            continue;
                        } else {
                            out.connect(lc_cid, "COUT", PortDir::Output, co_n)
                                .map_err(|e| PackError::Failed(e.to_string()))?;
                            prev_ded_cout = Some(co_n);
                        }
                    } else {
                        prev_ded_cout = None;
                    }
                    chain_lcs.push(lc_cid);
                }

                // Append final carry-sum SB_LUT4 consuming `last_co_net` on I3 (if any).
                if let Some(co_n) = last_co_net
                    && let Some(cands) = lut_by_i3.get(&co_n)
                    && let Some(&tail_lcid) =
                        cands.iter().find(|&&lcid| !consumed_cells.contains(&lcid))
                {
                    consumed_cells.insert(tail_lcid);
                    let lcell = &netlist.cells[tail_lcid.0 as usize];
                    let raw_init = lcell.params.get("LUT_INIT").ok_or_else(|| {
                        PackError::Failed(format!("SB_LUT4 `{}` missing LUT_INIT", lcell.hier_name))
                    })?;
                    let mut lut_init = parse_exact_bin_param(raw_init, 16, "LUT_INIT")? as u16;
                    let tail_lc = out.add_cell(lcell.hier_name.clone(), "ICESTORM_LC");
                    for p in &lcell.ports {
                        let pname = netlist.interner.resolve(p.port);
                        match p.signal {
                            Signal::Net(nid) => out
                                .connect(tail_lc, pname, p.dir, nid)
                                .map_err(|e| PackError::Failed(e.to_string()))?,
                            Signal::Const(ConstBit::Zero) => {
                                let idx = match pname {
                                    "I0" => 0,
                                    "I1" => 1,
                                    "I2" => 2,
                                    "I3" => 3,
                                    _ => continue,
                                };
                                lut_init = fold_lut4_const(lut_init, idx, false);
                            }
                            Signal::Const(ConstBit::One) => {
                                let idx = match pname {
                                    "I0" => 0,
                                    "I1" => 1,
                                    "I2" => 2,
                                    "I3" => 3,
                                    _ => continue,
                                };
                                lut_init = fold_lut4_const(lut_init, idx, true);
                            }
                            Signal::Const(ConstBit::X | ConstBit::Z) => {
                                return Err(PackError::Failed("X/Z on tail LUT".into()));
                            }
                        }
                    }
                    out.cells[tail_lc.0 as usize]
                        .params
                        .insert("LUT_INIT".into(), format!("{lut_init:016b}"));
                    chain_lcs.push(tail_lc);
                }

                if !chain_lcs.is_empty() {
                    let root = chain_lcs[0];
                    let members = chain_lcs[1..]
                        .iter()
                        .enumerate()
                        .map(|(i, &cid)| {
                            let slot = i + 1;
                            (cid, 0i16, (slot / 8) as i16, (slot % 8) as i16)
                        })
                        .collect();
                    clusters.push(RelativeCluster {
                        root,
                        require_root_z: Some(0),
                        members,
                    });
                }
            }

            // Fail closed on pure carry cycles (no head, so never visited above).
            for &cid in &carry_cells {
                if !consumed_cells.contains(&cid) {
                    return Err(PackError::Failed(format!(
                        "pure cyclic SB_CARRY loop involving cell {cid:?}"
                    )));
                }
            }
        }

        // 2. Lower remaining unconsumed logical cells fail-closed.
        for cell in &netlist.cells {
            if consumed_cells.contains(&cell.id) {
                continue;
            }
            let kind = netlist.interner.resolve(cell.kind);
            if kind == "SB_LUT4" {
                let raw_init = cell.params.get("LUT_INIT").ok_or_else(|| {
                    PackError::Failed(format!("SB_LUT4 `{}` missing LUT_INIT", cell.hier_name))
                })?;
                let mut lut_init = parse_exact_bin_param(raw_init, 16, "LUT_INIT")? as u16;
                let mut net_conns: Vec<(&str, PortDir, NetId)> = Vec::new();

                for p in &cell.ports {
                    let pname = netlist.interner.resolve(p.port);
                    match p.signal {
                        Signal::Net(nid) => net_conns.push((pname, p.dir, nid)),
                        Signal::Const(cb) => {
                            let input_idx = match pname {
                                "I0" => 0,
                                "I1" => 1,
                                "I2" => 2,
                                "I3" => 3,
                                other => {
                                    return Err(PackError::Failed(format!(
                                        "constant connected to non-input port `{other}` on SB_LUT4 `{}`",
                                        cell.hier_name
                                    )));
                                }
                            };
                            let val = match cb {
                                ConstBit::Zero => false,
                                ConstBit::One => true,
                                ConstBit::X | ConstBit::Z => {
                                    return Err(PackError::Failed(format!(
                                        "unsupported X/Z constant on SB_LUT4 `{}` port `{pname}`",
                                        cell.hier_name
                                    )));
                                }
                            };
                            lut_init = fold_lut4_const(lut_init, input_idx, val);
                        }
                    }
                }

                let cid = out.add_cell(cell.hier_name.clone(), "ICESTORM_LC");
                out.cells[cid.0 as usize]
                    .params
                    .insert("LUT_INIT".into(), format!("{lut_init:016b}"));
                for (pname, dir, nid) in net_conns {
                    out.connect(cid, pname, dir, nid)
                        .map_err(|e| PackError::Failed(e.to_string()))?;
                }
            } else if let Some(dff) = classify_sb_dff(kind) {
                let cid = out.add_cell(cell.hier_name.clone(), "ICESTORM_LC");
                out.cells[cid.0 as usize]
                    .params
                    .insert("LUT_INIT".into(), "1010101010101010".into());
                out.cells[cid.0 as usize]
                    .params
                    .insert("DFF_ENABLE".into(), "1".into());
                if dff.set_noreset {
                    out.cells[cid.0 as usize]
                        .params
                        .insert("SET_NORESET".into(), "1".into());
                }
                if dff.async_sr {
                    out.cells[cid.0 as usize]
                        .params
                        .insert("ASYNC_SR".into(), "1".into());
                }
                if dff.neg_clk {
                    out.cells[cid.0 as usize]
                        .params
                        .insert("NEG_CLK".into(), "1".into());
                }

                for p in &cell.ports {
                    let pname = netlist.interner.resolve(p.port);
                    let mapped = match pname {
                        "D" => ("I0", PortDir::Input),
                        "C" => ("CLK", PortDir::Input),
                        "Q" => ("O", PortDir::Output),
                        "E" if dff.has_en => ("CEN", PortDir::Input),
                        "R" | "S" if dff.has_sr => ("SR", PortDir::Input),
                        other => {
                            return Err(PackError::Failed(format!(
                                "unexpected port `{other}` on {kind} `{}`",
                                cell.hier_name
                            )));
                        }
                    };
                    let nid = match p.signal {
                        Signal::Net(n) => n,
                        Signal::Const(ConstBit::Zero) => get_const_net(&mut out, false)?,
                        Signal::Const(ConstBit::One) => get_const_net(&mut out, true)?,
                        Signal::Const(ConstBit::X | ConstBit::Z) => {
                            return Err(PackError::Failed(format!(
                                "unsupported X/Z constant on {kind} `{}` port `{pname}`",
                                cell.hier_name
                            )));
                        }
                    };
                    out.connect(cid, mapped.0, mapped.1, nid)
                        .map_err(|e| PackError::Failed(e.to_string()))?;
                }
            } else {
                return Err(PackError::UnsupportedPrimitive(
                    kind.to_owned(),
                    "ice40".into(),
                ));
            }
        }

        // 3. Insert SB_IO cells for top-level ports and reject surplus/typo PCF entries.
        let mut matched_pcf_ports: FxHashSet<String> = FxHashSet::default();
        let top_ports = out.top_ports.clone();
        for tp in &top_ports {
            for (bit_idx, sig) in tp.bits.iter().enumerate() {
                let port_key = if tp.bits.len() == 1 {
                    tp.name.clone()
                } else {
                    format!("{}[{bit_idx}]", tp.name)
                };
                let pin_name = self.pcf.port_to_pin.get(&port_key).ok_or_else(|| {
                    PackError::Failed(format!("missing PCF `set_io` for top port `{port_key}`"))
                })?;
                matched_pcf_ports.insert(port_key.clone());
                let bel_id = self
                    .device
                    .pin_bel(pin_name)
                    .map_err(|e| PackError::Failed(e.to_string()))?;

                let net_id = match *sig {
                    Signal::Net(n) => n,
                    Signal::Const(ConstBit::Zero) if tp.dir == PortDir::Output => {
                        get_const_net(&mut out, false)?
                    }
                    Signal::Const(ConstBit::One) if tp.dir == PortDir::Output => {
                        get_const_net(&mut out, true)?
                    }
                    other => {
                        return Err(PackError::Failed(format!(
                            "unsupported constant signal {other:?} on top port `{port_key}`"
                        )));
                    }
                };

                let io_cid = out.add_cell(format!("$io_{port_key}"), "SB_IO");
                match tp.dir {
                    PortDir::Input => {
                        out.cells[io_cid.0 as usize]
                            .params
                            .insert("PIN_TYPE".into(), "000001".into());
                        out.connect(io_cid, "D_IN_0", PortDir::Output, net_id)
                            .map_err(|e| PackError::Failed(e.to_string()))?;
                    }
                    PortDir::Output => {
                        out.cells[io_cid.0 as usize]
                            .params
                            .insert("PIN_TYPE".into(), "011000".into());
                        out.connect(io_cid, "D_OUT_0", PortDir::Input, net_id)
                            .map_err(|e| PackError::Failed(e.to_string()))?;
                    }
                    PortDir::Inout => {
                        return Err(PackError::Failed(format!(
                            "inout port `{port_key}` not yet supported in Gate-1 packer"
                        )));
                    }
                }
                fixed_bels.insert(io_cid, bel_id);
            }
        }

        for pcf_port in self.pcf.port_to_pin.keys() {
            if !matched_pcf_ports.contains(pcf_port) && !self.pcf.warn_no_port.contains(pcf_port) {
                return Err(PackError::Failed(format!(
                    "PCF binds unknown port `{pcf_port}` (not in top module; pass `--warn-no-port` if intentional)"
                )));
            }
        }

        let mut pd = PackedDesign::from_netlist(out);
        pd.fixed_bels = fixed_bels;
        pd.clusters = clusters;
        Ok(pd)
    }
}
