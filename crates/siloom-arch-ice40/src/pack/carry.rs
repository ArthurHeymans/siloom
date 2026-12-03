//! Phase 1: `SB_CARRY` chain packing with fused `SB_LUT4` and `SB_DFF*`.

use super::PackCtx;
use super::params::{classify_sb_dff, fold_lut4_const, parse_exact_bin_param};
use rustc_hash::{FxHashMap, FxHashSet};
use siloom_ir::{CellId, ConstBit, NetId, Netlist, PortDir, Signal};
use siloom_pack::PackError;
use siloom_physdb::RelativeCluster;

impl PackCtx<'_> {
    pub(super) fn pack_carry_chains(&mut self, netlist: &Netlist) -> Result<(), PackError> {
        // 1. Identify and pack `SB_CARRY` chains (+ fused `SB_LUT4`s consuming CO on I3).
        let carry_cells: Vec<CellId> = netlist.cells_of_kind("SB_CARRY").map(|c| c.id).collect();

        if !carry_cells.is_empty() {
            let mut co_driver: FxHashMap<NetId, CellId> = FxHashMap::default();
            let mut ci_consumers: FxHashMap<NetId, Vec<CellId>> = FxHashMap::default();
            for &cid in &carry_cells {
                let c = &netlist.cells[cid];
                if let Some(Signal::Net(co)) = netlist.port_signal(c.id, "CO") {
                    co_driver.insert(co, cid);
                }
                if let Some(Signal::Net(ci)) = netlist.port_signal(c.id, "CI") {
                    ci_consumers.entry(ci).or_default().push(cid);
                }
            }
            for v in ci_consumers.values_mut() {
                v.sort();
            }

            let mut lut_by_i3: FxHashMap<NetId, Vec<CellId>> = FxHashMap::default();
            for c in &netlist.cells {
                if netlist.interner.resolve(c.kind) == "SB_LUT4"
                    && let Some(Signal::Net(i3)) = netlist.port_signal(c.id, "I3")
                {
                    lut_by_i3.entry(i3).or_default().push(c.id);
                }
            }

            let mut needs_passout: FxHashSet<CellId> = FxHashSet::default();
            for &cid in &carry_cells {
                let c = &netlist.cells[cid];
                let Some(Signal::Net(co_net)) = netlist.port_signal(c.id, "CO") else {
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
                for u in &netlist.nets[co_net].users {
                    let uc = &netlist.cells[u.cell];
                    let ukind = netlist.interner.resolve(uc.kind);
                    let uport = netlist.interner.resolve(u.port);
                    if Some(u.cell) == next_carry && uport == "CI" {
                        continue;
                    }
                    if ukind == "SB_LUT4" && uport == "I3" && dedicated_lut_count == 0 {
                        if let Some(nc) = next_carry {
                            let ncell = &netlist.cells[nc];
                            let ni0 = netlist
                                .port_signal(ncell.id, "I0")
                                .unwrap_or(Signal::Const(ConstBit::Zero));
                            let ni1 = netlist
                                .port_signal(ncell.id, "I1")
                                .unwrap_or(Signal::Const(ConstBit::Zero));
                            if netlist.port_signal(uc.id, "I1") == Some(ni0)
                                && netlist.port_signal(uc.id, "I2") == Some(ni1)
                            {
                                dedicated_lut_count += 1;
                                continue;
                            }
                        } else {
                            dedicated_lut_count += 1;
                            continue;
                        }
                    }
                    needs_passout.insert(cid);
                    break;
                }
            }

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
                    let c = &netlist.cells[cid];
                    match netlist.port_signal(c.id, "CI") {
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
                    if !self.consumed_cells.insert(cid) {
                        return Err(PackError::Failed("cyclic SB_CARRY chain detected".into()));
                    }
                    chain.push(cid);
                    cur = primary_next.get(&cid).copied();
                }

                let mut chain_lcs: Vec<CellId> = Vec::new();
                let head_ci = netlist
                    .port_signal(head, "CI")
                    .ok_or_else(|| PackError::Failed("SB_CARRY missing CI port".into()))?;

                let mut initial_const_ci: Option<bool> = None;
                let mut prev_ded_cout: Option<NetId> = None;

                match head_ci {
                    Signal::Const(ConstBit::Zero) => initial_const_ci = Some(false),
                    Signal::Const(ConstBit::One) => initial_const_ci = Some(true),
                    Signal::Const(ConstBit::X | ConstBit::Z) => {
                        return Err(PackError::Failed("SB_CARRY CI cannot be X/Z".into()));
                    }
                    Signal::Net(ci_net) => {
                        let entry_lc = self
                            .out
                            .add_cell(format!("$carry_entry_{}", head.0), "ICESTORM_LC");
                        self.out.cells[entry_lc]
                            .params
                            .insert("LUT_INIT".into(), "0000000000000000".into());
                        self.out.cells[entry_lc]
                            .params
                            .insert("CARRY_ENABLE".into(), "1".into());
                        self.out.cells[entry_lc]
                            .params
                            .insert("CIN_CONST".into(), "1".into());
                        self.out.cells[entry_lc]
                            .params
                            .insert("CIN_SET".into(), "0".into());
                        self.out.connect(entry_lc, "I1", PortDir::Input, ci_net)?;
                        self.out.connect(entry_lc, "I2", PortDir::Input, ci_net)?;
                        let entry_co = self.out.add_net(format!("$carry_entry_co_{}", head.0));
                        self.out
                            .connect(entry_lc, "COUT", PortDir::Output, entry_co)?;
                        prev_ded_cout = Some(entry_co);
                        chain_lcs.push(entry_lc);
                    }
                }

                type ChainDffCtrl = (Option<Signal>, Option<Signal>, Option<Signal>, bool);
                let mut last_co_net: Option<NetId> = None;
                let mut chain_dff_ctrl: Option<ChainDffCtrl> = None;
                for (step_idx, &carry_cid) in chain.iter().enumerate() {
                    let c = &netlist.cells[carry_cid];
                    let ci_sig = netlist.port_signal(c.id, "CI");
                    let i0_sig = netlist
                        .port_signal(c.id, "I0")
                        .unwrap_or(Signal::Const(ConstBit::Zero));
                    let i1_sig = netlist
                        .port_signal(c.id, "I1")
                        .unwrap_or(Signal::Const(ConstBit::Zero));
                    let co_net = match netlist.port_signal(c.id, "CO") {
                        Some(Signal::Net(n)) => Some(n),
                        _ => None,
                    };
                    last_co_net = co_net;

                    let fused_lut: Option<CellId> = match ci_sig {
                        Some(Signal::Net(ci_n)) => lut_by_i3.get(&ci_n).and_then(|cands| {
                            cands.iter().copied().find(|&lcid| {
                                if self.consumed_cells.contains(&lcid) {
                                    return false;
                                }
                                let lc = &netlist.cells[lcid];
                                netlist.port_signal(lc.id, "I1") == Some(i0_sig)
                                    && netlist.port_signal(lc.id, "I2") == Some(i1_sig)
                            })
                        }),
                        Some(Signal::Const(cb)) if step_idx == 0 => {
                            netlist.cells.iter().find_map(|lc| {
                                if self.consumed_cells.contains(&lc.id)
                                    || netlist.interner.resolve(lc.kind) != "SB_LUT4"
                                {
                                    return None;
                                }
                                let i3_ok = netlist
                                    .port_signal(lc.id, "I3")
                                    .unwrap_or(Signal::Const(ConstBit::Zero))
                                    == Signal::Const(cb);
                                (i3_ok
                                    && netlist.port_signal(lc.id, "I1") == Some(i0_sig)
                                    && netlist.port_signal(lc.id, "I2") == Some(i1_sig))
                                .then_some(lc.id)
                            })
                        }
                        _ => None,
                    };

                    let lc_cid = self.out.add_cell(c.hier_name.clone(), "ICESTORM_LC");
                    self.out.cells[lc_cid]
                        .params
                        .insert("CARRY_ENABLE".into(), "1".into());
                    if step_idx == 0
                        && let Some(set_val) = initial_const_ci
                    {
                        self.out.cells[lc_cid]
                            .params
                            .insert("CIN_CONST".into(), "1".into());
                        self.out.cells[lc_cid]
                            .params
                            .insert("CIN_SET".into(), if set_val { "1" } else { "0" }.into());
                    }

                    let mut lut_init: u16 = 0;
                    if let Some(lcid) = fused_lut {
                        self.consumed_cells.insert(lcid);
                        let lcell = &netlist.cells[lcid];
                        let raw_init = lcell.params.get("LUT_INIT").ok_or_else(|| {
                            PackError::Failed(format!(
                                "SB_LUT4 `{}` missing LUT_INIT",
                                lcell.hier_name
                            ))
                        })?;
                        lut_init = parse_exact_bin_param(raw_init, 16, "LUT_INIT")? as u16;
                        if let Some(sig_i0) = netlist.port_signal(lcell.id, "I0") {
                            match sig_i0 {
                                Signal::Net(n) => {
                                    self.out.connect(lc_cid, "I0", PortDir::Input, n)?
                                }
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
                        if let Some(Signal::Net(o_net)) = netlist.port_signal(lcell.id, "O") {
                            let fused_dff = if !self.top_port_net_to_key.contains_key(&o_net)
                                && netlist.nets[o_net].users.len() == 1
                            {
                                let u = &netlist.nets[o_net].users[0];
                                if !self.consumed_cells.contains(&u.cell)
                                    && netlist.interner.resolve(u.port) == "D"
                                {
                                    let dcell = &netlist.cells[u.cell];
                                    let dkind = netlist.interner.resolve(dcell.kind);
                                    classify_sb_dff(dkind).and_then(|dff| {
                                        let ctrl = (
                                            netlist.port_signal(dcell.id, "C"),
                                            if dff.has_en {
                                                netlist.port_signal(dcell.id, "E")
                                            } else {
                                                None
                                            },
                                            if dff.has_sr {
                                                netlist
                                                    .port_signal(dcell.id, "R")
                                                    .or_else(|| netlist.port_signal(dcell.id, "S"))
                                            } else {
                                                None
                                            },
                                            dff.neg_clk,
                                        );
                                        if chain_dff_ctrl.is_none() || chain_dff_ctrl == Some(ctrl)
                                        {
                                            chain_dff_ctrl = Some(ctrl);
                                            Some((u.cell, dff))
                                        } else {
                                            None
                                        }
                                    })
                                } else {
                                    None
                                }
                            } else {
                                None
                            };

                            if let Some((dff_cid, dff)) = fused_dff {
                                self.consumed_cells.insert(dff_cid);
                                let dcell = &netlist.cells[dff_cid];
                                let dkind = netlist.interner.resolve(dcell.kind);
                                self.out.cells[lc_cid]
                                    .params
                                    .insert("DFF_ENABLE".into(), "1".into());
                                if dff.set_noreset {
                                    self.out.cells[lc_cid]
                                        .params
                                        .insert("SET_NORESET".into(), "1".into());
                                }
                                if dff.async_sr {
                                    self.out.cells[lc_cid]
                                        .params
                                        .insert("ASYNC_SR".into(), "1".into());
                                }
                                if dff.neg_clk {
                                    self.out.cells[lc_cid]
                                        .params
                                        .insert("NEG_CLK".into(), "1".into());
                                }
                                for dp in &dcell.ports {
                                    let dpname = netlist.interner.resolve(dp.port);
                                    if dpname == "D" {
                                        continue;
                                    }
                                    let mapped = match dpname {
                                        "C" => ("CLK", PortDir::Input),
                                        "Q" => ("O", PortDir::Output),
                                        "E" if dff.has_en => ("CEN", PortDir::Input),
                                        "R" | "S" if dff.has_sr => ("SR", PortDir::Input),
                                        other => {
                                            return Err(PackError::Failed(format!(
                                                "unexpected port `{other}` on {dkind} `{}`",
                                                dcell.hier_name
                                            )));
                                        }
                                    };
                                    let nid = match dp.signal {
                                        Signal::Net(n) => n,
                                        Signal::Const(ConstBit::Zero) => self.const_net(false)?,
                                        Signal::Const(ConstBit::One) => self.const_net(true)?,
                                        Signal::Const(ConstBit::X | ConstBit::Z) => {
                                            return Err(PackError::Failed(format!(
                                                "unsupported X/Z constant on {dkind} `{}` port `{dpname}`",
                                                dcell.hier_name
                                            )));
                                        }
                                    };
                                    self.out.connect(lc_cid, mapped.0, mapped.1, nid)?;
                                }
                            } else {
                                self.out.connect(lc_cid, "O", PortDir::Output, o_net)?;
                            }
                        }
                        if let Some(ded_in) = prev_ded_cout {
                            self.out.connect(lc_cid, "I3", PortDir::Input, ded_in)?;
                        } else if let Some(Signal::Net(ci_n)) = ci_sig {
                            self.out.connect(lc_cid, "I3", PortDir::Input, ci_n)?;
                        } else if let Some(Signal::Const(ConstBit::One)) = ci_sig {
                            lut_init = fold_lut4_const(lut_init, 3, true);
                        } else if let Some(Signal::Const(ConstBit::Zero)) = ci_sig {
                            lut_init = fold_lut4_const(lut_init, 3, false);
                        }
                    } else if let Some(ded_in) = prev_ded_cout {
                        self.out.connect(lc_cid, "I3", PortDir::Input, ded_in)?;
                    }

                    for (port_name, sig) in [("I1", i0_sig), ("I2", i1_sig)] {
                        let nid = match sig {
                            Signal::Net(n) => n,
                            Signal::Const(ConstBit::Zero) => self.const_net(false)?,
                            Signal::Const(ConstBit::One) => self.const_net(true)?,
                            Signal::Const(ConstBit::X | ConstBit::Z) => {
                                return Err(PackError::Failed(format!(
                                    "X/Z constant on SB_CARRY `{}` {port_name}",
                                    c.hier_name
                                )));
                            }
                        };
                        self.out.connect(lc_cid, port_name, PortDir::Input, nid)?;
                    }

                    self.out.cells[lc_cid]
                        .params
                        .insert("LUT_INIT".into(), format!("{lut_init:016b}"));

                    if let Some(co_n) = co_net {
                        if needs_passout.contains(&carry_cid) {
                            let ded_co = self.out.add_net(format!("$carry_ded_co_{}", carry_cid.0));
                            self.out.connect(lc_cid, "COUT", PortDir::Output, ded_co)?;
                            prev_ded_cout = Some(ded_co);
                            chain_lcs.push(lc_cid);

                            let passout = self
                                .out
                                .add_cell(format!("$carry_passout_{}", carry_cid.0), "ICESTORM_LC");
                            self.out.cells[passout]
                                .params
                                .insert("LUT_INIT".into(), "1111111100000000".into());
                            self.out.connect(passout, "I3", PortDir::Input, ded_co)?;
                            self.out.connect(passout, "O", PortDir::Output, co_n)?;
                            chain_lcs.push(passout);
                            last_co_net = None;
                            continue;
                        } else {
                            self.out.connect(lc_cid, "COUT", PortDir::Output, co_n)?;
                            prev_ded_cout = Some(co_n);
                        }
                    } else {
                        prev_ded_cout = None;
                    }
                    chain_lcs.push(lc_cid);
                }

                if let Some(co_n) = last_co_net
                    && let Some(cands) = lut_by_i3.get(&co_n)
                    && let Some(&tail_lcid) = cands
                        .iter()
                        .find(|&&lcid| !self.consumed_cells.contains(&lcid))
                {
                    self.consumed_cells.insert(tail_lcid);
                    let lcell = &netlist.cells[tail_lcid];
                    let raw_init = lcell.params.get("LUT_INIT").ok_or_else(|| {
                        PackError::Failed(format!("SB_LUT4 `{}` missing LUT_INIT", lcell.hier_name))
                    })?;
                    let mut lut_init = parse_exact_bin_param(raw_init, 16, "LUT_INIT")? as u16;
                    let tail_lc = self.out.add_cell(lcell.hier_name.clone(), "ICESTORM_LC");
                    for p in &lcell.ports {
                        let pname = netlist.interner.resolve(p.port);
                        match p.signal {
                            Signal::Net(nid) => self.out.connect(tail_lc, pname, p.dir, nid)?,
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
                    self.out.cells[tail_lc]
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
                    self.clusters.push(RelativeCluster {
                        root,
                        require_root_z: Some(0),
                        members,
                    });
                }
            }

            for &cid in &carry_cells {
                if !self.consumed_cells.contains(&cid) {
                    return Err(PackError::Failed(format!(
                        "pure cyclic SB_CARRY loop involving cell {cid:?}"
                    )));
                }
            }
        }
        Ok(())
    }
}
