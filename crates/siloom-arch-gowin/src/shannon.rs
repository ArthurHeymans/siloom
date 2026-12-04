//! Shannon-cofactor wide-LUT (`MUX2_LUT5`, `MUX2_LUT6`) reconstruction from
//! mapped `LUT1..4` cones.
//!
//! AIG-based LUT mapping often lowers wide muxes (4:1, 8:1) into AND-OR LUT4
//! trees whose root is an `OR2` rather than a 2:1 mux `LUT3`, bypassing direct
//! `match_mux2_lut` matching. This pass collects fanout-free `LUT1..4` cones,
//! evaluates their exact Boolean truth tables (up to 11 leaves), and rewrites
//! cones that strictly reduce LUT count into Gowin hardwired `MUX2_LUT5` /
//! `MUX2_LUT6` trees.

use crate::arch::{is_gowin_dff, is_gowin_lut};
use rustc_hash::{FxHashMap, FxHashSet};
use siloom_ir::{CellId, NetId, Netlist, PortDir};
use siloom_pack::PackError;
use std::collections::VecDeque;

const MAX_CONE_LUTS: usize = 7;
const MAX_LEAVES: usize = 11;

struct LeafLutSpec {
    vars: Vec<usize>,
    init: u16,
}

enum MuxPlan {
    Lut5 {
        sel: usize,
        c0: LeafLutSpec,
        c1: LeafLutSpec,
    },
    Lut6 {
        sel_top: usize,
        sel0: usize,
        c00: LeafLutSpec,
        c01: LeafLutSpec,
        sel1: usize,
        c10: LeafLutSpec,
        c11: LeafLutSpec,
    },
}

fn parse_lut_tt(kind: &str, init: &str) -> Option<(usize, u16)> {
    let k = match kind {
        "LUT1" => 1,
        "LUT2" => 2,
        "LUT3" => 3,
        "LUT4" => 4,
        _ => return None,
    };
    let expected_len = 1usize << k;
    if init.len() != expected_len || !init.bytes().all(|b| b == b'0' || b == b'1') {
        return None;
    }
    let val = u16::from_str_radix(init, 2).ok()?;
    Some((k, val))
}

fn lut_input_nets(nl: &Netlist, cid: CellId, k: usize) -> Option<Vec<NetId>> {
    const PORTS: [&str; 4] = ["I0", "I1", "I2", "I3"];
    let mut nets = Vec::with_capacity(k);
    for &p in &PORTS[..k] {
        nets.push(nl.port_net(cid, p)?);
    }
    Some(nets)
}

fn leaf_table(n_leaves: usize, var: usize) -> Vec<u64> {
    let total = 1usize << n_leaves;
    let words = total.div_ceil(64);
    let mut out = vec![0u64; words];
    for m in 0..total {
        if ((m >> var) & 1) != 0 {
            out[m >> 6] |= 1u64 << (m & 63);
        }
    }
    out
}

fn eval_lut_table(n_leaves: usize, inputs: &[&[u64]], init: u16) -> Vec<u64> {
    let total = 1usize << n_leaves;
    let words = total.div_ceil(64);
    let k = inputs.len();
    let mut out = vec![0u64; words];
    let last_mask = if total.is_multiple_of(64) {
        u64::MAX
    } else {
        (1u64 << (total & 63)) - 1
    };
    for w in 0..words {
        let valid = if w + 1 == words { last_mask } else { u64::MAX };
        let mut acc = 0u64;
        for row in 0..(1usize << k) {
            if ((init >> row) & 1) == 0 {
                continue;
            }
            let mut term = valid;
            for (bit, inp) in inputs.iter().enumerate() {
                if ((row >> bit) & 1) != 0 {
                    term &= inp[w];
                } else {
                    term &= !inp[w];
                }
            }
            acc |= term;
        }
        out[w] = acc;
    }
    out
}

fn get_bit(tt: &[u64], m: usize) -> bool {
    ((tt[m >> 6] >> (m & 63)) & 1) != 0
}

fn cofactor(tt: &[u64], n_leaves: usize, var: usize, val: bool) -> Vec<u64> {
    let total = 1usize << n_leaves;
    let words = tt.len();
    let mut out = vec![0u64; words];
    let bit_mask = 1usize << var;
    for m in 0..total {
        let src = if val { m | bit_mask } else { m & !bit_mask };
        if get_bit(tt, src) {
            out[m >> 6] |= 1u64 << (m & 63);
        }
    }
    out
}

fn support_vars(tt: &[u64], n_leaves: usize) -> Vec<usize> {
    let total = 1usize << n_leaves;
    let mut vars = Vec::new();
    for v in 0..n_leaves {
        let bit_mask = 1usize << v;
        let mut depends = false;
        for m in 0..total {
            if (m & bit_mask) == 0 && get_bit(tt, m) != get_bit(tt, m | bit_mask) {
                depends = true;
                break;
            }
        }
        if depends {
            vars.push(v);
        }
    }
    vars
}

fn build_leaf_lut(tt: &[u64], vars: Vec<usize>) -> LeafLutSpec {
    debug_assert!(vars.len() <= 4);
    let mut init = 0u16;
    for r in 0..16usize {
        let mut m = 0usize;
        for (i, &v) in vars.iter().enumerate() {
            if ((r >> i) & 1) != 0 {
                m |= 1usize << v;
            }
        }
        if get_bit(tt, m) {
            init |= 1u16 << r;
        }
    }
    LeafLutSpec { vars, init }
}

fn try_split_lut5(tt: &[u64], n_leaves: usize) -> Option<(usize, LeafLutSpec, LeafLutSpec)> {
    let sup = support_vars(tt, n_leaves);
    if sup.len() <= 4 {
        return None;
    }
    for &s in &sup {
        let f0 = cofactor(tt, n_leaves, s, false);
        let sup0 = support_vars(&f0, n_leaves);
        if sup0.len() > 4 {
            continue;
        }
        let f1 = cofactor(tt, n_leaves, s, true);
        let sup1 = support_vars(&f1, n_leaves);
        if sup1.len() <= 4 {
            return Some((s, build_leaf_lut(&f0, sup0), build_leaf_lut(&f1, sup1)));
        }
    }
    None
}

fn try_split_lut6(tt: &[u64], n_leaves: usize) -> Option<MuxPlan> {
    let sup = support_vars(tt, n_leaves);
    if sup.len() <= 5 {
        return None;
    }
    for &s_top in &sup {
        let f0 = cofactor(tt, n_leaves, s_top, false);
        let sup0 = support_vars(&f0, n_leaves);
        let (sel0, c00, c01) = if sup0.len() <= 4 {
            // Trivial cofactor: duplicate into both leaves with an arbitrary select.
            let leaf = build_leaf_lut(&f0, sup0);
            let dummy_s = sup.iter().copied().find(|&v| v != s_top).unwrap_or(s_top);
            (
                dummy_s,
                LeafLutSpec {
                    vars: leaf.vars.clone(),
                    init: leaf.init,
                },
                leaf,
            )
        } else if let Some(sp0) = try_split_lut5(&f0, n_leaves) {
            sp0
        } else {
            continue;
        };

        let f1 = cofactor(tt, n_leaves, s_top, true);
        let sup1 = support_vars(&f1, n_leaves);
        let (sel1, c10, c11) = if sup1.len() <= 4 {
            let leaf = build_leaf_lut(&f1, sup1);
            let dummy_s = sup.iter().copied().find(|&v| v != s_top).unwrap_or(s_top);
            (
                dummy_s,
                LeafLutSpec {
                    vars: leaf.vars.clone(),
                    init: leaf.init,
                },
                leaf,
            )
        } else if let Some(sp1) = try_split_lut5(&f1, n_leaves) {
            sp1
        } else {
            continue;
        };

        return Some(MuxPlan::Lut6 {
            sel_top: s_top,
            sel0,
            c00,
            c01,
            sel1,
            c10,
            c11,
        });
    }
    None
}

fn connect_leaf_lut(
    nl: &mut Netlist,
    cid: CellId,
    spec: &LeafLutSpec,
    leaves: &[NetId],
    out_net: NetId,
) -> Result<(), PackError> {
    const PORTS: [&str; 4] = ["I0", "I1", "I2", "I3"];
    nl.cells[cid.0 as usize].kind = nl.interner.intern("LUT4");
    nl.cells[cid.0 as usize]
        .params
        .insert("INIT".into(), format!("{:016b}", spec.init));
    for (i, &var) in spec.vars.iter().enumerate() {
        nl.connect(cid, PORTS[i], PortDir::Input, leaves[var])
            .map_err(|e| PackError::Failed(e.to_string()))?;
    }
    nl.connect(cid, "F", PortDir::Output, out_net)
        .map_err(|e| PackError::Failed(e.to_string()))?;
    Ok(())
}

/// Reconstruct `MUX2_LUT5` / `MUX2_LUT6` trees from fanout-free `LUT1..4` cones
/// via Shannon cofactor decomposition, then compact any freed LUT cells.
pub(crate) fn infer_shannon_wide_muxes(
    nl: &mut Netlist,
    claimed: &mut FxHashSet<CellId>,
    ff_d_from_sel: bool,
) -> Result<(), PackError> {
    // Nets that directly feed a DFF `D` port: on GW2A a MUX2_LUT* output cannot
    // drive DFF.D without a `$pass_lut`, so account for that +1 LUT cost.
    let mut dff_d_nets: FxHashSet<NetId> = FxHashSet::default();
    for cell in &nl.cells {
        if is_gowin_dff(nl.interner.resolve(cell.kind))
            && let Some(n) = nl.port_net(cell.id, "D")
        {
            dff_d_nets.insert(n);
        }
    }

    // Candidate roots: prefer LUTs whose fanout-free cone is largest (bottom-up conflicts avoided).
    let mut candidates: Vec<(usize, CellId, Vec<CellId>, Vec<NetId>)> = Vec::new();
    let num_cells = nl.cells.len();
    for ci in 0..num_cells {
        let root = CellId(ci as u32);
        if claimed.contains(&root) {
            continue;
        }
        let kind = nl.interner.resolve(nl.cells[ci].kind);
        if !is_gowin_lut(kind) {
            continue;
        }
        let Some(out_net) = nl.port_net(root, "F") else {
            continue;
        };
        // Skip internal single-fanout LUTs whose sole user is another LUT4 (we want the cone root).
        if nl.nets[out_net.0 as usize].users.len() == 1 {
            let user_cell = nl.nets[out_net.0 as usize].users[0].cell;
            if user_cell != root
                && !claimed.contains(&user_cell)
                && is_gowin_lut(nl.interner.resolve(nl.cells[user_cell.0 as usize].kind))
            {
                continue;
            }
        }

        // BFS to gather fanout-free LUT cone.
        let mut cone: Vec<CellId> = vec![root];
        let mut cone_set: FxHashSet<CellId> = FxHashSet::default();
        cone_set.insert(root);
        let mut queue: VecDeque<CellId> = VecDeque::new();
        queue.push_back(root);
        let mut aborted = false;

        while let Some(cur) = queue.pop_front() {
            let ck = nl.interner.resolve(nl.cells[cur.0 as usize].kind);
            let Some(init_s) = nl.cells[cur.0 as usize]
                .params
                .get("INIT")
                .map(String::as_str)
            else {
                aborted = true;
                break;
            };
            let Some((k, _)) = parse_lut_tt(ck, init_s) else {
                aborted = true;
                break;
            };
            let Some(in_nets) = lut_input_nets(nl, cur, k) else {
                aborted = true;
                break;
            };
            for nid in in_nets {
                if nl.nets[nid.0 as usize].users.len() != 1 {
                    continue;
                }
                if let Some(drv) = nl.nets[nid.0 as usize].driver.as_ref() {
                    let dc = drv.cell;
                    if !cone_set.contains(&dc)
                        && !claimed.contains(&dc)
                        && is_gowin_lut(nl.interner.resolve(nl.cells[dc.0 as usize].kind))
                        && cone.len() < MAX_CONE_LUTS
                    {
                        cone_set.insert(dc);
                        cone.push(dc);
                        queue.push_back(dc);
                    }
                }
            }
        }
        if aborted || cone.len() < 3 {
            continue;
        }

        // Collect distinct leaf nets feeding the cone from outside.
        let mut leaves: Vec<NetId> = Vec::new();
        let mut leaf_set: FxHashSet<NetId> = FxHashSet::default();
        let mut ok = true;
        for &cid in &cone {
            let ck = nl.interner.resolve(nl.cells[cid.0 as usize].kind);
            let Some(init_s) = nl.cells[cid.0 as usize]
                .params
                .get("INIT")
                .map(String::as_str)
            else {
                ok = false;
                break;
            };
            let Some((k, _)) = parse_lut_tt(ck, init_s) else {
                ok = false;
                break;
            };
            let Some(in_nets) = lut_input_nets(nl, cid, k) else {
                ok = false;
                break;
            };
            for nid in in_nets {
                let driven_inside = nl.nets[nid.0 as usize]
                    .driver
                    .as_ref()
                    .is_some_and(|d| cone_set.contains(&d.cell));
                if !driven_inside && leaf_set.insert(nid) {
                    leaves.push(nid);
                }
            }
        }
        if !ok || leaves.len() < 5 || leaves.len() > MAX_LEAVES {
            continue;
        }
        candidates.push((cone.len(), root, cone, leaves));
    }

    candidates.sort_by_key(|(sz, root, _, _)| (std::cmp::Reverse(*sz), *root));

    let mut dead_cells: FxHashSet<CellId> = FxHashSet::default();
    for (_, root, cone, leaves) in candidates {
        if cone.iter().any(|c| claimed.contains(c)) {
            continue;
        }
        let Some(out_net) = nl.port_net(root, "F") else {
            continue;
        };
        let feeds_dff = dff_d_nets.contains(&out_net);
        let pass_penalty = usize::from(feeds_dff && !ff_d_from_sel);

        // Topologically evaluate cone truth tables (reverse BFS order is leaves -> root).
        let n_leaves = leaves.len();
        let mut net_tt: FxHashMap<NetId, Vec<u64>> = FxHashMap::default();
        for (i, &nid) in leaves.iter().enumerate() {
            net_tt.insert(nid, leaf_table(n_leaves, i));
        }
        // Iterative fixed-point topo eval (at most MAX_CONE_LUTS rounds).
        let mut eval_ok = true;
        for _ in 0..cone.len() {
            let mut progress = false;
            for &cid in &cone {
                let Some(fnet) = nl.port_net(cid, "F") else {
                    eval_ok = false;
                    break;
                };
                if net_tt.contains_key(&fnet) {
                    continue;
                }
                let ck = nl.interner.resolve(nl.cells[cid.0 as usize].kind);
                let init_s = nl.cells[cid.0 as usize].params["INIT"].as_str();
                let Some((k, init_val)) = parse_lut_tt(ck, init_s) else {
                    eval_ok = false;
                    break;
                };
                let Some(in_nets) = lut_input_nets(nl, cid, k) else {
                    eval_ok = false;
                    break;
                };
                if in_nets.iter().all(|n| net_tt.contains_key(n)) {
                    let refs: Vec<&[u64]> = in_nets.iter().map(|n| net_tt[n].as_slice()).collect();
                    let tt = eval_lut_table(n_leaves, &refs, init_val);
                    net_tt.insert(fnet, tt);
                    progress = true;
                }
            }
            if !eval_ok || !progress {
                break;
            }
        }
        let Some(root_tt) = net_tt.get(&out_net) else {
            continue;
        };

        // Try Level 5 first (2 LUT4s), then Level 6 (4 LUT4s).
        let plan = if 2 + pass_penalty < cone.len()
            && let Some((sel, c0, c1)) = try_split_lut5(root_tt, n_leaves)
        {
            Some(MuxPlan::Lut5 { sel, c0, c1 })
        } else if 4 + pass_penalty < cone.len() {
            try_split_lut6(root_tt, n_leaves)
        } else {
            None
        };

        let Some(plan) = plan else {
            continue;
        };

        // Commit rewrite: disconnect all cone cells first.
        for &cid in &cone {
            claimed.insert(cid);
            for p in ["I0", "I1", "I2", "I3", "F"] {
                nl.disconnect_port(cid, p);
            }
            nl.cells[cid.0 as usize].params.remove("INIT");
        }
        let root_name = nl.cells[root.0 as usize].hier_name.clone();
        let mut pool: Vec<CellId> = cone.iter().copied().filter(|&c| c != root).collect();
        let mut alloc_cell = |nl: &mut Netlist, suffix: &str, kind: &str| -> CellId {
            if let Some(c) = pool.pop() {
                nl.cells[c.0 as usize].kind = nl.interner.intern(kind);
                c
            } else {
                nl.add_cell(format!("{root_name}${suffix}"), kind)
            }
        };

        match plan {
            MuxPlan::Lut5 { sel, c0, c1 } => {
                let l0 = alloc_cell(nl, "sh_l0", "LUT4");
                let l1 = alloc_cell(nl, "sh_l1", "LUT4");
                let n0 = nl.add_net(format!("{root_name}$sh_f0"));
                let n1 = nl.add_net(format!("{root_name}$sh_f1"));
                connect_leaf_lut(nl, l0, &c0, &leaves, n0)?;
                connect_leaf_lut(nl, l1, &c1, &leaves, n1)?;
                nl.cells[root.0 as usize].kind = nl.interner.intern("MUX2_LUT5");
                nl.connect(root, "I0", PortDir::Input, n0)
                    .map_err(|e| PackError::Failed(e.to_string()))?;
                nl.connect(root, "I1", PortDir::Input, n1)
                    .map_err(|e| PackError::Failed(e.to_string()))?;
                nl.connect(root, "S0", PortDir::Input, leaves[sel])
                    .map_err(|e| PackError::Failed(e.to_string()))?;
                nl.connect(root, "O", PortDir::Output, out_net)
                    .map_err(|e| PackError::Failed(e.to_string()))?;
            }
            MuxPlan::Lut6 {
                sel_top,
                sel0,
                c00,
                c01,
                sel1,
                c10,
                c11,
            } => {
                let l00 = alloc_cell(nl, "sh_l00", "LUT4");
                let l01 = alloc_cell(nl, "sh_l01", "LUT4");
                let l10 = alloc_cell(nl, "sh_l10", "LUT4");
                let l11 = alloc_cell(nl, "sh_l11", "LUT4");
                let m0 = alloc_cell(nl, "sh_m0", "MUX2_LUT5");
                let m1 = alloc_cell(nl, "sh_m1", "MUX2_LUT5");
                let n00 = nl.add_net(format!("{root_name}$sh_f00"));
                let n01 = nl.add_net(format!("{root_name}$sh_f01"));
                let n10 = nl.add_net(format!("{root_name}$sh_f10"));
                let n11 = nl.add_net(format!("{root_name}$sh_f11"));
                let nm0 = nl.add_net(format!("{root_name}$sh_m0"));
                let nm1 = nl.add_net(format!("{root_name}$sh_m1"));
                connect_leaf_lut(nl, l00, &c00, &leaves, n00)?;
                connect_leaf_lut(nl, l01, &c01, &leaves, n01)?;
                connect_leaf_lut(nl, l10, &c10, &leaves, n10)?;
                connect_leaf_lut(nl, l11, &c11, &leaves, n11)?;

                nl.connect(m0, "I0", PortDir::Input, n00)
                    .map_err(|e| PackError::Failed(e.to_string()))?;
                nl.connect(m0, "I1", PortDir::Input, n01)
                    .map_err(|e| PackError::Failed(e.to_string()))?;
                nl.connect(m0, "S0", PortDir::Input, leaves[sel0])
                    .map_err(|e| PackError::Failed(e.to_string()))?;
                nl.connect(m0, "O", PortDir::Output, nm0)
                    .map_err(|e| PackError::Failed(e.to_string()))?;

                nl.connect(m1, "I0", PortDir::Input, n10)
                    .map_err(|e| PackError::Failed(e.to_string()))?;
                nl.connect(m1, "I1", PortDir::Input, n11)
                    .map_err(|e| PackError::Failed(e.to_string()))?;
                nl.connect(m1, "S0", PortDir::Input, leaves[sel1])
                    .map_err(|e| PackError::Failed(e.to_string()))?;
                nl.connect(m1, "O", PortDir::Output, nm1)
                    .map_err(|e| PackError::Failed(e.to_string()))?;

                nl.cells[root.0 as usize].kind = nl.interner.intern("MUX2_LUT6");
                nl.connect(root, "I0", PortDir::Input, nm0)
                    .map_err(|e| PackError::Failed(e.to_string()))?;
                nl.connect(root, "I1", PortDir::Input, nm1)
                    .map_err(|e| PackError::Failed(e.to_string()))?;
                nl.connect(root, "S0", PortDir::Input, leaves[sel_top])
                    .map_err(|e| PackError::Failed(e.to_string()))?;
                nl.connect(root, "O", PortDir::Output, out_net)
                    .map_err(|e| PackError::Failed(e.to_string()))?;
            }
        }
        dead_cells.extend(pool);
    }

    if !dead_cells.is_empty() {
        nl.remove_cells(|c| dead_cells.contains(&c.id));
    }
    Ok(())
}
