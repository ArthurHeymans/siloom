//! Simulation-guided SAT sweeping (ABC `fraig` style) for AIGs.
//!
//! Uses 256-bit parallel random simulation to bucket functionally similar AIG
//! nodes (up to complementation), refines false classes with SAT counterexamples,
//! and merges SAT-proven equivalent nodes onto the shallowest representative so
//! AIG depth never increases.

use rustc_hash::FxHashMap;

use crate::{Aig, AigLit, AigNode, sat};

const SIM_WORDS: usize = 16;
const MAX_COI_NODES: usize = 1024;
const SAT_STEP_BUDGET: u64 = 1_500;
const MAX_CEX_SIMS: usize = 64;
const MAX_BUCKET_CHECKS: usize = 16;

#[inline]
fn splitmix64(mut x: u64) -> u64 {
    x = x.wrapping_add(0x9E37_79B9_7F4A_7C15);
    x = (x ^ (x >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    x = (x ^ (x >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    x ^ (x >> 31)
}

#[inline]
fn eval_lit_sim(sims: &[[u64; SIM_WORDS]], lit: AigLit) -> [u64; SIM_WORDS] {
    let mut v = sims[lit.node_index()];
    if lit.is_inverted() {
        for w in &mut v {
            *w = !*w;
        }
    }
    v
}

#[inline]
fn canonical_sig(mut sig: [u64; SIM_WORDS]) -> ([u64; SIM_WORDS], bool) {
    if (sig[0] & 1) != 0 {
        for w in &mut sig {
            *w = !*w;
        }
        (sig, true)
    } else {
        (sig, false)
    }
}

/// Resolve a literal through `subst` (path-compressed via iterative lookup).
#[inline]
fn resolve_subst(subst: &[Option<AigLit>], mut lit: AigLit) -> AigLit {
    let mut inv = false;
    while let Some(next) = subst[lit.node_index()] {
        inv ^= lit.is_inverted();
        lit = next;
    }
    if inv { lit.inv() } else { lit }
}

/// Prove whether `rep == (cand ^ inv)` is a tautology over the AIG PIs using
/// cone-of-influence Tseitin CNF and the budgeted CDCL solver.
///
/// Returns `Ok(None)` when proven equivalent (miter UNSAT), `Ok(Some(pi_vals))`
/// with a counterexample PI map when not equivalent, or `Err(())` when skipped
/// (COI too large or SAT budget exhausted).
fn prove_equiv(
    nodes: &[AigNode],
    subst: &[Option<AigLit>],
    rep: usize,
    cand: usize,
    inv: bool,
) -> Result<Option<Vec<(usize, bool)>>, ()> {
    // Collect COI of `rep` and `cand` (following resolved substitutions).
    let rep_lit = resolve_subst(subst, AigLit((rep as u32) << 1));
    let cand_lit = resolve_subst(subst, AigLit((cand as u32) << 1));
    let target_inv = inv ^ rep_lit.is_inverted() ^ cand_lit.is_inverted();
    let r_idx = rep_lit.node_index();
    let c_idx = cand_lit.node_index();
    if r_idx == c_idx {
        return if target_inv {
            // x == !x is always false; trivial counterexample
            Ok(Some(Vec::new()))
        } else {
            Ok(None)
        };
    }

    let mut coi_var: FxHashMap<usize, i32> = FxHashMap::default();
    let mut stack = vec![r_idx, c_idx];
    let mut order: Vec<usize> = Vec::new();
    let mut pis: Vec<usize> = Vec::new();

    while let Some(idx) = stack.pop() {
        if coi_var.contains_key(&idx) {
            continue;
        }
        if coi_var.len() >= MAX_COI_NODES {
            return Err(());
        }
        let v = (coi_var.len() + 1) as i32;
        coi_var.insert(idx, v);
        order.push(idx);
        match nodes[idx] {
            AigNode::Const0 => {}
            AigNode::Pi(_) => pis.push(idx),
            AigNode::And(a, b) => {
                let ra = resolve_subst(subst, a).node_index();
                let rb = resolve_subst(subst, b).node_index();
                if !coi_var.contains_key(&ra) {
                    stack.push(ra);
                }
                if !coi_var.contains_key(&rb) {
                    stack.push(rb);
                }
            }
        }
    }

    let num_vars = coi_var.len();
    let mut clause_buf: Vec<[i32; 3]> = Vec::with_capacity(order.len() * 3 + 4);
    let mut clause_lens: Vec<u8> = Vec::with_capacity(order.len() * 3 + 4);

    for &idx in &order {
        let v = coi_var[&idx];
        match nodes[idx] {
            AigNode::Const0 => {
                clause_buf.push([-v, 0, 0]);
                clause_lens.push(1);
            }
            AigNode::Pi(_) => {}
            AigNode::And(a, b) => {
                let ra = resolve_subst(subst, a);
                let rb = resolve_subst(subst, b);
                let la = if ra.is_inverted() {
                    -coi_var[&ra.node_index()]
                } else {
                    coi_var[&ra.node_index()]
                };
                let lb = if rb.is_inverted() {
                    -coi_var[&rb.node_index()]
                } else {
                    coi_var[&rb.node_index()]
                };
                // v <=> (la & lb)
                clause_buf.push([-v, la, 0]);
                clause_lens.push(2);
                clause_buf.push([-v, lb, 0]);
                clause_lens.push(2);
                clause_buf.push([v, -la, -lb]);
                clause_lens.push(3);
            }
        }
    }

    // Assert miter: r_idx != (c_idx ^ target_inv)
    let vr = coi_var[&r_idx];
    let vc = if target_inv {
        -coi_var[&c_idx]
    } else {
        coi_var[&c_idx]
    };
    // vr != vc  <=>  (vr | vc) & (-vr | -vc)
    clause_buf.push([vr, vc, 0]);
    clause_lens.push(2);
    clause_buf.push([-vr, -vc, 0]);
    clause_lens.push(2);

    let refs: Vec<&[i32]> = clause_buf
        .iter()
        .zip(&clause_lens)
        .map(|(arr, &len)| &arr[..usize::from(len)])
        .collect();

    let mut budget = SAT_STEP_BUDGET;
    match sat::solve(num_vars, &refs, &mut budget) {
        Ok(None) => Ok(None),
        Ok(Some(model)) => {
            let pi_vals: Vec<(usize, bool)> = pis
                .into_iter()
                .map(|p_idx| {
                    let v = coi_var[&p_idx] as usize;
                    (p_idx, model[v] > 0)
                })
                .collect();
            Ok(Some(pi_vals))
        }
        Err(()) => Err(()),
    }
}

impl Aig {
    /// Merge functionally equivalent (or complementary) AIG nodes proven by
    /// simulation + budgeted CDCL SAT, always mapping deeper nodes onto the
    /// shallowest equivalent representative so AIG depth never increases.
    pub fn fraig(&mut self) -> Vec<Option<AigLit>> {
        let n = self.nodes.len();
        if n <= 2 {
            return (0..n).map(|i| Some(AigLit((i as u32) << 1))).collect();
        }

        // 1. Compute AIG depths and 256-bit random simulation signatures.
        let mut levels = vec![0u32; n];
        let mut sims = vec![[0u64; SIM_WORDS]; n];
        for (i, node) in self.nodes.iter().enumerate() {
            match *node {
                AigNode::Const0 => {}
                AigNode::Pi(pi_id) => {
                    let base = u64::from(pi_id).wrapping_mul(0x9E37_79B9_7F4A_7C15) ^ 0x517C_C1B7;
                    for (w, slot) in sims[i].iter_mut().enumerate() {
                        *slot = splitmix64(base.wrapping_add((w as u64 + 1) * 0xBF58_476D));
                    }
                }
                AigNode::And(a, b) => {
                    levels[i] = levels[a.node_index()].max(levels[b.node_index()]) + 1;
                    let sa = eval_lit_sim(&sims, a);
                    let sb = eval_lit_sim(&sims, b);
                    for w in 0..SIM_WORDS {
                        sims[i][w] = sa[w] & sb[w];
                    }
                }
            }
        }

        // 2. Bucket nodes by canonical 256-bit signature.
        let mut buckets: FxHashMap<[u64; SIM_WORDS], Vec<(usize, bool)>> = FxHashMap::default();
        for (i, &sig) in sims.iter().enumerate() {
            let (canon, inv) = canonical_sig(sig);
            buckets.entry(canon).or_default().push((i, inv));
        }

        // 3. Process multi-node buckets in topological order of representatives.
        let mut classes: Vec<Vec<(usize, bool)>> =
            buckets.into_values().filter(|v| v.len() >= 2).collect();
        for cls in &mut classes {
            cls.sort_unstable_by_key(|&(idx, _)| (levels[idx], idx));
        }
        classes.sort_unstable_by_key(|cls| (levels[cls[0].0], cls[0].0));

        let mut subst: Vec<Option<AigLit>> = vec![None; n];
        let mut cex_sigs: Vec<u64> = vec![0u64; n];
        let mut cex_mask: u64 = 0;
        let mut cex_count: usize = 0;
        let mut merged_any = false;

        for cls in classes {
            // Sub-representatives within the bucket (splits when SAT finds a CEX).
            let mut reps: Vec<(usize, bool)> = Vec::new();
            for &(cand, cand_inv) in &cls {
                let mut matched = false;
                let mut checks = 0usize;
                for &(rep, rep_inv) in &reps {
                    let expected_inv = rep_inv ^ cand_inv;
                    // Fast O(1) counterexample signature filter.
                    if cex_mask != 0 {
                        let r_cex = cex_sigs[rep];
                        let c_cex = if expected_inv {
                            !cex_sigs[cand]
                        } else {
                            cex_sigs[cand]
                        };
                        if ((r_cex ^ c_cex) & cex_mask) != 0 {
                            continue;
                        }
                    }
                    if checks >= MAX_BUCKET_CHECKS {
                        break;
                    }
                    checks += 1;
                    match prove_equiv(&self.nodes, &subst, rep, cand, expected_inv) {
                        Ok(None) => {
                            let rep_lit = resolve_subst(&subst, AigLit((rep as u32) << 1));
                            let target = if expected_inv { rep_lit.inv() } else { rep_lit };
                            if target.node_index() != cand {
                                subst[cand] = Some(target);
                                merged_any = true;
                            }
                            matched = true;
                            break;
                        }
                        Ok(Some(pi_vals)) => {
                            if cex_count < MAX_CEX_SIMS && !pi_vals.is_empty() {
                                let bit = 1u64 << cex_count;
                                cex_mask |= bit;
                                cex_count += 1;
                                // Seed PIs with counterexample values (unassigned PIs get 0).
                                for &(p_idx, val) in &pi_vals {
                                    if val {
                                        cex_sigs[p_idx] |= bit;
                                    }
                                }
                                // Propagate single CEX bit across the entire AIG in O(N).
                                for idx in 1..n {
                                    if let AigNode::And(a, b) = self.nodes[idx] {
                                        let va = (cex_sigs[a.node_index()] & bit)
                                            ^ if a.is_inverted() { bit } else { 0 };
                                        let vb = (cex_sigs[b.node_index()] & bit)
                                            ^ if b.is_inverted() { bit } else { 0 };
                                        if (va & vb) != 0 {
                                            cex_sigs[idx] |= bit;
                                        }
                                    }
                                }
                            }
                        }
                        Err(()) => {}
                    }
                }
                if !matched && reps.len() < MAX_BUCKET_CHECKS {
                    reps.push((cand, cand_inv));
                }
            }
        }

        if !merged_any {
            return (0..n).map(|i| Some(AigLit((i as u32) << 1))).collect();
        }

        // 4. Rebuild strashed AIG with proven equivalences applied, then sweep.
        //    Because every `subst[cand] -> rep` strictly decreases `(levels[u], u)`
        //    and every `And(a, b)` strictly decreases `levels[u]`, the combined graph
        //    is strictly acyclic; use an iterative post-order DFS so `rep > cand` works.
        let mut rebuilt = Aig::default();
        let mut map: Vec<Option<AigLit>> = vec![None; n];
        map[0] = Some(AigLit::FALSE);

        let mut stack: Vec<(usize, bool)> = Vec::new();
        for start in 1..n {
            if map[start].is_some() {
                continue;
            }
            stack.push((start, false));
            while let Some((i, ready)) = stack.pop() {
                if map[i].is_some() {
                    continue;
                }
                if let Some(sub) = subst[i] {
                    let s_lit = resolve_subst(&subst, sub);
                    let target_idx = s_lit.node_index();
                    if let Some(mapped) = map[target_idx] {
                        map[i] = Some(if s_lit.is_inverted() {
                            mapped.inv()
                        } else {
                            mapped
                        });
                    } else {
                        stack.push((i, true));
                        stack.push((target_idx, false));
                    }
                    continue;
                }
                match self.nodes[i] {
                    AigNode::Const0 => map[i] = Some(AigLit::FALSE),
                    AigNode::Pi(id) => map[i] = Some(rebuilt.add_pi(id)),
                    AigNode::And(a, b) => {
                        let ai = a.node_index();
                        let bi = b.node_index();
                        if ready || (map[ai].is_some() && map[bi].is_some()) {
                            let la = map[ai].unwrap();
                            let lb = map[bi].unwrap();
                            let la = if a.is_inverted() { la.inv() } else { la };
                            let lb = if b.is_inverted() { lb.inv() } else { lb };
                            map[i] = Some(rebuilt.add_and(la, lb));
                        } else {
                            stack.push((i, true));
                            if map[ai].is_none() {
                                stack.push((ai, false));
                            }
                            if map[bi].is_none() {
                                stack.push((bi, false));
                            }
                        }
                    }
                }
            }
        }
        rebuilt.pos = self
            .pos
            .iter()
            .map(|&lit| {
                let m = map[lit.node_index()].unwrap();
                if lit.is_inverted() { m.inv() } else { m }
            })
            .collect();
        let sweep_remap = rebuilt.sweep();
        *self = rebuilt;

        map.into_iter()
            .map(|opt| {
                let m = opt.unwrap_or(AigLit::FALSE);
                sweep_remap[m.node_index()].map(|s| if m.is_inverted() { s.inv() } else { s })
            })
            .collect()
    }
}

/// Multi-snapshot choice AIG (`&dch`-style): combines structurally diverse AIG
/// snapshots into one strashed graph, proves cross-snapshot functional
/// equivalences via simulation + budgeted CDCL SAT, and builds an acyclic
/// quotient DAG of equivalence classes for choice-aware K-LUT mapping.
pub(crate) struct ChoiceGraph {
    pub(crate) aig: Aig,
    /// Maps every node `i` in `aig` to its class representative literal `(rep << 1) | inv`.
    pub(crate) rep_of: Vec<AigLit>,
    /// For each representative `r`, all equivalent nodes `(node_idx, inv_rel_to_r)`.
    /// Empty for non-representatives.
    pub(crate) members: Vec<Vec<(usize, bool)>>,
    /// Acyclic topological order of all representative nodes.
    pub(crate) topo_reps: Vec<usize>,
    /// Family ID per node in `aig` (taken from the snapshot that created it).
    pub(crate) families: Vec<usize>,
}

/// Combine multiple functionally equivalent AIG snapshots (sharing the same PI
/// NetIds and PO order) into a verified acyclic `ChoiceGraph`.
pub(crate) fn build_choice_graph(
    snapshots: &[(&Aig, &[usize])],
    default_family: usize,
) -> ChoiceGraph {
    assert!(!snapshots.is_empty());
    let mut combined = Aig::default();
    let mut pi_map: FxHashMap<u32, AigLit> = FxHashMap::default();
    let mut families: Vec<usize> = vec![default_family]; // node 0 = Const0
    let mut snap_pos: Vec<Vec<AigLit>> = Vec::with_capacity(snapshots.len());

    for &(snap, snap_fam) in snapshots {
        let mut node_map = vec![AigLit::FALSE; snap.nodes.len()];
        for (i, node) in snap.nodes.iter().enumerate() {
            match *node {
                AigNode::Const0 => node_map[i] = AigLit::FALSE,
                AigNode::Pi(id) => {
                    let lit = *pi_map.entry(id).or_insert_with(|| {
                        let l = combined.add_pi(id);
                        while families.len() < combined.nodes.len() {
                            families.push(snap_fam.get(i).copied().unwrap_or(default_family));
                        }
                        l
                    });
                    node_map[i] = lit;
                }
                AigNode::And(a, b) => {
                    let la = node_map[a.node_index()];
                    let lb = node_map[b.node_index()];
                    let la = if a.is_inverted() { la.inv() } else { la };
                    let lb = if b.is_inverted() { lb.inv() } else { lb };
                    let lit = combined.add_and(la, lb);
                    while families.len() < combined.nodes.len() {
                        families.push(snap_fam.get(i).copied().unwrap_or(default_family));
                    }
                    node_map[i] = lit;
                }
            }
        }
        let pos: Vec<AigLit> = snap
            .pos
            .iter()
            .map(|&lit| {
                let m = node_map[lit.node_index()];
                if lit.is_inverted() { m.inv() } else { m }
            })
            .collect();
        snap_pos.push(pos);
    }
    combined.pos = snap_pos.last().unwrap().clone();

    let n = combined.nodes.len();
    let mut levels = vec![0u32; n];
    let mut sims = vec![[0u64; SIM_WORDS]; n];
    for (i, node) in combined.nodes.iter().enumerate() {
        match *node {
            AigNode::Const0 => {}
            AigNode::Pi(pi_id) => {
                let base = u64::from(pi_id).wrapping_mul(0x9E37_79B9_7F4A_7C15) ^ 0x517C_C1B7;
                for (w, slot) in sims[i].iter_mut().enumerate() {
                    *slot = splitmix64(base.wrapping_add((w as u64 + 1) * 0xBF58_476D));
                }
            }
            AigNode::And(a, b) => {
                levels[i] = levels[a.node_index()].max(levels[b.node_index()]) + 1;
                let sa = eval_lit_sim(&sims, a);
                let sb = eval_lit_sim(&sims, b);
                for w in 0..SIM_WORDS {
                    sims[i][w] = sa[w] & sb[w];
                }
            }
        }
    }

    let mut subst: Vec<Option<AigLit>> = vec![None; n];

    // Seed exact PO equivalences across snapshots (guaranteed equivalent by construction).
    let num_pos = combined.pos.len();
    for po_idx in 0..num_pos {
        let mut group: Vec<AigLit> = snap_pos.iter().map(|p| p[po_idx]).collect();
        group.sort_unstable_by_key(|l| (levels[l.node_index()], l.node_index()));
        let rep_lit = group[0];
        let rep_idx = rep_lit.node_index();
        for &other in &group[1..] {
            let o_idx = other.node_index();
            if o_idx == rep_idx || subst[o_idx].is_some() {
                continue;
            }
            // Only attach And nodes as choices (never redirect Const0/Pi).
            if matches!(combined.nodes[o_idx], AigNode::And(..)) {
                let inv = rep_lit.is_inverted() ^ other.is_inverted();
                let target = AigLit((rep_idx as u32) << 1);
                subst[o_idx] = Some(if inv { target.inv() } else { target });
            }
        }
    }

    // Bucket all nodes by canonical 256-bit simulation signature and prove equivalences.
    let mut buckets: FxHashMap<[u64; SIM_WORDS], Vec<(usize, bool)>> = FxHashMap::default();
    for (i, &sig) in sims.iter().enumerate() {
        let (canon, inv) = canonical_sig(sig);
        buckets.entry(canon).or_default().push((i, inv));
    }
    let mut classes: Vec<Vec<(usize, bool)>> =
        buckets.into_values().filter(|v| v.len() >= 2).collect();
    for cls in &mut classes {
        cls.sort_unstable_by_key(|&(idx, _)| (levels[idx], idx));
    }
    classes.sort_unstable_by_key(|cls| (levels[cls[0].0], cls[0].0));

    // Prove equivalence classes in level-ordered parallel waves so deeper
    // cones benefit from shallow `subst` merges while SAT proving scales across cores.
    let n_threads = std::thread::available_parallelism()
        .map(|p| p.get())
        .unwrap_or(1)
        .min(8);
    let w1 = classes.partition_point(|cls| levels[cls[0].0] <= 3);
    let w2 = classes.partition_point(|cls| levels[cls[0].0] <= 6);
    let w3 = classes.partition_point(|cls| levels[cls[0].0] <= 10);
    let waves: [&[Vec<(usize, bool)>]; 4] = [
        &classes[..w1],
        &classes[w1..w2],
        &classes[w2..w3],
        &classes[w3..],
    ];
    for wave in waves {
        if wave.is_empty() {
            continue;
        }
        let use_threads = if wave.len() >= 64 { n_threads } else { 1 };
        let nodes_ref = &combined.nodes;
        let subst_ref = &subst;
        let wave_results: Vec<Vec<(usize, usize, AigLit)>> = if use_threads <= 1 {
            let mut local_out = Vec::new();
            let mut cex_sigs: Vec<u64> = vec![0u64; n];
            let mut cex_mask: u64 = 0;
            let mut cex_count: usize = 0;
            for (ci, cls) in wave.iter().enumerate() {
                let mut reps: Vec<(usize, bool)> = Vec::new();
                for &(cand, cand_inv) in cls {
                    if subst_ref[cand].is_some() {
                        let r = resolve_subst(subst_ref, AigLit((cand as u32) << 1));
                        let r_entry = (r.node_index(), cand_inv ^ r.is_inverted());
                        if reps.len() < MAX_BUCKET_CHECKS && !reps.contains(&r_entry) {
                            reps.push(r_entry);
                        }
                        continue;
                    }
                    let mut matched = false;
                    let mut checks = 0usize;
                    for &(rep, rep_inv) in &reps {
                        let expected_inv = rep_inv ^ cand_inv;
                        if cex_mask != 0 {
                            let r_cex = cex_sigs[rep];
                            let c_cex = if expected_inv {
                                !cex_sigs[cand]
                            } else {
                                cex_sigs[cand]
                            };
                            if ((r_cex ^ c_cex) & cex_mask) != 0 {
                                continue;
                            }
                        }
                        if checks >= MAX_BUCKET_CHECKS {
                            break;
                        }
                        checks += 1;
                        match prove_equiv(nodes_ref, subst_ref, rep, cand, expected_inv) {
                            Ok(None) => {
                                let rep_lit = resolve_subst(subst_ref, AigLit((rep as u32) << 1));
                                let target = if expected_inv { rep_lit.inv() } else { rep_lit };
                                if target.node_index() != cand
                                    && matches!(nodes_ref[cand], AigNode::And(..))
                                {
                                    local_out.push((ci, cand, target));
                                }
                                matched = true;
                                break;
                            }
                            Ok(Some(pi_vals)) => {
                                if cex_count < MAX_CEX_SIMS && !pi_vals.is_empty() {
                                    let bit = 1u64 << cex_count;
                                    cex_mask |= bit;
                                    cex_count += 1;
                                    for &(p_idx, val) in &pi_vals {
                                        if val {
                                            cex_sigs[p_idx] |= bit;
                                        }
                                    }
                                    for idx in 1..n {
                                        if let AigNode::And(a, b) = nodes_ref[idx] {
                                            let va = (cex_sigs[a.node_index()] & bit)
                                                ^ if a.is_inverted() { bit } else { 0 };
                                            let vb = (cex_sigs[b.node_index()] & bit)
                                                ^ if b.is_inverted() { bit } else { 0 };
                                            if (va & vb) != 0 {
                                                cex_sigs[idx] |= bit;
                                            }
                                        }
                                    }
                                }
                            }
                            Err(()) => {}
                        }
                    }
                    if !matched && reps.len() < MAX_BUCKET_CHECKS {
                        reps.push((cand, cand_inv));
                    }
                }
            }
            vec![local_out]
        } else {
            std::thread::scope(|s| {
                let handles: Vec<_> = (0..use_threads)
                    .map(|tid| {
                        s.spawn(move || {
                            let mut local_out = Vec::new();
                            let mut cex_sigs: Vec<u64> = vec![0u64; n];
                            let mut cex_mask: u64 = 0;
                            let mut cex_count: usize = 0;
                            for ci in (tid..wave.len()).step_by(use_threads) {
                                let cls = &wave[ci];
                                let mut reps: Vec<(usize, bool)> = Vec::new();
                                for &(cand, cand_inv) in cls {
                                    if subst_ref[cand].is_some() {
                                        let r =
                                            resolve_subst(subst_ref, AigLit((cand as u32) << 1));
                                        let r_entry = (r.node_index(), cand_inv ^ r.is_inverted());
                                        if reps.len() < MAX_BUCKET_CHECKS
                                            && !reps.contains(&r_entry)
                                        {
                                            reps.push(r_entry);
                                        }
                                        continue;
                                    }
                                    let mut matched = false;
                                    let mut checks = 0usize;
                                    for &(rep, rep_inv) in &reps {
                                        let expected_inv = rep_inv ^ cand_inv;
                                        if cex_mask != 0 {
                                            let r_cex = cex_sigs[rep];
                                            let c_cex = if expected_inv {
                                                !cex_sigs[cand]
                                            } else {
                                                cex_sigs[cand]
                                            };
                                            if ((r_cex ^ c_cex) & cex_mask) != 0 {
                                                continue;
                                            }
                                        }
                                        if checks >= MAX_BUCKET_CHECKS {
                                            break;
                                        }
                                        checks += 1;
                                        match prove_equiv(
                                            nodes_ref,
                                            subst_ref,
                                            rep,
                                            cand,
                                            expected_inv,
                                        ) {
                                            Ok(None) => {
                                                let rep_lit = resolve_subst(
                                                    subst_ref,
                                                    AigLit((rep as u32) << 1),
                                                );
                                                let target = if expected_inv {
                                                    rep_lit.inv()
                                                } else {
                                                    rep_lit
                                                };
                                                if target.node_index() != cand
                                                    && matches!(nodes_ref[cand], AigNode::And(..))
                                                {
                                                    local_out.push((ci, cand, target));
                                                }
                                                matched = true;
                                                break;
                                            }
                                            Ok(Some(pi_vals)) => {
                                                if cex_count < MAX_CEX_SIMS && !pi_vals.is_empty() {
                                                    let bit = 1u64 << cex_count;
                                                    cex_mask |= bit;
                                                    cex_count += 1;
                                                    for &(p_idx, val) in &pi_vals {
                                                        if val {
                                                            cex_sigs[p_idx] |= bit;
                                                        }
                                                    }
                                                    for idx in 1..n {
                                                        if let AigNode::And(a, b) = nodes_ref[idx] {
                                                            let va = (cex_sigs[a.node_index()]
                                                                & bit)
                                                                ^ if a.is_inverted() {
                                                                    bit
                                                                } else {
                                                                    0
                                                                };
                                                            let vb = (cex_sigs[b.node_index()]
                                                                & bit)
                                                                ^ if b.is_inverted() {
                                                                    bit
                                                                } else {
                                                                    0
                                                                };
                                                            if (va & vb) != 0 {
                                                                cex_sigs[idx] |= bit;
                                                            }
                                                        }
                                                    }
                                                }
                                            }
                                            Err(()) => {}
                                        }
                                    }
                                    if !matched && reps.len() < MAX_BUCKET_CHECKS {
                                        reps.push((cand, cand_inv));
                                    }
                                }
                            }
                            local_out
                        })
                    })
                    .collect();
                handles.into_iter().map(|h| h.join().unwrap()).collect()
            })
        };
        let mut all_proven: Vec<(usize, usize, AigLit)> =
            wave_results.into_iter().flatten().collect();
        all_proven.sort_unstable_by_key(|&(ci, cand, _)| (ci, cand));
        for (_, cand, target) in all_proven {
            if subst[cand].is_none() {
                let resolved = resolve_subst(&subst, target);
                if resolved.node_index() != cand {
                    subst[cand] = Some(resolved);
                }
            }
        }
    }

    // Build quotient DAG and ensure 100% acyclicity via Kahn's topological sort.
    // Any rare cyclic equivalence class is split back into singletons.
    let (rep_of, members, topo_reps) = loop {
        let mut rep_of = vec![AigLit::FALSE; n];
        let mut members: Vec<Vec<(usize, bool)>> = vec![Vec::new(); n];
        for (i, slot) in rep_of.iter_mut().enumerate().take(n) {
            let r = resolve_subst(&subst, AigLit((i as u32) << 1));
            *slot = r;
            members[r.node_index()].push((i, r.is_inverted()));
        }
        let mut is_rep = vec![false; n];
        let mut rep_count = 0usize;
        for r in 0..n {
            if !members[r].is_empty() {
                is_rep[r] = true;
                rep_count += 1;
            }
        }
        // Build unique quotient edges `dep -> r` and in-degrees.
        let mut indeg = vec![0u32; n];
        let mut adj: Vec<Vec<usize>> = vec![Vec::new(); n];
        let mut self_loop_members: Vec<usize> = Vec::new();
        for r in 0..n {
            if !is_rep[r] {
                continue;
            }
            let mut deps: Vec<usize> = Vec::new();
            for &(m, _) in &members[r] {
                if let AigNode::And(a, b) = combined.nodes[m] {
                    let da = rep_of[a.node_index()].node_index();
                    let db = rep_of[b.node_index()].node_index();
                    if da == r || db == r {
                        if m != r {
                            self_loop_members.push(m);
                        }
                        continue;
                    }
                    deps.push(da);
                    deps.push(db);
                }
            }
            deps.sort_unstable();
            deps.dedup();
            indeg[r] = deps.len() as u32;
            for d in deps {
                adj[d].push(r);
            }
        }
        if !self_loop_members.is_empty() {
            for m in self_loop_members {
                subst[m] = None;
            }
            continue;
        }
        let mut queue: std::collections::VecDeque<usize> = std::collections::VecDeque::new();
        for r in 0..n {
            if is_rep[r] && indeg[r] == 0 {
                queue.push_back(r);
            }
        }
        let mut topo_reps = Vec::with_capacity(rep_count);
        let mut visited = vec![false; n];
        while let Some(u) = queue.pop_front() {
            visited[u] = true;
            topo_reps.push(u);
            for &v in &adj[u] {
                indeg[v] -= 1;
                if indeg[v] == 0 {
                    queue.push_back(v);
                }
            }
        }
        if topo_reps.len() == rep_count {
            break (rep_of, members, topo_reps);
        }
        // Break any remaining cycles by detaching non-rep choices from unvisited classes.
        let mut detached = false;
        for r in 0..n {
            if is_rep[r] && !visited[r] {
                for &(m, _) in &members[r] {
                    if m != r {
                        subst[m] = None;
                        detached = true;
                    }
                }
            }
        }
        assert!(detached, "cycle in acyclic snapshot AIG");
    };

    // Rewrite combined POs to point directly to their class representatives.
    for po in &mut combined.pos {
        let r = rep_of[po.node_index()];
        *po = if po.is_inverted() { r.inv() } else { r };
    }

    ChoiceGraph {
        aig: combined,
        rep_of,
        members,
        topo_reps,
        families,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fraig_merges_functionally_equivalent_cones_without_increasing_depth() {
        let mut aig = Aig::default();
        let a = aig.add_pi(0);
        let b = aig.add_pi(1);
        let c = aig.add_pi(2);

        // Two structurally different representations of `(a & b) | (a & c)` vs `a & (b | c)`:
        let b_or_c = aig.add_and(b.inv(), c.inv()).inv();
        let f1 = aig.add_and(a, b_or_c);

        let ab = aig.add_and(a, b);
        let ac = aig.add_and(a, c);
        let f2 = aig.add_and(ab.inv(), ac.inv()).inv();

        // Combine both into POs so both stay live until fraig merges them.
        aig.pos.push(f1);
        aig.pos.push(f2);
        let before = aig.nodes().len();
        aig.fraig();
        assert_eq!(aig.pos[0], aig.pos[1], "equivalent POs should merge");
        assert!(
            aig.nodes().len() < before,
            "redundant cone should be removed"
        );
    }
}
