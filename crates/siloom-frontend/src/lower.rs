//! Lowering elaborated `svlang` word-level RTL netlists to gate-level [`siloom_ir::Netlist`].

use crate::affine::{effective_shift_affine, try_fold_affine_cmp};
use crate::blaster::{Blaster, flatten_next_state_mux_tree};
use crate::{FrontendError, FrontendOptions, collect_bb_input_roots, format_sv_param};
use crate::{bsram, dff_opt, inout};
use rustc_hash::{FxHashMap, FxHashSet};
use siloom_ir::{ConstBit, NetId, Netlist, PortDir, PortRange, Signal, TopPort};
use siloom_synth::generic::{DffReset, GenericDff};
use std::num::NonZeroUsize;
use svlang::BitState;
use svlang::netlist::{Edge, NetOp, Netlist as SvNetlist, ValueId, ValueKind};
use svlang::semantic::elab_ir::{
    ElaboratedDesign, PortDir as SvPortDir, RtlType, SymbolId, SymbolKind,
};

/// Strip identity width-preserving wrappers (`CastFourState`, same-width
/// `ZeroExt`/`SignExt`, full-width `Slice { lo: 0 }`) so resource sharing
/// matches across `$signed(...)` and type-cast boundaries.
fn strip_noop_cast(sv: &SvNetlist, mut v: ValueId) -> ValueId {
    loop {
        let w = sv.values[v.0 as usize].width;
        match &sv.values[v.0 as usize].kind {
            ValueKind::Op {
                op: NetOp::CastFourState { .. },
                args,
            } if args.len() == 1 => v = args[0],
            ValueKind::Op {
                op: NetOp::ZeroExt { .. } | NetOp::SignExt { .. },
                args,
            } if args.len() == 1 && sv.values[args[0].0 as usize].width == w => v = args[0],
            ValueKind::Op {
                op: NetOp::Slice { lo: 0, .. },
                args,
            } if args.len() == 1 && sv.values[args[0].0 as usize].width == w => v = args[0],
            _ => return v,
        }
    }
}

/// Like [`strip_noop_cast`], but verifies that every node along the wrapper
/// chain (including the unwrapped producer) is live and has `use_count == 1`,
/// returning `(producer, all_chain_nodes)` so absorbing the arm cannot leave a
/// live intermediate slice reading an empty `val_bits` vector.
fn strip_noop_cast_single_use(
    sv: &SvNetlist,
    mut v: ValueId,
    live_val: &[bool],
    val_uses: &[u32],
) -> Option<(ValueId, Vec<ValueId>)> {
    let mut chain = Vec::new();
    loop {
        let idx = v.0 as usize;
        if !live_val[idx] || val_uses[idx] != 1 {
            return None;
        }
        chain.push(v);
        let w = sv.values[idx].width;
        match &sv.values[idx].kind {
            ValueKind::Op {
                op: NetOp::CastFourState { .. },
                args,
            } if args.len() == 1 => v = args[0],
            ValueKind::Op {
                op: NetOp::ZeroExt { .. } | NetOp::SignExt { .. },
                args,
            } if args.len() == 1 && sv.values[args[0].0 as usize].width == w => v = args[0],
            ValueKind::Op {
                op: NetOp::Slice { lo: 0, .. },
                args,
            } if args.len() == 1 && sv.values[args[0].0 as usize].width == w => v = args[0],
            _ => return Some((v, chain)),
        }
    }
}

/// Unwrap matching `SignExt` (when `signed`) or `ZeroExt` (when `!signed`) on a
/// pair of comparison operands when both originate from the same narrower width.
fn strip_cmp_ext(sv: &SvNetlist, a: ValueId, b: ValueId, signed: bool) -> (ValueId, ValueId) {
    let a = strip_noop_cast(sv, a);
    let b = strip_noop_cast(sv, b);
    let peel = |v: ValueId| -> Option<ValueId> {
        match &sv.values[v.0 as usize].kind {
            ValueKind::Op {
                op: NetOp::SignExt { .. },
                args,
            } if signed && args.len() == 1 => Some(strip_noop_cast(sv, args[0])),
            ValueKind::Op {
                op: NetOp::ZeroExt { .. },
                args,
            } if !signed && args.len() == 1 => Some(strip_noop_cast(sv, args[0])),
            _ => None,
        }
    };
    if let (Some(na), Some(nb)) = (peel(a), peel(b))
        && sv.values[na.0 as usize].width >= 2
        && sv.values[na.0 as usize].width == sv.values[nb.0 as usize].width
    {
        return (na, nb);
    }
    (a, b)
}

pub(crate) fn lower_sv_netlist_with_elab(
    sv: &SvNetlist,
    elab: Option<&ElaboratedDesign>,
    active_blackboxes: &[String],
    opts: &FrontendOptions,
) -> Result<Netlist, FrontendError> {
    let bb_roots = collect_bb_input_roots(sv, elab, active_blackboxes);
    // Prefer distributed `RAM16SDP4` for shallow (`depth <= 16`) writable
    // memories so 18Kbit BSRAM blocks are reserved for deeper arrays.
    let ram16_plans = if opts.target.infer_ram16 && !sv.memories.is_empty() {
        let empty = FxHashSet::default();
        bsram::analyze_ram16s(sv, &empty, &bb_roots)
    } else {
        Vec::new()
    };
    let mut inferred_mems: FxHashSet<svlang::netlist::MemId> =
        ram16_plans.iter().map(|p| p.mem_id).collect();
    let bsram_plans = if opts.target.infer_block_ram && !sv.memories.is_empty() {
        bsram::analyze_sdp_bsrams(sv)
            .into_iter()
            .filter(|p| !inferred_mems.contains(&p.mem_id))
            .collect()
    } else {
        Vec::new()
    };
    inferred_mems.extend(bsram_plans.iter().map(|p| p.mem_id));
    if let Some(unhandled) = sv.memories.iter().find(|m| !inferred_mems.contains(&m.id)) {
        return Err(FrontendError::Unsupported(format!(
            "unblasted memory array `{}` ({}x{}) is not yet supported in bit-blasting",
            unhandled.name, unhandled.depth, unhandled.width
        )));
    }
    let bsram_states: FxHashSet<svlang::netlist::StateId> = bsram_plans
        .iter()
        .flat_map(|p| p.reads.iter().filter_map(|r| r.state_id))
        .collect();
    let bsram_mem_reads: FxHashSet<ValueId> = bsram_plans
        .iter()
        .flat_map(|p| p.reads.iter().map(|r| r.mem_read_vid))
        .collect();
    let mut b = Blaster::new(
        &sv.top,
        &opts.lib,
        opts.target.alu_carry_chains.map(NonZeroUsize::get),
        opts.target.dsp,
    )?;
    let mut bsram_mem_read_nets: FxHashMap<ValueId, Vec<Signal>> = FxHashMap::default();
    for plan in &bsram_plans {
        for (ri, rp) in plan.reads.iter().enumerate() {
            if rp.state_id.is_none() {
                let w = sv.values[rp.mem_read_vid.0 as usize].width as usize;
                let mut nets = Vec::with_capacity(w);
                for bit in 0..w {
                    let nid = b.nl.add_net(format!(
                        "{}$m{}$bsram_r{ri}_do[{bit}]",
                        plan.mem_name, plan.mem_id.0
                    ));
                    nets.push(Signal::Net(nid));
                }
                bsram_mem_read_nets.insert(rp.mem_read_vid, nets);
            }
        }
    }

    // Pre-allocate output nets for inferred `RAM16SDP4` async read ports so
    // Step 3 (`ValueKind::MemRead`) can wire consumers before Step 4d emits cells.
    let mut ram16_read_bits: FxHashMap<ValueId, Vec<Signal>> = FxHashMap::default();
    for plan in &ram16_plans {
        for (ri, rp) in plan.reads.iter().enumerate() {
            let mut bits = Vec::with_capacity(plan.width as usize);
            for bit in 0..plan.width {
                let n = b.nl.add_net(format!(
                    "{}$m{}$ram16_r{ri}_do[{bit}]",
                    plan.mem_name, plan.mem_id.0
                ));
                bits.push(Signal::Net(n));
            }
            ram16_read_bits.insert(rp.mem_read_vid, bits);
        }
    }

    // 0. Identify synthetic top-level `inout` triples (`P__siloom_{in,out,oe}`)
    //    rewritten by `inout::rewrite_inout_source`.
    let out_by_name: FxHashMap<&str, usize> = sv
        .outputs
        .iter()
        .enumerate()
        .map(|(i, o)| (o.name.as_str(), i))
        .collect();
    let mut inout_bases: FxHashSet<String> = FxHashSet::default();
    for inp in &sv.inputs {
        if let Some(base) = inp.name.strip_suffix(inout::IN_SUFFIX) {
            let out_name = format!("{base}{}", inout::OUT_SUFFIX);
            let oe_name = format!("{base}{}", inout::OE_SUFFIX);
            if let (Some(&oi), Some(&ei)) = (
                out_by_name.get(out_name.as_str()),
                out_by_name.get(oe_name.as_str()),
            ) && sv.outputs[oi].width == inp.width
                && sv.outputs[ei].width == inp.width
            {
                inout_bases.insert(base.to_owned());
            }
        }
    }

    // 0b. Pre-allocate nets for black-box instance output ports so `ValueKind::Undriven`
    //     for those outputs resolves to the cell's output nets instead of erroring.
    let sym_to_val: FxHashMap<SymbolId, ValueId> = sv.symbol_values.iter().copied().collect();
    let bb_set: FxHashSet<&str> = active_blackboxes.iter().map(String::as_str).collect();
    let mut bb_insts: Vec<&svlang::semantic::elab_ir::Instance> = Vec::new();
    let mut bb_output_bits: FxHashMap<ValueId, Vec<Signal>> = FxHashMap::default();
    if let Some(design) = elab {
        // Map ValueIds aliased by top-level internal wires to their short top-level
        // names (e.g. `clk`, `aux_clk`) so SDC `get_nets {clk}` matches PLLA/rPLL outputs.
        // Skip names that collide with top-level I/O pad ports when `io_buffers` are enabled
        // so fabric clock nets and pad nets never share the same name.
        let top_port_names: FxHashSet<&str> = if opts.io_buffers.is_some() {
            sv.inputs
                .iter()
                .map(|i| i.name.as_str())
                .chain(sv.outputs.iter().map(|o| o.name.as_str()))
                .collect()
        } else {
            FxHashSet::default()
        };
        let mut top_val_name: FxHashMap<ValueId, (&str, SymbolId)> = FxHashMap::default();
        if let Some(top_inst) = design.instances.iter().find(|i| i.path == sv.top) {
            for &sym_id in &top_inst.symbols {
                if let Some(&vid) = sym_to_val.get(&sym_id) {
                    let sym = design.symbol(sym_id);
                    let name = sym.name.as_str();
                    if name.is_empty() || top_port_names.contains(name) {
                        continue;
                    }
                    top_val_name
                        .entry(vid)
                        .and_modify(|cur| {
                            if (name.len(), name) < (cur.0.len(), cur.0) {
                                *cur = (name, sym_id);
                            }
                        })
                        .or_insert((name, sym_id));
                }
            }
        }
        for inst in crate::black_box_instances(design, &bb_set) {
            bb_insts.push(inst);
            for &sym_id in &inst.ports {
                let sym = design.symbol(sym_id);
                if matches!(
                    sym.kind,
                    SymbolKind::Port {
                        dir: SvPortDir::Output,
                        ..
                    }
                ) && let Some(&vid) = sym_to_val.get(&sym_id)
                {
                    let w = sv.values[vid.0 as usize].width as usize;
                    let (base_name, range) = match top_val_name.get(&vid) {
                        Some(&(name, top_sym)) => {
                            (name.to_owned(), symbol_range(design, Some(top_sym))?)
                        }
                        None => (
                            format!("{}.{}", inst.path, sym.name),
                            symbol_range(design, Some(sym_id))?,
                        ),
                    };
                    let mut nets = Vec::with_capacity(w);
                    for i in 0..w {
                        let nid = b.nl.add_net(range.bit_name(&base_name, w, i));
                        if opts.clock_output_ports.iter().any(|(kind, prefix)| {
                            kind == &inst.definition && sym.name.starts_with(prefix.as_str())
                        }) {
                            b.nl.nets[nid].is_clock = true;
                        }
                        nets.push(Signal::Net(nid));
                    }
                    bb_output_bits.insert(vid, nets);
                }
            }
        }
    }

    // 0c. Extract Gowin DFF sync-reset / clock-enable controls and compute backward
    //     liveness so peeled muxes and dead registers are never bit-blasted.
    let dff_ctrls: Vec<Option<dff_opt::ExtractedDffCtrl>> = sv
        .states
        .iter()
        .enumerate()
        .map(|(si, _)| {
            let sid = svlang::netlist::StateId(si as u32);
            (opts.target.extended_dffs && !bsram_states.contains(&sid))
                .then(|| dff_opt::extract_dff_ctrl(sv, sid))
        })
        .collect();
    let (live_val, live_state) = dff_opt::compute_liveness(
        sv,
        elab,
        &bb_insts,
        &sym_to_val,
        &bsram_plans,
        &ram16_plans,
        &bsram_states,
        &dff_ctrls,
        opts.target.extended_dffs,
    );

    // 1. Pre-allocate top-level input port nets (and optional IBUF cells).
    let mut input_bits: Vec<Vec<Signal>> = Vec::with_capacity(sv.inputs.len());
    let mut inout_in_nets: FxHashMap<String, Vec<NetId>> = FxHashMap::default();
    for inp in &sv.inputs {
        let w = inp.width as usize;
        let range = top_port_range(elab, &sv.top, &inp.name)?;
        if let Some(base) = inp.name.strip_suffix(inout::IN_SUFFIX)
            && inout_bases.contains(base)
        {
            let mut fab_nets = Vec::with_capacity(w);
            let mut fab_sigs = Vec::with_capacity(w);
            for i in 0..w {
                let pname = format!("{}$iobuf_o", range.bit_name(base, w, i));
                let n = b.nl.add_net(pname);
                fab_nets.push(n);
                fab_sigs.push(Signal::Net(n));
            }
            inout_in_nets.insert(base.to_owned(), fab_nets);
            input_bits.push(fab_sigs);
            continue;
        }
        let mut pad_bits = Vec::with_capacity(w);
        let mut fab_bits = Vec::with_capacity(w);
        for i in 0..w {
            let pname = range.bit_name(&inp.name, w, i);
            let pad_net = b.nl.add_net(pname.clone());
            pad_bits.push(Signal::Net(pad_net));
            if let Some((ref ibuf_kind, _)) = opts.io_buffers {
                let fab_net = b.nl.add_net(format!("{pname}$ibuf"));
                let cid = b.nl.add_cell(format!("{pname}$ibuf_cell"), ibuf_kind);
                b.connect(cid, "I", PortDir::Input, Signal::Net(pad_net))?;
                b.connect(cid, "O", PortDir::Output, Signal::Net(fab_net))?;
                fab_bits.push(Signal::Net(fab_net));
            } else {
                fab_bits.push(Signal::Net(pad_net));
            }
        }
        b.nl.top_ports.push(TopPort {
            range,
            name: inp.name.clone(),
            dir: PortDir::Input,
            bits: pad_bits,
        });
        input_bits.push(fab_bits);
    }

    // 2. Pre-allocate Q nets for all live flip-flop states (validating sequential constraints).
    let mut state_q: Vec<Vec<Signal>> = Vec::with_capacity(sv.states.len());
    for (si, st) in sv.states.iter().enumerate() {
        if !live_state[si] {
            state_q.push(Vec::new());
            continue;
        }
        if st.latch_enable.is_some() {
            return Err(FrontendError::Unsupported(format!(
                "level-sensitive latch `{}` is not supported",
                st.name
            )));
        }
        if st.async_reset.is_some() && !opts.target.extended_dffs {
            return Err(FrontendError::Unsupported(format!(
                "asynchronous reset on `{}` is not yet supported in generic lowering",
                st.name
            )));
        }
        let Some(clk) = st.clock else {
            return Err(FrontendError::Unsupported(format!(
                "state `{}` has no clock",
                st.name
            )));
        };
        if clk.edge != Edge::Posedge && !opts.target.extended_dffs {
            return Err(FrontendError::Unsupported(format!(
                "negedge clock on `{}` is not yet supported in generic lowering",
                st.name
            )));
        }
        let w = st.width as usize;
        // A whole register (`top.q`, not a slice `top.q[3:0]`) names its bits by its range.
        let range = match elab {
            Some(d) => symbol_range(d, d.symbol_by_path(&st.name))?,
            None => PortRange::default(),
        };
        let mut qs = Vec::with_capacity(w);
        for i in 0..w {
            qs.push(Signal::Net(b.nl.add_net(range.bit_name(&st.name, w, i))));
        }
        state_q.push(qs);
    }

    // 2b. Identify single-use linear `NetOp::Mux` chains (`Mux(c, t, Mux(...))`)
    //     so their root lowers as a decoded binary mux tree or balanced O(log N)
    //     priority-mux tree instead of an O(N)-deep linear chain.
    let mut val_uses = vec![0u32; sv.values.len()];
    let mut mark_root = |vid: ValueId| {
        if let Some(slot) = val_uses.get_mut(vid.0 as usize) {
            *slot = slot.saturating_add(2);
        }
    };
    for out in &sv.outputs {
        mark_root(out.value);
    }
    for (si, st) in sv.states.iter().enumerate() {
        if !live_state[si] || bsram_states.contains(&svlang::netlist::StateId(si as u32)) {
            continue;
        }
        if let Some(clk) = &st.clock {
            let (clk_vid, _) = dff_opt::unwrap_clock_spec(sv, *clk, opts.target.extended_dffs);
            mark_root(clk_vid);
        }
        if let Some(arst) = &st.async_reset {
            mark_root(arst.signal);
            mark_root(arst.value);
        }
        if let Some(ctrl) = &dff_ctrls[si] {
            mark_root(ctrl.data);
            for &(ce, _) in &ctrl.ce_terms {
                mark_root(ce);
            }
            if let Some((sr, _, _)) = ctrl.sync_rst {
                mark_root(sr);
            }
        } else {
            mark_root(st.next);
        }
    }
    for plan in &bsram_plans {
        if let Some(wp) = plan.write {
            mark_root(wp.wr_clk);
            mark_root(wp.wr_en);
            mark_root(wp.wr_addr);
            mark_root(wp.wr_data);
        }
        for rp in &plan.reads {
            mark_root(rp.rd_clk);
            mark_root(rp.rd_addr);
            if let Some((en_vid, _)) = rp.rd_en {
                mark_root(en_vid);
            }
        }
    }
    for plan in &ram16_plans {
        mark_root(plan.write.wr_clk);
        mark_root(plan.write.wr_en);
        mark_root(plan.write.wr_addr);
        mark_root(plan.write.wr_data);
        for rp in &plan.reads {
            mark_root(rp.rd_addr);
        }
    }
    if let Some(design) = elab {
        for inst in &bb_insts {
            for &sym_id in &inst.ports {
                let sym = design.symbol(sym_id);
                if matches!(
                    sym.kind,
                    SymbolKind::Port {
                        dir: SvPortDir::Input,
                        ..
                    }
                ) && let Some(&vid) = sym_to_val.get(&sym_id)
                {
                    mark_root(vid);
                }
            }
        }
    }
    for (vi, v) in sv.values.iter().enumerate() {
        if !live_val[vi] {
            continue;
        }
        if let ValueKind::Op { op, args } = &v.kind {
            if args.len() == 2 && try_fold_affine_cmp(sv, op, args[0], args[1]).is_some() {
                continue;
            }
            if let Some((idx_vid, _, _)) = effective_shift_affine(sv, op, args) {
                for a in [args[0], idx_vid] {
                    if let Some(slot) = val_uses.get_mut(a.0 as usize) {
                        *slot = slot.saturating_add(1);
                    }
                }
            } else {
                for &a in args {
                    if let Some(slot) = val_uses.get_mut(a.0 as usize) {
                        *slot = slot.saturating_add(1);
                    }
                }
            }
        }
    }
    let is_bsram_oob_mux = |vid: ValueId| -> bool {
        matches!(
            &sv.values[vid.0 as usize].kind,
            ValueKind::Op { op: NetOp::Mux, args }
                if args.len() == 3
                    && bsram_mem_read_nets.contains_key(&args[1])
                    && matches!(
                        &sv.values[args[2].0 as usize].kind,
                        ValueKind::Const(cv) if (0..cv.w).all(|i| cv.bit_state(i) == BitState::X)
                    )
        )
    };
    let mut absorbed_mux = vec![false; sv.values.len()];
    for (vi, v) in sv.values.iter().enumerate() {
        if !live_val[vi] {
            continue;
        }
        if let ValueKind::Op {
            op: NetOp::Mux,
            args,
        } = &v.kind
            && args.len() == 3
        {
            let f_idx = args[2].0 as usize;
            if live_val[f_idx]
                && val_uses[f_idx] == 1
                && !is_bsram_oob_mux(args[2])
                && matches!(sv.values[f_idx].kind, ValueKind::Op { op: NetOp::Mux, .. })
            {
                absorbed_mux[f_idx] = true;
            }
        }
    }

    // 2c. Detect single-use `Mux(sel, Add(a, b), Sub(a, b))` (or reversed) on Gowin
    //     so both arms merge into a single `ALU_MODE = "2"` (`ADDSUB`) chain.
    let mut absorbed_addsub = vec![false; sv.values.len()];
    let mut addsub_mux: FxHashMap<usize, (ValueId, ValueId, ValueId, bool)> = FxHashMap::default();
    for (vi, v) in sv.values.iter().enumerate() {
        if !live_val[vi] || absorbed_mux[vi] {
            continue;
        }
        let w = v.width as usize;
        if !b.supports_addsub(w) {
            continue;
        }
        let ValueKind::Op {
            op: NetOp::Mux,
            args,
        } = &v.kind
        else {
            continue;
        };
        if args.len() != 3 {
            continue;
        }
        let t_idx = args[1].0 as usize;
        let f_idx = args[2].0 as usize;
        if !live_val[t_idx] || !live_val[f_idx] || val_uses[t_idx] != 1 || val_uses[f_idx] != 1 {
            continue;
        }
        let match_pair = match (&sv.values[t_idx].kind, &sv.values[f_idx].kind) {
            (
                ValueKind::Op {
                    op: NetOp::Add,
                    args: ta,
                },
                ValueKind::Op {
                    op: NetOp::Sub,
                    args: fa,
                },
            ) if ta.len() == 2
                && fa.len() == 2
                && ((ta[0] == fa[0] && ta[1] == fa[1]) || (ta[0] == fa[1] && ta[1] == fa[0])) =>
            {
                Some((fa[0], fa[1], true))
            }
            (
                ValueKind::Op {
                    op: NetOp::Sub,
                    args: ta,
                },
                ValueKind::Op {
                    op: NetOp::Add,
                    args: fa,
                },
            ) if ta.len() == 2
                && fa.len() == 2
                && ((ta[0] == fa[0] && ta[1] == fa[1]) || (ta[0] == fa[1] && ta[1] == fa[0])) =>
            {
                Some((ta[0], ta[1], false))
            }
            _ => None,
        };
        if let Some((a_vid, b_vid, t_is_add)) = match_pair {
            absorbed_addsub[t_idx] = true;
            absorbed_addsub[f_idx] = true;
            addsub_mux.insert(vi, (args[0], a_vid, b_vid, t_is_add));
        }
    }

    // 2d. Detect single-use common-operand `Mux(sel, Add(a, b), Add(a, c))` and
    //     `Mux(sel, Sub(a, b), Sub(a, c))` (and `Sub(a, c)`/`Sub(b, c)`) so both
    //     arms share a single carry chain (`a + mux(sel, b, c)`).
    enum SharedArithPlan {
        /// `Add(common, Mux(sel, b_t, b_f))`
        Add {
            sel: ValueId,
            common: ValueId,
            b_t: ValueId,
            b_f: ValueId,
        },
        /// `Sub(common, Mux(sel, b_t, b_f))`
        SubRhs {
            sel: ValueId,
            common: ValueId,
            b_t: ValueId,
            b_f: ValueId,
        },
        /// `Sub(Mux(sel, a_t, a_f), common)`
        SubLhs {
            sel: ValueId,
            a_t: ValueId,
            a_f: ValueId,
            common: ValueId,
        },
        /// `Mux(sel, AShr(data, sh), LShr(data, sh))` (or reversed): single right
        /// barrel shifter with `fill = (sel_is_arith ? sel : !sel) & data[MSB]`.
        RightShift {
            sel: ValueId,
            sel_is_arith: bool,
            data: ValueId,
            sh: ValueId,
        },
    }
    let mut absorbed_shared_arith = vec![false; sv.values.len()];
    let mut shared_arith_mux: FxHashMap<usize, SharedArithPlan> = FxHashMap::default();
    for (vi, v) in sv.values.iter().enumerate() {
        if !live_val[vi] || addsub_mux.contains_key(&vi) {
            continue;
        }
        let w = v.width as usize;
        let allow_arith = opts
            .target
            .alu_carry_chains
            .is_some_and(|min| w >= min.get());
        let ValueKind::Op {
            op: NetOp::Mux,
            args,
        } = &v.kind
        else {
            continue;
        };
        if args.len() != 3 {
            continue;
        }
        let t_raw = args[1];
        let f_raw = args[2];
        let Some((t_vid, t_chain)) = strip_noop_cast_single_use(sv, t_raw, &live_val, &val_uses)
        else {
            continue;
        };
        let Some((f_vid, f_chain)) = strip_noop_cast_single_use(sv, f_raw, &live_val, &val_uses)
        else {
            continue;
        };
        let t_idx = t_vid.0 as usize;
        let f_idx = f_vid.0 as usize;
        if absorbed_addsub[t_idx] || absorbed_addsub[f_idx] {
            continue;
        }
        let plan = match (&sv.values[t_idx].kind, &sv.values[f_idx].kind) {
            (
                ValueKind::Op {
                    op: NetOp::Add,
                    args: ta,
                },
                ValueKind::Op {
                    op: NetOp::Add,
                    args: fa,
                },
            ) if allow_arith && ta.len() == 2 && fa.len() == 2 => {
                let (t0, t1) = (strip_noop_cast(sv, ta[0]), strip_noop_cast(sv, ta[1]));
                let (f0, f1) = (strip_noop_cast(sv, fa[0]), strip_noop_cast(sv, fa[1]));
                if t0 == f0 {
                    Some(SharedArithPlan::Add {
                        sel: args[0],
                        common: t0,
                        b_t: t1,
                        b_f: f1,
                    })
                } else if t0 == f1 {
                    Some(SharedArithPlan::Add {
                        sel: args[0],
                        common: t0,
                        b_t: t1,
                        b_f: f0,
                    })
                } else if t1 == f0 {
                    Some(SharedArithPlan::Add {
                        sel: args[0],
                        common: t1,
                        b_t: t0,
                        b_f: f1,
                    })
                } else if t1 == f1 {
                    Some(SharedArithPlan::Add {
                        sel: args[0],
                        common: t1,
                        b_t: t0,
                        b_f: f0,
                    })
                } else {
                    None
                }
            }
            (
                ValueKind::Op {
                    op: NetOp::Sub,
                    args: ta,
                },
                ValueKind::Op {
                    op: NetOp::Sub,
                    args: fa,
                },
            ) if allow_arith && ta.len() == 2 && fa.len() == 2 => {
                let (t0, t1) = (strip_noop_cast(sv, ta[0]), strip_noop_cast(sv, ta[1]));
                let (f0, f1) = (strip_noop_cast(sv, fa[0]), strip_noop_cast(sv, fa[1]));
                if t0 == f0 {
                    Some(SharedArithPlan::SubRhs {
                        sel: args[0],
                        common: t0,
                        b_t: t1,
                        b_f: f1,
                    })
                } else if t1 == f1 {
                    Some(SharedArithPlan::SubLhs {
                        sel: args[0],
                        a_t: t0,
                        a_f: f0,
                        common: t1,
                    })
                } else {
                    None
                }
            }
            (
                ValueKind::Op {
                    op: NetOp::AShr,
                    args: ta,
                },
                ValueKind::Op {
                    op: NetOp::LShr,
                    args: fa,
                },
            ) if w >= 4
                && ta.len() == 2
                && fa.len() == 2
                && effective_shift_affine(sv, &NetOp::AShr, ta).is_none()
                && effective_shift_affine(sv, &NetOp::LShr, fa).is_none()
                && strip_noop_cast(sv, ta[0]) == strip_noop_cast(sv, fa[0])
                && strip_noop_cast(sv, ta[1]) == strip_noop_cast(sv, fa[1])
                && live_val[strip_noop_cast(sv, ta[0]).0 as usize]
                && live_val[strip_noop_cast(sv, ta[1]).0 as usize]
                && !absorbed_mux[strip_noop_cast(sv, ta[1]).0 as usize]
                && !absorbed_addsub[strip_noop_cast(sv, ta[1]).0 as usize]
                && !absorbed_shared_arith[strip_noop_cast(sv, ta[1]).0 as usize]
                && sv.values[strip_noop_cast(sv, ta[0]).0 as usize].width == v.width =>
            {
                Some(SharedArithPlan::RightShift {
                    sel: args[0],
                    sel_is_arith: true,
                    data: strip_noop_cast(sv, ta[0]),
                    sh: strip_noop_cast(sv, ta[1]),
                })
            }
            (
                ValueKind::Op {
                    op: NetOp::LShr,
                    args: ta,
                },
                ValueKind::Op {
                    op: NetOp::AShr,
                    args: fa,
                },
            ) if w >= 4
                && ta.len() == 2
                && fa.len() == 2
                && effective_shift_affine(sv, &NetOp::LShr, ta).is_none()
                && effective_shift_affine(sv, &NetOp::AShr, fa).is_none()
                && strip_noop_cast(sv, ta[0]) == strip_noop_cast(sv, fa[0])
                && strip_noop_cast(sv, ta[1]) == strip_noop_cast(sv, fa[1])
                && live_val[strip_noop_cast(sv, ta[0]).0 as usize]
                && live_val[strip_noop_cast(sv, ta[1]).0 as usize]
                && !absorbed_mux[strip_noop_cast(sv, ta[1]).0 as usize]
                && !absorbed_addsub[strip_noop_cast(sv, ta[1]).0 as usize]
                && !absorbed_shared_arith[strip_noop_cast(sv, ta[1]).0 as usize]
                && sv.values[strip_noop_cast(sv, ta[0]).0 as usize].width == v.width =>
            {
                Some(SharedArithPlan::RightShift {
                    sel: args[0],
                    sel_is_arith: false,
                    data: strip_noop_cast(sv, ta[0]),
                    sh: strip_noop_cast(sv, ta[1]),
                })
            }
            _ => None,
        };
        if let Some(plan) = plan {
            absorbed_mux[vi] = false;
            for cid in t_chain.into_iter().chain(f_chain) {
                absorbed_shared_arith[cid.0 as usize] = true;
            }
            shared_arith_mux.insert(vi, plan);
        }
    }

    // 2e. Share a single bidirectional barrel shifter across `Shl(data, sh)` and
    //     `LShr`/`AShr`/`RightShift(data, sh)` arms inside a single-use mux chain
    //     (e.g. RISC-V ALU `case (funct3)`): reverse `data` on left-shift, run one
    //     right barrel shifter, and wire-reverse the output for the `Shl` arm.
    struct BidirShiftPlan {
        shl_raw: ValueId,
        shr_raw: ValueId,
        sel_cond: ValueId,
        sel_is_left: bool,
        arith_sel: Option<(ValueId, bool)>,
        always_arith: bool,
        data: ValueId,
        sh: ValueId,
    }
    let mut mux_chain_bidir_shift: FxHashMap<usize, BidirShiftPlan> = FxHashMap::default();
    for (vi, v) in sv.values.iter().enumerate() {
        if !live_val[vi]
            || absorbed_mux[vi]
            || absorbed_addsub[vi]
            || absorbed_shared_arith[vi]
            || addsub_mux.contains_key(&vi)
            || shared_arith_mux.contains_key(&vi)
        {
            continue;
        }
        let w = v.width as usize;
        if w < 8 {
            continue;
        }
        let ValueKind::Op {
            op: NetOp::Mux,
            args,
        } = &v.kind
        else {
            continue;
        };
        if args.len() != 3 || !absorbed_mux[args[2].0 as usize] {
            continue;
        }
        // Walk the absorbed false-spine to collect `(Option<cond>, arm_raw)`.
        let mut chain_arms: Vec<(Option<ValueId>, ValueId)> = Vec::new();
        let mut cur = ValueId(vi as u32);
        while let ValueKind::Op {
            op: NetOp::Mux,
            args: margs,
        } = &sv.values[cur.0 as usize].kind
        {
            if margs.len() != 3 {
                break;
            }
            chain_arms.push((Some(margs[0]), margs[1]));
            if absorbed_mux[margs[2].0 as usize] {
                cur = margs[2];
            } else {
                chain_arms.push((None, margs[2]));
                break;
            }
        }
        // Find a single-use dynamic `Shl(data, sh)` arm.
        struct ShlMatch {
            ai: usize,
            raw: ValueId,
            chain: Vec<ValueId>,
            data: ValueId,
            sh: ValueId,
        }
        let mut shl_match: Option<ShlMatch> = None;
        for (ai, &(_, arm_raw)) in chain_arms.iter().enumerate() {
            let Some((arm_vid, arm_chain)) =
                strip_noop_cast_single_use(sv, arm_raw, &live_val, &val_uses)
            else {
                continue;
            };
            let aidx = arm_vid.0 as usize;
            if arm_chain
                .iter()
                .any(|c| absorbed_shared_arith[c.0 as usize] || absorbed_addsub[c.0 as usize])
            {
                continue;
            }
            if let ValueKind::Op {
                op: NetOp::Shl,
                args: sa,
            } = &sv.values[aidx].kind
                && sa.len() == 2
                && !matches!(sv.values[sa[1].0 as usize].kind, ValueKind::Const(_))
                && effective_shift_affine(sv, &NetOp::Shl, sa).is_none()
            {
                let d = strip_noop_cast(sv, sa[0]);
                let s = strip_noop_cast(sv, sa[1]);
                let sidx = s.0 as usize;
                if live_val[d.0 as usize]
                    && live_val[sidx]
                    && !absorbed_mux[sidx]
                    && !absorbed_addsub[sidx]
                    && !absorbed_shared_arith[sidx]
                    && sv.values[d.0 as usize].width == v.width
                {
                    shl_match = Some(ShlMatch {
                        ai,
                        raw: arm_raw,
                        chain: arm_chain,
                        data: d,
                        sh: s,
                    });
                    break;
                }
            }
        }
        let Some(ShlMatch {
            ai: shl_ai,
            raw: shl_raw,
            chain: shl_chain,
            data,
            sh,
        }) = shl_match
        else {
            continue;
        };
        // Find a matching single-use right shift (`RightShift`, `LShr`, or `AShr`)
        // on the same `(data, sh)`.
        struct ShrMatch {
            ai: usize,
            raw: ValueId,
            vid: ValueId,
            chain: Vec<ValueId>,
            arith_sel: Option<(ValueId, bool)>,
            always_arith: bool,
        }
        let mut shr_match: Option<ShrMatch> = None;
        for (ai, &(_, arm_raw)) in chain_arms.iter().enumerate() {
            if ai == shl_ai {
                continue;
            }
            let Some((arm_vid, arm_chain)) =
                strip_noop_cast_single_use(sv, arm_raw, &live_val, &val_uses)
            else {
                continue;
            };
            let aidx = arm_vid.0 as usize;
            if arm_chain
                .iter()
                .any(|c| absorbed_shared_arith[c.0 as usize] || absorbed_addsub[c.0 as usize])
            {
                continue;
            }
            if let Some(SharedArithPlan::RightShift {
                sel,
                sel_is_arith,
                data: rd,
                sh: rs,
            }) = shared_arith_mux.get(&aidx)
                && *rd == data
                && *rs == sh
            {
                shr_match = Some(ShrMatch {
                    ai,
                    raw: arm_raw,
                    vid: arm_vid,
                    chain: arm_chain,
                    arith_sel: Some((*sel, *sel_is_arith)),
                    always_arith: false,
                });
                break;
            }
            if let ValueKind::Op {
                op: op @ (NetOp::LShr | NetOp::AShr),
                args: ra,
            } = &sv.values[aidx].kind
                && ra.len() == 2
                && effective_shift_affine(sv, op, ra).is_none()
                && strip_noop_cast(sv, ra[0]) == data
                && strip_noop_cast(sv, ra[1]) == sh
            {
                shr_match = Some(ShrMatch {
                    ai,
                    raw: arm_raw,
                    vid: arm_vid,
                    chain: arm_chain,
                    arith_sel: None,
                    always_arith: matches!(op, NetOp::AShr),
                });
                break;
            }
        }
        let Some(ShrMatch {
            ai: shr_ai,
            raw: shr_raw,
            vid: shr_vid,
            chain: shr_chain,
            arith_sel,
            always_arith,
        }) = shr_match
        else {
            continue;
        };
        let (sel_cond, sel_is_left) = if shl_ai < shr_ai {
            let Some(c) = chain_arms[shl_ai].0 else {
                continue;
            };
            (c, true)
        } else {
            let Some(c) = chain_arms[shr_ai].0 else {
                continue;
            };
            (c, false)
        };
        for cid in shl_chain.into_iter().chain(shr_chain) {
            absorbed_shared_arith[cid.0 as usize] = true;
        }
        shared_arith_mux.remove(&(shr_vid.0 as usize));
        mux_chain_bidir_shift.insert(
            vi,
            BidirShiftPlan {
                shl_raw,
                shr_raw,
                sel_cond,
                sel_is_left,
                arith_sel,
                always_arith,
                data,
                sh,
            },
        );
    }

    // 3. Lower every live value node in topological order.
    let mut val_bits: Vec<Vec<Signal>> = Vec::with_capacity(sv.values.len());
    // Cache `(a, b) -> (is_signed, out_sig)` so matching `ULt(a, b)` and `SLt(a, b)`
    // share a single carry chain (`SLt = (a_msb ^ b_msb) ? a_msb : ULt`).
    let mut cmp_lt_cache: FxHashMap<(ValueId, ValueId), (bool, Signal)> = FxHashMap::default();
    for (vi, v) in sv.values.iter().enumerate() {
        if !live_val[vi] || absorbed_mux[vi] || absorbed_addsub[vi] || absorbed_shared_arith[vi] {
            val_bits.push(Vec::new());
            continue;
        }
        let vid = ValueId(vi as u32);
        let bits = if let Some(&(sel_vid, a_vid, b_vid, t_is_add)) = addsub_mux.get(&vi) {
            let sel = val_bits[sel_vid.0 as usize][0];
            let is_add = if t_is_add { sel } else { b.not1(sel)? };
            b.alu_addsub_chain(
                &val_bits[a_vid.0 as usize],
                &val_bits[b_vid.0 as usize],
                is_add,
            )?
        } else if let Some(plan) = shared_arith_mux.get(&vi) {
            match *plan {
                SharedArithPlan::Add {
                    sel,
                    common,
                    b_t,
                    b_f,
                } => {
                    let s = val_bits[sel.0 as usize][0];
                    let rhs =
                        b.mux2_vec(s, &val_bits[b_t.0 as usize], &val_bits[b_f.0 as usize])?;
                    b.ripple_add(
                        &val_bits[common.0 as usize],
                        &rhs,
                        Signal::Const(ConstBit::Zero),
                    )?
                    .0
                }
                SharedArithPlan::SubRhs {
                    sel,
                    common,
                    b_t,
                    b_f,
                } => {
                    let s = val_bits[sel.0 as usize][0];
                    let rhs =
                        b.mux2_vec(s, &val_bits[b_t.0 as usize], &val_bits[b_f.0 as usize])?;
                    b.ripple_sub(&val_bits[common.0 as usize], &rhs)?.0
                }
                SharedArithPlan::SubLhs {
                    sel,
                    a_t,
                    a_f,
                    common,
                } => {
                    let s = val_bits[sel.0 as usize][0];
                    let lhs =
                        b.mux2_vec(s, &val_bits[a_t.0 as usize], &val_bits[a_f.0 as usize])?;
                    b.ripple_sub(&lhs, &val_bits[common.0 as usize])?.0
                }
                SharedArithPlan::RightShift {
                    sel,
                    sel_is_arith,
                    data,
                    sh,
                } => {
                    let s = val_bits[sel.0 as usize][0];
                    let arith_en = if sel_is_arith { s } else { b.not1(s)? };
                    let data_bits = &val_bits[data.0 as usize];
                    let msb = data_bits
                        .last()
                        .copied()
                        .unwrap_or(Signal::Const(ConstBit::Zero));
                    let fill = b.and2(arith_en, msb)?;
                    b.lower_right_shift_with_fill(data_bits, &val_bits[sh.0 as usize], fill)?
                }
            }
        } else {
            match &v.kind {
                ValueKind::Input(idx) => input_bits[*idx].clone(),
                ValueKind::Const(cval) => (0..v.width)
                    .map(|i| match cval.bit_state(i) {
                        BitState::One => Signal::Const(ConstBit::One),
                        // 2-state FPGA synthesis lowers X/Z don't-care constants to 0.
                        BitState::Zero | BitState::X | BitState::Z => Signal::Const(ConstBit::Zero),
                    })
                    .collect(),
                ValueKind::StateOut(sid) => state_q[sid.0 as usize].clone(),
                ValueKind::Op {
                    op: NetOp::Mux,
                    args,
                } if args.len() == 3 && absorbed_mux[args[2].0 as usize] => {
                    if let Some(plan) = mux_chain_bidir_shift.get(&vi) {
                        let cond = val_bits[plan.sel_cond.0 as usize][0];
                        let is_left = if plan.sel_is_left {
                            cond
                        } else {
                            b.not1(cond)?
                        };
                        let data_bits = &val_bits[plan.data.0 as usize];
                        let rev_data: Vec<Signal> = data_bits.iter().rev().copied().collect();
                        let in_bits = b.mux2_vec(is_left, &rev_data, data_bits)?;
                        let arith_en = match plan.arith_sel {
                            Some((sel_v, pos)) => {
                                let s = val_bits[sel_v.0 as usize][0];
                                if pos { s } else { b.not1(s)? }
                            }
                            None if plan.always_arith => Signal::Const(ConstBit::One),
                            None => Signal::Const(ConstBit::Zero),
                        };
                        let is_right = b.not1(is_left)?;
                        let right_arith = b.and2(is_right, arith_en)?;
                        let msb = data_bits
                            .last()
                            .copied()
                            .unwrap_or(Signal::Const(ConstBit::Zero));
                        let fill = b.and2(right_arith, msb)?;
                        let shifted = b.lower_right_shift_with_fill(
                            &in_bits,
                            &val_bits[plan.sh.0 as usize],
                            fill,
                        )?;
                        let shl_out: Vec<Signal> = shifted.iter().rev().copied().collect();
                        val_bits[plan.shl_raw.0 as usize] = shl_out;
                        val_bits[plan.shr_raw.0 as usize] = shifted;
                    }
                    b.lower_mux_chain(sv, vid, &absorbed_mux, &val_bits)?
                }
                ValueKind::Op { op, args } => {
                    if *op == NetOp::Mux
                        && args.len() == 3
                        && bsram_mem_read_nets.contains_key(&args[1])
                        && matches!(
                            &sv.values[args[2].0 as usize].kind,
                            ValueKind::Const(cv) if (0..cv.w).all(|i| cv.bit_state(i) == BitState::X)
                        )
                    {
                        val_bits[args[1].0 as usize].clone()
                    } else if args.len() == 2
                        && let Some(const_res) = try_fold_affine_cmp(sv, op, args[0], args[1])
                    {
                        vec![Signal::Const(if const_res {
                            ConstBit::One
                        } else {
                            ConstBit::Zero
                        })]
                    } else if let Some((idx_vid, stride, offset)) =
                        effective_shift_affine(sv, op, args)
                    {
                        b.lower_affine_shift(
                            op,
                            &val_bits[args[0].0 as usize],
                            idx_vid,
                            &val_bits[idx_vid.0 as usize],
                            stride,
                            offset,
                            v.width as usize,
                        )?
                    } else if matches!(op, NetOp::ULt | NetOp::SLt | NetOp::ULe | NetOp::SLe)
                        && args.len() == 2
                        && sv.values[args[0].0 as usize].width >= 2
                        && sv.values[args[0].0 as usize].width
                            == sv.values[args[1].0 as usize].width
                    {
                        let (want_signed, invert, raw_lhs, raw_rhs) = match op {
                            NetOp::ULt => (false, false, args[0], args[1]),
                            NetOp::SLt => (true, false, args[0], args[1]),
                            // `a <= b` iff `!(b < a)`
                            NetOp::ULe => (false, true, args[1], args[0]),
                            NetOp::SLe => (true, true, args[1], args[0]),
                            _ => unreachable!(),
                        };
                        let (lhs_v, rhs_v) = strip_cmp_ext(sv, raw_lhs, raw_rhs, want_signed);
                        let key = (lhs_v, rhs_v);
                        if let Some(&(cached_signed, cached_sig)) = cmp_lt_cache.get(&key) {
                            let lt_sig = if cached_signed == want_signed {
                                cached_sig
                            } else {
                                let a_msb = *val_bits[lhs_v.0 as usize].last().unwrap();
                                let b_msb = *val_bits[rhs_v.0 as usize].last().unwrap();
                                let diff = b.xor2(a_msb, b_msb)?;
                                let sign_pick = if want_signed { a_msb } else { b_msb };
                                b.mux2(diff, sign_pick, cached_sig)?
                            };
                            vec![if invert { b.not1(lt_sig)? } else { lt_sig }]
                        } else {
                            let res = b.lower_op(op, args, v.width as usize, &val_bits)?;
                            if let Some(&sig) = res.first() {
                                let lt_sig = if invert { b.not1(sig)? } else { sig };
                                cmp_lt_cache.insert(key, (want_signed, lt_sig));
                            }
                            res
                        }
                    } else {
                        b.lower_op(op, args, v.width as usize, &val_bits)?
                    }
                }
                ValueKind::MemRead { .. } => {
                    if let Some(nets) = bsram_mem_read_nets.get(&vid) {
                        nets.clone()
                    } else if bsram_mem_reads.contains(&vid) {
                        vec![Signal::Const(ConstBit::Zero); v.width as usize]
                    } else if let Some(bits) = ram16_read_bits.get(&vid) {
                        bits.clone()
                    } else {
                        return Err(FrontendError::Unsupported(
                            "unblasted memory read is not supported".into(),
                        ));
                    }
                }
                ValueKind::Sampled(_) => {
                    return Err(FrontendError::Unsupported(
                        "SVA sampled-value expression is not synthesizable".into(),
                    ));
                }
                ValueKind::Undriven(idx) => {
                    if let Some(bb_nets) = bb_output_bits.get(&vid) {
                        bb_nets.clone()
                    } else if opts.undriven_as_zero
                        && sv.undriven[*idx].free == svlang::netlist::FreeKind::Undriven
                    {
                        // Only what nothing drives: an output a black box
                        // failed to provide or a formal free variable is
                        // still an error.
                        vec![Signal::Const(ConstBit::Zero); v.width as usize]
                    } else {
                        let u = &sv.undriven[*idx];
                        return Err(FrontendError::Unsupported(format!(
                            "undriven signal `{}`[{}:{}] ({:?})",
                            u.signal, u.hi, u.lo, u.free
                        )));
                    }
                }
            }
        };
        debug_assert_eq!(bits.len(), v.width as usize);
        val_bits.push(bits);
    }

    // 4. Emit DFF cells for every live sequential state (skipping states absorbed into BSRAMs).
    for (si, st) in sv.states.iter().enumerate() {
        if !live_state[si] || bsram_states.contains(&svlang::netlist::StateId(si as u32)) {
            continue;
        }
        let clk_spec = st.clock.expect("validated above");
        let (clk_vid, negedge) =
            dff_opt::unwrap_clock_spec(sv, clk_spec, opts.target.extended_dffs);
        let clk_sig = val_bits[clk_vid.0 as usize][0];
        if let Signal::Net(cn) = clk_sig {
            b.nl.nets[cn].is_clock = true;
        }
        let ctrl = dff_ctrls[si].as_ref();
        let next_vid = ctrl.map_or(st.next, |c| c.data);
        let next_bits = &val_bits[next_vid.0 as usize];
        let q_bits = &state_q[si];

        let mut base_ce_sig: Option<Signal> = None;
        if let Some(c) = ctrl {
            for &(ce_vid, active_hi) in &c.ce_terms {
                let raw_ce = val_bits[ce_vid.0 as usize][0];
                let ce_hi = if active_hi { raw_ce } else { b.not1(raw_ce)? };
                base_ce_sig = match (base_ce_sig, ce_hi) {
                    (cur, Signal::Const(ConstBit::One)) => cur,
                    (_, Signal::Const(ConstBit::Zero)) => Some(Signal::Const(ConstBit::Zero)),
                    (Some(Signal::Const(ConstBit::Zero)), _) => Some(Signal::Const(ConstBit::Zero)),
                    (None, sig) => Some(sig),
                    (Some(prev), sig) => Some(b.and2(prev, sig)?),
                };
            }
        }
        let ce_sig_opt = match base_ce_sig {
            None | Some(Signal::Const(ConstBit::One)) => None,
            Some(other) => Some(Signal::Net(b.ensure_net(other)?)),
        };

        let async_rst = match st.async_reset {
            Some(ar) => {
                let raw_rst = val_bits[ar.signal.0 as usize][0];
                let rst_hi = if ar.active_high {
                    raw_rst
                } else {
                    b.not1(raw_rst)?
                };
                let rst_net = b.ensure_net(rst_hi)?;
                Some((Signal::Net(rst_net), ar.value))
            }
            None => None,
        };

        let sync_rst = match ctrl.and_then(|c| c.sync_rst.as_ref()) {
            Some((rst_vid, active_hi, cv)) => {
                let raw_rst = val_bits[rst_vid.0 as usize][0];
                let rst_hi = if *active_hi {
                    raw_rst
                } else {
                    b.not1(raw_rst)?
                };
                match rst_hi {
                    Signal::Const(ConstBit::Zero) => None,
                    other => Some((Signal::Net(b.ensure_net(other)?), cv)),
                }
            }
            None => None,
        };

        // Flatten single-use (and wide DAG) next-state mux trees into mutually
        // exclusive `(path_cond, leaf)` arms so nested hold branches become
        // native CE, shared clear arms become native sync RESET (when LSR is
        // free), and sibling-hold selects are pruned from `D` conditions.
        let allow_sync_rst = async_rst.is_none() && sync_rst.is_none();
        let flat = if opts.target.extended_dffs {
            flatten_next_state_mux_tree(
                &mut b,
                sv,
                next_vid,
                q_bits,
                &val_bits,
                &val_uses,
                allow_sync_rst,
            )?
        } else {
            None
        };

        // Per-bit Q-feedback mux / AND-OR hold pre-scan (also covers bits where
        // `flat` produced no CE, such as indexed partial-slice writes).
        let mut peeled_bits: Vec<(Signal, Vec<(Signal, bool)>)> =
            Vec::with_capacity(st.width as usize);
        let mut chain_counts: FxHashMap<Vec<(Signal, bool)>, usize> = FxHashMap::default();
        if opts.target.extended_dffs {
            for i in 0..st.width as usize {
                let mut cur_d = next_bits[i];
                if let Some(fl) = &flat {
                    if fl[i].ce.is_some() || fl[i].sync_rst.is_some() {
                        peeled_bits.push((fl[i].d, Vec::new()));
                        continue;
                    }
                    cur_d = fl[i].d;
                }
                let q_sig = q_bits[i];
                let mut terms: Vec<(Signal, bool)> = Vec::new();
                for _ in 0..4 {
                    if let Some((nd, sel, active_hi)) = b.try_peel_lut_ce_raw(cur_d, q_sig) {
                        terms.push((sel, active_hi));
                        cur_d = nd;
                    } else {
                        break;
                    }
                }
                if !terms.is_empty() {
                    *chain_counts.entry(terms.clone()).or_insert(0) += 1;
                }
                peeled_bits.push((cur_d, terms));
            }
        }
        let mut ce_cache: FxHashMap<Vec<(Signal, bool)>, Option<Signal>> = FxHashMap::default();

        for i in 0..st.width as usize {
            let mut d_sig = next_bits[i];
            let q_sig = q_bits[i];
            let mut bit_ce_opt = ce_sig_opt;
            let mut bit_sync_rst: Option<(Signal, bool)> =
                sync_rst.map(|(rst_sig, cv)| (rst_sig, cv.bit_state(i as u32) == BitState::One));
            if let Some(fl) = &flat
                && !(fl[i].ce.is_none()
                    && fl[i].sync_rst.is_none()
                    && peeled_bits.get(i).is_some_and(|p| !p.1.is_empty()))
            {
                d_sig = fl[i].d;
                bit_ce_opt = match (base_ce_sig, fl[i].ce) {
                    (base, None) | (base, Some(Signal::Const(ConstBit::One))) => match base {
                        None | Some(Signal::Const(ConstBit::One)) => None,
                        Some(o) => Some(Signal::Net(b.ensure_net(o)?)),
                    },
                    (None, Some(c)) | (Some(Signal::Const(ConstBit::One)), Some(c)) => {
                        Some(Signal::Net(b.ensure_net(c)?))
                    }
                    (Some(base), Some(c)) => {
                        let a = b.and2(base, c)?;
                        Some(Signal::Net(b.ensure_net(a)?))
                    }
                };
                if let Some(flat_rst) = fl[i].sync_rst {
                    // Only factored when `sync_rst.is_none()` and `extended_dffs`
                    // (where sync reset overrides CE, e.g. Gowin/Xilinx FDRE).
                    let eff_rst = match base_ce_sig {
                        None | Some(Signal::Const(ConstBit::One)) => flat_rst,
                        Some(Signal::Const(ConstBit::Zero)) => Signal::Const(ConstBit::Zero),
                        Some(bce) => b.and2(bce, flat_rst)?,
                    };
                    if eff_rst != Signal::Const(ConstBit::Zero) {
                        debug_assert!(bit_sync_rst.is_none());
                        bit_sync_rst = Some((Signal::Net(b.ensure_net(eff_rst)?), false));
                    }
                }
            } else if opts.target.extended_dffs
                && let Some((peeled_d, terms)) = peeled_bits.get(i)
                && !terms.is_empty()
            {
                let shared = chain_counts.get(terms).copied().unwrap_or(0);
                // Without an existing CE, peeling always saves a feedback LUT.
                // With an existing CE, composing saves `shared - 1` LUTs when
                // >= 2 bits share the same lane enable chain.
                if ce_sig_opt.is_none() || shared >= 2 {
                    d_sig = *peeled_d;
                    bit_ce_opt = if let Some(&cached) = ce_cache.get(terms) {
                        cached
                    } else {
                        let mut acc = base_ce_sig;
                        for &(sel, active_hi) in terms {
                            let ce_hi = if active_hi { sel } else { b.not1(sel)? };
                            acc = match (acc, ce_hi) {
                                (cur, Signal::Const(ConstBit::One)) => cur,
                                (_, Signal::Const(ConstBit::Zero)) => {
                                    Some(Signal::Const(ConstBit::Zero))
                                }
                                (Some(Signal::Const(ConstBit::Zero)), _) => {
                                    Some(Signal::Const(ConstBit::Zero))
                                }
                                (None, sig) => Some(sig),
                                (Some(prev), sig) => Some(b.and2(prev, sig)?),
                            };
                        }
                        let resolved = match acc {
                            None | Some(Signal::Const(ConstBit::One)) => None,
                            Some(other) => Some(Signal::Net(b.ensure_net(other)?)),
                        };
                        ce_cache.insert(terms.clone(), resolved);
                        resolved
                    };
                }
            }
            let cell_name = if st.width == 1 {
                format!("{}$dff", st.name)
            } else {
                format!("{}_{i}$dff", st.name)
            };
            let reset = if let Some((rst_sig, val_id)) = async_rst {
                let kind = match val_bits[val_id.0 as usize][i] {
                    Signal::Const(ConstBit::One) => DffReset::AsyncPreset,
                    Signal::Const(ConstBit::Zero | ConstBit::X | ConstBit::Z) => {
                        DffReset::AsyncClear
                    }
                    Signal::Net(_) => {
                        return Err(FrontendError::Unsupported(format!(
                            "non-constant asynchronous reset value on `{}`[{i}]",
                            st.name
                        )));
                    }
                };
                Some((kind, rst_sig))
            } else if let Some((rst_sig, is_one)) = bit_sync_rst {
                let kind = if is_one {
                    DffReset::SyncSet
                } else {
                    DffReset::SyncReset
                };
                Some((kind, rst_sig))
            } else {
                None
            };
            let dff = GenericDff {
                negedge,
                enable: bit_ce_opt.is_some(),
                reset: reset.map_or(DffReset::None, |(kind, _)| kind),
            };
            // The plain posedge flop comes from the target's TechLibrary.
            const PLAIN: GenericDff = GenericDff {
                negedge: false,
                enable: false,
                reset: DffReset::None,
            };
            if dff == PLAIN {
                b.emit_dff(&cell_name, clk_sig, d_sig, q_sig)?;
                continue;
            }
            let cid = b.nl.add_cell(&cell_name, dff.kind());
            let d_net = b.ensure_net(d_sig)?;
            b.connect(cid, "CLK", PortDir::Input, clk_sig)?;
            b.connect(cid, "D", PortDir::Input, Signal::Net(d_net))?;
            if let Some((kind, rst_sig)) = reset {
                let rst_port = kind.port().expect("reset kind has a port");
                b.connect(cid, rst_port, PortDir::Input, rst_sig)?;
            }
            if let Some(ce_sig) = bit_ce_opt {
                b.connect(cid, "CE", PortDir::Input, ce_sig)?;
            }
            b.connect(cid, "Q", PortDir::Output, q_sig)?;
        }
    }

    // 4b. Emit black-box primitive instances (e.g. `rPLL`, `BUFG`, `OSC*`, `GSR`).
    if let Some(design) = elab {
        for inst in bb_insts {
            let cid = b.nl.add_cell(inst.path.clone(), &inst.definition);
            for (pname, cval_opt) in &inst.params {
                if let Some(cv) = cval_opt {
                    b.nl.cells[cid]
                        .params
                        .insert(pname.clone(), format_sv_param(cv));
                }
            }
            for &sym_id in &inst.ports {
                let sym = design.symbol(sym_id);
                let SymbolKind::Port { dir, .. } = sym.kind else {
                    continue;
                };
                let Some(&vid) = sym_to_val.get(&sym_id) else {
                    continue;
                };
                let bits = &val_bits[vid.0 as usize];
                let w = bits.len();
                let pdir = match dir {
                    SvPortDir::Output => PortDir::Output,
                    SvPortDir::Inout => PortDir::Inout,
                    _ => PortDir::Input,
                };
                for (i, &sig) in bits.iter().enumerate() {
                    let port_name = if w == 1 {
                        sym.name.clone()
                    } else {
                        format!("{}[{i}]", sym.name)
                    };
                    b.connect(cid, &port_name, pdir, sig)?;
                }
            }
        }
    }

    // 4c. Emit inferred Gowin BSRAM (`SDPB` / `SDPX9B`) primitives (with optional width slicing & INIT_RAM_*).
    for plan in &bsram_plans {
        let mem = &sv.memories[plan.mem_id.0 as usize];
        let write_sigs = plan.write.map(|wp| {
            let wr_clk = val_bits[wp.wr_clk.0 as usize][0];
            if let Signal::Net(cn) = wr_clk {
                b.nl.nets[cn].is_clock = true;
            }
            (
                wr_clk,
                val_bits[wp.wr_en.0 as usize][0],
                &val_bits[wp.wr_addr.0 as usize],
                &val_bits[wp.wr_data.0 as usize],
            )
        });
        for (ri, rp) in plan.reads.iter().enumerate() {
            let rd_clk = val_bits[rp.rd_clk.0 as usize][0];
            if let Signal::Net(cn) = rd_clk {
                b.nl.nets[cn].is_clock = true;
            }
            let rd_en = match rp.rd_en {
                None => Signal::Const(ConstBit::One),
                Some((s, true)) => val_bits[s.0 as usize][0],
                Some((s, false)) => b.not1(val_bits[s.0 as usize][0])?,
            };
            let rd_addr_raw = &val_bits[rp.rd_addr.0 as usize];
            let rd_addr_inv: Vec<Signal> = if rp.rd_addr_invert {
                let mut inv = Vec::with_capacity(rd_addr_raw.len());
                for &sig in rd_addr_raw {
                    inv.push(b.not1(sig)?);
                }
                inv
            } else {
                Vec::new()
            };
            let rd_addr = if rp.rd_addr_invert {
                &rd_addr_inv
            } else {
                rd_addr_raw
            };
            let q_bits = match rp.state_id {
                Some(sid) => &state_q[sid.0 as usize],
                None => &bsram_mem_read_nets[&rp.mem_read_vid],
            };

            for (si, slice) in plan.slices.iter().enumerate() {
                let cname = match (plan.reads.len() == 1, plan.slices.len() == 1) {
                    (true, true) => format!("{}$m{}$bsram", plan.mem_name, plan.mem_id.0),
                    (true, false) => format!("{}$m{}$bsram_s{si}", plan.mem_name, plan.mem_id.0),
                    (false, true) => format!("{}$m{}$bsram_{ri}", plan.mem_name, plan.mem_id.0),
                    (false, false) => {
                        format!("{}$m{}$bsram_{ri}_s{si}", plan.mem_name, plan.mem_id.0)
                    }
                };
                let cid = b.nl.add_cell(cname, siloom_synth::generic::GENERIC_SDP_RAM);
                {
                    let params = &mut b.nl.cells[cid].params;
                    params.insert("BIT_WIDTH".into(), slice.bit_width.to_string());
                    params.insert("IS_X9".into(), if slice.is_x9 { "1" } else { "0" }.into());
                    params.insert("READ_MODE".into(), "0".into());
                    if plan.has_init {
                        let row_width: usize = if slice.is_x9 { 288 } else { 256 };
                        let mut rows: std::collections::BTreeMap<usize, Vec<u8>> =
                            std::collections::BTreeMap::new();
                        let bw = slice.bit_width as usize;
                        for &(word_idx, ref cval) in &mem.init {
                            let base_bit = (word_idx as usize) * bw;
                            for local_bit in 0..(slice.bit_hi - slice.bit_lo) {
                                let src_bit = slice.bit_lo + local_bit;
                                if src_bit < cval.w && cval.bit_state(src_bit) == BitState::One {
                                    let bit_pos = base_bit + local_bit as usize;
                                    let row_idx = bit_pos / row_width;
                                    let col_idx = bit_pos % row_width;
                                    if row_idx < 64 {
                                        let row = rows
                                            .entry(row_idx)
                                            .or_insert_with(|| vec![b'0'; row_width]);
                                        row[row_width - 1 - col_idx] = b'1';
                                    }
                                }
                            }
                        }
                        // Always emit `INIT_RAM_00` when any row is non-zero (Apycula
                        // gates all BSRAM init processing on the presence of `INIT_RAM_00`).
                        if !rows.is_empty() {
                            rows.entry(0).or_insert_with(|| vec![b'0'; row_width]);
                        }
                        for (row_idx, bits) in rows {
                            let s = String::from_utf8(bits).unwrap_or_default();
                            params.insert(format!("INIT_RAM_{row_idx:02X}"), s);
                        }
                    }
                }

                // Port A (write; tied disabled for read-only ROMs)
                let (wr_clk, wr_en, wr_addr_opt, wr_data_opt) = match write_sigs {
                    Some((c, e, a, d)) => (c, e, Some(a), Some(d)),
                    None => (rd_clk, Signal::Const(ConstBit::Zero), None, None),
                };
                b.connect(cid, "CLKA", PortDir::Input, wr_clk)?;
                b.connect(cid, "CEA", PortDir::Input, wr_en)?;
                b.connect(cid, "RESETA", PortDir::Input, Signal::Const(ConstBit::Zero))?;
                for k in 0..3 {
                    b.connect(
                        cid,
                        &format!("BLKSELA[{k}]"),
                        PortDir::Input,
                        Signal::Const(ConstBit::Zero),
                    )?;
                }
                for bit_idx in 0..14u32 {
                    let sig = if (slice.bit_width == 16 || slice.bit_width == 18) && bit_idx < 2
                        || (slice.bit_width == 32 || slice.bit_width == 36) && bit_idx < 4
                    {
                        Signal::Const(ConstBit::One)
                    } else if let Some(wr_addr) = wr_addr_opt
                        && bit_idx >= slice.addr_shift
                        && ((bit_idx - slice.addr_shift) as usize) < wr_addr.len()
                    {
                        wr_addr[(bit_idx - slice.addr_shift) as usize]
                    } else {
                        Signal::Const(ConstBit::Zero)
                    };
                    b.connect(cid, &format!("ADA[{bit_idx}]"), PortDir::Input, sig)?;
                }
                for i in 0..slice.bit_width as usize {
                    let word_bit = slice.bit_lo as usize + i;
                    let sig = if word_bit < slice.bit_hi as usize {
                        wr_data_opt
                            .and_then(|wd| wd.get(word_bit).copied())
                            .unwrap_or(Signal::Const(ConstBit::Zero))
                    } else {
                        Signal::Const(ConstBit::Zero)
                    };
                    b.connect(cid, &format!("DI[{i}]"), PortDir::Input, sig)?;
                }

                // Port B (read)
                b.connect(cid, "CLKB", PortDir::Input, rd_clk)?;
                b.connect(cid, "CEB", PortDir::Input, rd_en)?;
                b.connect(cid, "RESETB", PortDir::Input, Signal::Const(ConstBit::Zero))?;
                b.connect(cid, "OCE", PortDir::Input, Signal::Const(ConstBit::One))?;
                for k in 0..3 {
                    b.connect(
                        cid,
                        &format!("BLKSELB[{k}]"),
                        PortDir::Input,
                        Signal::Const(ConstBit::Zero),
                    )?;
                }
                for bit_idx in 0..14u32 {
                    let sig = if bit_idx >= slice.addr_shift
                        && ((bit_idx - slice.addr_shift) as usize) < rd_addr.len()
                    {
                        rd_addr[(bit_idx - slice.addr_shift) as usize]
                    } else {
                        Signal::Const(ConstBit::Zero)
                    };
                    b.connect(cid, &format!("ADB[{bit_idx}]"), PortDir::Input, sig)?;
                }
                for i in 0..(slice.bit_hi - slice.bit_lo) as usize {
                    if let Some(&q_sig) = q_bits.get(slice.bit_lo as usize + i) {
                        b.connect(cid, &format!("DO[{i}]"), PortDir::Output, q_sig)?;
                    }
                }
            }
        }
    }

    // 4d. Emit inferred Gowin `RAM16SDP4` distributed SSRAM primitives (with optional INIT_0..3).
    for plan in &ram16_plans {
        let mem = &sv.memories[plan.mem_id.0 as usize];
        let wr_clk = val_bits[plan.write.wr_clk.0 as usize][0];
        if let Signal::Net(cn) = wr_clk {
            b.nl.nets[cn].is_clock = true;
        }
        let wr_en = val_bits[plan.write.wr_en.0 as usize][0];
        let wr_addr = &val_bits[plan.write.wr_addr.0 as usize];
        let wr_data = &val_bits[plan.write.wr_data.0 as usize];
        let num_slices = plan.width.div_ceil(4) as usize;

        for (ri, rp) in plan.reads.iter().enumerate() {
            let rd_addr = &val_bits[rp.rd_addr.0 as usize];
            let do_bits = &ram16_read_bits[&rp.mem_read_vid];

            for si in 0..num_slices {
                let bit_lo = (si * 4) as u32;
                let bit_hi = ((si + 1) * 4).min(plan.width as usize) as u32;
                let cname = match (plan.reads.len() == 1, num_slices == 1) {
                    (true, true) => format!("{}$m{}$ram16", plan.mem_name, plan.mem_id.0),
                    (true, false) => format!("{}$m{}$ram16_s{si}", plan.mem_name, plan.mem_id.0),
                    (false, true) => format!("{}$m{}$ram16_r{ri}", plan.mem_name, plan.mem_id.0),
                    (false, false) => {
                        format!("{}$m{}$ram16_r{ri}_s{si}", plan.mem_name, plan.mem_id.0)
                    }
                };
                let cid =
                    b.nl.add_cell(cname, siloom_synth::generic::GENERIC_DIST_RAM);
                {
                    let params = &mut b.nl.cells[cid].params;
                    let mut init_rows = [[b'0'; 16]; 4];
                    if plan.has_init {
                        for &(word_idx, ref cval) in &mem.init {
                            if word_idx >= 16 {
                                continue;
                            }
                            for local_bit in 0..(bit_hi - bit_lo) {
                                let src_bit = bit_lo + local_bit;
                                if src_bit < cval.w && cval.bit_state(src_bit) == BitState::One {
                                    // `gowin_pack` reads `INIT_{i}` MSB-first (`init[::-1]`),
                                    // so address `word_idx` sits at index `15 - word_idx`.
                                    init_rows[local_bit as usize][15 - word_idx as usize] = b'1';
                                }
                            }
                        }
                    }
                    for (i, row) in init_rows.iter().enumerate() {
                        params.insert(
                            format!("INIT_{i}"),
                            String::from_utf8(row.to_vec()).unwrap_or_default(),
                        );
                    }
                }
                b.connect(cid, "CLK", PortDir::Input, wr_clk)?;
                b.connect(cid, "WRE", PortDir::Input, wr_en)?;
                for k in 0..4usize {
                    let wa = wr_addr
                        .get(k)
                        .copied()
                        .unwrap_or(Signal::Const(ConstBit::Zero));
                    let ra = rd_addr
                        .get(k)
                        .copied()
                        .unwrap_or(Signal::Const(ConstBit::Zero));
                    b.connect(cid, &format!("WAD[{k}]"), PortDir::Input, wa)?;
                    b.connect(cid, &format!("RAD[{k}]"), PortDir::Input, ra)?;
                }
                for k in 0..4usize {
                    let word_bit = bit_lo as usize + k;
                    let di = if word_bit < bit_hi as usize {
                        wr_data
                            .get(word_bit)
                            .copied()
                            .unwrap_or(Signal::Const(ConstBit::Zero))
                    } else {
                        Signal::Const(ConstBit::Zero)
                    };
                    b.connect(cid, &format!("DI[{k}]"), PortDir::Input, di)?;
                    if let Some(&do_sig) = do_bits.get(word_bit) {
                        b.connect(cid, &format!("DO[{k}]"), PortDir::Output, do_sig)?;
                    }
                }
            }
        }
    }

    // 5. Connect top-level output ports (and optional OBUF cells) + stitch `inout` IOBUFs.
    let mut inout_out_sigs: FxHashMap<String, Vec<Signal>> = FxHashMap::default();
    let mut inout_oe_sigs: FxHashMap<String, Vec<Signal>> = FxHashMap::default();
    for out in &sv.outputs {
        if let Some(base) = out.name.strip_suffix(inout::OUT_SUFFIX)
            && inout_bases.contains(base)
        {
            inout_out_sigs.insert(base.to_owned(), val_bits[out.value.0 as usize].clone());
            continue;
        }
        if let Some(base) = out.name.strip_suffix(inout::OE_SUFFIX)
            && inout_bases.contains(base)
        {
            inout_oe_sigs.insert(base.to_owned(), val_bits[out.value.0 as usize].clone());
            continue;
        }
        let w = out.width as usize;
        let range = top_port_range(elab, &sv.top, &out.name)?;
        let src_bits = &val_bits[out.value.0 as usize];
        let mut pad_bits = Vec::with_capacity(w);
        for (i, &src_sig) in src_bits.iter().enumerate().take(w) {
            let pname = range.bit_name(&out.name, w, i);
            if let Some((_, ref obuf_kind)) = opts.io_buffers {
                let pad_net = b.nl.add_net(pname.clone());
                let cid = b.nl.add_cell(format!("{pname}$obuf_cell"), obuf_kind);
                let in_net = b.ensure_net(src_sig)?;
                b.connect(cid, "I", PortDir::Input, Signal::Net(in_net))?;
                b.connect(cid, "O", PortDir::Output, Signal::Net(pad_net))?;
                pad_bits.push(Signal::Net(pad_net));
            } else {
                let out_net = b.ensure_net(src_sig)?;
                pad_bits.push(Signal::Net(out_net));
            }
        }
        b.nl.top_ports.push(TopPort {
            range,
            name: out.name.clone(),
            dir: PortDir::Output,
            bits: pad_bits,
        });
    }

    let mut sorted_inouts: Vec<String> = inout_bases.into_iter().collect();
    sorted_inouts.sort();
    for base in sorted_inouts {
        let in_nets = &inout_in_nets[&base];
        let out_sigs = &inout_out_sigs[&base];
        let oe_sigs = &inout_oe_sigs[&base];
        let w = in_nets.len();
        let iobuf_kind = opts.iobuf_kind.as_deref().unwrap_or("IOBUF");
        // The inout was split before elaboration; its input half keeps the range.
        let range = top_port_range(elab, &sv.top, &format!("{base}{}", inout::IN_SUFFIX))?;
        let mut pad_bits = Vec::with_capacity(w);
        for i in 0..w {
            let pname = range.bit_name(&base, w, i);
            let pad_net = b.nl.add_net(pname.clone());
            let cid = b.nl.add_cell(format!("{pname}$iobuf_cell"), iobuf_kind);
            let i_net = b.ensure_net(out_sigs[i])?;
            let oen_sig = b.not1(oe_sigs[i])?;
            let oen_net = b.ensure_net(oen_sig)?;
            b.connect(cid, "I", PortDir::Input, Signal::Net(i_net))?;
            b.connect(cid, "OEN", PortDir::Input, Signal::Net(oen_net))?;
            b.connect(cid, "O", PortDir::Output, Signal::Net(in_nets[i]))?;
            b.connect(cid, "IO", PortDir::Inout, Signal::Net(pad_net))?;
            pad_bits.push(Signal::Net(pad_net));
        }
        b.nl.top_ports.push(TopPort {
            range,
            name: base,
            dir: PortDir::Inout,
            bits: pad_bits,
        });
    }

    if let Some((ref ibuf_kind, ref obuf_kind)) = opts.io_buffers
        && !opts.explicit_io_pad_ports.is_empty()
    {
        unwrap_explicit_io_wrappers(&mut b.nl, ibuf_kind, obuf_kind, &opts.explicit_io_pad_ports);
    }

    Ok(dff_opt::sweep_dead_cells(&b.nl))
}

/// HDL range of top-level port `name` as the top module declares it.
fn top_port_range(
    elab: Option<&ElaboratedDesign>,
    top: &str,
    name: &str,
) -> Result<PortRange, FrontendError> {
    let Some(d) = elab else {
        return Ok(PortRange::default());
    };
    let sym = d
        .instance_by_path(top)
        .and_then(|inst| d.instance(inst).symbol(name));
    symbol_range(d, sym)
}

/// HDL range of vector `sym` as declared: `[N-1:0]` unless it is a
/// one-dimensional vector, as Yosys `write_json` flattens a
/// multi-dimensional packed one. Its bits are named by it, as nextpnr names
/// a net's bits by its `offset` and `upto`.
fn symbol_range(d: &ElaboratedDesign, sym: Option<SymbolId>) -> Result<PortRange, FrontendError> {
    let Some(sym) = sym.map(|id| d.symbol(id)) else {
        return Ok(PortRange::default());
    };
    // svlang reports the outer range of `nib_t [0:1]` too, whose type is a
    // packed array of 4-bit elements.
    let bounds = matches!(sym.ty, RtlType::Integral { .. })
        .then_some(sym.packed_bounds)
        .flatten();
    let Some((left, right)) = bounds else {
        return Ok(PortRange::default());
    };
    let index = |i: i128| {
        i64::try_from(i).map_err(|_| {
            FrontendError::Unsupported(format!("`{}` index {i} is out of range", sym.full_path))
        })
    };
    Ok(PortRange::from_bounds(index(left)?, index(right)?))
}

/// Bypass and disconnect redundant frontend-inserted `IBUF`/`OBUF` wrappers on top-level
/// pad ports that connect exclusively to an explicit vendor IO primitive (e.g. `TLVDS_OBUF`).
/// `sweep_dead_cells` subsequently removes the disconnected wrapper cells.
fn unwrap_explicit_io_wrappers(
    nl: &mut Netlist,
    ibuf_kind: &str,
    obuf_kind: &str,
    explicit_io_pad_ports: &[(String, String, bool)],
) {
    let mut top_port_nets: FxHashSet<NetId> = FxHashSet::default();
    for tp in &nl.top_ports {
        for sig in &tp.bits {
            if let Signal::Net(nid) = *sig {
                top_port_nets.insert(nid);
            }
        }
    }
    let mut by_kind: FxHashMap<&str, Vec<(&str, bool)>> = FxHashMap::default();
    for (kind, port, is_input) in explicit_io_pad_ports {
        by_kind
            .entry(kind.as_str())
            .or_default()
            .push((port.as_str(), *is_input));
    }

    let mut rewires: Vec<(siloom_ir::CellId, String, siloom_ir::CellId, NetId, bool)> = Vec::new();
    for ci in 0..nl.cells.len() {
        let cid = siloom_ir::CellId(ci as u32);
        let kind = nl.interner.resolve(nl.cells[ci].kind);
        let Some(pad_specs) = by_kind.get(kind) else {
            continue;
        };
        for &(port_name, is_input) in pad_specs {
            let cur_net = nl.cells[ci]
                .ports
                .iter()
                .find(|p| nl.interner.resolve(p.port) == port_name)
                .and_then(|p| match p.signal {
                    Signal::Net(n) => Some(n),
                    _ => None,
                });
            let Some(cur_net) = cur_net else {
                continue;
            };
            if top_port_nets.contains(&cur_net) {
                continue;
            }
            if is_input {
                let Some(drv) = nl.nets[cur_net].driver.as_ref() else {
                    continue;
                };
                if nl.nets[cur_net].users.len() != 1 {
                    continue;
                }
                let w_cid = drv.cell;
                if nl.cell_kind(w_cid) != ibuf_kind || nl.interner.resolve(drv.port) != "O" {
                    continue;
                }
                let pad_net = nl.cells[w_cid]
                    .ports
                    .iter()
                    .find(|p| nl.interner.resolve(p.port) == "I")
                    .and_then(|p| match p.signal {
                        Signal::Net(n) => Some(n),
                        _ => None,
                    });
                if let Some(pad_net) = pad_net
                    && top_port_nets.contains(&pad_net)
                    && nl.nets[pad_net].driver.is_none()
                    && nl.nets[pad_net].users.len() == 1
                {
                    rewires.push((cid, port_name.to_owned(), w_cid, pad_net, true));
                }
            } else {
                let users = &nl.nets[cur_net].users;
                if users.len() != 1 {
                    continue;
                }
                let w_cid = users[0].cell;
                if nl.cell_kind(w_cid) != obuf_kind || nl.interner.resolve(users[0].port) != "I" {
                    continue;
                }
                let pad_net = nl.cells[w_cid]
                    .ports
                    .iter()
                    .find(|p| nl.interner.resolve(p.port) == "O")
                    .and_then(|p| match p.signal {
                        Signal::Net(n) => Some(n),
                        _ => None,
                    });
                if let Some(pad_net) = pad_net
                    && top_port_nets.contains(&pad_net)
                    && nl.nets[pad_net].users.is_empty()
                    && nl.nets[pad_net]
                        .driver
                        .as_ref()
                        .is_some_and(|d| d.cell == w_cid)
                {
                    rewires.push((cid, port_name.to_owned(), w_cid, pad_net, false));
                }
            }
        }
    }

    if rewires.is_empty() {
        return;
    }
    let mut removed_wrappers: FxHashSet<siloom_ir::CellId> = FxHashSet::default();
    for (cid, port_name, w_cid, pad_net, is_input) in rewires {
        removed_wrappers.insert(w_cid);
        let p_sym = nl.interner.intern(&port_name);
        let old_net = nl.cells[cid]
            .ports
            .iter()
            .find(|p| p.port == p_sym)
            .and_then(|p| match p.signal {
                Signal::Net(n) => Some(n),
                _ => None,
            });
        if let Some(old_net) = old_net {
            let net = &mut nl.nets[old_net];
            if net
                .driver
                .as_ref()
                .is_some_and(|d| d.cell == cid || d.cell == w_cid)
            {
                net.driver = None;
            }
            net.users.retain(|u| u.cell != cid && u.cell != w_cid);
        }
        nl.cells[w_cid].ports.clear();
        for p in &mut nl.cells[cid].ports {
            if p.port == p_sym {
                p.signal = Signal::Net(pad_net);
            }
        }
        if is_input {
            nl.nets[pad_net].users.clear();
            nl.nets[pad_net].users.push(siloom_ir::PinRef {
                cell: cid,
                port: p_sym,
            });
        } else {
            nl.nets[pad_net].driver = Some(siloom_ir::PinRef {
                cell: cid,
                port: p_sym,
            });
        }
    }

    // Compact out the bypassed wrapper cells and renumber remaining cell references.
    nl.remove_cells(|c| removed_wrappers.contains(&c.id));
}
