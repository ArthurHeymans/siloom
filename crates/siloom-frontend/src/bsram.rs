//! Gowin 18Kbit BSRAM (`SDPB` / `SDPX9B`) inference from word-level
//! [`svlang::netlist::Memory`] arrays.
//!
//! Recognizes synchronous 1-write-port, 1..=8-synchronous-read-port memories
//! (`depth >= 32`, fitting within a single 18Kbit block) whose every
//! `ValueKind::MemRead` feeds directly into a rising-edge [`State`] (with
//! optional clock-enable hold mux). Each inferred read port becomes a Gowin
//! `SDPB` (widths 1..=8, 16, 32) or `SDPX9B` (widths 9, 18, 36) primitive in
//! bypass mode (`READ_MODE = "0"`), replacing the read register's DFFs.

use rustc_hash::{FxHashMap, FxHashSet};
use svlang::netlist::{
    ClockSpec, Edge, MemId, Memory, NetOp, Netlist as SvNetlist, StateId, ValueId, ValueKind,
};

/// One inferred synchronous read port on a BSRAM-eligible memory.
#[derive(Debug, Clone)]
pub(crate) struct InferredReadPort {
    /// The `ValueId` of the `ValueKind::MemRead` node.
    pub mem_read_vid: ValueId,
    /// The registered `StateId` whose DFFs are absorbed into the BSRAM output.
    pub state_id: StateId,
    /// Read clock signal (1-bit, rising edge).
    pub rd_clk: ValueId,
    /// Optional 1-bit read enable `(signal, active_high)` extracted from a hold mux.
    pub rd_en: Option<(ValueId, bool)>,
    /// Zero-based read address `ValueId`.
    pub rd_addr: ValueId,
}

/// One Gowin `SDPB` / `SDPX9B` BSRAM plan for a [`Memory`].
#[derive(Debug, Clone)]
pub(crate) struct InferredBsram {
    pub mem_id: MemId,
    pub mem_name: String,
    pub depth: u32,
    /// Physical BSRAM port width (`1, 2, 4, 8, 9, 16, 18, 32, 36`).
    pub bit_width: u32,
    /// `"SDPB"` or `"SDPX9B"`.
    pub prim_kind: &'static str,
    /// Left-shift applied to word address onto `ADA[13:0]` / `ADB[13:0]`.
    pub addr_shift: u32,
    /// Write clock signal (1-bit, rising edge).
    pub wr_clk: ValueId,
    /// Write enable signal (1-bit, active high).
    pub wr_en: ValueId,
    /// Zero-based write address `ValueId`.
    pub wr_addr: ValueId,
    /// Write data `ValueId`.
    pub wr_data: ValueId,
    /// Synchronous read ports (each emitted as one `SDPB`/`SDPX9B` sharing Port A).
    pub reads: Vec<InferredReadPort>,
}

/// Pick the smallest Gowin 18Kb BSRAM mode (`prim_kind`, `bit_width`, `addr_shift`, `max_depth`)
/// that holds `(width, depth)`.
fn select_bsram_mode(width: u32, depth: u32) -> Option<(&'static str, u32, u32, u32)> {
    const MODES: &[(&str, u32, u32, u32)] = &[
        ("SDPB", 1, 0, 16384),
        ("SDPB", 2, 1, 8192),
        ("SDPB", 4, 2, 4096),
        ("SDPB", 8, 3, 2048),
        ("SDPX9B", 9, 3, 2048),
        ("SDPB", 16, 4, 1024),
        ("SDPX9B", 18, 4, 1024),
        ("SDPB", 32, 5, 512),
        ("SDPX9B", 36, 5, 512),
    ];
    MODES
        .iter()
        .copied()
        .find(|&(_, bw, _, max_d)| width <= bw && depth <= max_d)
}

/// Unwrap `svlang`'s out-of-bounds don't-care mux `Mux(in_bounds, MemRead, Const(all_x))`
/// to reach the underlying `ValueKind::MemRead` node.
fn unwrap_mem_read(sv: &SvNetlist, use_count: &[usize], vid: ValueId) -> Option<ValueId> {
    match &sv.values[vid.0 as usize].kind {
        ValueKind::MemRead { .. } => Some(vid),
        ValueKind::Op {
            op: NetOp::Mux,
            args,
        } if args.len() == 3 => {
            let (t_val, f_val) = (args[1], args[2]);
            let f_is_x = matches!(
                &sv.values[f_val.0 as usize].kind,
                ValueKind::Const(cv) if (0..cv.w).all(|i| cv.bit_state(i) == svlang::BitState::X)
            );
            if f_is_x
                && use_count[t_val.0 as usize] == 1
                && matches!(sv.values[t_val.0 as usize].kind, ValueKind::MemRead { .. })
            {
                Some(t_val)
            } else {
                None
            }
        }
        _ => None,
    }
}

type ReadStateBinding = (StateId, ValueId, Option<(ValueId, bool)>);

/// Inspect `sv` and return all memories eligible for Gowin `SDPB`/`SDPX9B` inference.
pub(crate) fn analyze_gowin_bsrams(sv: &SvNetlist) -> Vec<InferredBsram> {
    if sv.memories.is_empty() {
        return Vec::new();
    }

    // Count all uses of every ValueId across values, states, outputs, and memory writes.
    let mut use_count = vec![0usize; sv.values.len()];
    for v in &sv.values {
        match &v.kind {
            ValueKind::Op { args, .. } => {
                for &a in args {
                    use_count[a.0 as usize] += 1;
                }
            }
            ValueKind::MemRead { addr, .. } => {
                use_count[addr.0 as usize] += 1;
            }
            _ => {}
        }
    }
    for st in &sv.states {
        use_count[st.next.0 as usize] += 1;
        if let Some(c) = st.clock {
            use_count[c.signal.0 as usize] += 1;
        }
        if let Some(ar) = st.async_reset {
            use_count[ar.signal.0 as usize] += 1;
            use_count[ar.value.0 as usize] += 1;
        }
        if let Some(le) = st.latch_enable {
            use_count[le.0 as usize] += 1;
        }
    }
    for out in &sv.outputs {
        use_count[out.value.0 as usize] += 1;
    }
    for m in &sv.memories {
        for wp in &m.writes {
            if let Some(c) = wp.clock {
                use_count[c.signal.0 as usize] += 1;
            }
            use_count[wp.addr.0 as usize] += 1;
            use_count[wp.data.0 as usize] += 1;
            use_count[wp.enable.0 as usize] += 1;
        }
    }

    // Map each `StateId` whose `next` directly registers a `MemRead` (with optional hold mux).
    // Returns `(mem_read_vid, mem_id, rd_addr, rd_en_opt)`.
    let mut read_to_state: FxHashMap<ValueId, ReadStateBinding> = FxHashMap::default();
    for (si, st) in sv.states.iter().enumerate() {
        if st.latch_enable.is_some() || st.async_reset.is_some() {
            continue;
        }
        let Some(ClockSpec {
            signal: rd_clk,
            edge: Edge::Posedge,
        }) = st.clock
        else {
            continue;
        };
        let sid = StateId(si as u32);
        if use_count[st.next.0 as usize] != 1 {
            continue;
        }
        if let Some(mr) = unwrap_mem_read(sv, &use_count, st.next) {
            read_to_state.insert(mr, (sid, rd_clk, None));
            continue;
        }
        if let ValueKind::Op {
            op: NetOp::Mux,
            args,
        } = &sv.values[st.next.0 as usize].kind
            && args.len() == 3
        {
            let (sel, t_val, f_val) = (args[0], args[1], args[2]);
            let t_is_self =
                matches!(sv.values[t_val.0 as usize].kind, ValueKind::StateOut(s) if s == sid);
            let f_is_self =
                matches!(sv.values[f_val.0 as usize].kind, ValueKind::StateOut(s) if s == sid);
            if f_is_self
                && use_count[t_val.0 as usize] == 1
                && let Some(mr) = unwrap_mem_read(sv, &use_count, t_val)
            {
                read_to_state.insert(mr, (sid, rd_clk, Some((sel, true))));
            } else if t_is_self
                && use_count[f_val.0 as usize] == 1
                && let Some(mr) = unwrap_mem_read(sv, &use_count, f_val)
            {
                read_to_state.insert(mr, (sid, rd_clk, Some((sel, false))));
            }
        }
    }

    // Collect all `MemRead` nodes per `MemId`.
    let mut mem_reads: FxHashMap<MemId, Vec<(ValueId, ValueId)>> = FxHashMap::default();
    for (vi, v) in sv.values.iter().enumerate() {
        if let ValueKind::MemRead { mem, addr } = v.kind {
            mem_reads
                .entry(mem)
                .or_default()
                .push((ValueId(vi as u32), addr));
        }
    }

    let mut plans = Vec::new();
    for mem in &sv.memories {
        if let Some(plan) = try_infer_one(mem, &mem_reads, &read_to_state) {
            plans.push(plan);
        }
    }
    plans
}

fn try_infer_one(
    mem: &Memory,
    mem_reads: &FxHashMap<MemId, Vec<(ValueId, ValueId)>>,
    read_to_state: &FxHashMap<ValueId, ReadStateBinding>,
) -> Option<InferredBsram> {
    // Only infer BSRAM for arrays large enough to benefit (`>= 32` words) with no init table.
    if mem.depth < 32 || !mem.init.is_empty() || mem.writes.len() != 1 {
        return None;
    }
    let wp = &mem.writes[0];
    let ClockSpec {
        signal: wr_clk,
        edge: Edge::Posedge,
    } = wp.clock?
    else {
        return None;
    };
    let (prim_kind, bit_width, addr_shift, _) = select_bsram_mode(mem.width, mem.depth)?;
    let raw_reads = mem_reads.get(&mem.id)?;
    if raw_reads.is_empty() || raw_reads.len() > 8 {
        return None;
    }
    let mut reads = Vec::with_capacity(raw_reads.len());
    let mut seen_states = FxHashSet::default();
    for &(mr_vid, rd_addr) in raw_reads {
        let &(state_id, rd_clk, rd_en) = read_to_state.get(&mr_vid)?;
        if !seen_states.insert(state_id) {
            return None;
        }
        reads.push(InferredReadPort {
            mem_read_vid: mr_vid,
            state_id,
            rd_clk,
            rd_en,
            rd_addr,
        });
    }
    Some(InferredBsram {
        mem_id: mem.id,
        mem_name: mem.name.clone(),
        depth: mem.depth,
        bit_width,
        prim_kind,
        addr_shift,
        wr_clk,
        wr_en: wp.enable,
        wr_addr: wp.addr,
        wr_data: wp.data,
        reads,
    })
}
