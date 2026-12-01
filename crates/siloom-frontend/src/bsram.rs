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

/// Write port of an inferred SDP BSRAM (absent for read-only synchronous ROMs).
#[derive(Debug, Clone, Copy)]
pub(crate) struct InferredWritePort {
    /// Write clock signal (1-bit, rising edge).
    pub wr_clk: ValueId,
    /// Write enable signal (1-bit, active high).
    pub wr_en: ValueId,
    /// Zero-based write address `ValueId`.
    pub wr_addr: ValueId,
    /// Write data `ValueId`.
    pub wr_data: ValueId,
}

/// One physical 18Kbit BSRAM width slice covering word bits `bit_lo..bit_hi`.
#[derive(Debug, Clone, Copy)]
pub(crate) struct InferredBsramSlice {
    pub bit_lo: u32,
    pub bit_hi: u32,
    /// Physical BSRAM port width (`1, 2, 4, 8, 9, 16, 18, 32, 36`).
    pub bit_width: u32,
    /// `"SDPB"` or `"SDPX9B"`.
    pub prim_kind: &'static str,
    /// Left-shift applied to word address onto `ADA[13:0]` / `ADB[13:0]`.
    pub addr_shift: u32,
}

/// One Gowin `SDPB` / `SDPX9B` BSRAM plan for a [`Memory`].
#[derive(Debug, Clone)]
pub(crate) struct InferredBsram {
    pub mem_id: MemId,
    pub mem_name: String,
    pub depth: u32,
    /// Physical width slices (1 for narrow memories, multiple for wide memories).
    pub slices: Vec<InferredBsramSlice>,
    /// Optional write port (`None` for initialized read-only synchronous ROMs).
    pub write: Option<InferredWritePort>,
    /// Synchronous read ports (each emitted as one BSRAM per width slice).
    pub reads: Vec<InferredReadPort>,
    /// Whether `sv.memories[mem_id].init` is non-empty and must be emitted via `INIT_RAM_*`.
    pub has_init: bool,
}

/// Pick the smallest Gowin 18Kb BSRAM mode (`prim_kind`, `bit_width`, `addr_shift`, `max_depth`)
/// that holds `(width, depth)` with `bit_width <= max_slice_width`.
fn select_bsram_mode(
    width: u32,
    depth: u32,
    max_slice_width: u32,
) -> Option<(&'static str, u32, u32, u32)> {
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
        .find(|&(_, bw, _, max_d)| bw <= max_slice_width && width <= bw && depth <= max_d)
}

/// Partition `(width, depth)` into one or more physical 18Kbit BSRAM width slices.
/// When `has_init` is true, caps per-slice width to 18 bits so GW5A never needs to
/// split `INIT_RAM_*` rows across two 18-bit halves.
fn select_bsram_slices(width: u32, depth: u32, has_init: bool) -> Option<Vec<InferredBsramSlice>> {
    const MAX_MODES: &[(u32, u32)] = &[
        (36, 512),
        (18, 1024),
        (9, 2048),
        (4, 4096),
        (2, 8192),
        (1, 16384),
    ];
    let cap = if has_init { 18 } else { 36 };
    let max_slice_w = MAX_MODES
        .iter()
        .copied()
        .find(|&(bw, max_d)| bw <= cap && depth <= max_d)?
        .0;
    let mut slices = Vec::new();
    let mut bit_lo = 0u32;
    while bit_lo < width {
        let rem = width - bit_lo;
        let chunk = rem.min(max_slice_w);
        let (prim_kind, bit_width, addr_shift, _) = select_bsram_mode(chunk, depth, max_slice_w)?;
        slices.push(InferredBsramSlice {
            bit_lo,
            bit_hi: bit_lo + chunk,
            bit_width,
            prim_kind,
            addr_shift,
        });
        bit_lo += chunk;
    }
    (!slices.is_empty()).then_some(slices)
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

/// Inspect `sv` and return all memories eligible for SDP 18Kbit block-RAM inference.
pub(crate) fn analyze_sdp_bsrams(sv: &SvNetlist) -> Vec<InferredBsram> {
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
    // Infer BSRAM for arrays with enough storage (`>= 512` bits, `>= 4` words)
    // and at most one synchronous write port (0 writes = initialized ROM, 1 write = SDP RAM).
    let total_bits = u64::from(mem.width).saturating_mul(u64::from(mem.depth));
    if mem.depth < 4 || total_bits < 512 || mem.writes.len() > 1 {
        return None;
    }
    let has_init = !mem.init.is_empty();
    let write = if let Some(wp) = mem.writes.first() {
        // Keep initialized writable RAMs on the fallback path unless collision-safe.
        if has_init {
            return None;
        }
        let ClockSpec {
            signal: wr_clk,
            edge: Edge::Posedge,
        } = wp.clock?
        else {
            return None;
        };
        Some(InferredWritePort {
            wr_clk,
            wr_en: wp.enable,
            wr_addr: wp.addr,
            wr_data: wp.data,
        })
    } else if has_init {
        None
    } else {
        return None;
    };
    let slices = select_bsram_slices(mem.width, mem.depth, has_init)?;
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
        slices,
        write,
        reads,
        has_init,
    })
}
