//! GPU-accelerated `TileLookahead` precomputation on NVIDIA CUDA (via `cudarc` + NVRTC).
//!
//! CUDA driver and NVRTC libraries are loaded dynamically at runtime; when no
//! compatible CUDA device or library is present, initialization returns an
//! error and callers fall back cleanly to the CPU implementation without
//! panicking.

#![allow(unsafe_code)]

use cudarc::driver::{
    CudaContext, CudaFunction, CudaModule, CudaSlice, CudaStream, LaunchConfig, PushKernelArg,
};
use cudarc::nvrtc::{CompileOptions, Ptx, compile_ptx_with_opts};
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, OnceLock};
use thiserror::Error;

const BLOCK_SIZE: u32 = 256;
/// Upper bound on sink classes processed in a single GPU batch.
const MAX_CLASSES_PER_BATCH: usize = 192;

#[derive(Debug, Error)]
pub enum GpuError {
    #[error("CUDA unavailable: {0}")]
    Unavailable(String),
    #[error("invalid GPU input: {0}")]
    InvalidInput(&'static str),
    #[error("CUDA driver error: {0}")]
    Driver(#[from] cudarc::driver::DriverError),
    #[error("NVRTC compile error: {0}")]
    Nvrtc(#[from] cudarc::nvrtc::CompileError),
}

const KERNEL_SRC: &str = r#"
extern "C" __global__ void tile_lookahead_sssp(
    const unsigned int* __restrict__ up_offsets,
    const unsigned int* __restrict__ up_dst,
    const unsigned short* __restrict__ up_delay,
    const unsigned int* __restrict__ wire_table_idx,
    const unsigned int* __restrict__ reps,
    unsigned int* __restrict__ dist_all,
    unsigned int* __restrict__ frontier_a_all,
    unsigned int* __restrict__ frontier_b_all,
    unsigned int* __restrict__ in_next_all,
    unsigned int* __restrict__ table_u32_all,
    unsigned short* __restrict__ table_u16_all,
    unsigned int num_wires,
    unsigned int mask_words,
    unsigned int table_len
) {
    unsigned int cls = blockIdx.x;
    unsigned int tid = threadIdx.x;
    unsigned int bdim = blockDim.x;

    unsigned int* dist = dist_all + (size_t)cls * (size_t)num_wires;
    unsigned int* f_in = frontier_a_all + (size_t)cls * (size_t)num_wires;
    unsigned int* f_out = frontier_b_all + (size_t)cls * (size_t)num_wires;
    unsigned int* in_next = in_next_all + (size_t)cls * (size_t)mask_words;
    unsigned int* tbl32 = table_u32_all + (size_t)cls * (size_t)table_len;
    unsigned short* tbl16 = table_u16_all + (size_t)cls * (size_t)table_len;

    for (unsigned int w = tid; w < num_wires; w += bdim) {
        dist[w] = 0x7FFFFFFFu;
    }
    for (unsigned int w = tid; w < mask_words; w += bdim) {
        in_next[w] = 0u;
    }
    for (unsigned int i = tid; i < table_len; i += bdim) {
        tbl32[i] = 65535u;
    }
    __syncthreads();

    __shared__ unsigned int s_next_len;
    unsigned int rep = reps[cls];
    if (tid == 0) {
        dist[rep] = 0u;
        f_in[0] = rep;
    }
    unsigned int f_len = 1u;
    __syncthreads();

    while (f_len > 0u) {
        if (tid == 0) {
            s_next_len = 0u;
        }
        __syncthreads();

        for (unsigned int i = tid; i < f_len; i += bdim) {
            unsigned int v = f_in[i];
            unsigned int dv = dist[v];
            unsigned int e_start = up_offsets[v];
            unsigned int e_end = up_offsets[v + 1u];
            for (unsigned int e = e_start; e < e_end; ++e) {
                unsigned int u = up_dst[e];
                unsigned int nd = dv + (unsigned int)up_delay[e];
                if (nd < dist[u]) {
                    unsigned int old = atomicMin(&dist[u], nd);
                    if (nd < old) {
                        unsigned int word = u >> 5;
                        unsigned int bit = 1u << (u & 31u);
                        unsigned int prev = atomicOr(&in_next[word], bit);
                        if ((prev & bit) == 0u) {
                            unsigned int pos = atomicAdd(&s_next_len, 1u);
                            f_out[pos] = u;
                        }
                    }
                }
            }
        }
        __syncthreads();

        unsigned int next_len = s_next_len;
        if (next_len > 0u) {
            if (next_len < 4096u) {
                for (unsigned int i = tid; i < next_len; i += bdim) {
                    unsigned int u = f_out[i];
                    atomicAnd(&in_next[u >> 5], ~(1u << (u & 31u)));
                }
            } else {
                for (unsigned int w = tid; w < mask_words; w += bdim) {
                    in_next[w] = 0u;
                }
            }
        }
        __syncthreads();

        unsigned int* tmp = f_in;
        f_in = f_out;
        f_out = tmp;
        f_len = next_len;
    }

    for (unsigned int w = tid; w < num_wires; w += bdim) {
        unsigned int tidx = wire_table_idx[w];
        if (tidx != 0xFFFFFFFFu) {
            unsigned int d = dist[w];
            if (d < 0x7FFFFFFFu) {
                unsigned int clamped = d > 65534u ? 65534u : d;
                if (clamped < tbl32[tidx]) {
                    atomicMin(&tbl32[tidx], clamped);
                }
            }
        }
    }
    __syncthreads();

    for (unsigned int i = tid; i < table_len; i += bdim) {
        tbl16[i] = (unsigned short)tbl32[i];
    }
}
"#;

fn compute_arch_str(maj: i32, minor: i32) -> Option<&'static str> {
    match (maj, minor) {
        (5, 0) => Some("compute_50"),
        (5, 2) => Some("compute_52"),
        (6, 0) => Some("compute_60"),
        (6, 1) => Some("compute_61"),
        (7, 0) => Some("compute_70"),
        (7, 5) => Some("compute_75"),
        (8, 0) => Some("compute_80"),
        (8, 6) => Some("compute_86"),
        (8, 9) => Some("compute_89"),
        (9, 0) => Some("compute_90"),
        (10, 0) => Some("compute_100"),
        (12, 0) => Some("compute_120"),
        _ => None,
    }
}

fn fnv1a_64(parts: &[&[u8]]) -> u64 {
    let mut h: u64 = 0xcbf2_9ce4_8422_2325;
    for part in parts {
        for &b in *part {
            h ^= u64::from(b);
            h = h.wrapping_mul(0x0100_0000_01b3);
        }
        h ^= 0xff;
        h = h.wrapping_mul(0x0100_0000_01b3);
    }
    h
}

fn ptx_cache_path(arch_label: &str) -> Option<PathBuf> {
    let base = std::env::var_os("XDG_CACHE_HOME")
        .filter(|s| !s.is_empty())
        .map(PathBuf::from)
        .or_else(|| std::env::var_os("HOME").map(|h| PathBuf::from(h).join(".cache")))?;
    let hash = fnv1a_64(&[KERNEL_SRC.as_bytes(), arch_label.as_bytes()]);
    Some(
        base.join("siloom")
            .join("ptx")
            .join(format!("tile_la_{arch_label}_{hash:016x}.ptx")),
    )
}

fn write_ptx_atomic(path: &std::path::Path, ptx_src: &str) {
    let Some(parent) = path.parent() else {
        return;
    };
    if std::fs::create_dir_all(parent).is_err() {
        return;
    }
    let tmp = parent.join(format!(
        ".tmp_{}_{:x}",
        std::process::id(),
        fnv1a_64(&[ptx_src.as_bytes()])
    ));
    if std::fs::write(&tmp, ptx_src).is_ok() && std::fs::rename(&tmp, path).is_err() {
        let _ = std::fs::remove_file(&tmp);
    }
}

struct SharedGpuRuntime {
    ctx: Arc<CudaContext>,
    _module: Arc<CudaModule>,
    tile_la_fn: CudaFunction,
}

static GPU_RUNTIME: OnceLock<Result<SharedGpuRuntime, String>> = OnceLock::new();
static WARMUP_STARTED: AtomicBool = AtomicBool::new(false);

/// Start CUDA context creation and PTX compilation/loading on a background
/// thread so driver startup overlaps with device loading and placement.
pub fn warmup_async() {
    if GPU_RUNTIME.get().is_some() || WARMUP_STARTED.swap(true, Ordering::AcqRel) {
        return;
    }
    let _ = std::thread::Builder::new()
        .name("siloom-gpu-warmup".to_owned())
        .spawn(|| {
            let _ = get_runtime();
        });
}

fn init_runtime() -> Result<SharedGpuRuntime, String> {
    // SAFETY: `is_culib_present` probes dynamic library availability without
    // panicking when CUDA or NVRTC is absent from the system.
    let cuda_ok = unsafe { cudarc::driver::sys::is_culib_present() };
    if !cuda_ok {
        return Err("libcuda not found".to_owned());
    }
    // SAFETY: Probes libnvrtc availability without panicking when absent.
    let nvrtc_ok = unsafe { cudarc::nvrtc::sys::is_culib_present() };
    if !nvrtc_ok {
        return Err("libnvrtc not found".to_owned());
    }

    let ctx = std::panic::catch_unwind(|| CudaContext::new(0))
        .map_err(|_| "CUDA initialization panicked".to_owned())?
        .map_err(|e| e.to_string())?;
    let (maj, minor) = ctx.compute_capability().map_err(|e| e.to_string())?;
    let arch = compute_arch_str(maj, minor);
    let arch_label = arch.unwrap_or("default");
    let cache_path = ptx_cache_path(arch_label);

    let compile = || -> Result<Ptx, String> {
        let compiled = compile_ptx_with_opts(
            KERNEL_SRC,
            CompileOptions {
                arch,
                ..Default::default()
            },
        )
        .map_err(|e| e.to_string())?;
        if let Some(ref p) = cache_path {
            write_ptx_atomic(p, &compiled.to_src());
        }
        Ok(compiled)
    };

    let module = if let Some(ref p) = cache_path
        && let Ok(cached) = std::fs::read_to_string(p)
    {
        match ctx.load_module(Ptx::from_src(cached)) {
            Ok(m) => m,
            Err(_) => {
                let ptx = compile()?;
                ctx.load_module(ptx).map_err(|e| e.to_string())?
            }
        }
    } else {
        let ptx = compile()?;
        ctx.load_module(ptx).map_err(|e| e.to_string())?
    };

    let tile_la_fn = module
        .load_function("tile_lookahead_sssp")
        .map_err(|e| e.to_string())?;
    Ok(SharedGpuRuntime {
        ctx,
        _module: module,
        tile_la_fn,
    })
}

fn get_runtime() -> Result<&'static SharedGpuRuntime, GpuError> {
    let res = GPU_RUNTIME.get_or_init(init_runtime);
    match res {
        Ok(rt) => Ok(rt),
        Err(msg) => Err(GpuError::Unavailable(msg.clone())),
    }
}

/// Compact static uphill fabric graph uploaded to GPU VRAM for computing
/// exact tile-class lookahead delay fields.
pub struct GpuStaticGraph {
    rt: &'static SharedGpuRuntime,
    stream: Arc<CudaStream>,
    num_wires: usize,
    up_offsets: CudaSlice<u32>,
    up_dst: CudaSlice<u32>,
    up_delay: CudaSlice<u16>,
    wire_table_idx: CudaSlice<u32>,
    table_len: usize,
}

impl GpuStaticGraph {
    /// Validate and upload the filtered static uphill CSR graph and per-wire
    /// dense table indices to GPU VRAM.
    pub fn new(
        up_offsets: &[u32],
        up_dst: &[u32],
        up_delay: &[u16],
        wire_table_idx: &[u32],
        table_len: usize,
    ) -> Result<Self, GpuError> {
        let num_wires = wire_table_idx.len();
        if num_wires == 0 || table_len == 0 {
            return Err(GpuError::InvalidInput("empty graph or table"));
        }
        if up_offsets.len() != num_wires + 1 {
            return Err(GpuError::InvalidInput("up_offsets length mismatch"));
        }
        if up_dst.len() != up_delay.len() {
            return Err(GpuError::InvalidInput("up_dst/up_delay length mismatch"));
        }
        let mut prev = 0u32;
        for &off in up_offsets {
            if off < prev || (off as usize) > up_dst.len() {
                return Err(GpuError::InvalidInput("invalid CSR offsets"));
            }
            prev = off;
        }
        if (prev as usize) != up_dst.len() {
            return Err(GpuError::InvalidInput("CSR final offset mismatch"));
        }
        if up_dst.iter().any(|&u| (u as usize) >= num_wires) {
            return Err(GpuError::InvalidInput("up_dst wire index out of range"));
        }
        if wire_table_idx
            .iter()
            .any(|&idx| idx != u32::MAX && (idx as usize) >= table_len)
        {
            return Err(GpuError::InvalidInput("wire_table_idx out of range"));
        }

        let rt = get_runtime()?;
        let stream = rt.ctx.new_stream()?;
        let d_up_offsets = stream.clone_htod(up_offsets)?;
        let d_up_dst = stream.clone_htod(if up_dst.is_empty() {
            &[0u32][..]
        } else {
            up_dst
        })?;
        let d_up_delay = stream.clone_htod(if up_delay.is_empty() {
            &[0u16][..]
        } else {
            up_delay
        })?;
        let d_wire_table_idx = stream.clone_htod(wire_table_idx)?;

        Ok(Self {
            rt,
            stream,
            num_wires,
            up_offsets: d_up_offsets,
            up_dst: d_up_dst,
            up_delay: d_up_delay,
            wire_table_idx: d_wire_table_idx,
            table_len,
        })
    }

    /// Compute exact backward shortest-path delay fields for all representative
    /// sink wires `reps`, returning a flat `[rep_idx * table_len + idx]` buffer.
    pub fn compute_tile_lookahead_fields(&self, reps: &[u32]) -> Result<Vec<u16>, GpuError> {
        if reps.is_empty() {
            return Ok(Vec::new());
        }
        if reps.iter().any(|&r| (r as usize) >= self.num_wires) {
            return Err(GpuError::InvalidInput("rep wire index out of range"));
        }

        let num_wires = self.num_wires;
        let mask_words = num_wires.div_ceil(32);
        let table_len = self.table_len;
        let total_elems = reps
            .len()
            .checked_mul(table_len)
            .ok_or(GpuError::InvalidInput("output table size overflow"))?;
        let mut out: Vec<u16> = Vec::with_capacity(total_elems);

        let bytes_per_class = num_wires
            .saturating_mul(12)
            .saturating_add(mask_words.saturating_mul(4))
            .saturating_add(table_len.saturating_mul(6))
            .max(1);
        let (free_vram, _total_vram) = self.rt.ctx.mem_get_info()?;
        let vram_budget = (free_vram / 2).max(bytes_per_class);
        let vram_cap = (vram_budget / bytes_per_class).max(1);
        let batch_cap = reps.len().min(MAX_CLASSES_PER_BATCH).min(vram_cap);

        // SAFETY: `tile_lookahead_sssp` initializes `dist`, `in_next`, and
        // `tbl32` before reading, and writes `f_in`, `f_out`, and `tbl16`
        // before any read or host copy.
        let (mut d_dist, mut d_fa, mut d_fb, mut d_in_next, mut d_tbl32, mut d_tbl16) = unsafe {
            (
                self.stream.alloc::<u32>(batch_cap * num_wires)?,
                self.stream.alloc::<u32>(batch_cap * num_wires)?,
                self.stream.alloc::<u32>(batch_cap * num_wires)?,
                self.stream.alloc::<u32>(batch_cap * mask_words)?,
                self.stream.alloc::<u32>(batch_cap * table_len)?,
                self.stream.alloc::<u16>(batch_cap * table_len)?,
            )
        };

        let num_wires_u32 = u32::try_from(num_wires)
            .map_err(|_| GpuError::InvalidInput("num_wires exceeds u32::MAX"))?;
        let mask_words_u32 = u32::try_from(mask_words)
            .map_err(|_| GpuError::InvalidInput("mask_words exceeds u32::MAX"))?;
        let table_len_u32 = u32::try_from(table_len)
            .map_err(|_| GpuError::InvalidInput("table_len exceeds u32::MAX"))?;

        for chunk in reps.chunks(batch_cap) {
            let d_reps = self.stream.clone_htod(chunk)?;
            let cfg = LaunchConfig {
                grid_dim: (chunk.len() as u32, 1, 1),
                block_dim: (BLOCK_SIZE, 1, 1),
                shared_mem_bytes: 0,
            };
            let mut builder = self.stream.launch_builder(&self.rt.tile_la_fn);
            builder.arg(&self.up_offsets);
            builder.arg(&self.up_dst);
            builder.arg(&self.up_delay);
            builder.arg(&self.wire_table_idx);
            builder.arg(&d_reps);
            builder.arg(&mut d_dist);
            builder.arg(&mut d_fa);
            builder.arg(&mut d_fb);
            builder.arg(&mut d_in_next);
            builder.arg(&mut d_tbl32);
            builder.arg(&mut d_tbl16);
            builder.arg(&num_wires_u32);
            builder.arg(&mask_words_u32);
            builder.arg(&table_len_u32);
            // SAFETY: All graph indices, offsets, and representative wire IDs
            // were bounds-checked above; all scratch buffers hold at least
            // `batch_cap >= chunk.len()` blocks.
            unsafe {
                builder.launch(cfg)?;
            }

            let needed = chunk.len() * table_len;
            if chunk.len() == reps.len() && out.is_empty() {
                out = self.stream.clone_dtoh(&d_tbl16)?;
                out.truncate(needed);
            } else {
                let flat = self.stream.clone_dtoh(&d_tbl16)?;
                out.extend_from_slice(&flat[..needed]);
            }
        }
        Ok(out)
    }
}
