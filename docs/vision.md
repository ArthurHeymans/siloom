# Siloom — Architecture & Execution Plan (v2)

> **Project Name:** `siloom` (*silicon + loom*)  
> **Goal:** A modern, open-source, library-first FPGA synthesis, static timing analysis (STA), and place-and-route (PnR) toolchain written in Rust—engineered for fast iteration, hardware-as-software CI, AI-native workflows, and high-velocity parallel agent development.

> **Status note (December 2026).** This is the original design document and
> roadmap; it describes intent, not the current code. See the
> [README](../README.md) for what exists today. Notable differences so far:
> the SystemVerilog frontend is the pure-Rust `svlang` (not C++ `slang`);
> equivalence checking uses siloom's own `ConeEquivOracle` (no CaDiCaL); Gowin
> devices are imported from Apycula `.msgpack.xz` / `.gwdb` (not Himbaechel
> BBA); and there is no `salsa`, `siloom-core`, GPU placer, MCP/LSP/UI crate,
> or `.slm` checkpoint format yet. The FPGA Interchange backend
> (`siloom-arch-interchange`) is experimental and not wired into the CLI.

---

## 1. Core Thesis

Existing open-source flows (`Yosys → flat JSON → nextpnr → bitstream`) drop hierarchy, source spans, clock constraints, and timing context across process boundaries. Commercial flows (Vivado, Quartus, Gowin EDA) are closed, slow, non-deterministic, and hostile to programmatic/AI control.

**Siloom** unifies synthesis, STA, packing, placement, physical synthesis, and routing into a **single Cargo workspace and in-process library** built on four load-bearing principles:

1. **Separate Typed IRs + Shared Provenance:** Distinct, cache-friendly representations per phase (word-level RTL, dense AIG, mapped netlist, physical PnR) sharing interned symbols, **stable hierarchical identities**, and a **many-to-many provenance side-table** mapping physical cells/nets/PIPs back to HDL `file:line:col` spans.
2. **One Shared Incremental STA Engine:** A single SDC-aware, Multi-Corner Multi-Mode (MCMM) setup+hold timing engine shared across LUT mapping, placement, physical synthesis, and routing.
3. **Zero-Copy Tile-Deduplicated Device DB (`rkyv`):** Tile-template + coordinate-instance representation (Himbaechel / RapidWright style) with pinned endianness/pointer width for both native `mmap` and `wasm32` buffer access.
4. **Right-Sized State Management:**
   * **`salsa`** for coarse, immutable frontend & per-module queries (never inside hot PnR loops).
   * **Transactional undo journal** over mutable Struct-of-Arrays (SoA) placement/routing/STA state for microsecond physical-synthesis "what-if" moves.
   * **Chunked Copy-on-Write (CoW) snapshots** only for long-lived speculative agent/DSE branches.
   * **Explicit ECO algorithm** (keyed by stable hierarchical names) for region-locked incremental PnR.

---

## 2. State, Identity & Determinism Contract

| Artifact | Owner | Identity Lifetime | Invalidation / Mutation | Serialization |
|---|---|---|---|---|
| **HDL Sources & Module AST** | `salsa` DB | `FileId` + `ModulePath` | Memoized on file hash | Ephemeral / cache |
| **Logical Mapped Netlist** | `siloom-ir` | Stable `HierName` + per-revision dense `CellId(u32)` / `NetId(u32)` | Rebuilt per dirty module; provenance side-table maps `ObjId → SmallVec<[SpanId]>` | Compact binary / Yosys JSON import |
| **Device Graph (`ChipDb`)** | `siloom-physdb` | Immutable `BelId` / `WireId` / `PipId` | Immutable per `(part, package, speed_grade)` | `rkyv` (pinned `u32` relptrs, little-endian) |
| **Placed & Routed State** | `siloom-place` / `siloom-route` | Bound to `ChipDb` + `NetlistRev` | Mutable SoA + **undo journal** for local moves; chunked CoW for agent forks | Checkpoint (`.slm`) |
| **Incremental STA Cache** | `siloom-sta` | Keyed to `(PhysStateRev, ConstraintsHash)` | Dirty-cone recomputation on committed deltas | Derived (recomputable) |
| **GPU Buffers** | `siloom-place` (GPU) | Phase-local scratch | Uploaded per global-placement pass; never part of snapshots | Never serialized |

### Determinism Contract
* **Clean CPU builds:** Bit-exact identical output for `(netlist, constraints, chipdb, seed, tool_version)`, **independent of CPU thread count**.
* **Incremental CPU builds:** **Replay determinism**—identical output for `(base_checkpoint, edit, constraints, chipdb, seed, tool_version)`. Not required to match a clean build; periodic clean-build comparison bounds QoR drift (forcing full re-place if Fmax/wirelength regresses past threshold).
* **GPU backend:** Excluded from cross-vendor bit-exact determinism (driver/FFT/scatter variance); guaranteed deterministic within a fixed device+driver or bounded QoR variance, with CPU remaining the canonical deterministic reference.

---

## 3. Reuse vs. Build-From-Scratch Boundary

Rule of thumb: **reuse massive/ambiguous specs and reverse-engineered silicon data; build the clean math, hot loops, and shared data structures in Rust—backed by automated oracles.**

### Reuse / Wrap
| Component | Choice | Rationale |
|---|---|---|
| **Gate-1 Frontend & Baseline Synth** | **Yosys (+ABC)** (techmapped JSON with `src` attributes) | Unblocks PnR + STA + physical synthesis on Day 1 while providing an exact QoR baseline. |
| **Full SystemVerilog Frontend (Gate 3)** | **`slang`** (C++ behind a thin boundary) | Full SV-2017/2023 elaboration without spending months on LRM edge cases. |
| **Device & Bitstream Data** | **Himbaechel BBA + Project Apicula (`gowin_pack`)** first; then **IceStorm / Trellis / PrjXray / RapidWright (FPGA Interchange)** | Never re-reverse-engineer silicon. Compile existing databases into `siloom-physdb` (`rkyv`). |
| **Formal Equivalence Oracle** | **`CaDiCaL`** (FFI; pure-Rust fallback for WASM) | Battle-tested SAT solver as the ground-truth verifier for combinational synthesis passes. |
| **Rust Ecosystem Plumbing** | `rayon`, `wgpu`/`cubecl`, `cudarc`, `rkyv`, `salsa`, `egui`, `PyO3`, `wasmtime` | Standard building blocks. |

### Build From Scratch in Rust (Workspace Crates)
| Crate | Responsibility | Verification Oracle |
|---|---|---|
| `siloom-ir` | Separate typed IRs (RTL, AIG, mapped netlist), stable hierarchical IDs, provenance side-table, Yosys JSON importer | Round-trip invariants, structural lints |
| `siloom-physdb` | Tile-deduplicated `rkyv` device DB, `Arch` trait, data-driven legality checker (`archcheck`), Himbaechel BBA & Interchange Cap'n Proto importers | `archcheck` physical legality, graph & timing consistency |
| `siloom-pack` + `arch-gowin` (then `arch-ecp5`, `arch-ice40`, `arch-xc7`) | Per-family packing heuristics (CLB/CLS, carry chains, BRAM/DSP, clocks) + config/bitstream emission (e.g., Gowin JSON/FASM → `gowin_pack`) | Independent `archcheck` + hardware boot/test on real boards |
| `siloom-sta` | Incremental MCMM STA (setup + hold, explicit SDC subset, unconstrained-path reporting, dirty-cone updates) | Arithmetic `<1 ps` regression on matched graphs + per-family timing correlation vs. nextpnr / Gowin / OpenSTA / Vivado |
| `siloom-place` | CPU analytical placer (ePlace/ELFPlace-style) + pluggable `DensitySolver` / `WirelengthGrad` trait for GPU (`wgpu`/`cubecl`/CUDA) + legalizer | `archcheck`, HPWL, routed wirelength, Fmax, runtime |
| `siloom-route` | Deterministic parallel negotiated-congestion A* (PathFinder/router2 with explicit resource ownership / fixed-bin proposal-commit) + hold-time fixing | 0-overlap legality, thread-count-independent hash, critical-path delay |
| `siloom-synth` | Native AIG/MIG optimizer, K-LUT mapper, **in-process physical synthesis loop** (pin swap, cloning, LUT remapping, retiming), optional `egglog` bounded datapath pass | Combinational SAT FEC (`CaDiCaL`), sequential equivalence for retiming, `proptest` fuzzing |
| `siloom-cli` / `siloom-mcp` / `siloom-lsp` / `siloom-ui` | Native CLI, AI-agent MCP server (CoW branches + structured timing/congestion queries), editor LSP, `PyO3`, `wasmtime` DRC plugins, `wgpu`+`egui` viewer (native + static WASM PR reports) | End-to-end board tests, QoR scoreboard, CI wasm32 build check |

---

## 4. Per-Device Support & Verification Contracts

### Primary Hardware Targets: **iCE40 (`iCE40UP5K-SG48`, MCH2022 Badge) & Gowin (GW1N / GW2A / GW5A)**
* **Why iCE40 + Gowin first:** Real physical hardware is on-hand for both!
  * **iCE40 (`iCE40UP5K-SG48`, MCH2022 hacker camp badge):** 5,280 LUTs, simple architecture, tiny chipdb (~1 MB), instant `icepack`/`icetime` oracle, drives RGB LED + ILI9341 LCD + ESP32/RP2040—ideal for Day-1 bringup, fuzzing, and WASM demos.
  * **Gowin (GW1N / GW2A / GW5A):** Native **Himbaechel** uarch (`himbaechel/uarch/gowin`) backed by **Project Apicula** (`gowin_pack`), validating the Himbaechel BBA → `rkyv` pipeline on real boards right away.
* **Per-device contract** (required before declaring any part supported):
  * Exact `part`, `package`, `speed_grade`, and pinned source DB version (IceStorm / Apicula / Himbaechel commit).
  * Explicit list of supported primitives (LUT4, DFF, CARRY/ALU, BRAM/BSRAM, DSP, PLL, IOB) and SDC commands — **fail loudly** on unsupported primitives or constraints (never silently ignore an SDC exception and report timing pass).
  * Independent `archcheck` validator that checks packed/routed output without replaying the packer.
  * Hardware-verified bitstream test (e.g., LED/display/UART/PicoRV32 self-test on physical iCE40 badge and Gowin boards).

### Hardware Target Roadmap
1. **Gate 1 (Primary Hardware):** **Lattice iCE40** (IceStorm `icepack`/`icetime`) & **Gowin GW1N / GW2A / GW5A** (Himbaechel BBA + Apicula `gowin_pack`).
2. **Gate 2 (Broaden Open Targets):** **Lattice ECP5** (direct Trellis importer) + **GateMate** (Himbaechel BBA).
3. **Gate 3 (Commercial Scale):** **Xilinx 7-Series** (PrjXray + Himbaechel) and **UltraScale / UltraScale+** via native Rust **FPGA Interchange Format** reader/writer + offline RapidWright `.dcp` handoff to Vivado `write_bitstream` (gated on a measured Vivado top-K critical-path rank-correlation study).
4. **Gate 4 (Greenfield):** Custom eFPGAs (`FABulous` / `OpenFPGA`).

### Verification Split (No Overclaiming)
Each claim has its own explicit oracle (timeouts/unsupported report **`not verified`**, never pass):
* **Combinational synthesis / LUT mapping:** SAT-based FEC (`CaDiCaL`) with register correspondence.
* **Retiming / sequential transforms:** Bounded/inductive sequential equivalence (explicit reset/init-state contract).
* **Packing & Routing:** Independent `archcheck` + 0-congestion check + determinism hash across thread counts.
* **Incremental STA:** Randomized edit tests asserting `incremental_sta == full_sta` to 0 ps.
* **Bitstream & Hardware:** Vendor/Apicula pack + physical FPGA board self-test.

---

## 5. Dependency-Gated Execution Plan (High-Velocity AI Workflow)

Instead of slow calendar quarters, progress is gated on **falsifiable engineering milestones** so parallel agent tracks can move as fast as the oracles turn green:

### Gate 0: Workspace, Storage-Neutral Traits & Oracle Harness
* Scaffold Cargo workspace with storage-neutral trait interfaces (`DeviceView`, `Arch`, `TimingEngine`, `Packer`, `Placer`, `Router`, `LogicPass`, `DensitySolver`) and commit `Cargo.lock`.
* Curate a **two-family Gate-1 smoke & benchmark corpus** covering both **iCE40 (e.g. `iCE40UP5K-SG48`, CCCamp badge)** and **Gowin (e.g. `GW2A-LV18PG256C8/I7` or `GW1N-LV9QN88C6/I5`)**, starting with one verified end-to-end smoke design per family before expanding to 10–15 designs.
* Build `cargo xtask bench` with canonical FNV-1a/BLAKE3 artifact hashes, real incremental-STA mutation checks (both delay increases and decreases), explicit `"not_verified"` reporting for unavailable external/hardware oracles, and baseline capture against Yosys + `nextpnr-ice40` / `nextpnr-himbaechel`.
* Run two fast **pre-Gate-1 spikes**:
  1. `rkyv` chipdb size + validated load time + neighbor-iteration throughput for iCE40 & Gowin (native + `wasm32`).
  2. Deterministic parallel router prototype on `nextpnr`-placed designs.

### Gate 1: End-to-End Vertical Slice on iCE40 & Gowin Hardware
* `siloom-physdb` (IceStorm → `rkyv` for iCE40, Himbaechel BBA → `rkyv` for Gowin behind `DeviceView`) + lossless `siloom-ir` (Yosys JSON with ports, constants, and `src` spans).
* `siloom-pack` (`PackedDesign` with clusters, fixed I/O, pin bindings) + `arch-ice40` (`.asc` → `icepack`) + `arch-gowin` (Apicula config → `gowin_pack`).
* `siloom-sta` (sink-specific routed-tree delays, explicit SDC subset, fail-closed loop detection, validated against `icetime` / `nextpnr-himbaechel`).
* `siloom-place` (atomic `PhysState` + CPU analytical placer + legalizer) + `siloom-route` (fixed-point deterministic PathFinder/Dijkstra → parallel fixed-bin router).
* **Exit Gate:** Valid bitstreams booting on both physical **iCE40 CCCamp badge** and **Gowin** hardware, 100% independent `archcheck`, bit-exact across thread counts, and **geomean Fmax ≥ 95% of `nextpnr`**.

### Gate 2: Core Differentiators (Parallel Fan-Out)
Once Gate 1's traits and `xtask bench` scoreboard are green, fan out **four parallel tracks**:
* **Track A — Physical Synthesis & Native Mapper (`siloom-synth`):** Native AIG/MIG optimizer + K-LUT mapper (verified by `CaDiCaL` FEC, benchmarked vs. ABC) + live transactional physical synthesis (pin swap, high-fanout cloning, critical-path LUT remapping, retiming).
* **Track B — GPU Analytical Placement (`siloom-place`):** Implement `wgpu`/`cubecl` + CUDA backends behind `DensitySolver`/`WirelengthGrad`; benchmark full-iteration wall-clock (including transfers + legalization) against tuned SIMD CPU on large designs (GW5A / XC7 / UltraScale+ IF).
* **Track C — Multi-Arch & Commercial Scale:** Add `arch-ecp5`/`arch-ice40` + Xilinx 7-Series + Rust FPGA Interchange Format reader/writer with a Vivado timing-correlation calibration harness.
* **Track D — AI-Native & Product Layer:** `slang` → `siloom-ir` lowering, `siloom-mcp` (structured timing/congestion queries + CoW branching), `siloom-lsp` (source-mapped diagnostics), `PyO3` bindings, `wasmtime` DRC plugins, and `wgpu`+`egui` viewer (native + static WASM PR reports).

---

## 6. Multi-Agent Parallelization Architecture

With frozen trait boundaries and `cargo xtask bench` as an objective oracle, Siloom is designed to be built by **parallel autonomous agents** without merge chaos:

### Topology: 1 Coordinator + Isolated Worktree Workers + Shared Oracle
* **Coordinator (Main Thread):** Owns `plan.md`, trait definitions in `siloom-core`/`siloom-ir`, integration merges, and gate sign-off. Never writes deep algorithm code while workers are active—focuses on unblocking interfaces and resolving cross-crate contract changes.
* **Parallel Workers (Each in its own Git Worktree):** Every crate has a strict ownership boundary so agents never edit the same files:

```text
                    ┌──────────────────────────┐
                    │   Coordinator + xtask    │
                    │  (Traits, Oracle, Merge) │
                    └────────────┬─────────────┘
       ┌─────────────┬───────────┼───────────┬─────────────┐
       ▼             ▼           ▼           ▼             ▼
  [Worker 1]    [Worker 2]  [Worker 3]  [Worker 4]    [Worker 5]
  siloom-physdb siloom-sta  siloom-pack siloom-place  siloom-route
  (BBA→rkyv +   (SDC + inc  (arch-gowin (CPU→GPU      (parallel A*
   archcheck)    timing)     + bitgen)   analytical)   + hold fix)
```

### Rules That Keep Parallel Agents Fast and Clean
1. **Freeze traits before fanning out:** Workers code against `siloom-ir` and `siloom-physdb` traits + mock/fixture chipdbs. Any trait change goes through a quick coordinator PR first.
2. **Every worker ships with its own local oracle:**
   * `siloom-sta` worker runs `incremental_sta == full_sta` fuzz tests + `nextpnr` diff tests.
   * `siloom-pack` worker runs `archcheck` + `gowin_pack` round-trip tests.
   * `siloom-place` / `siloom-route` workers run `xtask bench --fast` (checking legality, determinism across `1` vs `8` threads, and Fmax/wirelength deltas).
   * `siloom-synth` worker runs `CaDiCaL` FEC on every pass + `proptest` random circuits.
3. **Cross-model review on merge gates:** Use a separate model (e.g., Claude Fable / GPT Astra) strictly as a read-only reviewer on trait/architecture PRs and before promoting a gate—not on every tiny commit.
4. **Hill-climbing loop for QoR:** Once Gate 1 passes, dedicate autonomous optimization agents to `siloom-place`, `siloom-route`, and `siloom-synth` where each agent proposes a change, runs `cargo xtask bench`, and only keeps commits that strictly improve the Pareto frontier (Fmax, LUTs, runtime) with 100% oracle pass.
