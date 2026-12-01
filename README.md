# Siloom

Pure-Rust FPGA synthesis, placement, routing, static timing analysis (STA), and offline visual reporting.

Siloom is designed for deterministic, parallel, architecture-neutral FPGA place-and-route with a clean core/architecture split, zero-copy binary device archives, incremental STA, and built-in floorplan/timing reporting.

## Supported Targets & Status

| Target | Crate | Status | Inputs / Outputs |
|---|---|---|---|
| Synthetic Mock Grid | `siloom-physdb` | Active (CI oracle) | Synthetic netlist -> `archcheck` + STA |
| Lattice iCE40 (HX/LP/UP5K) | `siloom-arch-ice40` | Active | Pure-Rust SystemVerilog (`--sv`) or Yosys JSON + IceStorm `chipdb-*.txt` (optional `.slmar` cache) + `.pcf` + `.sdc` -> `.asc` (hard primitives: `SB_GB*`, `SB_RAM40_4K*`, `SB_SPRAM256KA`, `SB_MAC16`, `SB_PLL40_*`, `SB_HFOSC`/`LFOSC`) |
| Gowin (GW1N / GW2A / GW5A) | `siloom-arch-gowin` | Active | Pure-Rust SystemVerilog (`--sv`) or Yosys JSON + Apycula `.msgpack.xz` / `.gwdb` + `.cst` + `.sdc` -> `gowin_pack` PNR JSON |

## Architecture & Crate Map

| Crate | Layer | Responsibility |
|---|---|---|
| `siloom-ir` | Leaf IR | Typed netlist IR, string interning, hierarchical IDs, HDL source provenance, Yosys JSON import |
| `siloom-board` | Core | Board-aware electrical & PCB preflight checker (Tang Nano 9K, MCH2022, custom TOML profiles, explicit `unchecked` reporting) |
| `siloom-physdb` | Core | Storage-neutral `DeviceView` & `Arch` traits, `ChipDb`, `TileBelIndex`, independent `archcheck` legality validator |
| `siloom-archive` | Core | Zero-copy `rkyv` + `memmap2` `.slmar` binary device archive (sole crate allowed `unsafe_code`) |
| `siloom-sta` | Core | Incremental setup + hold STA, expanded SDC subset (`create_clock`, `create_generated_clock`, `set_input/output_delay`, `set_clock_groups`, `set_false_path`, `set_multicycle_path`), and HDL `file:line:col` provenance |
| `siloom-synth` | Core | AIG LUT mapper, combinational equivalence oracle, physical LUT pin swapper & remapper |
| `siloom-frontend` | Core | Vendor-neutral pure-Rust SystemVerilog/Verilog frontend (`svlang`) |
| `siloom-pack` | Core | `Packer` & `BitstreamEmitter` traits plus mock packer |
| `siloom-place` | Core | Dense `PhysState`, transactional moves, analytical + timing-driven placement |
| `siloom-route` | Core | Deterministic negotiated-congestion A* router (`RouterCtx`), parallel disjoint-batch routing |
| `siloom-flow` | Core | Reusable PnR + STA orchestration (`Effort::Fast` / `Default` / `High`) and arch conformance harness |
| `siloom-verify` | Core | Independent post-emit functional equivalence verifier (decodes iCE40 `.asc` & Gowin PNR JSON back to canonical netlists and checks with `ConeEquivOracle`) |
| `siloom-report` | Core | Structured design/timing/congestion analysis, transactional what-if moves, and offline single-file HTML report generator |
| `siloom-arch-*` | Arch | Family-specific device DB, timing/legality `Arch`, packer, and emitter (`ice40`, `gowin`) |
| `siloom-cli` | Bin | `siloom` CLI wiring core flow, verification, preflight, HTML reports, and all architecture crates |
| `xtask` | Tooling | Workspace hygiene (`check-workspace`), QoR/determinism benchmarks (`bench`), full CI gate (`ci`) |

## Quickstart

### Build & Run CLI

```bash
# Synthetic mock-grid end-to-end smoke flow
cargo run -p siloom-cli -- mock

# Lattice iCE40 (Yosys JSON or --sv + IceStorm chipdb + PCF -> ASC)
cargo run -p siloom-cli -- ice40 \
  --chipdb path/to/chipdb-5k.txt \
  --sv top.sv \
  --pcf pins.pcf \
  --sdc timing.sdc \
  --speed up5k \
  --board mch2022 \
  --report-timing 5 \
  --verify \
  --asc out.asc

# Gowin with pure-Rust SystemVerilog frontend (--sv), board preflight, and HTML report
cargo run -p siloom-cli -- gowin \
  --db path/to/GW1N-9C.msgpack.xz \
  --part GW1NR-LV9QN88PC6/I5 \
  --sv top.sv \
  --cst board.cst \
  --sdc timing.sdc \
  --board tangnano9k \
  --report-timing 5 \
  --html-report report.html \
  --pnr-json out_pnr.json

# Standalone board electrical preflight and post-emit verification
cargo run -p siloom-cli -- preflight --board tangnano9k --cst benchmarks/gowin_smoke/tangnano9k.cst
cargo run -p siloom-cli -- verify gowin --json benchmarks/gowin_smoke/inv_and.json --pnr-json benchmarks/gowin_smoke/inv_and_siloom_pnr.json
```

Common optimization flags on `ice40` and `gowin`: `--opt`, `--verify-opt`, `--phys-remap`, `--effort fast|default|high`, `--threads <N>`, `--report-timing <N>`, `--html-report <path>`.

### Hardware Release Gate

- **Tang Nano 9K UART + BSRAM self-test** ([benchmarks/hw_selftest/](benchmarks/hw_selftest/README.md)): synthesizable SystemVerilog challenge-response gate verified through `siloom gowin --sv`, with a pure-Rust host verifier (`cargo xtask hw-selftest --dry-run` for CI, `--port /dev/ttyUSB*` for live board testing).

### Visual Reports & Analysis (`siloom-report`)

`siloom-report` is a core library crate (no `siloom-arch-*` dependencies) providing structured design summaries, timing reports with HDL provenance spans, per-tile congestion maps, transactional speculative `what_if_move` evaluation, and self-contained offline HTML/SVG floorplan reports.

## Development & CI

```bash
cargo xtask ci                       # Full gate: fmt, clippy (-D warnings), test, doc, check-workspace, bench --fast
cargo xtask check-workspace          # Verify manifest inheritance, core/arch layering, and unsafe_code quarantine
cargo xtask bench                    # Synthetic stress QoR, archcheck, 1T vs 4T determinism, and incremental-STA oracle
cargo xtask bench --fast             # Fast synthetic subset (used by CI)
cargo xtask bench --real             # Real iCE40 UP5K + Gowin GW1N-9C QoR & stage-timing suite (add --compare-nextpnr)
cargo bench --workspace              # Hot-loop microbenchmarks (router A*, placer, incremental STA, AIG mapper)
```

### Workspace Invariants

- **Determinism**: `std::collections::HashMap` and `HashSet` are denied via `clippy.toml`; use `BTreeMap`/`BTreeSet` or `rustc_hash::FxHashMap`/`FxHashSet`.
- **Layering**: Core crates (everything except `siloom-cli`, `xtask`, and `siloom-arch-*`) must never depend on `siloom-arch-*`.
- **Safety**: `unsafe_code = "deny"` workspace-wide; only `crates/siloom-archive/src/lib.rs` is permitted to allow `unsafe_code`.
- **Library cleanliness**: `print_stdout`, `print_stderr`, and `dbg_macro` are denied workspace-wide.

## License

Dual-licensed under `Apache-2.0 OR MIT`.
