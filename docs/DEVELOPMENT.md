# Development and CI

## Crate map

| Crate | Layer | Responsibility |
| --- | --- | --- |
| `siloom-ir` | Leaf IR | Typed netlist IR, string interning, hierarchical IDs, HDL source provenance, Yosys JSON import |
| `siloom-board` | Core | Board-aware electrical and PCB preflight checker (Tang Nano 9K, MCH2022, custom TOML profiles, explicit `unchecked` reporting) |
| `siloom-physdb` | Core | Storage-neutral `DeviceView` and `Arch` traits, `ChipDb`, `TileBelIndex`, independent `archcheck` legality validator |
| `siloom-archive` | Core | Zero-copy `rkyv` `.slmar` binary device archive |
| `siloom-sta` | Core | Incremental setup and hold STA, SDC subset, and HDL `file:line:col` provenance |
| `siloom-synth` | Core | `TechLibrary`, AIG LUT mapper, combinational equivalence oracle, and generic primitive cells (`siloom_synth::generic`); depends only on `siloom-ir` |
| `siloom-frontend` | Core | Pure-Rust SystemVerilog/Verilog frontend (`svlang`) lowering to generic cells, with optional block-RAM and DSP macro inference |
| `siloom-pack` | Core | `Packer` and `BitstreamEmitter` traits plus mock packer |
| `siloom-place` | Core | Dense `PhysState`, transactional undo journal, analytical and timing-driven placement |
| `siloom-route` | Core | Deterministic negotiated-congestion A* router (`RouterCtx`) and parallel disjoint-batch routing |
| `siloom-gpu` | Core | Optional CUDA acceleration (`--features gpu`) for uncached tile routing lookahead tables with CPU fallback |
| `siloom-flow` | Core | PnR and STA orchestration (`Effort::Fast` / `Default` / `High`), physical synthesis (LUT pin swapping, critical-cone remapping), and the arch conformance harness |
| `siloom-verify` | Core | Independent post-emit functional equivalence verifier with zero `siloom-arch-*` dependencies |
| `siloom-prove` | Core | Formal RTL assertion prover (`siloom prove`) and module equivalence differ (`siloom diff`) |
| `siloom-report` | Core | Offline single-file HTML/SVG floorplan, timing-path, and congestion report |
| `siloom-arch-*` | Arch | Family-specific device DB, timing and legality `Arch`, packer, and emitter (`ice40`, `gowin`, experimental `interchange`) |
| `siloom-cli` | App | `siloom` binary plus shared compile pipeline (`siloom_cli::compile`) and target presets (`siloom_cli::targets`) |
| `siloom-testkit` | Dev | Shared helpers for tests, benchmarks, and `xtask` |
| `xtask` | Tooling | Workspace hygiene (`check-workspace`), QoR and determinism benchmarks (`bench`), hardware self-test host (`hw-selftest`), full CI gate (`ci`) |

## Common commands

```bash
cargo xtask ci                       # Local CI gate: fmt, clippy (-D warnings), test, doc, check-workspace, bench --fast, hw-selftest --dry-run (see .github/workflows/ci.yml for deny, real-device-e2e, fuzz, verus, and kani jobs)
cargo xtask check-workspace          # Verify manifest inheritance, crate layering, and unsafe_code quarantine
cargo xtask bench                    # Synthetic stress QoR, archcheck, 1T vs 4T determinism, and incremental-STA oracle
cargo xtask bench --fast             # Fast synthetic subset (used by CI)
cargo xtask bench --real             # Real iCE40 UP5K/HX8K + Gowin GW1N-9C QoR and stage-timing suite (add --compare-nextpnr)
cargo xtask bench --real --update-baseline   # Record intended QoR changes in benchmarks/qor_baseline.json
cargo bench --workspace              # Hot-loop microbenchmarks (router A*, placer, incremental STA, AIG mapper)
cargo xtask miri                     # Run Miri (-Zmiri-tree-borrows) on siloom-archive
cargo xtask fuzz --smoke             # 10 s smoke run across all 11 libFuzzer harnesses in fuzz/

# Workspace tests with real-device databases required (CI requires them).
# PicoRV32 also needs nextpnr's ice40/smoketest/attosoc (set SILOOM_ATTOSOC_DIR or check out nextpnr beside this repo).
nix-shell --run 'SILOOM_REQUIRE_REAL_DB=1 cargo test --workspace --release'
```

## Building the book locally

```bash
mdbook build docs/book
mdbook serve docs/book --open
```

## QoR baseline

`cargo xtask bench` (with and without `--real`) compares cell count, wirelength, routing PIPs, slack, and Fmax of every benchmark design against [benchmarks/qor_baseline.json](../benchmarks/qor_baseline.json) and fails on a difference in either direction. A change that intentionally moves QoR updates the file with `--update-baseline` so the effect is visible in review. Designs synthesized by Yosys during the run (`external_synthesis`) may improve freely, fail only when they regress past a tolerance, and are not rewritten by `--update-baseline` while passing.

## Hardware release gate

- **Tang Nano 9K UART + BSRAM self-test** ([benchmarks/hw_selftest/](../benchmarks/hw_selftest/README.md)): synthesizable SystemVerilog challenge-response gate compiled with `siloom gowin --sv` and verified by `cargo xtask hw-selftest` (`--dry-run` in CI, `--port /dev/ttyUSB*` on hardware).

## Workspace invariants

Write production code and repository tooling in Rust. Put development commands in `xtask` and keep HDL fixtures and board constraints in their native formats. `cargo xtask check-workspace` rejects Python and shell scripts. Tests and benchmarks may invoke external reference tools such as Yosys, Apycula, and Gowin Education.

- **Determinism:** `std::collections::HashMap` and `HashSet` are denied via `clippy.toml`; use `BTreeMap`/`BTreeSet` or `rustc_hash::FxHashMap`/`FxHashSet`.
- **Layering:** Core crates (everything except `siloom-cli`, `xtask`, and `siloom-arch-*`) must never depend on `siloom-arch-*`; architecture crates must not depend on each other or on the frontend; `siloom-physdb` and `siloom-synth` depend only on `siloom-ir`, and `siloom-testkit` depends only on `siloom-ir` and `siloom-physdb`.
- **Safety:** `unsafe_code = "deny"` workspace-wide; exceptions are confined to `siloom-archive` and `siloom-gpu`.
- **Library cleanliness:** `print_stdout`, `print_stderr`, and `dbg_macro` are denied workspace-wide.
