# Siloom

Pure-Rust FPGA synthesis, placement, routing, static timing analysis (STA), and offline visual reporting.

Siloom is designed for deterministic, parallel, architecture-neutral FPGA place-and-route with a clean core/architecture split, zero-copy binary device archives, incremental STA, and built-in floorplan/timing reporting.

## Supported Targets & Status

| Target | Crate | Status | Inputs / Outputs |
|---|---|---|---|
| Synthetic Mock Grid | `siloom-physdb` | Synthetic test device | Synthetic netlist -> `archcheck` + STA |
| Lattice iCE40 (HX/LP/UP5K) | `siloom-arch-ice40` | Active | Pure-Rust SystemVerilog (`--sv`) or Yosys JSON + IceStorm `chipdb-*.txt` (optional `.slmar` cache) + `.pcf` + `.sdc` -> `.asc` and/or native SPI `.bin` (hard primitives: `SB_GB*`, `SB_RAM40_4K*`, `SB_SPRAM256KA`, `SB_MAC16`, `SB_PLL40_*`, `SB_HFOSC`/`LFOSC`) |
| Gowin (GW1N / GW2A / GW5A) | `siloom-arch-gowin` | Active | Pure-Rust SystemVerilog (`--sv`) or Yosys JSON + Apycula `.msgpack.xz` / `.gwdb` + `.cst` + `.sdc` -> `gowin_pack` PNR JSON or native `.fs` for supported Gowin configurations |
| FPGA Interchange (Xilinx) | `siloom-arch-interchange` | Experimental (library only, synthetic devices; not in the CLI) | Siloom-specific Cap'n Proto device layout + `.xdc` -> PhysicalNetlist JSON. The layout is not the upstream `DeviceResources` schema. |

Long-term goals and the original design rationale are in [docs/vision.md](docs/vision.md).

### Native configuration output

`ice40 --bin` writes a single warmboot-enabled image at the low SPI clock rate. With `--verify`, Siloom independently decodes that image and checks the CRC, routing, tile configuration and RAM contents. `verify ice40 --bin` accepts the same format. `gowin --fs` writes uncompressed frames. Both flags work alone or with the existing text output. Neither invokes an external packer. `gowin --fs --verify` checks the FS commands, CRCs, checksum, and every decoded bit against the resolved fuse grid. It checks logical equivalence using routed JSON. That second check does not independently reconstruct circuit behavior from fuses.

With `--archive cache.slmar`, only `--fs` builds or opens `cache.slmar.gwfuses`. The sidecar stores configuration tables separately from the routing graph. A changed database or corrupt cache triggers a rebuild. Rust callers can keep a `FrameCache` across `GowinConfig::fs_incremental` calls to reuse unchanged frames. This still produces a full image, not a partial programming command.

The experimental FS writer accepts the following Apycula `.msgpack.xz` files. It checks the revision before synthesis because fuse numbers vary across database versions.

| Device | Database | Native coverage |
|---|---|---|
| GW1N-9C | 0.36 or development `925206b` | Logic, carry chains, LVCMOS pads, RAM16SDP4, initialized SDP RAM with equal port widths, static rPLL |
| GW2A-18C | Development `925206b` | DDR3 PHY, DHCEN clock enables, wide SDP RAM, differential SSTL15 pads and dual-purpose configuration pins |
| GW5A-25A | 0.36 or development `925206b` | Logic, register input selection, LVCMOS pads, transposed frames. No PLL slots or BSRAM |

For GW2A designs that reuse configuration pins after boot, specify the pins explicitly. NORbert on the Tang Primer 20K uses `--config-gpio mspi,sspi,done,ready` with `--fs`. The option affects only the native image. If you also emit JSON, pass the corresponding GPIO options to `gowin_pack` when comparing images.

Unsupported resources and database revisions return errors. Use `--pnr-json` without `--fs` for other targets. The native writer sets the direct register input select for `OF -> DI` routes, which stock 0.36 omits. The real-device tests compare complete images and check that correction against the device tables. No hardware validation is implied by a matching image.

## Architecture & Crate Map

| Crate | Layer | Responsibility |
|---|---|---|
| `siloom-ir` | Leaf IR | Typed netlist IR, string interning, hierarchical IDs, HDL source provenance, Yosys JSON import |
| `siloom-board` | Core | Board-aware electrical & PCB preflight checker (Tang Nano 9K, MCH2022, custom TOML profiles, explicit `unchecked` reporting) |
| `siloom-physdb` | Core | Storage-neutral `DeviceView` & `Arch` traits, `ChipDb`, `TileBelIndex`, independent `archcheck` legality validator |
| `siloom-archive` | Core | Zero-copy `rkyv` `.slmar` binary device archive |
| `siloom-sta` | Core | Incremental setup + hold STA, expanded SDC subset (`create_clock`, `create_generated_clock`, `set_input/output_delay`, `set_clock_groups`, `set_false_path`, `set_multicycle_path`), and HDL `file:line:col` provenance |
| `siloom-synth` | Core | `TechLibrary`, AIG LUT mapper, combinational equivalence oracle, and the generic primitive cell set (`siloom_synth::generic`); depends only on `siloom-ir` |
| `siloom-frontend` | Core | Pure-Rust SystemVerilog/Verilog frontend (`svlang`) lowering to generic cells; optional block-RAM/DSP inference emits generic `$siloom_sdp_ram`, `$siloom_dist_ram` and `$siloom_mul` macro cells, which the Gowin packer lowers |
| `siloom-pack` | Core | `Packer` & `BitstreamEmitter` traits plus mock packer |
| `siloom-place` | Core | Dense `PhysState`, transactional moves, analytical + timing-driven placement |
| `siloom-route` | Core | Deterministic negotiated-congestion A* router (`RouterCtx`), parallel disjoint-batch routing |
| `siloom-flow` | Core | Reusable PnR + STA orchestration (`Effort::Fast` / `Default` / `High`), physical synthesis (LUT pin swapping, critical-cone remapping), and the arch conformance harness (`conformance` feature, for tests) |
| `siloom-verify` | Core | Independent post-emit functional equivalence verifier (decodes iCE40 `.asc` / `.bin` & Gowin PNR JSON back to canonical netlists and checks with `ConeEquivOracle`) |
| `siloom-report` | Core | Offline single-file HTML report with design summary, timing paths, and congestion |
| `siloom-arch-*` | Arch | Family-specific device DB, timing/legality `Arch`, packer, and emitter (`ice40`, `gowin`, experimental `interchange`) |
| `siloom-cli` | App | `siloom` binary, plus a small library (`siloom_cli::targets`) with the per-architecture frontend presets shared by tests and `xtask` |
| `siloom-testkit` | Dev | Helpers shared by tests, benches and `xtask` (device-database discovery, netlist builders, bench timing) |
| `xtask` | Tooling | Workspace hygiene (`check-workspace`), QoR/determinism benchmarks (`bench`), hardware self-test host (`hw-selftest`), full CI gate (`ci`) |

## Reusing routing lookahead

Siloom automatically caches device archives and routing delay fields under `$XDG_CACHE_HOME/siloom` or `~/.cache/siloom`. It recomputes missing or damaged entries and can run without a writable cache. Use `--archive PATH` to manage a specific device archive yourself. Siloom does not evict old entries. Remove unused cache directories to reclaim space. See [large-design benchmarks](benchmarks/README.md#large-gowin-designs).

## Optional CUDA routing lookahead

Build with `cargo build --release -p siloom-cli --features gpu` to try CUDA automatically for uncached tile delay tables. Missing driver or NVRTC libraries, or a failed GPU computation, cause a CPU fallback. To check parity on an NVIDIA machine without accepting fallback, run `SILOOM_REQUIRE_GPU=1 cargo test -p siloom-route --features gpu gpu_tile_lookahead`.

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
  --asc out.asc --bin out.bin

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
  --pnr-json out_pnr.json --fs out.fs

# Standalone board electrical preflight
cargo run -p siloom-cli -- preflight --board tangnano9k --cst benchmarks/gowin_smoke/tangnano9k.cst

# Standalone post-emit verification against a pre-PnR Yosys JSON netlist
cargo run -p siloom-cli -- verify ice40 --json design.json --asc out.asc --chipdb path/to/chipdb-5k.txt --pcf pins.pcf
cargo run -p siloom-cli -- verify gowin --json design.json --pnr-json out_pnr.json
```

Options shared by `ice40` and `gowin`: `--json` or `--sv`/`-f`/`-F` (+ `--top`), `--sdc`, `--archive <cache.slmar>`, `--board`, `--report-timing <N>`, `--html-report <path>`, `--verify`, `--effort fast|default|high`, `--threads <N>`. Run `siloom <command> --help` for the full list.

Siloom maps RTL automatically and preserves technology-mapped JSON. `--verify` checks RTL mapping as well as the emitted design. Default and high effort try physical remapping of critical RTL cones. Fast skips this pass. Gowin compares direct and buffered routes for eligible clocks and keeps the better result.

For native `--fs` builds of the Tang Primer 20K (`GW2A-LV18PG256C8/I7`), Siloom tries LW0 and LW1 for the largest eligible registered enable after placement. All 64 to 256 loads must be DFF0 enables in the characterized left regions. Siloom keeps fabric routing unless a legal alternative improves timing or resource use without worsening timing violations. Requesting `--pnr-json` keeps fabric routing because external packers do not model these links. See [the hardware probes](benchmarks/README.md#gowin-long-wire-characterization).

With `APYCULA_DIR` pointing at the directory containing `GW1N-9C.msgpack.xz`, the Tang Nano 9K profile supplies the part and database name:

```sh
siloom gowin --board tang-nano-9k --sv benchmarks/gowin_smoke/inv_and.v \
  --cst benchmarks/gowin_smoke/tangnano9k.cst --fs inv_and.fs --verify
```

### Timing in CI

Add `--timing-policy strict --timing-json timing.json` to either target. Strict mode exits unsuccessfully before writing the ASC or PNR JSON if setup or hold slack is negative, a clock target is unmatched, or a capture endpoint is unconstrained. Existing configuration files remain untouched. Include output delays in the SDC: a clock alone does not constrain output ports.

The default `--timing-policy report` warns and continues. Both modes write the same requested JSON summary before applying the policy. It includes `wns_ps`, `whs_ps`, `fmax_mhz`, `clock_domains`, `derived_clocks`, `unmatched_clocks`, `unconstrained_endpoints` and `violations`. Strict mode evaluates the STA results. It does not certify that every delay in the device model was characterized.

### Device databases

- **iCE40**: IceStorm `chipdb-*.txt` (e.g. `share/icebox/chipdb-5k.txt` from an IceStorm install).
- **Gowin**: an Apycula `<family>.msgpack.xz` (shipped inside the `apycula` Python package) or a `.gwdb` text DB.

`nix-shell` (see `shell.nix`) provides IceStorm, Apycula, Yosys, nextpnr and Icarus Verilog. The real-device tests and `cargo xtask bench --real` find the databases automatically; see [benchmarks/README.md](benchmarks/README.md) for the lookup order and the `SILOOM_*` environment variables.

### Hardware Release Gate

- **Tang Nano 9K UART + BSRAM self-test** ([benchmarks/hw_selftest/](benchmarks/hw_selftest/README.md)): synthesizable SystemVerilog challenge-response gate verified through `siloom gowin --sv`, with a pure-Rust host verifier (`cargo xtask hw-selftest --dry-run` for CI, `--port /dev/ttyUSB*` for live board testing).

### Visual Reports & Analysis (`siloom-report`)

`siloom-report` is a core library crate (no `siloom-arch-*` dependencies). Its `render_html_report` writes a self-contained offline HTML/SVG floorplan report with a design summary, timing paths with HDL provenance spans, and per-tile congestion.

## Development & CI

```bash
cargo xtask ci                       # Full gate: fmt, clippy (-D warnings), test, doc, check-workspace, bench --fast, hw-selftest --dry-run
cargo xtask check-workspace          # Verify manifest inheritance, crate layering, and unsafe_code quarantine
cargo xtask bench                    # Synthetic stress QoR, archcheck, 1T vs 4T determinism, and incremental-STA oracle
cargo xtask bench --fast             # Fast synthetic subset (used by CI)
cargo xtask bench --real             # Real iCE40 UP5K/HX8K + Gowin GW1N-9C QoR & stage-timing suite, incl. PicoRV32 on both (add --compare-nextpnr)
cargo xtask bench --real --update-baseline   # Record intended QoR changes in benchmarks/qor_baseline.json (without --real: the synthetic suite)
cargo bench --workspace              # Hot-loop microbenchmarks (router A*, placer, incremental STA, AIG mapper)

# Workspace tests with the real-device tests required (they skip without device databases; CI requires them).
# The PicoRV32 test also needs nextpnr's ice40/smoketest/attosoc: set SILOOM_ATTOSOC_DIR or check out nextpnr next to this repo.
nix-shell --run 'SILOOM_REQUIRE_REAL_DB=1 cargo test --workspace --release'
```

### QoR Baseline

`cargo xtask bench` (with and without `--real`) compares the size, wirelength, routing PIPs, slack and Fmax of every benchmark design with [benchmarks/qor_baseline.json](benchmarks/qor_baseline.json) and fails on a difference, in either direction. A change that moves QoR updates the file with `--update-baseline`, so the effect is visible in review. A design that Yosys synthesizes during the run (`external_synthesis`) depends on the Yosys version: it may improve freely, fails only when Fmax, size or routing get worse than a tolerance, and is not rewritten by `--update-baseline` while it passes.

### Workspace Invariants

Write production code and repository tooling in Rust. Put development commands in `xtask` and keep HDL fixtures and board constraints in their native formats. `cargo xtask check-workspace` rejects Python and shell scripts. Tests and benchmarks may invoke external reference tools such as Yosys, Apycula and Gowin Education.

- **Determinism**: `std::collections::HashMap` and `HashSet` are denied via `clippy.toml`; use `BTreeMap`/`BTreeSet` or `rustc_hash::FxHashMap`/`FxHashSet`.
- **Layering**: Core crates (everything except `siloom-cli`, `xtask`, and `siloom-arch-*`) must never depend on `siloom-arch-*`; architecture crates must not depend on each other or on the frontend; `siloom-physdb`, `siloom-synth` and `siloom-testkit` depend only on `siloom-ir`.
- **Safety**: `unsafe_code = "deny"` workspace-wide; exceptions are confined to `siloom-archive` and `siloom-gpu`.
- **Library cleanliness**: `print_stdout`, `print_stderr`, and `dbg_macro` are denied workspace-wide.

## License

Dual-licensed under `Apache-2.0 OR MIT`.
