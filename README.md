# Siloom

Pure-Rust FPGA synthesis, placement, routing, static timing analysis (STA), and AI-native MCP tooling.

Siloom is designed for deterministic, parallel, architecture-neutral FPGA place-and-route with a clean core/architecture split, zero-copy binary device archives, incremental STA, and built-in visual/agentic inspection.

## Supported Targets & Status

| Target | Crate | Status | Inputs / Outputs |
|---|---|---|---|
| Synthetic Mock Grid | `siloom-physdb` | Active (CI oracle) | Synthetic netlist -> `archcheck` + STA |
| Lattice iCE40 | `siloom-arch-ice40` | Active | Yosys JSON + IceStorm `chipdb-*.txt` (optional `.slmar` cache via `--archive`) + `.pcf` + `.sdc` -> `.asc` |
| Gowin (GW1N / GW2A / GW5A) | `siloom-arch-gowin` | Active | Pure-Rust SystemVerilog (`--sv`) or Yosys JSON + Apycula `.msgpack.xz` / `.gwdb` + `.cst` + `.sdc` -> `gowin_pack` PNR JSON |
| FPGA Interchange | `siloom-arch-interchange` | Active | Interchange device / netlist interchange schema |

## Architecture & Crate Map

| Crate | Layer | Responsibility |
|---|---|---|
| `siloom-ir` | Leaf IR | Typed netlist IR, string interning, hierarchical IDs, HDL source provenance, Yosys JSON import |
| `siloom-physdb` | Core | Storage-neutral `DeviceView` & `Arch` traits, `ChipDb`, `TileBelIndex`, independent `archcheck` legality validator |
| `siloom-archive` | Core | Zero-copy `rkyv` + `memmap2` `.slmar` binary device archive (sole crate allowed `unsafe_code`) |
| `siloom-sta` | Core | Incremental sink-specific STA, SDC clock subset, derived clocks, criticality propagation |
| `siloom-synth` | Core | AIG LUT mapper, combinational equivalence oracle, physical LUT pin swapper & remapper |
| `siloom-frontend` | Core | Vendor-neutral pure-Rust SystemVerilog/Verilog frontend (`svlang`) |
| `siloom-pack` | Core | `Packer` & `BitstreamEmitter` traits plus mock packer |
| `siloom-place` | Core | Dense `PhysState`, transactional moves, analytical + timing-driven placement |
| `siloom-route` | Core | Deterministic negotiated-congestion A* router (`RouterCtx`), parallel disjoint-batch routing |
| `siloom-flow` | Core | Reusable PnR + STA orchestration (`Effort::Fast` / `Default` / `High`) |
| `siloom-mcp` | Core + Bin | Stdio JSON-RPC 2.0 MCP server (`siloom-mcp`) & offline single-file HTML report generator |
| `siloom-arch-*` | Arch | Family-specific device DB, timing/legality `Arch`, packer, and emitter (`ice40`, `gowin`, `interchange`) |
| `siloom-cli` | Bin | `siloom` CLI wiring core flow + architecture crates |
| `xtask` | Tooling | Workspace hygiene (`check-workspace`), QoR/determinism benchmarks (`bench`), full CI gate (`ci`) |

## Quickstart

### Build & Run CLI

```bash
# Synthetic mock-grid end-to-end smoke flow
cargo run -p siloom-cli -- mock

# Lattice iCE40 (Yosys JSON + IceStorm chipdb + PCF -> ASC)
cargo run -p siloom-cli -- ice40 \
  --chipdb path/to/chipdb-5k.txt \
  --json design.json \
  --pcf pins.pcf \
  --sdc timing.sdc \
  --asc out.asc

# Gowin with pure-Rust SystemVerilog frontend (--sv)
cargo run -p siloom-cli -- gowin \
  --db path/to/GW1NR-9C.msgpack.xz \
  --part GW1NR-LV9QN88PC6/I5 \
  --sv top.sv \
  --cst board.cst \
  --sdc timing.sdc \
  --pnr-json out_pnr.json
```

Common optimization flags on `ice40` and `gowin`: `--opt`, `--verify-opt`, `--phys-remap`, `--effort fast|default|high`, `--threads <N>`.

### MCP Server & Visual Reports (`siloom-mcp`)

`siloom-mcp` speaks newline-delimited JSON-RPC 2.0 (MCP `2025-06-18`) over stdio. Because `siloom-mcp` is a core crate (no `siloom-arch-*` dependencies), the standalone binary serves a deterministic clock-constrained mock pipeline with HDL provenance spans. Embedders with real architecture crates can construct `siloom_mcp::McpServer::new(Design::new(...)?)` directly in Rust.

```bash
cargo build -p siloom-mcp
./target/debug/siloom-mcp
```

Example MCP client configuration:

```json
{
  "mcpServers": {
    "siloom": {
      "command": "/path/to/siloom/target/debug/siloom-mcp"
    }
  }
}
```

Available tools:

| Tool | Purpose |
|---|---|
| `siloom_design_summary` | Cell/net counts, BEL utilization by kind, tile grid dimensions, HPWL, and headline WNS/TNS/Fmax |
| `siloom_timing_report` | WNS, endpoint TNS (sum of negative slacks across the selected constrained endpoint population), Fmax, and top-N critical paths with cell/net delays & provenance spans |
| `siloom_congestion_map` | Per-tile fabric wire utilization, overused wires, top congested tiles & nets, and optional row-major grid |
| `siloom_what_if_move` | Transactional speculative cell move(s) + incremental reroute + STA on a cloned state; returns HPWL/WNS/TNS/Fmax deltas and never mutates the base design (`committed: false`) |
| `siloom_render_html_report` | Self-contained offline HTML report (inline SVG tile grid, BEL heatmap, congestion overlay, interactive critical-path table; zero external URLs) |

Example stdio session (one JSON object per line):

```bash
printf '%s\n' \
  '{"jsonrpc":"2.0","id":1,"method":"initialize","params":{"protocolVersion":"2025-06-18","clientInfo":{"name":"cli","version":"0.1"},"capabilities":{}}}' \
  '{"jsonrpc":"2.0","method":"notifications/initialized"}' \
  '{"jsonrpc":"2.0","id":2,"method":"tools/call","params":{"name":"siloom_design_summary","arguments":{}}}' \
  | cargo run -q -p siloom-mcp
```

To save the self-contained HTML report locally, call `siloom_render_html_report` and write `result.structuredContent.html` to a `.html` file (for example with `jq -r '.result.structuredContent.html' > report.html`).

## Development & CI

```bash
cargo xtask ci               # Full gate: fmt, clippy (-D warnings), test, doc, check-workspace, bench --fast
cargo xtask check-workspace  # Verify manifest inheritance, core/arch layering, and unsafe_code quarantine
cargo xtask bench            # Synthetic QoR, archcheck, 1T vs 4T determinism, and incremental-STA oracle
cargo xtask bench --fast     # Fast single-case benchmark subset
```

### Workspace Invariants

- **Determinism**: `std::collections::HashMap` and `HashSet` are denied via `clippy.toml`; use `BTreeMap`/`BTreeSet` or `rustc_hash::FxHashMap`/`FxHashSet`.
- **Layering**: Core crates (everything except `siloom-cli`, `xtask`, and `siloom-arch-*`) must never depend on `siloom-arch-*`.
- **Safety**: `unsafe_code = "deny"` workspace-wide; only `crates/siloom-archive/src/lib.rs` is permitted to allow `unsafe_code`.
- **Library cleanliness**: `print_stdout`, `print_stderr`, and `dbg_macro` are denied workspace-wide.

## License

Dual-licensed under `Apache-2.0 OR MIT`.
