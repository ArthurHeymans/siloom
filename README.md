<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="docs/assets/logos/siloom-dark.svg">
    <img src="docs/assets/logos/siloom.svg" width="420" alt="siloom: a LUT with an S routed inside">
  </picture>
</p>

# Siloom

A pure-Rust FPGA synthesis, placement, routing, static timing analysis, formal verification, and bitstream toolchain.

Siloom compiles SystemVerilog (`--sv`) or Yosys JSON into legality-checked (and optionally `--verify` equivalence-checked) configuration images for Lattice iCE40 and Gowin FPGAs inside one deterministic binary.

![Traditional multi-tool FPGA flow compared to Siloom](docs/book/src/traditional-vs-siloom.svg)

## Documentation

Read [The Siloom Book](https://arthurheymans.github.io/siloom/book/) ([source](docs/book/src/SUMMARY.md)) for an illustrated guide to FPGA concepts, how Siloom works, why it is fast, and how it reaches its timing results, or see [docs/](docs/README.md):

- [Targets and native bitstreams](docs/TARGETS.md) - iCE40 and Gowin device DBs, native `.bin`/`.fs` coverage, timing policies, caching, and optional CUDA lookahead
- [Proving a design](docs/proving.md) - Formal assertion proving (`siloom prove`) and module equivalence diffing (`siloom diff`)
- [Verification invariants](docs/verification.md) - Compile-time legality guards and verification oracles
- [Development and CI](docs/DEVELOPMENT.md) - Crate map, `xtask` commands, QoR baselines, and workspace invariants
- [Benchmarks](benchmarks/README.md) - Real-device fixtures, QoR baselines, and hardware calibration probes

## Quick start

`nix-shell` provides IceStorm (`$ICESTORM_INSTALL_PREFIX`), Apycula, Yosys, nextpnr, and Icarus Verilog. Run `siloom <command> --help` for the full option list.

```bash
# Synthetic mock-grid smoke flow (no device database required)
cargo run -p siloom-cli -- mock

# Lattice iCE40 (SystemVerilog -> verified .asc and native SPI .bin)
cargo run --release -p siloom-cli -- ice40 \
  --chipdb "$ICESTORM_INSTALL_PREFIX/share/icebox/chipdb-5k.txt" --speed up5k \
  --sv benchmarks/ice40_smoke/counter12.v \
  --pcf benchmarks/ice40_smoke/counter12.pcf \
  --sdc benchmarks/ice40_smoke/counter12.sdc \
  --verify --asc out.asc --bin out.bin

# Gowin (SystemVerilog -> verified PNR JSON + offline HTML floorplan report)
# Native --fs needs Apycula 0.36 (or dev 925206b); nix-shell may provide an older release.
APYCULA_DIR=$(python3 -c 'import apycula, os; print(os.path.dirname(apycula.__file__))') \
cargo run --release -p siloom-cli -- gowin \
  --board tang-nano-9k --sv benchmarks/gowin_smoke/inv_and.v \
  --cst benchmarks/gowin_smoke/tangnano9k.cst \
  --html-report report.html --pnr-json inv_and_pnr.json --verify

# Prove RTL assertions or diff two versions of a module
cargo run --release -p siloom-cli -- diff --old old.v --new new.v --top top
cargo run --release -p siloom-cli -- prove --spec spec.sv design.v
```

## License

Dual-licensed under `Apache-2.0 OR MIT`.
