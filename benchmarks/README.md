# Benchmark designs and test fixtures

Small designs used by `cargo xtask bench --real`, the real-device end-to-end
tests (`crates/siloom-cli/tests/real_device_e2e.rs`), and a few unit and
integration tests. Generated outputs (`*.asc`, `*.bin`, `*.fs`, `*.json`, …)
are git-ignored; the fixtures marked *checked in* below are the exceptions.

| Path | What | Used by |
|---|---|---|
| `ice40_smoke/inv_and.v` | `y = !(a & b)` | source of `inv_and.json` |
| `ice40_smoke/inv_and.json` | *checked in*: Yosys `synth_ice40` netlist of `inv_and.v` | `siloom-verify` tests, real-device e2e, `xtask bench --real` |
| `ice40_smoke/inv_and_golden.asc` | *checked in*: nextpnr-ice40 placement of `inv_and.json` | `siloom-verify` `.asc` decoder test |
| `ice40_smoke/inv_and_siloom.asc` | *checked in*: an earlier siloom placement of `inv_and.json` (a decoder fixture, not a reference output) | `siloom-verify` `.asc` decoder test |
| `ice40_smoke/mch2022.pcf` | MCH2022 badge pins for `inv_and` | preflight tests, real-device e2e |
| `ice40_smoke/counter12.{v,pcf,sdc}` | 12-bit counter on the MCH2022 badge | real-device e2e, `xtask bench --real` |
| `gowin_smoke/inv_and.v`, `tangnano9k.cst` | `inv_and` on the Tang Nano 9K | preflight tests, real-device e2e, `xtask bench --real` |
| `gowin_smoke/rpll_blink.{sv,cst}` | rPLL with `CLKFB` tied low clocking a toggle flop on the Tang Nano 9K | real-device e2e |
| `gowin_attosoc/tangnano9k.cst`, `attosoc.sdc` | pins and clock for the PicoRV32 attosoc (fetched from nextpnr, synthesized by Yosys) on the Tang Nano 9K | `xtask bench --real` |
| `hw_selftest/` | Tang Nano 9K UART + BSRAM hardware self-test ([README](hw_selftest/README.md)) | `arch_conformance`, real-device e2e, `xtask hw-selftest` |

## QoR baseline

`qor_baseline.json` holds the expected quality of results of every design that
`cargo xtask bench` and `cargo xtask bench --real` run, one row per line. Both
commands fail when a measured row differs from it (rows marked
`external_synthesis` only when they get worse than a tolerance);
`--update-baseline` rewrites the measured rows instead. With
`SILOOM_REQUIRE_REAL_DB=1`, `bench --real` also fails when a design in the
baseline was not measured. See [`xtask/src/qor.rs`](../xtask/src/qor.rs).

## Device databases

Real-device tests and `xtask bench --real` look for device databases as
documented in [`siloom_testkit::devices`](../crates/siloom-testkit/src/devices.rs).
`nix-shell` (see `shell.nix`) provides IceStorm, Apycula, Yosys, nextpnr and
Icarus Verilog with the right environment. Without the databases the tests
skip, unless `SILOOM_REQUIRE_REAL_DB=1` is set (as in CI). `xtask bench --real`
fails if the iCE40 chipdb-5k or the Gowin GW1N-9C database is missing.
