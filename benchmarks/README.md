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
| `gowin_smoke/gw5a_pll_rom.sv` | PLLA clocking a counter through an initialized ROM on GW5A-25A | real-device e2e |
| `gowin_attosoc/tangnano9k.cst`, `attosoc.sdc` | pins and clock for the PicoRV32 attosoc (fetched from nextpnr, synthesized by Yosys) on the Tang Nano 9K | `xtask bench --real` |
| `hw_selftest/` | Tang Nano 9K UART + BSRAM hardware self-test ([README](hw_selftest/README.md)) | `arch_conformance`, real-device e2e, `xtask hw-selftest` |

## Native synthesis

Run `cargo run --release -p xtask --example synth -- 32 5` for 32-bit operands
and five timed repetitions per expression. The optional third argument filters
by design name. Use widths 8, 16, 32 and 64 for a sweep. Compare the same
example on both revisions on an idle host.

The CSV reports median frontend and total synthesis time in microseconds after
one warm-up. Total includes parsing, lowering and LUT optimization, not device
loading or placement. The probes use Gowin LUTs and a seven-bit carry threshold,
without IO buffers or DSP inference so `soft_mul` always measures fabric logic.
Depth counts cells, including individual carry bits, not picoseconds. Check ALUs
and LUTs separately. `cargo test -p siloom-frontend --test arithmetic` checks
lowered logic against integer results with and without carry inference.

## QoR baseline

`qor_baseline.json` holds the expected quality of results of every design that
`cargo xtask bench` and `cargo xtask bench --real` run, one row per line. Both
commands fail when a measured row differs from it (rows marked
`external_synthesis` only when they get worse than a tolerance);
`--update-baseline` rewrites the measured rows instead. With
`SILOOM_REQUIRE_REAL_DB=1`, `bench --real` also fails when a design in the
baseline was not measured. See [`xtask/src/qor.rs`](../xtask/src/qor.rs).

## Post-emit verification

`cargo xtask bench --real` reports a `verification` verdict for each emitted design, including the proof contract. A proved result lists routing coverage and any hard blocks whose pins and configuration were checked without modeling their contents. An inconclusive result gives the reason in `details`.

The suite requires full routing proofs. It permits up to four opaque `SB_RAM40_4K` blocks on iCE40 PicoRV32, 32 `RAM16SDP4` register-file blocks on Gowin PicoRV32 and one `SDP` on the Tang Nano self-test. The verifier checks the distributed RAM initializers and all four physical copies of each read address bit. It does not model memory contents. Inconclusive results, refutations and endpoint-only checks fail even with `--update-baseline`.

## Matched Gowin setup and hold paths

`cargo xtask gowin calibrate` runs Gowin Education 1.9.11.03 and Yosys + Siloom on
four FF → LUT4 → FF paths with either one source per path or a shared source.
It checks that the tools used the same launch, LUT and capture sites before
reporting clock-to-Q, routed wire, LUT and local connection delays in ps.
For the common clock with zero skew, `adjust_ps` adds setup time or subtracts
hold time. `total_ps` is the minimum period for setup or slack for hold.

```sh
cargo build --release -p siloom-cli
# Put gw_sh and yosys on PATH. Use a fresh output directory.
cargo xtask gowin calibrate --db "$SILOOM_GOWIN_DB" --out target/gowin-paths
```

Siloom includes launch clock insertion in `clk_q_ps` and subtracts capture insertion in `adjust_ps`. Gowin lists insertion separately. For a common clock with zero skew, compare the sum of those two columns before comparing individual data delays. Fixing the sites does not fix
routes or LUT input permutations. Gowin names the logical LUT input in its
report while Siloom reports the physical input after pin swapping. These
short paths do not characterize high-fanout control nets or clock skew.

## High-fanout Gowin enables

`cargo xtask gowin fanout` uses the same tools as the calibration benchmark. A registered
clock enable drives a shift register. For 32, 64, 128 and 256 loads the benchmark
first fixes both the driver and every sink, then frees only the driver, then
frees all cells. At 512 and 1024 loads it runs free placement only. Only the
fixed case compares matched placement. All runs use the same 27 MHz constraint.

```sh
cargo xtask gowin fanout --db "$SILOOM_GOWIN_DB" \
  --out target/gowin-enables --fanout 32 64 128 256 512 1024
```

The CSV separates enable wire delay from design Fmax. Siloom verifies the
routed netlist and reports all enable sinks. `siloom_ce_pips` counts switches
in the enable tree, not loads: several registers can share a physical pin.
`gowin_lw` records long-wire use from the vendor PnR report. Gowin lists only
the 25 worst setup paths. A blank enable delay means no enable was among them,
not that the wire had zero delay. The work directory retains the RTL, constraints,
reports and routed JSON. Use a fresh directory for each run.

## Gowin long-wire characterization

Run `cargo xtask gowin longwire GW1N-9C.msgpack.xz top.json pins.cst` with a fixed enable bank from `cargo xtask gowin fanout`. The command compares fabric and LW0 for the largest eligible registered enable on C6/I5. It checks the number of routed CE0 taps, routed equivalence and native frames before ranking the results. Only fixed DFF0 sinks in the characterized left region qualify. This experiment does not enable LW0 in production builds.

For the Tang Primer 20K Dock, use the GW2A-18C database with the GW2A-LV18PG256C8/I7 part. Build `cargo build --release -p xtask -p siloom-cli` first. The sweep requires `yosys` and Gowin Education 1.9.11.03 `gw_sh` on PATH. The Rust switch check reads the Apycula database and vendor frames directly.

```sh
cargo xtask gowin primer sweep "$APYCULA_DIR/GW2A-18C.msgpack.xz" target/primer
cargo xtask gowin primer check "$APYCULA_DIR/GW2A-18C.msgpack.xz" target/primer
cargo xtask gowin primer auto "$APYCULA_DIR/GW2A-18C.msgpack.xz" target/primer
cargo xtask gowin primer hardware "$APYCULA_DIR/GW2A-18C.msgpack.xz" target/primer
```

The sweep compares fabric, LW0 and LW1 for 64, 128 and 256 fixed CE0 sinks. The check compares the channel chosen by Gowin at each placement against the corresponding native image. It checks selector, isolation, tap, branch and CE0 bits, not whole-image equality. The delay estimates use C8/I7 SCLK arcs. The `auto` run uses the production CLI and the 27 MHz constraint. It checks fabric fallback and compares selected long-wire muxes with vendor images. Production routing keeps placement fixed while it tries each alternative. Only GW2A-18C C8/I7 DFF0 enables at zero-based X9..24 and Y10..17 or Y19..26 on the Primer part qualify. The Nano experiment remains separate.

Only `hardware` generates board test images. It does not program the board. `uart/pair/{fabric,LW0,LW1}.fs` use H11 for the 27 MHz clock and M11 for UART TX. A 256-stage Johnson counter shifts on alternate cycles. Its last stage must match the delayed phase counter bit every cycle. At 115200 8N1, `L` means no mismatch yet and `E` means a latched failure. Do not load the offline sweep fixtures onto a board.

## Gowin path delays on silicon

`cargo xtask gowin silicon` finds the clock frequency at which fixed paths fail on the Tang Primer 20K and compares it with the period Siloom predicts for the same routes. Each path is a launch register, 6 or 12 LUT buffers alternating between two tiles 1, 2 or 4 tiles apart in a row or column, or 8 columns apart, and a capture register. Every path launches the same pseudo-random bit. A reference register in the next tile samples what the path launched, and a flag there latches when the capture register disagrees.

```sh
cargo build --release -p siloom-cli
cargo xtask gowin silicon build "$APYCULA_DIR/GW2A-18C.msgpack.xz" target/silicon
# Load target/silicon/<MHz>/top.fs into SRAM, then append one row per image:
cargo xtask gowin silicon capture target/silicon --port /dev/ttyUSB1 >> captures.csv
cargo xtask gowin silicon report target/silicon captures.csv
```

For a complete sweep, add `--check` to `report`. It requires every planned image once, a clean sample at least as fast as the predicted limit on every chain, a failing sample above it and no return to passing. To replay the archived 82-image Primer 20K sweep without programming a board:

```sh
cargo xtask gowin silicon report benchmarks/hw_selftest/primer_sweep benchmarks/hw_selftest/primer_sweep/captures.csv --check
```

The CSV files record predictions and UART observations from the same December 16 run. Replay checks those files, not a new compiler build. Rebuild and capture again if the placement, routing or programmed logic changes.

`build` needs `yosys` on PATH. `--range` and `--step` choose the frequencies. It writes one image per rPLL setting and fails unless all images share one routed design. The SDC constrains the swept clock to 10 ns for every image, so the PLL dividers cannot change placement or routing. `paths.csv` lists the predicted minimum period of each path with its clock-to-Q, LUT and wire delays. `build` also fails if the launch, reference or compare logic of a path is predicted to miss the fastest image.

`capture` only listens. It does not program the board. The fixture counts cycles of the swept clock for 2^18 cycles of the 27 MHz oscillator, so each row carries its measured frequency and `report` matches rows to images by that number. A row is a digest of `paths.csv`, the frequency, the number of frames, the frames in which the PLL lost lock during the measurement, and for each path the frames with a failure. `report` rejects rows captured from another build. `capture` rejects an image whose step count cannot be decoded.

The minimum period of a path lies between the highest clean row and the first failing row. `report` prints the middle of that interval and half its width as the error. `predicted_over_measured` above 1 means the model is slower than this board. The second table divides the difference between the 12-stage and 6-stage chains by six. Both lengths have the same clock-to-Q and setup, so the difference is mostly six LUTs and six hops. The two chains use different sites, so their routes and clock skew differ. One board at room temperature does not bound the worst case over process, voltage and temperature.

Measured on one Primer 20K at room temperature with Apycula `925206b`, 82 images between 100 and 338 MHz. Each cell is `predicted_over_measured` with its error.

| Hop | 6 stages | 12 stages | Per added stage |
|---|---|---|---|
| 1 column | 1.26 ± 0.01 | 1.29 ± 0.02 | 1.32 ± 0.04 |
| 2 columns | 1.28 ± 0.01 | 1.29 ± 0.01 | 1.31 ± 0.03 |
| 4 columns | 1.32 ± 0.01 | 1.30 ± 0.01 | 1.29 ± 0.03 |
| 8 columns | 1.23 ± 0.02 | 1.26 ± 0.02 | 1.30 ± 0.05 |
| 1 row | 1.22 ± 0.01 | 1.24 ± 0.01 | 1.26 ± 0.03 |
| 2 rows | 1.25 ± 0.01 | 1.29 ± 0.01 | 1.34 ± 0.03 |
| 4 rows | 1.28 ± 0.01 | 1.29 ± 0.01 | 1.31 ± 0.03 |

No path failed below its predicted frequency. A run of 66 images from 60 to 594 MHz agreed within its wider error of 0.02, and no path worked again above its first failure.

## Large Gowin designs

`cargo xtask gowin compare` takes two release binaries and one pre-synthesized Yosys
JSON. It warms a temporary device archive, times one cold lookahead fill, then
alternates baseline and warm runs. Every Siloom run must emit byte-identical
PNR JSON. The benchmark also damages one real field and checks that the next run
repairs it. Run outside CI with several GiB of scratch space.

For NORbert, use the baseline `build-oss` Yosys output from the sibling tree
(`synth_gowin -family gw5a -nolutram -nowidelut -top top`):

```sh
cargo xtask gowin compare --before /tmp/siloom-before --after target/release/siloom \
  --db ../apicula/apycula/GW5A-25A.msgpack.xz --part GW5A-LV25MG121NC1/I0 --gpio \
  --json ../NORbert/impl/oss/top.json --cst ../NORbert/tangprimer25k.cst \
  --sdc ../NORbert/tangprimer25k.oss.sdc
```

For VTR `stereovision1` use its Gowin synthesis JSON and matching wrapper CST,
`GW5AST-138C.msgpack.xz` and `GW5AST-LV138PG484AC1/I0`. Omit `--gpio` and
supply `--sdc` only if available. Unconstrained Fmax is an estimate, not timing
closure. `--nextpnr nextpnr-himbaechel` adds a reference run with the same
netlist and constraints. Pass `--chipdb PATH` for an uninstalled nextpnr build.
Build both binaries with `--features gpu` to compare CUDA builds. Run the strict GPU test first.

JSON lines report wall, place, route and PnR in ms, slack in ps and Fmax in
MHz. Wall time includes loading and emission but excludes synthesis. Compare
medians on an idle host. Different tools do not necessarily time the same paths.

## Compare placement seed rankings

`seed_rank` packs the original design once and routes seeds 1 through 8
separately. Do not start from a `.slm` checkpoint: its LUT pins already reflect
the winning placement. For NORbert, use the Yosys netlist described above:

```sh
cargo run --locked --release -p xtask --example seed_rank -- \
  --sdc ../NORbert/tangprimer25k.oss.sdc gowin \
  --db ../apicula/apycula/GW5A-25A.msgpack.xz --part GW5A-LV25MG121NC1/I0 --gpio \
  --json ../NORbert/impl/oss/top.json --cst ../NORbert/tangprimer25k.cst > seeds.csv
```

`--archive device.slmar` reads an existing Gowin device cache. Run with
`--promote` separately to test the buffered clock candidate. For the Tang
Nano self-test use `--sv` instead of `--json`. To reproduce the two PicoRV32
benchmarks, run these commands from the repository root in `nix-shell`:

```sh
cargo build --locked --release -p xtask --example seed_rank
att=$(realpath ../nextpnr/ice40/smoketest/attosoc)
work=$(mktemp -d)
cp "$att/firmware.hex" "$work/"
for target in gowin ice40; do
  (cd "$work" && yosys -q -p "synth_$target -json $target.json -top attosoc" \
    "$att/attosoc.v" "$att/picorv32.v")
done
target/release/examples/seed_rank --sdc benchmarks/gowin_attosoc/attosoc.sdc gowin \
  --db ../apicula/apycula/GW1N-9C.msgpack.xz --part GW1NR-LV9QN88PC6/I5 --promote \
  --json "$work/gowin.json" --cst benchmarks/gowin_attosoc/tangnano9k.cst > "$work/nano.csv"
target/release/examples/seed_rank ice40 --chipdb "$ICESTORM_INSTALL_PREFIX/share/icebox/chipdb-8k.txt" \
  --json "$work/ice40.json" --pcf "$att/attosoc.pcf" > "$work/hx8k.csv"
```

Each CSV row reports placement timing before and after pin assignment, estimated
routing demand, and the legal initial route's timing **before refinement**.
The first route includes router setup. Prefer iteration counts and heap pops to
single-run wall times. RUDY spreads `(width + height) / (width * height)` across
an inclusive tile box for each non-clock net with at most 64 pins.

Standard error lists seed numbers for the first 2, 4 and 8 placements. `current`
uses the production timing order and 5% HPWL cap for that budget. `post_swap`
changes only the timing estimate; `uncapped` removes only the cap. `min_peak`
and `min_top1` minimize peak demand and mean demand on the busiest 1% of tiles.
`best_routed` maximizes fixable setup slack, or minimizes register period when
placement has no constrained slack. It is an upper bound for that one metric,
not a timing pass. Check hold slack and timing coverage separately. A failed
route stays in the prediction set but cannot win `best_routed`.

## Replay incremental routing and timing

Run `siloom gowin` with `--archive device.slmar --checkpoint-out design.slm`.
Keep the archive's `.gwnames` file beside it. Use the same checkpoint and
Apycula database on both revisions to exclude synthesis and placement time.

```sh
cargo run --locked --release -p xtask --example reroute -- \
  design.slm device.slmar ../apicula/apycula/GW5A-25A.msgpack.xz
```

After one warm-up, the example runs 20 single-threaded trials. Every fifth
trial requests up to 32 critical nets. The others request one net. Compare
these groups separately. `touched` includes nets the router displaced;
`changed` counts routes whose PIP lists differ. The example checks each
route for legality, compares incremental timing against fresh STA and
checks that rollback restores the original routes and timing report.

## Device databases

Real-device tests and `xtask bench --real` look for device databases as
documented in [`siloom_testkit::devices`](../crates/siloom-testkit/src/devices.rs).
`nix-shell` (see `shell.nix`) provides IceStorm, Apycula, Yosys, nextpnr and
Icarus Verilog with the right environment. Without the databases the tests
skip, unless `SILOOM_REQUIRE_REAL_DB=1` is set (as in CI). `xtask bench --real`
fails if the iCE40 chipdb-5k or the Gowin GW1N-9C database is missing.
