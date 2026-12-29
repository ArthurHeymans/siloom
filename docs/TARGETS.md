# Targets and native bitstreams

## Supported targets

| Target | Crate | Status | Inputs and outputs |
| --- | --- | --- | --- |
| Synthetic mock grid | `siloom-physdb` | Synthetic test device | Synthetic netlist to `archcheck` and STA |
| Lattice iCE40 (HX/LP/UP5K) | `siloom-arch-ice40` | Active | `--sv` or Yosys JSON + IceStorm `chipdb-*.txt` (optional `.slmar` cache) + `.pcf` + `.sdc` to `.asc` and/or native SPI `.bin` (hard blocks: `SB_GB*`, `SB_RAM40_4K*`, `SB_SPRAM256KA`, `SB_MAC16`, `SB_PLL40_*`, `SB_HFOSC`/`LFOSC`) |
| Gowin (GW1N / GW2A / GW5A) | `siloom-arch-gowin` | Active | `--sv` or Yosys JSON + Apycula `.msgpack.xz` / `.gwdb` + `.cst` + `.sdc` to `gowin_pack` PNR JSON or native `.fs` for supported configurations |
| FPGA Interchange (Xilinx) | `siloom-arch-interchange` | Experimental (library only, synthetic devices, not in CLI) | Siloom-specific Cap'n Proto device layout + `.xdc` to PhysicalNetlist JSON (not the upstream `DeviceResources` schema) |

## Device databases

- **iCE40:** IceStorm `chipdb-*.txt` (for example `share/icebox/chipdb-5k.txt`).
- **Gowin:** Apycula `<family>.msgpack.xz` (shipped inside the `apycula` Python package) or a `.gwdb` text database.

`nix-shell` (see [shell.nix](../shell.nix)) provides IceStorm, Apycula, Yosys, nextpnr, and Icarus Verilog. The nixpkgs Apycula may be too old for native `--fs`, which needs 0.36 or development `925206b` (GW2A-18C needs `925206b`; see the table below). If so, install a supported revision (for example `pip install apycula==0.36` in a virtual environment) and point `APYCULA_DIR` at it. With `APYCULA_DIR` pointing at the directory containing `GW1N-9C.msgpack.xz`, board profiles such as `--board tang-nano-9k` supply the part and database name automatically. Real-device tests and `cargo xtask bench --real` discover databases automatically; see [crates/siloom-testkit/src/devices.rs](../crates/siloom-testkit/src/devices.rs) and [benchmarks/README.md](../benchmarks/README.md) for the lookup order and `SILOOM_*` environment variables.

## Native configuration output

`ice40 --bin` writes a single warmboot-enabled image at the low SPI clock rate. With `--verify`, Siloom independently decodes that image and checks the CRC, routing, tile configuration, and RAM contents. `verify ice40 --bin` accepts the same format.

`gowin --fs` writes uncompressed frames. Both `--bin` and `--fs` work alone or alongside text/JSON output without invoking an external packer. `gowin --fs --verify` checks the FS commands, CRCs, checksum, and every decoded bit against the resolved fuse grid, and checks logical equivalence using routed JSON (it does not independently reconstruct circuit behavior from raw fuses).

With `--archive cache.slmar`, only `--fs` builds or opens `cache.slmar.gwfuses`. The sidecar stores configuration tables separately from the routing graph, and a changed database or corrupt cache triggers a rebuild. Rust callers can keep a `FrameCache` across `GowinConfig::fs_incremental` calls to reuse unchanged frames (this still produces a full image, not a partial programming command).

The experimental native Gowin FS writer checks the Apycula database revision before synthesis because fuse numbers vary across database versions:

| Device | Database | Native coverage |
| --- | --- | --- |
| GW1N-9C | 0.36 or development `925206b` | Logic, carry chains, LVCMOS pads, RAM16SDP4, BSRAM, static rPLL |
| GW2A-18C | Development `925206b` | DDR3 PHY, DHCEN clock enables, BSRAM, differential SSTL15 pads, and dual-purpose configuration pins |
| GW5A-25A | 0.36 or development `925206b` | Every cell Siloom can place: logic, latches, RAM16SDP4 (`925206b` only), BSRAM in every mode with contents (SDP with equal port widths), PLLA, DCS, CLKDIV, OSCA, DSP, ADC, DDR registers and serializers, registers in I/O blocks, LVCMOS and LVDS pads |

For designs that reuse configuration pins after boot, specify the pins explicitly. NORbert on the Tang Primer 20K uses `--config-gpio mspi,sspi,done,ready` with `--fs`. On GW5A, `--sspi-as-gpio` and `--i2c-as-gpio` release those two buses, and `--config-gpio` accepts `mspi,done,ready,jtag,reconfig,cpu`. `--config-gpio` affects only the native image; if you also emit JSON, pass the corresponding GPIO options to `gowin_pack` when comparing images.

Unsupported resources and database revisions return errors; use `--pnr-json` without `--fs` for other targets. The native writer sets the direct register input select for `OF -> DI` routes (omitted by stock 0.36), applies three post-0.36 GW5A fixes checked against vendor images (output enable of pads driven by I/O logic, supply of LVDS banks, and clocking of I/O-block registers), and sets vendor defaults for DSP selects `ACC_SEL` and `C_SEL` when omitted. `cargo xtask gowin fixtures --apicula ../apicula` builds Apicula's Tang Primer 25K examples and compares each native image with `gowin_pack`. No hardware validation is implied by a matching image.

## Shared CLI options and board preflight

Options shared by `ice40` and `gowin`: `--json` or `--sv`/`-f`/`-F` (+ `--top`), `--sdc`, `--archive <cache.slmar>`, `--board`, `--report-timing <N>`, `--html-report <path>`, `--verify`, `--effort fast|default|high`, `--threads <N>`. Run `siloom <command> --help` for the full list.

- **Board preflight:** `siloom preflight --board tangnano9k --cst benchmarks/gowin_smoke/tangnano9k.cst` runs electrical and PCB checks standalone.
- **Standalone verification:** `siloom verify ice40 --json design.json --asc out.asc --chipdb path/to/chipdb-5k.txt --pcf pins.pcf` and `siloom verify gowin --json design.json --pnr-json out_pnr.json` (note: standalone Gowin verification without a wire resolver checks endpoints only, `RoutingCoverage::EndpointsOnly`; integrated `siloom gowin --verify` supplies the wire resolver).
- **RTL mapping and refinement:** Siloom maps RTL automatically and preserves technology-mapped JSON. `--verify` proves RTL mapping (including removed and merged registers) and checks the emitted design; any unproved step fails the build, except explicitly reported opaque hard blocks whose pins and configuration are checked. `fast` skips post-route refinement (except the Tang Primer 20K long-wire trial in native-only `--fs` builds). `high` runs critical-net rerouting, LUT pin swapping, timing-driven re-placement, hold repair, and (when triggered on RTL input) critical-cone remapping; `default` runs the setup passes when timing fails, the margin is thin, or the design has at most 4,000 cells, plus hold repair and triggered RTL critical-cone remapping. Gowin compares direct and buffered routes for eligible clocks and keeps the better result.
- **Tang Primer 20K long-wire enables:** For native `--fs` builds of `GW2A-LV18PG256C8/I7`, Siloom tries `LW0` and `LW1` for the largest eligible registered enable after placement (64 to 256 DFF0 enables in the characterized left regions) and keeps fabric routing unless a legal alternative improves timing or resource use without worsening timing violations. Requesting `--pnr-json` keeps fabric routing because external packers do not model these links. See [the hardware probes](../benchmarks/README.md#gowin-long-wire-characterization).

## Timing in CI and SDC constraints

Add `--timing-policy strict --timing-json timing.json` to either target. `strict` blocks configuration emission on negative setup, hold, or bus skew slack, unmatched clocks, or unconstrained capture endpoints. The default `report` warns and continues. Both keep `coverage_gaps` separate from `violations`.

`--timing-policy signoff` also rejects missing setup or hold checks, estimated cell arcs, unclocked paths, unused path exceptions, incomplete I/O delays, and disagreement with a fresh STA run. The JSON report is written before the policy rejects emission. A port needs both `-min` and `-max` external delays unless it carries a clock. The policy checks the timing model, not the board. It cannot certify route delay tables, default setup/hold values, clock-domain crossing protocols, or voltage and temperature margins.

### Related clocks and clock crossings

`create_generated_clock -phase` takes signed decimal degrees of the output period (up to six fractional digits) and shifts both edges relative to the source rise:

```tcl
create_clock -period 20 -name osc [get_ports clk_50mhz]
create_generated_clock -source [get_ports clk_50mhz] -multiply_by 12 -divide_by 5 -name sys [get_nets sys_clk]
create_generated_clock -source [get_ports clk_50mhz] -multiply_by 12 -divide_by 5 -phase 216 -name aux [get_nets aux_clk]
```

`set_max_delay` and `set_min_delay` take whole-picosecond bounds expressed in ns and replace setup and hold edge relationships on clocked paths. Asynchronous groups and false paths take precedence. `set_false_path -hold` cuts only hold. `get_regs` matches packed flip-flop names exactly or by a nonempty prefix with a single trailing `*`.

`coverage.crossings` lists register launch classes crossing between named clocks, including paths cut by asynchronous groups or false paths. `possible_second_stage` identifies a direct single-consumer Q-to-D connection to another register on the same capture clock and edge (it does not prove synchronization). `set_bus_skew -from [get_regs src*] -to [get_regs dst*] 0.500` bounds a bundle to 500 ps even across a timing cut.

## Caching and optional CUDA lookahead

Siloom caches device archives and routing delay fields under `$XDG_CACHE_HOME/siloom` or `~/.cache/siloom`. It recomputes missing or damaged entries and can run without a writable cache. Use `--archive PATH` to manage a specific archive yourself. Siloom does not evict old entries; remove unused cache directories to reclaim space.

Build with `cargo build --release -p siloom-cli --features gpu` to try CUDA automatically for uncached tile delay tables. Missing driver or NVRTC libraries, or a failed GPU computation, fall back to the CPU. To check parity on an NVIDIA machine without accepting fallback:

```bash
SILOOM_REQUIRE_GPU=1 cargo test -p siloom-route --features gpu gpu_tile_lookahead
```
