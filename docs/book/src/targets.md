# Targets, boards, and scope

Siloom focuses on doing a small set of FPGA families well before expanding. CI runs real-device end-to-end tests against IceStorm iCE40 and Apycula Gowin GW1N-9C databases, and the repository includes hardware test fixtures for Gowin boards (the Tang Nano 9K UART + BSRAM self-test and Tang Primer 20K long-wire probes).

![Overview of Siloom target support across iCE40, Gowin, and FPGA Interchange.](target-coverage.svg)

## Active targets

- **Lattice iCE40 (HX, LP, UP5K).** Accepts `--sv` or Yosys JSON, IceStorm `chipdb-*.txt`, `.pcf` pin files, and `.sdc` timing constraints. Supports hard blocks including `SB_GB*`, `SB_RAM40_4K*`, `SB_SPRAM256KA`, `SB_MAC16`, `SB_PLL40_*`, and `SB_HFOSC`/`LFOSC`. Emits `.asc` text files and native warmboot-enabled SPI `.bin` images without `icepack`.
- **Gowin (GW1N, GW2A, GW5A).** Accepts `--sv` or Yosys JSON, Apycula `.msgpack.xz` or `.gwdb` databases, `.cst` pin files, and `.sdc` constraints. Emits `gowin_pack` PNR JSON and experimental native `.fs` bitstreams for supported configurations on GW1N-9C, GW2A-18C, and GW5A-25A.

For exact per-device native `.fs` coverage, Apycula database revisions, and configuration-pin options such as `--config-gpio`, see [Targets and native bitstreams](https://github.com/ArthurHeymans/siloom/blob/master/docs/TARGETS.md).

## Board preflight and visual reports

Passing `--board <profile>` (such as `tang-nano-9k`, `mch2022`, or a custom TOML profile) runs electrical and PCB preflight checks before place-and-route, catching bank voltage mismatches and pin conflicts while explicitly listing any rules that were left unchecked.

Passing `--html-report report.html` writes a self-contained offline HTML report with a design summary, top timing paths linked back to HDL `file:line:col` locations, and an SVG floorplan showing per-tile congestion.

## Known gaps and experimental work

- **FPGA Interchange (`siloom-arch-interchange`)** is an experimental library backend tested on synthetic devices with a Siloom-specific Cap'n Proto layout. It is not wired into the CLI and does not read upstream `DeviceResources` archives.
- **GW2A-18C DDR3 and native `.fs` tests** run whenever a compatible development Apycula database is present; standard CI installs PyPI Apycula 0.36 and skips them unless `SILOOM_REQUIRE_DDR3_DB=1` is set to fail on missing databases.
- **Gowin `.fs` verification** checks bitstream framing, CRCs, and every bit against the fuse grid, and proves logical equivalence on routed JSON. It does not reconstruct circuit behavior directly from raw fuses.
- **Build-time assertions** are ignored during synthesis (with a warning). Use `siloom prove` to check assertions formally.
- **Cache eviction** is manual. Siloom reuses and repairs entries under `~/.cache/siloom`, but does not delete old caches automatically.
