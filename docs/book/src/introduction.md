# The architecture of Siloom

An FPGA is a chip whose logic and wiring you can configure after manufacture. Siloom turns a hardware description (SystemVerilog or Yosys JSON) into a bitstream, the configuration file that tells a Lattice iCE40 or Gowin FPGA what circuit to implement.

Siloom implements synthesis, placement, routing, static timing analysis, formal verification, and bitstream emission inside one deterministic Rust binary.

## Prior art

Most open-source FPGA flows chain separate tools together. Yosys synthesizes the hardware description (and provides built-in `equiv_*` and `sat` commands for RTL and netlist equivalence) and writes a JSON netlist to disk. `nextpnr` reads that JSON, loads a precompiled binary chip database, runs timing-driven placement and routing while tracking `src` attributes for timing reports, and writes a text or JSON file. An external packer such as `icepack` or `gowin_pack` turns that output into a bitstream.

![Traditional open-source multi-tool flow compared to Siloom.](traditional-vs-siloom.svg)

That split keeps each program independent, but synthesis is frozen the moment Yosys exits. Once `nextpnr` discovers a slow routed path, it cannot remap the underlying RTL logic without re-running synthesis externally, and Gowin builds still spawn a separate Python packer at the end. Commercial suites such as Vivado and Gowin EDA integrate these steps in one toolchain, but they are closed-source.

## What Siloom does instead

Because every stage shares one process, three things become possible that the rest of this book explains:

- **Speed.** Cached binary device archives skip repeated decompression on Gowin, parallel disjoint-batch routing scales across CPU cores while keeping routes bit-identical across thread counts, and native `.bin` and `.fs` writers avoid spawning external packers.
- **Timing.** Placement, routing, and post-route refinement share the same device delay tables and constraints inside one binary, so Siloom can reroute critical nets, swap LUT pins, and remap slow RTL cones using routed delays.
- **Trust.** Mandatory legality checks (`archcheck`) block illegal designs from reaching bitstream emission, optional `--verify` checks logical equivalence in memory before writing configuration files, and `siloom prove` / `siloom diff` check RTL directly.

## Comparing the open-source flows

| Concern | Yosys + nextpnr + packer | Siloom |
| --- | --- | --- |
| Process model | Separate binaries, file handoffs | Single Rust binary |
| Post-route RTL remapping | Synthesis frozen before PnR | Built into the same process (`--sv` input) |
| Device loading | Precompiled binary chip databases | Validated zero-copy `rkyv` `.slmar` cache (Gowin); text `chipdb` + cache (iCE40) |
| Thread-count determinism | Backend-dependent | Bit-identical routes across thread counts (1T vs 4T hashed in CI; 1/2/4/8T in real-device tests) |
| Bitstream output | External `icepack` / `gowin_pack` | Native `.bin` and `.fs` writers |
| Built-in verification | Yosys `equiv_*` / `sat` on netlists | Optional `--verify` on emitted output + `siloom prove` / `diff` on RTL |
