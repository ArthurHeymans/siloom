# How Siloom compiles a design

Siloom takes either SystemVerilog source files (`--sv`) or a pre-synthesized Yosys JSON netlist, along with pin constraints (`.pcf` or `.cst`), optional timing constraints (`.sdc`), and a device database. Everything from parsing to writing the final configuration file happens inside one process.

![End-to-end compilation pipeline inside Siloom.](pipeline-stages.svg)

## The five stages

1. **Synthesize.** For SystemVerilog input, the pure-Rust frontend (`siloom-frontend`) lowers modules into generic logic cells and arithmetic carry chains, plus optional block RAM and DSP macros on Gowin. `siloom-synth` optimizes the logic as an AIG, maps it to target LUTs, and simplifies flip-flops. Technology-mapped Yosys JSON passes through intact.
2. **Pack.** The target's packer groups mapped cells into physical hardware slices, wires up carry chains, assigns clock buffers, and lowers memory and DSP macros into device primitives.
3. **Place.** The placer (`siloom-place`) spreads cells across the chip with an analytical solver, legalizes them onto hardware sites, and refines positions against a fast timing estimator. For designs with 64 or more cells, Siloom evaluates multiple initial placement seeds (2 at `fast` effort, 4 at `default` and `high`) and keeps the best candidate before routing. If every initial candidate fails to route, up to 3 fallback seeds are tried at any design size.
4. **Route.** The router (`siloom-route`) connects every net on the chip's wire graph using negotiated-congestion A* search, routing disjoint batches in parallel across CPU cores.
5. **Refine.** At `default` and `high` effort (`fast` skips post-route refinement, except the Tang Primer 20K long-wire trial in native-only `--fs` builds), `siloom-flow` uses modeled routed delays to run setup passes (where effort, timing, and size conditions enable them; see [the effort table](timing.md#effort-levels-and-post-route-refinement)), repair hold violations, and (when triggered on `--sv` RTL inputs) remap critical logic cones by re-running packing, placement, and routing at reduced effort.

Optional board electrical preflight (`--board`) runs after design load and before place-and-route. Before writing configuration files, Siloom runs mandatory legality checks (`archcheck`) and optional in-memory equivalence verification (`--verify`). Passing `--html-report` writes a self-contained offline floorplan and timing report (`siloom-report`).

## Keeping core algorithms separate from chip details

FPGA families differ in their tile grids, switch boxes, hard blocks, and bitstream formats. Siloom enforces a strict boundary between architecture-neutral core crates and target crates.

![Architecture-neutral core crates separated from target crates by Rust traits.](core-vs-arch.svg)

Core crates (including `siloom-ir`, `siloom-frontend`, `siloom-synth`, `siloom-place`, `siloom-route`, `siloom-gpu`, `siloom-sta`, `siloom-flow`, `siloom-board`, `siloom-verify`, `siloom-prove`, and `siloom-report`) never depend on `siloom-arch-ice40`, `siloom-arch-gowin`, or `siloom-arch-interchange`. Each target plugs in through `DeviceView`, `Arch`, `Packer`, and `BitstreamEmitter` traits, and `cargo xtask check-workspace` verifies this layering rule in CI and locally.

Because the core is target-neutral, improvements to placement, parallel routing, or STA benefit every FPGA family at once.
