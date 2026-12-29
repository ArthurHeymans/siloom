# Trusting the bitstream

An FPGA toolchain can fail silently in two ways. It can emit an illegal configuration with shorted wires or colliding sites, or it can emit a legal configuration whose logic no longer matches the input design. Siloom guards against both with a mandatory legality gate, opt-in equivalence verification before writing configuration files, and built-in RTL formal tools.

![Compile-time legality gate and opt-in in-memory verification before writing configuration files.](verification-wall.svg)

## Wall 1: mandatory legality gate

Every configuration emitter (`BitstreamEmitter::emit_config`, `Ice40Emitter::configure`, and `GowinEmitter::configure_with_gpio`) borrows `&LegalDesign`. `LegalDesign` has private fields, cannot be deserialized, and in production code is only minted by `archcheck_into` after verifying every cell placement, modeled site rule, and wire ownership constraint.

`LegalDesign::unchecked` exists only behind `cfg(any(test, feature = "testing"))`, and `cargo xtask check-workspace` rejects unchecked construction outside tests. A bug in placement, routing, or refinement cannot bypass `archcheck` and write an illegal design.

## Wall 2: opt-in verification before writing

Passing `archcheck` proves the layout is legal, not that it computes the right function. Passing `--verify` enables functional verification, which runs **in memory before writing any configuration file** so a failed check writes no `.asc`, `.bin`, `.fs`, or PNR JSON to disk (cache entries and `--timing-json` may still be written earlier in the run).

`siloom-verify` has zero dependencies on any `siloom-arch-*` crate. It reconstructs a logical netlist from the generated output and compares every combinational cone against the mapped input netlist using `ConeEquivOracle` (exhaustive simulation for small cones, plus Siloom's built-in CDCL SAT solver for larger ones). For `--sv` builds, `--verify` also proves the RTL-to-LUT mapping step, including removed and merged registers.

Coverage depends on the target:

- **iCE40 (`.asc` and `.bin`):** Both formats are decoded independently using IceStorm's chipdb and checked for routing, tile configuration, and RAM contents. The SPI `.bin` decoder also validates the CRC.
- **Gowin (PNR JSON and `.fs`):** Integrated `siloom gowin --verify` checks `.fs` commands, CRCs, checksum, and every bit against the resolved fuse grid. It proves logical equivalence on the routed JSON using wire tables supplied by the CLI from `siloom-arch-gowin`, without reconstructing circuit logic directly from raw fuses. Standalone `siloom verify gowin` without a wire resolver checks endpoints only.
- **Opaque hard blocks:** Hard blocks whose internal memory contents are not modeled by SAT (such as block RAMs) are reported explicitly in the verdict rather than silently claimed as proved. Any unproved step fails closed, except these explicitly listed opaque blocks whose pins and configuration are checked.

## Trust boundary at a glance

| Layer | Status | What it checks |
| --- | --- | --- |
| `archcheck` (`&LegalDesign`) | Always runs | Modeled site legality, routing connectivity, zero wire overlap |
| `--verify` (`siloom-verify`) | Opt-in, before writing config | RTL mapping proof + post-emit combinational equivalence |
| `siloom prove` / `siloom diff` | Standalone CLI | SystemVerilog assertions and module-edit equivalence |
| Trusted today | Not proved by `--verify` | SystemVerilog elaboration, device timing/fuse tables, opaque hard-block internals |

## Proving RTL before synthesis

Siloom includes `siloom-prove` for formal RTL checks with no external solver required:

- **`siloom diff`** compares two versions of a module across input sequences to check whether an edit changed behavior (reporting `UNDECIDED` if uninitialized registers can diverge).
- **`siloom prove`** checks SystemVerilog assertions using bounded search, induction, and invariant search, replaying counterexamples and independently checking proofs.

For details, see the [proving guide](https://github.com/ArthurHeymans/siloom/blob/master/docs/proving.md) (also printed by `siloom prove --help`) and the [verification invariant matrix](https://github.com/ArthurHeymans/siloom/blob/master/docs/verification.md).
