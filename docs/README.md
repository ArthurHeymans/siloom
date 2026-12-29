# Siloom documentation

- [The Siloom Book](book/src/SUMMARY.md) ([published online](https://arthurheymans.github.io/siloom/book/)) - Illustrated overview of Siloom's pipeline, speed, timing optimizations, verification, and target scope.
- [Targets and native bitstreams](TARGETS.md) - Supported iCE40 and Gowin devices, native `.bin`/`.fs` coverage, device databases, CI timing policies, SDC details, lookahead caching, and optional CUDA acceleration.
- [Proving a design](proving.md) - Using `siloom prove` and `siloom diff` for formal RTL verification.
- [Verification invariants](verification.md) - Invariant-to-oracle matrix mapping compile-time guards to runtime and formal checks.
- [Development and CI](DEVELOPMENT.md) - Workspace crate map, `xtask` commands, QoR baseline policy, hardware self-test gate, and workspace invariants.
- [Benchmarks](../benchmarks/README.md) - Benchmark fixtures, QoR baselines, and Gowin timing and long-wire calibration suites.
