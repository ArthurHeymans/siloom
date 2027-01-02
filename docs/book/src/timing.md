# How Siloom hits better timing

Keeping synthesis, placement, routing, and static timing analysis inside one binary lets Siloom feed timing information forward at every stage and reshape slow logic once routed wire delays are known.

![Frozen synthesis versus Siloom timing feedback and post-route refinement.](timing-loop.svg)

## Timing models across the flow

Different stages need different speed-versus-accuracy trade-offs, so Siloom pairs two timing layers built on the same device delay tables and SDC constraints:

- **Placement and multi-seed ranking.** During placement, `PlacementTiming` estimates net delays from tile distances so the placer can weight critical nets without running full routing. For designs with at least 64 cells, Siloom evaluates multiple initial placement seeds (2 at `fast`, 4 at `default` and `high`, with up to 3 fallback seeds if routing fails) and ranks candidates by estimated timing and half-perimeter wirelength.
- **Routed STA and incremental updates.** Once initial routing finishes, `StaEngine` computes setup and hold slack across the routed wire graph. It handles SDC clocks, phase-shifted generated clocks, false paths, multicycle paths, min/max delays, and bus skew bounds. For route-only edits, `StaEngine` recomputes only the dirty timing cone touched by the rerouted nets; property tests verify that incremental updates match a fresh full STA run to 0 ps.

## Effort levels and post-route refinement

`--effort` controls how much post-route work Siloom performs once modeled wire delays exist for every routed net:

| Effort | Initial placement seeds (64+ cells) | Post-route passes |
| --- | --- | --- |
| `fast` | 2 | None, except the Tang Primer 20K long-wire trial in native-only `--fs` builds |
| `default` | 4 | Critical-net reroute, LUT pin swapping, up to two re-placement rounds (rerouting moved nets), RTL cone remapping, hold repair. Setup passes run when timing fails, the margin is thin, or the design has at most 4,000 cells. |
| `high` | 4 | Critical-net reroute if setup fails, up to two re-placement rounds with full rerouting (stopping once setup is met), a whole-design timing reroute, LUT pin swapping, hold repair, RTL cone remapping |

Two logic-level optimizations benefit directly from running inside the same binary as the router:

![LUT pin swapping and RTL critical-cone remapping on a routed design.](post-route-refinement.svg)

- **LUT pin swapping (local edit).** A physical 4-input LUT has different propagation delays on its four input pins. If a late-arriving critical signal lands on a slow pin such as input `A` while an early signal sits on a fast pin such as input `D`, Siloom swaps the two signals, permutes the LUT's truth table, and reroutes the swapped pins locally. Because moving pins changes the timing graph, Siloom re-times the candidate with a fresh `StaEngine` and keeps the edit only when timing improves without introducing or worsening a hold violation.
- **Critical-cone remapping (RTL input only).** At `default` and `high` effort, Siloom extracts small combinational cones along the worst critical paths, remaps them into shallower LUT structures using routed arrival times, and re-runs packing, placement, and routing at one effort level lower. Remapping keeps the candidate when `PnrOutcome::improves_on` accepts it: eliminating or avoiding hold violations first, then improving setup timing, and on equal timing preferring fewer routing switches (PIPs) followed by lower estimated wirelength.

On the Tang Nano 9K self-test (27 MHz clock), `--effort fast` reaches 120 MHz, `default` reaches 133 MHz (+29.56 ns setup slack, matching `benchmarks/qor_baseline.json`), and `high` reaches 141 MHz with RTL cone remapping accepted. In the same baseline file, PicoRV32 `attosoc` reaches 77 MHz on Gowin GW1N-9C and 59 MHz on iCE40.

## Clock promotion and fast enable paths

High-fanout clocks and enables can dominate critical paths if routed on general fabric wires. On Gowin targets, Siloom compares direct and buffered routes for eligible clocks and keeps the better result. On Tang Primer 20K (`GW2A-18C`) native `--fs` builds, Siloom also evaluates dedicated long-wire enable channels (`LW0` and `LW1`) for eligible registered enable banks (64 to 256 DFF0 loads in the characterized left regions) and keeps them when they legally improve timing or routing cost.

## Enforcing timing in CI

`--timing-policy` turns timing analysis into a build gate:

- `report` (default) prints violations and continues.
- `strict` blocks configuration output on negative setup, hold, or bus skew slack, unmatched clocks, or unconstrained capture endpoints.
- `signoff` additionally rejects missing setup or hold checks, estimated cell arcs, unclocked paths, unused path exceptions, incomplete I/O delays, and any disagreement with a fresh full STA run.
