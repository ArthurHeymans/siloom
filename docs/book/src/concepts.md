# FPGA concepts in two minutes

Before diving into how Siloom compiles a design, it helps to see the actual hardware pieces an FPGA toolchain maps your code onto and how timing works.

## Lookup tables, flip-flops, and routing switches

![4-input LUT, D flip-flop, and programmable routing switches (PIPs).](fpga-lut-and-routing.svg)

- **RTL (Register-Transfer Level).** The SystemVerilog or Verilog source code you write, describing registers and the combinational logic between them.
- **LUT (Lookup Table).** A tiny programmable truth table (16 bits of SRAM behind a 16-to-1 multiplexer on 4-input LUT architectures like iCE40 and Gowin) that implements any boolean function of its inputs `A`, `B`, `C`, and `D`. Synthesis converts RTL expressions into networks of LUTs, often by first simplifying them as an **And-Inverter Graph (AIG)** of two-input AND gates and inverters.
- **Flip-flop (DFF).** A 1-bit storage element that captures its `D` input on a rising clock edge and holds it on `Q` until the next clock edge.
- **Net and PIP (Programmable Interconnect Point).** A net is a logical connection from one driver pin to one or more sink pins. Routing a net means closing programmable switches (PIPs) along a grid of fixed wire tracks to connect the driver to every sink.
- **Logic cone.** The combinational network of LUTs feeding a single flip-flop input or output pin.

## Timing waveforms, setup/hold, and slack

![Digital timing waveform showing launch edge, propagation delay, setup slack, and hold window.](fpga-timing-waveform.svg)

In a simple single-clock register-to-register path, a signal leaves the launch flip-flop on one rising clock edge (after `t_clk-to-Q`), propagates through LUTs and routed wires, and must settle at the capture flip-flop's `D` input before the **setup** window of the next clock edge, without changing so early that it violates the **hold** window of the previous capture.

**Static Timing Analysis (STA)** adds up the modeled cell and wire delays along every path and compares them to the clock and I/O constraints from the `.sdc` file:

- **Slack** is the time margin left before the deadline. Negative setup slack means the signal arrives too late; negative hold slack means it can arrive too early. On the Tang Nano 9K self-test (27 MHz, 37.04 ns period), data on the worst path arrives at 7.34 ns and needs 0.14 ns of setup time, leaving +29.56 ns of setup slack (133 MHz Fmax).
- **Critical path.** In a single-clock design, the setup path with the least slack usually limits the maximum clock frequency (`Fmax`); shortening that path can raise `Fmax`. Hold violations are different: they often need additional delay rather than less.

## Verification terms

- **Legality check (`archcheck`).** Checking that no two cells share a physical site, no two nets short the same wire, and the modeled architecture rules are satisfied.
- **SAT solver.** A boolean satisfiability engine used to prove mathematically that two logic cones produce the exact same output for every possible input combination, or to produce a concrete counterexample where they differ.
