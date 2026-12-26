# Proving properties of a design

`siloom prove` shows that a design keeps its promises for every input
sequence, however long, or prints a short run that breaks one. `siloom diff`
shows that an edit left the behaviour of a module unchanged, or prints a run
in which it differs. Both need only the `siloom` binary.

## Which command

- You edited a module and its behaviour should be the same: `siloom diff`.
  There is nothing to write.
- You wrote a new module, or want to know that one is right: `siloom prove`.

## Compare two versions

```sh
git show HEAD:src/fifo.v > /tmp/old_fifo.v
siloom diff --old /tmp/old_fifo.v --new src/fifo.v --top fifo -G NUM=16
```

Files that both versions share go at the end, without a flag. `SAME` covers
every input sequence. `CHANGED` prints the inputs and the output that differs.
Registers without an initial value power up with garbage. If the new version can
then do something that the old one perhaps cannot, the answer is `UNDECIDED` and
names the output. iCE40 and Gowin devices clear their registers: compare with
`--power-up zero` for them.
A changed latency is a change. An input
that only one version has can take any value, and an output that only one has
is not compared.

## Prove a design

Three kinds of file take part:

| File | Says | Who answers for it |
|---|---|---|
| Specification, `--spec` | what is assumed, promised and must stay possible | the person who asked for the design |
| Design | how it works | nobody has to trust it |
| Hints, `--hint` | facts about the inside of the design | nobody has to trust them |

```sh
siloom prove --spec fifo_spec.sv --hint fifo_hints.sv src/fifo.v
```

### The specification

A module that instantiates the design. Its inputs are free: the proof covers
every value they can take on every clock.

```systemverilog
module fifo_spec(input logic clk, reset, write, read, input logic [7:0] data_in);
  logic space, avail;
  logic [7:0] data_out;
  fifo #(.NUM(16)) dut(.clk, .reset, .space_available(space), .write_data(data_in),
    .write_strobe(write), .data_available(avail), .read_data(data_out),
    .read_strobe(read), .more_available());

  logic started = 0;
  always_ff @(posedge clk) started <= 1;

  // Assumed: what the logic around the design guarantees.
  starts_in_reset:  assume property (@(posedge clk) !started |-> reset);
  write_when_space: assume property (@(posedge clk) write |-> !reset && space);
  read_when_avail:  assume property (@(posedge clk) read |-> !reset && avail);

  // A model of what the design should do, as simple as possible.
  logic [7:0] q [14];
  logic [4:0] used;
  always_ff @(posedge clk)
    if (reset) used <= 0;
    else begin
      used <= used + write - read;
      if (read) for (int i = 0; i < 13; i++) q[i] <= q[i+1];
      if (write) q[used - read] <= data_in;
    end

  // Promised.
  avail_right: assert property (@(posedge clk) started |-> avail == (used != 0));
  in_order:    assert property (@(posedge clk) started && used != 0 |-> data_out == q[0]);

  // Must be possible, or the promises above are empty.
  fills: cover property (@(posedge clk) used == 14);
endmodule
```

- Describe the behaviour, not the implementation. Compare with a simple model
  (a queue, a counter, a table) where you can: one comparison replaces many
  separate rules.
- Assume only what the surrounding logic really guarantees. Every assumption
  is listed in the result.
- Give every check a name, and one `cover` to every situation that matters.
- Bound every wait, and drop it when a reset comes in between:
  `assert property (@(posedge clk) disable iff (reset) req |-> ##[1:8] ack)`.
- Registers without an initial value start with any value, those of the
  specification too. A promise about them can break in step 0. Use `started` as
  above to ignore them before the reset. A synchronizer without a reset needs a
  few clocks more.
- Connect a bidirectional port to a `wire` that the specification drives when
  the other side would: `assign bus = chip_drives ? chip_data : 'z;`. That two
  drivers never disagree is promised without being written: it shows up as
  `bus._tri_contention`. A driver whose enable has no initial value can break it
  in step 0. That is real, unless the device clears its registers: then use
  `--power-up zero`.
- `` `define `` and `` `include `` are not allowed here. Use `localparam`, or
  pass several files with `--spec`. A package that the specification uses has to
  be one of them, even if the design uses it as well.

`siloom` refuses a proof that rests on anything else:

- A design may use nothing of the specification but its own ports. `siloom` builds
  it a second time where no name leads out of it, and refuses it if anything is
  missing or different. A module of the specification in the design is refused as
  well: pass its file with the design.
- A specification may not use `$root`: start a path with the name of the top
  module. It may not import a package outside of a module, which would be for the
  design as well: write `module spec import cfg::*; (input logic clk);`. What it
  binds into the design may not be or have a module of the design, and cannot be
  read from outside.
- A design file may not use `bind`. The target of a `defparam` may not start with
  the name of an instance, module or block of the specification.
- With the hints, the design, the specification and the clocks have to be the
  same as without.
- A `cover` counts only if the inputs bring it about, not a lucky power-up value
  or a signal that nothing drives.
- An `assume` outside the top module of the specification is not believed. It
  has to be proved like an `assert`; in a hint, it is one more hint.
- A promise whose trigger never happens, and a `cover` that cannot be reached,
  make the result `EMPTY`.
- The macros are the ones of a build. `FORMAL` is not defined, so that a design
  cannot behave differently under proof.

### Read the result

| Result | Meaning | What to do |
|---|---|---|
| `PROVED` | every promise holds for ever | look at the blind spots |
| `FAILED` | the run shown breaks a promise | fix the design; or the run is impossible in practice, and an assumption is missing |
| `UNDECIDED` | no run breaks it in the steps shown as `open>N`, no proof either | write hints |
| `EMPTY` | the specification has no `assert`, or rules out what it asks for | fix the specification |

Each check has a line of its own:

| Shown | Meaning |
|---|---|
| `proved` | holds in every run |
| `BREAKS@7` | broken in step 7 of the run below; steps are clock edges, from 0 |
| `open>40` | holds in the first 40 steps, not proved beyond. At `--depth` the search stops: a wait of 40 clocks needs more |
| `wrong@7` | a hint that does not hold |
| `step 7` | a `cover` that can be reached |
| `unseen>40`, `NEVER` | a `cover` not reached in 40 steps, or shown to be impossible |

Changing an assumption or a promise changes the claim. Tell the person who
asked for the design; do not do it to make a proof pass.

*Blind spots* judge the specification. After a proof, every internal one-bit
signal of the design is tied to 0 and to 1, and every wider register is frozen.
A fault is listed when the design then acts differently, no promise breaks and
every `cover` can still be reached, whatever the inputs. `searched 13 steps` means that this is not proved, only
that no run of that length breaks a promise. Each line is a question: does the
specification forget something, or does this not matter? A proof with many
blind spots says little. The faults are put into the logic after it has been
simplified, so now and then the same fault in the source is noticed after all.

`--json` prints everything, including all signals of a run. There, an `assert`
is `proved`, `broken` or `open`, and a `cover` is `reached`, `impossible` or
`not_reached`. A blind spot with `searched_steps` null is proved. `--vcd DIR` writes
a waveform of every failure and difference. The exit status is 0 only for `PROVED` and `SAME`.

### Write hints

A proof has to rule out states that never occur, and the engine does not know
which those are. For an `UNDECIDED` promise the result shows a state from which
it would break. Decide whether the design can reach that state:

- It can: this is a bug. Search further with `--depth` and `--timeout`.
- It cannot: assert the reason, the relation between registers that the state
  violates. Hints live in a separate file, attached with `bind`. They can read
  every signal and change nothing: the design has to be the same without them.
  The design may not name anything outside of itself.

```systemverilog
module fifo_hints(input logic clk);
  count_ok: assert property (@(posedge clk)
    fifo_spec.started |-> fifo_spec.dut.count == fifo_spec.used && fifo_spec.used <= 14);
  ptr_ok: assert property (@(posedge clk) fifo_spec.started |->
    fifo_spec.dut.wr_ptr == 4'(fifo_spec.dut.rd_ptr + fifo_spec.used));
  for (genvar i = 0; i < 14; i++) begin : g
    slot: assert property (@(posedge clk) fifo_spec.started && fifo_spec.used > i |->
      fifo_spec.q[i] == fifo_spec.dut.ram[4'(fifo_spec.dut.rd_ptr + i)]);
  end
endmodule
bind fifo_spec fifo_hints h(.clk);
```

Typical hints: how the registers of the design relate to the model, the range
of a counter, which states exclude each other, where each stored value lives.
A hint is proved along with the promises. A wrong one does no
harm. If the search finds a run that breaks it, it is reported as `wrong@N`; one
that is still `open>N` may be wrong as well.

## When it takes too long

- Prove one module at a time, with small parameters (`NUM=16`, not `4096`).
- Prefer more hints over a longer `--timeout`.
- Memories up to `--max-memory-words` are modelled word by word.
- `--timeout` applies to the search, to checking the proof and to the blind
  spots separately. A single hard question of the check can overrun it.

## Limits

- One clock. `siloom diff` refuses versions that work on different clocks or
  edges, or on a clock that the module computes itself.
- A clock that is also read as data takes two steps per cycle, one for each
  level. A register whose input changes with its own clock is refused.
  A hint may read the clock like that only if the design or the specification
  does.
- What happens between two clock edges is not seen. An asynchronous reset acts at
  the next edge, and a latch follows its input once per step. `SAME` is
  about clock edges only. As a safeguard, `siloom diff` refuses two versions if a
  register of the same name has another asynchronous reset or is a latch in only
  one of them, or if an output depends on a kind of register (with this reset, a
  latch, neither) in only one of them. It does not count them, does not look at
  what enables a latch, and takes all resets that come from registers for one.
- Two-valued logic: no X or Z, except that unknown start values can be anything.
- Vendor primitives are black boxes. Their outputs can take any value.
  `siloom diff` refuses them: compare the modules around them.
- The reading of the source by `svlang` is trusted, as it is for a build. That
  includes the values of parameters, which it works out before the design is
  taken out of its surroundings.

## Keep a claim from changing

The result carries a hash of the claim: the specification, its top module,
parameters, macros and the power-up setting. `--expect-claim HASH` fails when
it differs. Protect the specification files and the place where the hash is
stored with a required review, such as `CODEOWNERS`.
