# Why Siloom is fast

Place-and-route speed comes down to avoiding repeated setup work before routing starts and scaling cleanly across CPU cores once routing runs. Siloom targets four main bottlenecks.

## Validated zero-copy archives and lookahead caches

Even modest FPGAs have large routing graphs: iCE40 UP5K has over 100,000 wires and 1.2 million switch entries, and Gowin GW1N-9C has over 118,000 wire IDs. Decompressing an Apycula `.msgpack.xz` database and rebuilding the routing graph from scratch takes about two seconds on GW1N-9C before placement even starts.

The first time Siloom loads a device database, it writes a `.slmar` binary archive serialized with `rkyv` under `$XDG_CACHE_HOME/siloom/devices/` (or `~/.cache/siloom/devices/`). On later runs, `LoadedArchive::from_file` reads the `.slmar` file into an aligned buffer and validates it with `bytecheck` so the routing graph can be accessed directly with zero object-graph reconstruction.

![First run versus warm cached build in Siloom.](cache-and-lookahead.svg)

On Gowin GW1N-9C, that cache cuts database loading by roughly 6 to 10x on warm runs compared to a cold `.msgpack.xz` parse (on iCE40, the CLI currently still parses IceStorm's `chipdb-*.txt` before opening the archive, so the cache win is largest on Gowin).

A* routing also needs a fast wire-delay estimate between tiles. Siloom computes approximate tile-level lookahead tables per sink class as designs need them and caches them under `<cache>/lookahead/v2-<graph-hash>/`. Building with `--features gpu` computes uncached lookahead tables on CUDA and falls back to the CPU automatically if CUDA is unavailable. For native Gowin `.fs` bitstreams, fuse tables live in a separate `.gwfuses` sidecar so builds that only need timing or PNR JSON never load them.

## Dense placement state and cheap undo

Placement tries thousands of small cell moves and rejects most of them. Siloom stores placement in flat arrays (`PhysState`) indexed by dense integer cell and site IDs. Speculative placement moves log their edits into an `UndoJournal`; accepting clears the log, and rejecting replays it in reverse without copying the chip state.

## Deterministic parallel routing

Routing is one of the most expensive stages of a build, especially when lookahead tables are cold. Running A* across threads is tricky because two threads routing nearby nets can race on shared wire congestion, causing non-deterministic outputs.

Siloom groups nets by their bounding boxes into batches whose regions do not overlap, keeping wire conflicts rare. Worker threads route all nets in a batch in parallel using private scratch buffers. At commit time, Siloom applies the routes in a fixed net order; if two nets in the same batch still picked a shared wire, the later net is replayed serially against the updated congestion map.

![Disjoint-batch parallel routing producing bit-identical results across thread counts.](parallel-routing.svg)

Because every conflict resolves in a fixed order and `clippy.toml` bans `std::collections::HashMap` and `HashSet` workspace-wide, 1 thread and N threads emit bit-identical routes and configuration outputs (`1T` vs `4T` route hashes are checked in CI, and real-device `attosoc` tests compare 1, 2, 4, and 8 threads). Measured on a 16-thread Linux workstation with a `--release` build on the Tang Nano 9K self-test (623 cells, 1,490 nets, `siloom gowin --threads 1` vs `16`), warm-cache routing speeds up by roughly 1.4 to 1.7x and cold-lookahead routing by roughly 4.5 to 5.5x while producing byte-identical outputs.

## Native bitstream emission

Writing bitstreams directly in Rust (`ice40 --bin` and `gowin --fs`) skips writing intermediate files for an external packer and avoids spawning Python (`gowin_pack`) on Gowin builds.
