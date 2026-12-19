# siloom

- Maps/sets: use `rustc_hash::FxHashMap`/`FxHashSet` or `BTreeMap`/`BTreeSet` (never `std::collections::HashMap`/`HashSet`, enforced by `clippy.toml`).
- Shared layers: `siloom-ir`, `siloom-physdb`, `siloom-archive` (`LoadedArchive`, `FastRouterGraph`), `siloom-flow` (PnR + STA orchestration), `siloom-testkit`, and `siloom-cli` (glue combining frontend and `siloom-arch-*`).
- Core crates must not depend on `siloom-arch-*`; arch crates must not depend on `siloom-frontend`. Vendor-specific modules belong in `siloom-arch-*`, not `siloom-frontend`.
- `unsafe_code` is quarantined to `crates/siloom-archive/src/lib.rs` and `crates/siloom-gpu/src/lib.rs`.
- Verify with `cargo xtask ci` (covers fmt, clippy, tests, docs, workspace layering checks, and fast benches).
