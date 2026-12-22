//! Application layer behind the `siloom` binary, shared with its integration
//! tests and `xtask`.
//!
//! Core crates must not depend on `siloom-arch-*`, and architecture crates
//! must not depend on the frontend, so the glue that combines them lives here:
//!
//! - [`compile`]: the mapping, place-and-route and refinement pipeline.
//! - [`targets`]: per-architecture frontend presets and the Gowin routing
//!   resolver used for post-emit verification.

pub mod compile;
pub mod targets;
