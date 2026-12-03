//! Shared helpers for siloom tests, benches, and `xtask`.
//!
//! - [`arch`]: configurable [`arch::TestArch`] mock delegating to [`siloom_physdb::MockArch`].
//! - [`netlist`]: small netlist builders and structural queries for assertions.
//! - [`devices`]: discovery of real device databases (IceStorm chipdb, Apycula)
//!   and external tools, honouring the `SILOOM_*` environment variables.
//! - [`bench`](mod@bench): a minimal timing harness for `harness = false` benches.
//!
//! Only used as a dev-dependency (and by `xtask`); never a runtime dependency.

pub mod arch;
pub mod bench;
pub mod devices;
pub mod netlist;
