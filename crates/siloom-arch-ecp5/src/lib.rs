//! Lattice ECP5 architecture support (Project Trellis / `ecppack` ecosystem:
//! `LFE5U-12F`, `LFE5U-25F`, `LFE5U-45F`, `LFE5U-85F`):
//! - `device`: Project Trellis JSON (`devices.json`, `tilegrid.json`, `iodb.json`, chipdb)
//!   ingestion, zero-copy `rkyv` archive round-trip ([`Ecp5ArchivedDevice`]), and synthetic
//!   mini-ECP5 fixture ([`Ecp5Device::synthetic_mini`]).
//! - `lpf`: Strict Lattice `.lpf` constraint parser (`LOCATE COMP`, `IOBUF PORT`, `FREQUENCY`,
//!   `SYSCONFIG`, `BLOCK`) with SDC clock conversion.
//! - `arch`: [`Ecp5Arch`] speed-grade timing tables, PLC2 slice/tile legality, and
//!   [`ecp5_tech_library`].
//! - `pack`: [`Ecp5Packer`] (`LUT4` + `TRELLIS_FF` slice packing, `CCU2C` carry chains,
//!   `TRELLIS_IO` locking, `DCCA`, `DP16KD`, `MULT18X18D`, `EHXPLLL`).
//! - `emit`: [`Ecp5Emitter`] emitting `ecppack`-compatible Trellis text `.config` files.

mod arch;
mod device;
mod emit;
mod lpf;
mod pack;
#[cfg(test)]
mod tests;

pub use arch::{Ecp5Arch, Ecp5Timing, ecp5_tech_library};
pub use device::{
    ECP5_NAMES_SCHEMA_VERSION, Ecp5ArchivedDevice, Ecp5Bel, Ecp5Db, Ecp5Device, Ecp5Error,
    Ecp5NamesArchive, Ecp5Pip, Ecp5Tile, LoadedEcp5Names, SpeedGrade,
};
pub use emit::Ecp5Emitter;
pub use lpf::{Ecp5Lpf, LpfFrequency};
pub use pack::{Ecp5Packer, fold_lut4_const};
