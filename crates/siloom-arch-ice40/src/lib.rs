//! Lattice iCE40 architecture support (`iCE40UP5K-SG48` / MCH2022 badge):
//! - [`device`]: Strict line-numbered IceStorm `chipdb-5k.txt` parser implementing `DeviceView`.
//! - [`pcf`]: Strict `.pcf` constraint parser (`set_io`) rejecting duplicates and typos.
//! - [`arch`]: `Ice40Arch` (shared tile `CLK`/`CEN`/`SR`/`NegClk` legality) and tech library.
//! - [`pack`]: `Ice40Packer` (`SB_LUT4` constant folding, `SB_DFF*` lowering, `SB_CARRY` chains, `SB_IO`).
//! - [`emit`]: `Ice40Emitter` (UP5K defaults + full `0/1` mux-bit conflict checking).

mod arch;
mod device;
mod emit;
mod pack;
mod pcf;
#[cfg(test)]
mod tests;

pub use arch::{Ice40Arch, ice40_tech_library};
pub use device::{
    CBit, ExtraBit, Ice40Bel, Ice40Device, Ice40Error, Ice40Pip, TileBitsDesc, TileKind,
};
pub use emit::Ice40Emitter;
pub use pack::{Ice40Packer, fold_lut4_const};
pub use pcf::Ice40Pcf;
