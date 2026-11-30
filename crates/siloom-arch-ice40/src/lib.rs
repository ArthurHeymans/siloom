//! Lattice iCE40 architecture support (`iCE40LP` / `iCE40HX` / `iCE40UP5K`):
//! - `device`: Strict line-numbered IceStorm `chipdb-*.txt` parser implementing `DeviceView`.
//! - `pcf`: Strict `.pcf` constraint parser (`set_io`) rejecting duplicates and typos.
//! - `arch`: [`struct@Ice40Arch`] (shared tile control-set & global-network legality, `icetime` timing) and tech library.
//! - `timing`: Speed-grade-specific `iCE40HX` / `iCE40LP` / `iCE40UP5K` timing tables.
//! - `pack`: [`Ice40Packer`] (`SB_LUT4`, `SB_DFF*`, `SB_CARRY`, `SB_IO`, `SB_GB*`, `SB_RAM40_4K*`, `SB_SPRAM256KA`, `SB_MAC16`, `SB_HFOSC`, `SB_PLL40_*`).
//! - `emit`: [`Ice40Emitter`] (family defaults, `.ram_data`, `.extra_bit`, full `0/1` mux-bit conflict checking).
//! - `stubs`: Verilog black-box declarations for `--sv` frontend elaboration.

mod arch;
mod device;
mod emit;
mod pack;
mod pcf;
pub mod stubs;
#[cfg(test)]
mod tests;
pub mod timing;

pub use arch::{Ice40Arch, ice40_tech_library};
pub use device::{
    CBit, ExtraBit, ExtraCellMeta, Ice40Bel, Ice40Device, Ice40Error, Ice40Pip, TileBitsDesc,
    TileKind,
};
pub use emit::Ice40Emitter;
pub use pack::{Ice40Packer, fold_lut4_const};
pub use pcf::Ice40Pcf;
pub use stubs::{ice40_black_box_stubs, ice40_blackbox_module_names, ice40_primitive_stub_list};
pub use timing::{
    ICE40_TIMING_HX, ICE40_TIMING_LP, ICE40_TIMING_UP5K, Ice40SpeedGrade, Ice40Timing,
};
