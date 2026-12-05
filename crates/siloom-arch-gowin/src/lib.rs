//! Gowin FPGA architecture support (`GW1N`, `GW2A`, `GW5A`):
//! - `device`: `.gwdb` / Apycula device graph ([`GowinDevice`]) and zero-copy `rkyv` view ([`GowinArchivedDevice`]).
//! - `cst`: Strict `.cst` constraint parser (`IO_LOC "port" pin;`).
//! - `arch`: [`GowinArch`] timing, legality, and tech library.
//! - `pack`: [`GowinPacker`] (`LUT1..4`, `DFF*`, `ALU`, `MUX2_LUT5..8`, `BSRAM`, `PLL`, `DSP`, `IOB`).
//! - `emit`: [`GowinEmitter`] emitting `gowin_pack`-compatible PNR JSON.
//! - [`stubs`]: Built-in Verilog black-box declarations for Gowin vendor primitives.

mod apycula;
mod apycula_msgpack;
mod arch;
mod cst;
mod device;
mod emit;
mod legality;
mod pack;
mod shannon;
pub mod stubs;
#[cfg(test)]
mod tests;
mod timing;

pub use arch::{
    ALU0_Z, ALUS_PER_TILE, BSRAM_Z, BUFG_Z, DHCEN_Z, DLL_Z, DQS_Z, DSP_BASE_Z, GowinArch,
    IOLOGICA_I_Z, IOLOGICA_O_Z, IOLOGICB_I_Z, IOLOGICB_O_Z, OSC_Z, PINCFG_Z, PLL_Z,
    gowin_mux_level, gowin_tech_library, is_gowin_dff, is_gowin_dsp, is_gowin_iologic,
    is_gowin_osc,
};
pub use cst::GowinCst;
pub use device::{
    GOWIN_NAMES_SCHEMA_VERSION, GowinArchivedDevice, GowinBel, GowinDb, GowinDevice, GowinError,
    GowinNamesArchive, GowinPip, LoadedGowinNames, apycula_archive_digest,
};
pub use emit::GowinEmitter;
pub use legality::{
    check_gowin_cls_legality, check_gowin_dsp_legality, check_gowin_placement_legality,
    check_gowin_slice_legality,
};
pub use pack::{GowinPacker, promote_global_clocks};
pub use stubs::{
    gowin_blackbox_module_names, gowin_explicit_io_pad_ports, gowin_primitive_stub_list,
};
pub use timing::GowinTiming;
