//! Lattice iCE40 `.asc`, PCF, and `chipdb-*.txt` parsers and the independent
//! canonical post-emit decoder.

pub mod asc;
mod bram;
pub mod chipdb;
pub mod decode;
pub mod pcf;
pub mod prims;
mod spi;

pub use asc::{AscFile, AscTile};
pub use chipdb::{CBit, Ice40BitDb, Switch, SwitchKind, TileKind};
pub use decode::{DecodedIce40, decode_asc};
pub use pcf::{Ice40Pcf, PortBitKey};
pub use prims::lower_ice40_reference;
