//! Independent Gowin `gowin_pack`-compatible PNR JSON parser, validator,
//! and canonical post-emit decoder.

mod bsram;
pub mod decode;
mod fs;
pub use fs::{FsContents, check_fs};
pub mod json;
pub mod prims;

pub use decode::{DecodedGowin, GowinWireResolver, MapWireResolver, decode_gowin_pnr_json};
pub use json::{GowinPnrCell, GowinPnrDoc, GowinPnrNet, RoutingEntry};
pub use prims::lower_gowin_reference;
