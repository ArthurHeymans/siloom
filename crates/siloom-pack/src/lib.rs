//! Per-family packing traits (`Packer`), configuration/bitstream emission
//! (`BitstreamEmitter`), and a mock packer for the synthetic mock grid.

use siloom_ir::{IrError, Netlist};
use siloom_physdb::{DeviceView, LegalDesign, PackedDesign};
use thiserror::Error;

#[derive(Debug, Error)]
pub enum PackError {
    #[error("unsupported primitive cell kind `{0}` for target family `{1}`")]
    UnsupportedPrimitive(String, String),
    #[error("packing failed: {0}")]
    Failed(String),
}

#[derive(Debug, Error)]
pub enum EmitError {
    #[error("bitstream/config emission failed: {0}")]
    Failed(String),
}

/// Netlist edits during packing/emission fail with the IR error text.
impl From<IrError> for PackError {
    fn from(e: IrError) -> Self {
        Self::Failed(e.to_string())
    }
}

/// Emitters reuse packer parameter helpers; keep their message.
impl From<PackError> for EmitError {
    fn from(e: PackError) -> Self {
        Self::Failed(e.to_string())
    }
}

impl From<IrError> for EmitError {
    fn from(e: IrError) -> Self {
        Self::Failed(e.to_string())
    }
}

/// Family-specific packer transforming a techmapped [`Netlist`] into a typed
/// [`PackedDesign`] with clusters, fixed BEL locks, and pin bindings.
pub trait Packer: Send + Sync {
    fn family(&self) -> &str;
    fn pack(&self, netlist: &Netlist, db: &dyn DeviceView) -> Result<PackedDesign, PackError>;
}

/// Family-specific textual/binary configuration emitter (e.g. IceStorm `.asc`
/// for `icepack`, or Apicula JSON/FASM for `gowin_pack`).
///
/// Requires a [`LegalDesign`] proof token produced by [`siloom_physdb::archcheck_into`]
/// so unrouted or illegal designs cannot be emitted.
pub trait BitstreamEmitter: Send + Sync {
    fn emit_config(&self, db: &dyn DeviceView, design: &LegalDesign) -> Result<String, EmitError>;
}

/// Mock packer that accepts only `LUT4`, `DFF` and `IOB` cells and returns the
/// netlist unclustered. It does not consult the `DeviceView`.
#[derive(Debug, Default)]
pub struct MockPacker;

impl Packer for MockPacker {
    fn family(&self) -> &str {
        "mock"
    }

    fn pack(&self, netlist: &Netlist, _db: &dyn DeviceView) -> Result<PackedDesign, PackError> {
        for cell in &netlist.cells {
            let kind = netlist.interner.resolve(cell.kind);
            if !matches!(kind, "LUT4" | "DFF" | "IOB") {
                return Err(PackError::UnsupportedPrimitive(
                    kind.to_owned(),
                    self.family().to_owned(),
                ));
            }
        }
        Ok(PackedDesign::from_netlist(netlist.clone()))
    }
}
