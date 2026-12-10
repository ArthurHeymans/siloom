//! Read-only netlist queries shared by the LUT and flip-flop passes.

use rustc_hash::FxHashSet;
use siloom_ir::{CellId, NetId, Netlist, PortDir, Signal};

use crate::TechLibrary;
use crate::generic::GenericDff;
use crate::mapper::is_keep_attr;

/// Nets bound to any top-level port bit.
pub(crate) fn top_port_nets(nl: &Netlist) -> FxHashSet<NetId> {
    let mut set = FxHashSet::default();
    for tp in &nl.top_ports {
        for sig in &tp.bits {
            if let Signal::Net(nid) = *sig {
                set.insert(nid);
            }
        }
    }
    set
}

/// Signal on the first port of `cid` named `port`.
pub(crate) fn cell_port_signal(nl: &Netlist, cid: CellId, port: &str) -> Option<Signal> {
    nl.cells[cid]
        .ports
        .iter()
        .find(|p| nl.interner.resolve(p.port) == port)
        .map(|p| p.signal)
}

/// Whether `net` has a `PortDir::Inout` user outside `dead` (bidirectional
/// terminals must not be rewired as ordinary inputs).
pub(crate) fn has_inout_user(nl: &Netlist, dead: &FxHashSet<CellId>, net: NetId) -> bool {
    nl.nets[net].users.iter().any(|u| {
        !dead.contains(&u.cell)
            && nl.cells[u.cell].ports.iter().any(|p| {
                p.port == u.port && p.dir == PortDir::Inout && p.signal == Signal::Net(net)
            })
    })
}

fn matches_protected_name(hier_name: &str, protected: &[String]) -> bool {
    protected.iter().any(|inst| {
        let dot_inst = inst.replace('/', ".");
        hier_name == inst
            || hier_name == dot_inst
            || hier_name.ends_with(&format!("/{inst}"))
            || hier_name.ends_with(&format!(".{dot_inst}"))
    })
}

/// Whether a flip-flop is pinned by `keep`, a placement attribute, a latch
/// marker, or a `protected` instance name.
pub(crate) fn is_protected_dff(nl: &Netlist, cid: CellId, protected: &[String]) -> bool {
    let cell = &nl.cells[cid];
    is_keep_attr(cell)
        || cell.attrs.contains_key("LOC")
        || cell.attrs.contains_key("BEL")
        || cell.attrs.contains_key("NEXTPNR_BEL")
        || cell.attrs.contains_key("LATCH")
        || cell.params.contains_key("LATCH")
        || matches_protected_name(&cell.hier_name, protected)
}

/// Parse a flip-flop's hardware power-up value if unambiguous for `lib`.
///
/// On Gowin (`lib.supports_dff_control_factoring`), power-up state is derived
/// from the primitive kind (`DFFS`/`DFFSE`/`DFFP`/`DFFPE` power up at `1`,
/// others at `0`); an explicit `INIT` param that contradicts the primitive's
/// power-up value is rejected as ambiguous. On other targets (e.g. iCE40),
/// all flops power up at `0` regardless of `SET`/`PRESET` kind.
pub(crate) fn dff_init_value(
    nl: &Netlist,
    cid: CellId,
    dff: GenericDff,
    lib: &TechLibrary,
) -> Option<bool> {
    let hw_default = if lib.supports_dff_control_factoring {
        dff.reset.value().unwrap_or(false)
    } else {
        false
    };
    match nl.cells[cid].params.get("INIT").map(String::as_str) {
        Some("0" | "1'b0") => {
            if lib.supports_dff_control_factoring && hw_default {
                None
            } else {
                Some(false)
            }
        }
        Some("1" | "1'b1") => {
            if lib.supports_dff_control_factoring && hw_default {
                Some(true)
            } else {
                None
            }
        }
        Some(_) => None,
        None => Some(hw_default),
    }
}
