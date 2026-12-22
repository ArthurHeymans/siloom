//! Read-only netlist queries shared by the LUT and flip-flop passes.

use rustc_hash::FxHashSet;
use siloom_ir::{CellId, NetId, Netlist, PortDir, Signal};

use crate::generic::GenericDff;
use crate::mapper::is_keep_attr;
use crate::{DffPowerUp, TechLibrary};

/// Set of instance names protected from synthesis removal, merging, or remapping
/// (in addition to `keep`, `LOC`, `BEL`, and `NEXTPNR_BEL` cell attributes).
#[derive(Clone, Debug, Default)]
pub struct ProtectedCells {
    /// Canonicalized (`/` normalized to `.`) exact instance names.
    exact: FxHashSet<String>,
    /// Precomputed `.{canonical}` suffixes for hierarchical matching.
    suffixes: Vec<String>,
}

impl ProtectedCells {
    pub fn new(protected: &[String]) -> Self {
        let mut exact = FxHashSet::default();
        let mut suffixes = Vec::with_capacity(protected.len());
        for inst in protected {
            let norm = inst.replace('/', ".");
            if exact.insert(norm.clone()) {
                suffixes.push(format!(".{norm}"));
            }
        }
        Self { exact, suffixes }
    }

    pub fn matches_name(&self, hier_name: &str) -> bool {
        if self.exact.is_empty() {
            return false;
        }
        let norm = if hier_name.contains('/') {
            std::borrow::Cow::Owned(hier_name.replace('/', "."))
        } else {
            std::borrow::Cow::Borrowed(hier_name)
        };
        self.exact.contains(norm.as_ref()) || self.suffixes.iter().any(|s| norm.ends_with(s))
    }

    /// Whether `cid` is pinned by `keep`, a placement attribute (`LOC`, `BEL`,
    /// `NEXTPNR_BEL`), or a protected instance name.
    pub fn is_protected_cell(&self, nl: &Netlist, cid: CellId) -> bool {
        let cell = &nl.cells[cid];
        is_keep_attr(cell)
            || cell.attrs.contains_key("LOC")
            || cell.attrs.contains_key("BEL")
            || cell.attrs.contains_key("NEXTPNR_BEL")
            || self.matches_name(&cell.hier_name)
    }

    /// Whether a flip-flop is pinned by [`Self::is_protected_cell`] or a latch marker.
    pub fn is_protected_dff(&self, nl: &Netlist, cid: CellId) -> bool {
        let cell = &nl.cells[cid];
        self.is_protected_cell(nl, cid)
            || cell.attrs.contains_key("LATCH")
            || cell.params.contains_key("LATCH")
    }
}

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

/// Parse a flip-flop's hardware power-up value if unambiguous for `lib`.
///
/// Under [`DffPowerUp::MatchesResetValue`] (e.g. Gowin), power-up state is
/// derived from the primitive kind (`DFFS`/`DFFSE`/`DFFP`/`DFFPE` power up at
/// `1`, others at `0`); an explicit `INIT` param that contradicts the
/// primitive's power-up value is rejected as ambiguous. Under
/// [`DffPowerUp::AlwaysZero`] (e.g. iCE40), all flops power up at `0`.
pub(crate) fn dff_init_value(
    nl: &Netlist,
    cid: CellId,
    dff: GenericDff,
    lib: &TechLibrary,
) -> Option<bool> {
    power_up_value(
        nl.cells[cid].params.get("INIT").map(String::as_str),
        dff,
        lib,
    )
}

/// [`dff_init_value`] from the flip-flop's `INIT` parameter alone.
pub(crate) fn power_up_value(
    init: Option<&str>,
    dff: GenericDff,
    lib: &TechLibrary,
) -> Option<bool> {
    let hw_default = match lib.dff_power_up {
        DffPowerUp::MatchesResetValue => dff.reset.value().unwrap_or(false),
        DffPowerUp::AlwaysZero => false,
    };
    match init {
        Some("0" | "1'b0") => (!hw_default).then_some(false),
        Some("1" | "1'b1") => hw_default.then_some(true),
        Some(_) => None,
        None => Some(hw_default),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn protected_cells_match_separators_suffixes_and_placement_attrs() {
        let mut nl = Netlist::new("prot");
        let dot_path = nl.add_cell("top.sub.u_lut", "LUT4");
        let slash_path = nl.add_cell("top/sub/u_lut", "LUT4");
        let loc_lut = nl.add_cell("u_loc", "LUT4");
        nl.cells[loc_lut].attrs.insert("LOC".into(), "R1C1".into());
        let plain = nl.add_cell("u_plain", "LUT4");

        let prot = ProtectedCells::new(&["sub/u_lut".to_string()]);
        assert!(prot.is_protected_cell(&nl, dot_path));
        assert!(prot.is_protected_cell(&nl, slash_path));
        assert!(prot.is_protected_cell(&nl, loc_lut));
        assert!(!prot.is_protected_cell(&nl, plain));
    }
}
