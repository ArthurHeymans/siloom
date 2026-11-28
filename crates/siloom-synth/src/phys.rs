use crate::cone::{INPUTS, parse_lut};
use crate::{SynthError, TechLibrary};
use siloom_ir::{CellId, NetId, Netlist, PortDir, Signal};
use siloom_physdb::{Arch, DeviceView, PackedDesign, PlacedRouted};
use siloom_sta::{SdcConstraints, StaEngine, TimingEngine, TimingReport};

/// Timing-driven pin swapping on placed, unrouted standalone LUTs.
#[derive(Clone, Debug, Default)]
pub struct PhysicalPinSwapper {
    library: TechLibrary,
}

impl PhysicalPinSwapper {
    pub fn with_library(library: TechLibrary) -> Self {
        Self { library }
    }

    /// Return the number of accepted swaps. Call after placement and before
    /// routing; any nonempty PIP list is rejected. STA then models cell arcs
    /// with zero interconnect delay, so routed timing can differ.
    ///
    /// Only connected net inputs on distinct BEL wires are considered. The
    /// logical-to-physical pin map stays fixed: moving the signals between
    /// logical input slots also moves them between their assigned BEL pins.
    /// A swap must lower the worst driver/sink arrival across the design
    /// without worsening setup WNS. The caller's STA cache describes the
    /// resulting design on success.
    pub fn run(
        &self,
        db: &dyn DeviceView,
        arch: &dyn Arch,
        packed: &mut PackedDesign,
        pr: &PlacedRouted,
        sdc: &SdcConstraints,
        sta: &mut StaEngine,
    ) -> Result<usize, SynthError> {
        if pr.net_pips.values().any(|pips| !pips.is_empty()) {
            return Err(SynthError::Failed(
                "pin swapping requires an unrouted design".into(),
            ));
        }
        let sta_error = |err: siloom_sta::StaError| SynthError::Failed(err.to_string());
        let mut report = sta
            .full_analyze(db, arch, packed, pr, sdc)
            .map_err(sta_error)?;
        let mut accepted = 0;
        for idx in 0..packed.netlist.cells.len() {
            let cell = &packed.netlist.cells[idx];
            let id = cell.id;
            let Some(&bel) = pr.cell_to_bel.get(&id) else {
                continue;
            };
            let kind = packed.netlist.interner.resolve(cell.kind);
            if arch.is_timing_endpoint(&packed.netlist, cell) {
                continue;
            }
            // Skip primitives outside this library or single-input LUTs.
            let Ok(Some((spec_idx, gate))) = parse_lut(&packed.netlist, cell, &self.library) else {
                continue;
            };
            let n = gate.inputs.len();
            if n < 2 {
                continue;
            }
            let spec = &self.library.luts[spec_idx];
            let mut delays = [0; 4];
            for (delay, pin) in delays[..n].iter_mut().zip(INPUTS) {
                *delay = arch.cell_delay(kind, pin, spec.output_port).max.0;
            }
            if delays[..n].iter().all(|&delay| delay == delays[0]) {
                continue;
            }
            let init_key = spec.init_param;
            let width = 1 << n;
            let mut table = gate.table;
            let wires = INPUTS.map(|pin| db.bel_pin_wire(bel, packed.physical_pin(id, pin)));
            for a in 0..n {
                for b in a + 1..n {
                    if delays[a] == delays[b]
                        || wires[a].is_none()
                        || wires[a] == wires[b]
                        || wires[b].is_none()
                    {
                        continue;
                    }
                    let arrivals = INPUTS.map(|pin| {
                        report
                            .sink_arrival_max
                            .get(&(id, pin.into()))
                            .map(|d| i64::from(d.0))
                    });
                    let local_max = |arrivals: [Option<i64>; 4]| {
                        arrivals
                            .into_iter()
                            .zip(delays)
                            .take(n)
                            .filter_map(|(arr, delay)| arr.map(|arr| arr + i64::from(delay)))
                            .fold(0, i64::max)
                    };
                    if arrivals[a].is_none() || arrivals[b].is_none() {
                        continue;
                    }
                    let mut swapped = arrivals;
                    swapped.swap(a, b);
                    if local_max(swapped) >= local_max(arrivals) {
                        continue;
                    }
                    let nl = &packed.netlist;
                    let (Some(pin_a), Some(pin_b)) = (
                        InputPin::find(nl, id, INPUTS[a]),
                        InputPin::find(nl, id, INPUTS[b]),
                    ) else {
                        continue;
                    };
                    if pin_a.net == pin_b.net {
                        continue;
                    }
                    let new_table = swap_table(table, width, a, b);
                    let old_init = packed.netlist.cells[idx].params.get_mut(init_key).unwrap();
                    let old_init = std::mem::replace(old_init, format!("{new_table:0width$b}"));
                    swap_inputs(&mut packed.netlist, id, pin_a, pin_b);

                    let dirty = [pin_a.net, pin_b.net];
                    let legal = arch
                        .check_placement_legality(db, packed, &pr.cell_to_bel)
                        .is_ok();
                    let trial =
                        legal.then(|| sta.incremental_update(db, arch, packed, pr, sdc, &dirty));
                    let failure = match trial {
                        Some(Ok(next))
                            if worst_arrival(&next) < worst_arrival(&report)
                                && next.wns_ps >= report.wns_ps =>
                        {
                            accepted += 1;
                            table = new_table;
                            report = next;
                            continue;
                        }
                        Some(Err(err)) => Some(err),
                        _ => None,
                    };
                    swap_inputs(&mut packed.netlist, id, pin_a, pin_b);
                    *packed.netlist.cells[idx].params.get_mut(init_key).unwrap() = old_init;
                    if let Some(err) = failure {
                        sta.full_analyze(db, arch, packed, pr, sdc)
                            .map_err(sta_error)?;
                        return Err(sta_error(err));
                    }
                    if legal {
                        report = sta
                            .incremental_update(db, arch, packed, pr, sdc, &dirty)
                            .map_err(sta_error)?;
                    }
                }
            }
        }
        Ok(accepted)
    }
}

fn worst_arrival(report: &TimingReport) -> i32 {
    report
        .driver_arrival_max
        .values()
        .chain(report.sink_arrival_max.values())
        .map(|delay| delay.0)
        .max()
        .unwrap_or(0)
}

#[derive(Clone, Copy)]
struct InputPin {
    slot: usize,
    net: NetId,
    user: usize,
}

impl InputPin {
    fn find(nl: &Netlist, id: CellId, name: &str) -> Option<Self> {
        let ports = &nl.cells[id.0 as usize].ports;
        let slot = ports
            .iter()
            .position(|p| p.dir == PortDir::Input && nl.interner.resolve(p.port) == name)?;
        let Signal::Net(net) = ports[slot].signal else {
            return None;
        };
        let user = nl.nets[net.0 as usize]
            .users
            .iter()
            .position(|u| u.cell == id && u.port == ports[slot].port)?;
        Some(Self { slot, net, user })
    }
}

// Keep port and backlink order intact, so applying the same transposition
// to the same slots/entries is an exact rollback.
fn swap_inputs(nl: &mut Netlist, id: CellId, a: InputPin, b: InputPin) {
    let ports = &mut nl.cells[id.0 as usize].ports;
    let signal = ports[a.slot].signal;
    ports[a.slot].signal = std::mem::replace(&mut ports[b.slot].signal, signal);
    let a_user = &nl.nets[a.net.0 as usize].users[a.user];
    let port = a_user.port;
    let b_user = &mut nl.nets[b.net.0 as usize].users[b.user];
    nl.nets[a.net.0 as usize].users[a.user].port = std::mem::replace(&mut b_user.port, port);
}

fn swap_table(table: u16, width: usize, a: usize, b: usize) -> u16 {
    let mut result = 0;
    for row in 0..width {
        let flip = ((row >> a) ^ (row >> b)) & 1;
        let original = row ^ ((flip << a) | (flip << b));
        result |= ((table >> original) & 1) << row;
    }
    result
}
