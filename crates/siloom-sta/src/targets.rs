//! Setup targets of register-to-register paths, for estimates before routing.
//!
//! Timing analysis tracks the exact clock edges and latencies of every path.
//! Placement only needs to know how long a path may take, so this groups
//! launches and captures that the constraints treat alike and gives each pair
//! of groups one target. Both follow the same exception rules.

use crate::analyze::cell_pin_clock_bindings;
use crate::clocks::{ClockInfo, NameIndex, clamp_i64_to_i32, resolve_clocks_internal};
use crate::exceptions::{CheckEdge, matching_exceptions, path_checks};
use crate::filters::PointRef;
use crate::{ExceptionKind, PathException, PathFilter, SdcConstraints, TimingGraph};
use rustc_hash::FxHashMap;
use siloom_ir::{CellId, NetId, Netlist, PinKey, PortDir, Signal};
use siloom_physdb::Arch;

/// Users keep one arrival per net and launch group, so bound the groups. The
/// launches past the bound share a group with the strictest of their targets,
/// which may time a path that an exception cuts.
const MAX_LAUNCH_GROUPS: usize = 32;

/// Leaves room to subtract path delays from a negative limit.
const MIN_LIMIT_PS: i32 = i32::MIN / 2;

/// How long a path may take.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct SetupTarget {
    /// `None` if the capture has no clock constraint.
    pub limit_ps: Option<i32>,
    /// Clock cycles that the path may take.
    pub cycles: i32,
}

impl SetupTarget {
    /// The stricter of two targets, where `None` is a path that is not timed.
    fn stricter(a: Option<Self>, b: Option<Self>) -> Option<Self> {
        let rank = |t: &Self| (t.limit_ps.unwrap_or(i32::MAX), t.cycles);
        a.into_iter().chain(b).min_by_key(rank)
    }
}

type Side = fn(&PathException) -> &[PathFilter];

/// Launches or captures with the same clock and matching exceptions.
struct PathEnd {
    clock: Option<ClockInfo>,
    matches: Vec<(u32, u8)>,
}

/// Clock name and matching exceptions.
type PathEndKey = (Option<String>, Vec<(u32, u8)>);

#[derive(Default)]
struct PathEnds {
    ends: Vec<PathEnd>,
    ids: FxHashMap<PathEndKey, usize>,
}

impl PathEnds {
    fn intern(&mut self, end: PathEnd) -> usize {
        let key = (
            end.clock.as_ref().map(|c| c.name.clone()),
            end.matches.clone(),
        );
        *self.ids.entry(key).or_insert_with(|| {
            self.ends.push(end);
            self.ends.len() - 1
        })
    }
}

#[derive(Debug)]
pub struct SetupTargets {
    /// Launch group of each net that a register drives.
    launches: Vec<Option<usize>>,
    /// Capture group of each register input.
    captures: FxHashMap<PinKey, usize>,
    /// Per launch group, the target to each capture group. `None` is cut.
    targets: Vec<Vec<Option<SetupTarget>>>,
    max_period_ps: i32,
}

impl SetupTargets {
    /// Constraints that do not resolve are ignored. Timing analysis, which
    /// follows, reports them.
    pub fn build(arch: &dyn Arch, nl: &Netlist, sdc: &SdcConstraints, graph: &TimingGraph) -> Self {
        let idx = NameIndex::build(nl, arch);
        let net_to_clock = resolve_clocks_internal(arch, nl, sdc, &idx).net_to_clock;
        let path_end = |cell: CellId, port: &str, net: NetId, side: Side| {
            // The fastest clock sets the target of a pin that has several.
            let clock = cell_pin_clock_bindings(arch, nl, &net_to_clock, &nl.cells[cell], port)
                .into_iter()
                .filter_map(|binding| binding?.info)
                .reduce(|a, b| if b.is_faster_than(&a) { b } else { a });
            let point = PointRef {
                clock_name: clock.as_ref().map(|c| c.name.as_str()),
                cell: Some(cell),
                port: Some(port),
                net,
                io_net: None,
            };
            let mut matches = matching_exceptions(sdc, side, nl, &idx, &point);
            matches.retain(|&(i, _)| affects_setup(sdc.exceptions[i as usize].kind));
            PathEnd { clock, matches }
        };

        let mut launch_ends = PathEnds::default();
        let mut launches = vec![None; nl.nets.len()];
        for net in &nl.nets {
            if let Some(driver) = &net.driver
                && graph.launch(net.id).is_some_and(|l| !l.role.is_io())
            {
                let port = nl.interner.resolve(driver.port);
                let end = path_end(driver.cell, port, net.id, |exc| &exc.from);
                launches[net.id.0 as usize] = Some(launch_ends.intern(end));
            }
        }

        let mut capture_ends = PathEnds::default();
        let mut captures = FxHashMap::default();
        for cell in &nl.cells {
            let role = arch.cell_role(nl, cell);
            if !role.is_endpoint() || role.is_io() {
                continue;
            }
            let kind = nl.interner.resolve(cell.kind);
            for pin in &cell.ports {
                let port = nl.interner.resolve(pin.port);
                if pin.dir != PortDir::Output
                    && let Signal::Net(net) = pin.signal
                    && !arch.is_clock_port(kind, port)
                {
                    let end = path_end(cell.id, port, net, |exc| &exc.to);
                    captures.insert((cell.id, pin.port), capture_ends.intern(end));
                }
            }
        }

        let period = |end: &PathEnd| end.clock.as_ref().map_or(0, |c| c.period_ps);
        let max_period_ps = capture_ends.ends.iter().map(period).max().unwrap_or(0);

        // Launches that have the same target everywhere share a group. Without
        // exceptions that is one group per clock period.
        let mut targets: Vec<Vec<Option<SetupTarget>>> = Vec::new();
        let group_of: Vec<usize> = launch_ends
            .ends
            .iter()
            .map(|launch| {
                let row: Vec<_> = capture_ends
                    .ends
                    .iter()
                    .map(|capture| setup_target(sdc, launch, capture))
                    .collect();
                if let Some(group) = targets.iter().position(|known| *known == row) {
                    return group;
                }
                if targets.len() < MAX_LAUNCH_GROUPS {
                    targets.push(row);
                } else if let Some(last) = targets.last_mut() {
                    for (known, new) in last.iter_mut().zip(row) {
                        *known = SetupTarget::stricter(*known, new);
                    }
                }
                targets.len() - 1
            })
            .collect();
        for launch in launches.iter_mut().flatten() {
            *launch = group_of[*launch];
        }

        Self {
            launches,
            captures,
            targets,
            max_period_ps,
        }
    }

    pub fn num_launch_groups(&self) -> usize {
        self.targets.len()
    }

    /// Launch group of `net`, if a register drives it.
    pub fn launch_group(&self, net: NetId) -> Option<usize> {
        self.launches[net.0 as usize]
    }

    /// Capture group of `pin`, if it is a register input.
    pub fn capture_group(&self, pin: PinKey) -> Option<usize> {
        self.captures.get(&pin).copied()
    }

    /// Target from a launch group to a capture group, or `None` if such paths
    /// are not timed.
    #[inline]
    pub fn target(&self, launch: usize, capture: usize) -> Option<SetupTarget> {
        self.targets[launch][capture]
    }

    /// Longest period of the clocks that capture data, or 0.
    pub fn max_period_ps(&self) -> i32 {
        self.max_period_ps
    }
}

fn affects_setup(kind: ExceptionKind) -> bool {
    match kind {
        ExceptionKind::FalsePath
        | ExceptionKind::MaxDelay(_)
        | ExceptionKind::MulticycleSetup(_) => true,
        ExceptionKind::FalseHold
        | ExceptionKind::MinDelay(_)
        | ExceptionKind::MulticycleHold(_)
        | ExceptionKind::BusSkew(_) => false,
    }
}

fn setup_target(sdc: &SdcConstraints, launch: &PathEnd, capture: &PathEnd) -> Option<SetupTarget> {
    let to_specificity = |rule: usize| {
        let matches = &capture.matches;
        let found = matches.binary_search_by_key(&rule, |&(i, _)| i as usize);
        found.ok().map(|i| matches[i].1)
    };
    let (from, to) = (launch.clock.as_ref(), capture.clock.as_ref());
    let checks = path_checks(sdc, from, to, &launch.matches, to_specificity).ok()?;
    Some(match checks.setup {
        CheckEdge::Delay(ps) => SetupTarget {
            limit_ps: Some(clamp_i64_to_i32(ps).max(MIN_LIMIT_PS)),
            cycles: 1,
        },
        CheckEdge::Cycles(n) => {
            let cycles = i32::try_from(n.max(1)).unwrap_or(i32::MAX);
            // The first edge depends on the phase of the clocks, so assume the
            // shorter period. Further cycles are cycles of the capture clock.
            let limit_ps = to.map(|to| {
                let first = from.map_or(to.period_ps, |from| from.period_ps.min(to.period_ps));
                let further = to.period_ps.saturating_mul(cycles - 1);
                first.saturating_add(further)
            });
            SetupTarget { limit_ps, cycles }
        }
    })
}
