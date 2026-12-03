//! Core multi-clock setup/hold static timing analysis engine.

use crate::clocks::{
    ClockInfo, NameIndex, are_clocks_async, clamp_i64_to_i32, div_ceil_i128, hold_edge_ps,
    resolve_clocks_internal, setup_edge_ps,
};
use crate::filters::{
    CaptureEndpoint, ClassKey, ClassNetArrival, LaunchKind, PathCandidate, PointRef, PredArc,
    ResolvedIoDelay, class_arrival_entry_mut, class_arrival_get, filter_list_matches,
    resolve_io_delays, validate_path_filter,
};
use crate::paths::{CheckKind, TimingDetails};
use crate::reconstruct::build_worst_paths;
use crate::sdc::{ExceptionKind, SdcConstraints};
use crate::{
    ClockDomainTiming, DEFAULT_HOLD_TIME_PS, SinkPinKey, StaEngine, StaError, SymPinKey,
    TimingReport,
};
use rustc_hash::{FxHashMap, FxHashSet};
use siloom_ir::{CellId, NetId, Netlist, PortDir, Signal};
use siloom_physdb::{Arch, DelayPair};
use std::collections::{BTreeMap, VecDeque};

impl StaEngine {
    pub(crate) fn analyze_core(
        &self,
        arch: &dyn Arch,
        netlist: &Netlist,
        sdc: &SdcConstraints,
        max_paths: usize,
        need_details: bool,
    ) -> Result<(TimingReport, TimingDetails), StaError> {
        let track_paths = max_paths > 0;
        let idx = NameIndex::build(netlist);
        let clk_res = resolve_clocks_internal(arch, netlist, sdc, &idx);
        if let Some(err) = clk_res.error {
            return Err(err);
        }
        let net_to_clock = clk_res.net_to_clock;
        let clock_infos = clk_res.clock_name_to_info;
        let unmatched_clocks = clk_res.unmatched_clocks;
        let derived_clocks = clk_res.derived_clocks;

        // Validate `set_clock_groups -asynchronous` clock names.
        for groups in &sdc.async_clock_groups {
            for g in groups {
                for clk_name in g {
                    if !clock_infos.contains_key(clk_name) {
                        return Err(StaError::UnmatchedConstraint(format!(
                            "set_clock_groups references unknown clock `{clk_name}`"
                        )));
                    }
                }
            }
        }

        // Validate `set_false_path` / `set_multicycle_path` filters & multipliers.
        for exc in &sdc.exceptions {
            if let ExceptionKind::MulticycleSetup(0) = exc.kind {
                return Err(StaError::UnmatchedConstraint(
                    "set_multicycle_path -setup requires multiplier >= 1".to_owned(),
                ));
            }
            for f in &exc.from {
                validate_path_filter(f, netlist, &idx, &clock_infos, &net_to_clock)?;
            }
            for f in &exc.to {
                validate_path_filter(f, netlist, &idx, &clock_infos, &net_to_clock)?;
            }
        }

        // Resolve `set_input_delay` and `set_output_delay`.
        let input_delays = resolve_io_delays(&sdc.input_delay_entries, &idx, &clock_infos, true)?;
        let output_delays =
            resolve_io_delays(&sdc.output_delay_entries, &idx, &clock_infos, false)?;

        // Compute topological net order (combinational DAG).
        let n_nets = netlist.nets.len();
        let mut indeg = vec![0u32; n_nets];
        let mut net_succs: Vec<Vec<NetId>> = vec![Vec::new(); n_nets];
        for net in &netlist.nets {
            for u in &net.users {
                let ucell = &netlist.cells[u.cell];
                let ukind = netlist.interner.resolve(ucell.kind);
                let uport = netlist.interner.resolve(u.port);
                let is_ep = arch.is_timing_endpoint(netlist, ucell);
                for p in &ucell.ports {
                    if p.dir == PortDir::Output
                        && let Signal::Net(on) = p.signal
                    {
                        if is_ep
                            && !arch.is_comb_arc_on_endpoint(
                                ukind,
                                uport,
                                netlist.interner.resolve(p.port),
                            )
                        {
                            continue;
                        }
                        net_succs[net.id.0 as usize].push(on);
                        indeg[on.0 as usize] += 1;
                    }
                }
            }
        }
        let mut q = VecDeque::new();
        for (i, &deg) in indeg.iter().enumerate() {
            if deg == 0 {
                q.push_back(NetId(i as u32));
            }
        }
        let mut topo_nets = Vec::with_capacity(n_nets);
        while let Some(nid) = q.pop_front() {
            topo_nets.push(nid);
            for &succ in &net_succs[nid.0 as usize] {
                indeg[succ.0 as usize] -= 1;
                if indeg[succ.0 as usize] == 0 {
                    q.push_back(succ);
                }
            }
        }
        if topo_nets.len() != n_nets {
            let loop_net = indeg
                .iter()
                .enumerate()
                .find_map(|(i, &deg)| (deg > 0).then_some(NetId(i as u32)))
                .unwrap();
            return Err(StaError::CombinationalLoop(loop_net));
        }

        let cell_pin_clock_info = |cell: &siloom_ir::Cell, pin_name: &str| -> Option<ClockInfo> {
            let kind = netlist.interner.resolve(cell.kind);
            let preferred_clk: Option<&str> = if pin_name.starts_with("ADB")
                || pin_name.starts_with("DOB")
                || pin_name.starts_with("DO[")
                || pin_name == "DO"
                || pin_name.starts_with("BLKSELB")
                || matches!(pin_name, "CEB" | "WREB" | "RESETB" | "OCE" | "OCEB")
            {
                Some("CLKB")
            } else if pin_name.starts_with("ADA")
                || pin_name.starts_with("DI")
                || pin_name.starts_with("DOA")
                || pin_name.starts_with("BLKSELA")
                || matches!(pin_name, "CEA" | "WREA" | "RESETA" | "OCEA")
            {
                Some("CLKA")
            } else if pin_name.starts_with("RADDR")
                || pin_name.starts_with("RDATA")
                || matches!(pin_name, "RCLKE" | "RE")
            {
                Some("RCLK")
            } else if pin_name.starts_with("WADDR")
                || pin_name.starts_with("WDATA")
                || pin_name.starts_with("MASK")
                || matches!(pin_name, "WCLKE" | "WE")
            {
                Some("WCLK")
            } else {
                None
            };
            let mut first_clk: Option<ClockInfo> = None;
            for p in &cell.ports {
                if p.dir == PortDir::Input {
                    let pname = netlist.interner.resolve(p.port);
                    if arch.is_clock_port(kind, pname)
                        && let Signal::Net(nid) = p.signal
                    {
                        if preferred_clk == Some(pname) {
                            return net_to_clock.get(&nid).cloned();
                        }
                        if first_clk.is_none() {
                            first_clk = net_to_clock.get(&nid).cloned();
                        }
                    }
                }
            }
            first_clk
        };

        // Intern launch classes.
        let mut class_keys: Vec<ClassKey> = Vec::new();
        let mut class_map: BTreeMap<ClassKey, usize> = BTreeMap::new();
        let mut intern_class = |key: ClassKey| -> usize {
            if let Some(&id) = class_map.get(&key) {
                return id;
            }
            let id = class_keys.len();
            class_keys.push(key.clone());
            class_map.insert(key, id);
            id
        };

        let compute_from_matches = |clk: Option<&str>,
                                    cell: Option<CellId>,
                                    port: Option<&str>,
                                    nid: NetId,
                                    io_nid: Option<NetId>|
         -> Vec<(u32, u8)> {
            let pt = PointRef {
                clock_name: clk,
                cell,
                port,
                net: nid,
                io_net: io_nid,
            };
            let mut m = Vec::new();
            for (ei, exc) in sdc.exceptions.iter().enumerate() {
                if let Some(spec) = filter_list_matches(&exc.from, netlist, &idx, &pt) {
                    m.push((ei as u32, spec));
                }
            }
            m
        };

        let mut net_arrivals: Vec<Vec<(usize, ClassNetArrival)>> = vec![Vec::new(); n_nets];
        let mut constrained_io_nets: FxHashSet<NetId> = FxHashSet::default();

        let seed_net = |net_arrivals: &mut [Vec<(usize, ClassNetArrival)>],
                        nid: NetId,
                        cid: usize,
                        max_val: Option<i64>,
                        min_val: Option<i64>,
                        pred_max: Option<PredArc>,
                        pred_min: Option<PredArc>| {
            let entry = class_arrival_entry_mut(&mut net_arrivals[nid.0 as usize], cid);
            if let Some(v) = max_val
                && entry.max.is_none_or(|cur| v > cur)
            {
                entry.max = Some(v);
                entry.pred_max = pred_max;
            }
            if let Some(v) = min_val
                && entry.min.is_none_or(|cur| v < cur)
            {
                entry.min = Some(v);
                entry.pred_min = pred_min;
            }
        };

        // 1. Seed constrained primary inputs (`set_input_delay`).
        for idelay in &input_delays {
            let pad_net = idelay.net;
            let io_users: Vec<(CellId, String)> = netlist.nets[pad_net]
                .users
                .iter()
                .filter_map(|u| {
                    let ucell = &netlist.cells[u.cell];
                    arch.is_io_endpoint(netlist, ucell)
                        .then(|| (u.cell, netlist.interner.resolve(u.port).to_owned()))
                })
                .collect();

            if !io_users.is_empty() {
                for (iob_id, in_port) in io_users {
                    let iob = &netlist.cells[iob_id];
                    let iob_kind = netlist.interner.resolve(iob.kind);
                    for p in &iob.ports {
                        if p.dir == PortDir::Output
                            && let Signal::Net(core_net) = p.signal
                        {
                            let out_port = netlist.interner.resolve(p.port);
                            let cd = arch.cell_delay(iob_kind, &in_port, out_port);
                            let from_matches = compute_from_matches(
                                Some(&idelay.clock_info.name),
                                Some(iob_id),
                                Some(out_port),
                                core_net,
                                Some(pad_net),
                            );
                            let cid = intern_class(ClassKey {
                                kind: LaunchKind::IoConstrained,
                                clock: Some(idelay.clock_info.name.clone()),
                                from_matches,
                            });
                            let max_v = idelay
                                .has_max
                                .then_some(i64::from(idelay.delay.max.0) + i64::from(cd.max.0));
                            let min_v = idelay
                                .has_min
                                .then_some(i64::from(idelay.delay.min.0) + i64::from(cd.min.0));
                            seed_net(
                                &mut net_arrivals,
                                core_net,
                                cid,
                                max_v,
                                min_v,
                                max_v.map(|d| PredArc::Startpoint {
                                    cell: Some(iob_id),
                                    out_port: Some(out_port.to_owned()),
                                    io_net: Some(pad_net),
                                    delay_ps: d,
                                }),
                                min_v.map(|d| PredArc::Startpoint {
                                    cell: Some(iob_id),
                                    out_port: Some(out_port.to_owned()),
                                    io_net: Some(pad_net),
                                    delay_ps: d,
                                }),
                            );
                            constrained_io_nets.insert(core_net);
                        }
                    }
                }
            } else if let Some(drv) = &netlist.nets[pad_net].driver
                && arch.is_io_endpoint(netlist, &netlist.cells[drv.cell])
            {
                let iob = &netlist.cells[drv.cell];
                let iob_kind = netlist.interner.resolve(iob.kind);
                let out_port = netlist.interner.resolve(drv.port);
                let cd = arch.cell_delay(iob_kind, "CLK", out_port);
                let from_matches = compute_from_matches(
                    Some(&idelay.clock_info.name),
                    Some(iob.id),
                    Some(out_port),
                    pad_net,
                    Some(pad_net),
                );
                let cid = intern_class(ClassKey {
                    kind: LaunchKind::IoConstrained,
                    clock: Some(idelay.clock_info.name.clone()),
                    from_matches,
                });
                let max_v = idelay
                    .has_max
                    .then_some(i64::from(idelay.delay.max.0) + i64::from(cd.max.0));
                let min_v = idelay
                    .has_min
                    .then_some(i64::from(idelay.delay.min.0) + i64::from(cd.min.0));
                seed_net(
                    &mut net_arrivals,
                    pad_net,
                    cid,
                    max_v,
                    min_v,
                    max_v.map(|d| PredArc::Startpoint {
                        cell: Some(iob.id),
                        out_port: Some(out_port.to_owned()),
                        io_net: Some(pad_net),
                        delay_ps: d,
                    }),
                    min_v.map(|d| PredArc::Startpoint {
                        cell: Some(iob.id),
                        out_port: Some(out_port.to_owned()),
                        io_net: Some(pad_net),
                        delay_ps: d,
                    }),
                );
                constrained_io_nets.insert(pad_net);
            } else {
                // Bare top-level input port net (no IOB cell).
                let from_matches = compute_from_matches(
                    Some(&idelay.clock_info.name),
                    None,
                    None,
                    pad_net,
                    Some(pad_net),
                );
                let cid = intern_class(ClassKey {
                    kind: LaunchKind::IoConstrained,
                    clock: Some(idelay.clock_info.name.clone()),
                    from_matches,
                });
                let max_v = idelay.has_max.then_some(i64::from(idelay.delay.max.0));
                let min_v = idelay.has_min.then_some(i64::from(idelay.delay.min.0));
                seed_net(
                    &mut net_arrivals,
                    pad_net,
                    cid,
                    max_v,
                    min_v,
                    max_v.map(|d| PredArc::Startpoint {
                        cell: None,
                        out_port: None,
                        io_net: Some(pad_net),
                        delay_ps: d,
                    }),
                    min_v.map(|d| PredArc::Startpoint {
                        cell: None,
                        out_port: None,
                        io_net: Some(pad_net),
                        delay_ps: d,
                    }),
                );
                constrained_io_nets.insert(pad_net);
            }
        }

        // 2. Seed registers, unconstrained I/O endpoints, and 0-input sources,
        // and propagate forward along `topo_nets`.
        let mut updates: Vec<(usize, ClassNetArrival)> = Vec::new();
        for &nid in &topo_nets {
            let net = &netlist.nets[nid];
            if let Some(drv) = &net.driver {
                let dcell = &netlist.cells[drv.cell];
                let dkind = netlist.interner.resolve(dcell.kind);
                let out_port = netlist.interner.resolve(drv.port);
                let is_endpoint = arch.is_timing_endpoint(netlist, dcell);
                if is_endpoint && !arch.is_comb_output_on_endpoint(dkind, out_port) {
                    if !arch.is_io_endpoint(netlist, dcell) {
                        let clk_info = cell_pin_clock_info(dcell, out_port);
                        let cd = arch.cell_delay(dkind, "CLK", out_port);
                        let from_matches = compute_from_matches(
                            clk_info.as_ref().map(|c| c.name.as_str()),
                            Some(dcell.id),
                            Some(out_port),
                            nid,
                            None,
                        );
                        let cid = intern_class(ClassKey {
                            kind: LaunchKind::Reg,
                            clock: clk_info.as_ref().map(|c| c.name.clone()),
                            from_matches,
                        });
                        seed_net(
                            &mut net_arrivals,
                            nid,
                            cid,
                            Some(i64::from(cd.max.0)),
                            Some(i64::from(cd.min.0)),
                            track_paths.then(|| PredArc::Startpoint {
                                cell: Some(dcell.id),
                                out_port: Some(out_port.to_owned()),
                                io_net: None,
                                delay_ps: i64::from(cd.max.0),
                            }),
                            track_paths.then(|| PredArc::Startpoint {
                                cell: Some(dcell.id),
                                out_port: Some(out_port.to_owned()),
                                io_net: None,
                                delay_ps: i64::from(cd.min.0),
                            }),
                        );
                    } else if !constrained_io_nets.contains(&nid) {
                        let cd = arch.cell_delay(dkind, "CLK", out_port);
                        let from_matches =
                            compute_from_matches(None, Some(dcell.id), Some(out_port), nid, None);
                        let cid = intern_class(ClassKey {
                            kind: LaunchKind::IoUnconstrained,
                            clock: None,
                            from_matches,
                        });
                        seed_net(
                            &mut net_arrivals,
                            nid,
                            cid,
                            Some(i64::from(cd.max.0)),
                            Some(i64::from(cd.min.0)),
                            track_paths.then(|| PredArc::Startpoint {
                                cell: Some(dcell.id),
                                out_port: Some(out_port.to_owned()),
                                io_net: None,
                                delay_ps: i64::from(cd.max.0),
                            }),
                            track_paths.then(|| PredArc::Startpoint {
                                cell: Some(dcell.id),
                                out_port: Some(out_port.to_owned()),
                                io_net: None,
                                delay_ps: i64::from(cd.min.0),
                            }),
                        );
                    }
                }

                // Combinational cell (or combinational-through-endpoint inputs such as
                // `RAM16SDP4`'s async read address `RAD*`): propagate all active classes from inputs.
                let mut has_net_input = false;
                updates.clear();
                for p in &dcell.ports {
                    if p.dir == PortDir::Input
                        && let Signal::Net(in_nid) = p.signal
                    {
                        let in_port = netlist.interner.resolve(p.port);
                        if is_endpoint && !arch.is_comb_arc_on_endpoint(dkind, in_port, out_port) {
                            continue;
                        }
                        has_net_input = true;
                        let route_d = self
                            .sink_route_delay_sym
                            .get(&(dcell.id, p.port))
                            .copied()
                            .unwrap_or_default();
                        let cd = arch.cell_delay(dkind, in_port, out_port);
                        for &(cid, ref in_arr) in &net_arrivals[in_nid.0 as usize] {
                            let entry = class_arrival_entry_mut(&mut updates, cid);
                            if let Some(in_max) = in_arr.max {
                                let cand = in_max
                                    .saturating_add(i64::from(route_d.max.0))
                                    .saturating_add(i64::from(cd.max.0));
                                if entry.max.is_none_or(|cur| cand > cur) {
                                    entry.max = Some(cand);
                                    if track_paths {
                                        entry.pred_max = Some(PredArc::CombStep {
                                            cell: dcell.id,
                                            in_port: in_port.to_owned(),
                                            out_port: out_port.to_owned(),
                                            in_net: in_nid,
                                            cell_delay_ps: i64::from(cd.max.0),
                                            wire_delay_ps: i64::from(route_d.max.0),
                                        });
                                    }
                                }
                            }
                            if let Some(in_min) = in_arr.min {
                                let cand = in_min
                                    .saturating_add(i64::from(route_d.min.0))
                                    .saturating_add(i64::from(cd.min.0));
                                if entry.min.is_none_or(|cur| cand < cur) {
                                    entry.min = Some(cand);
                                    if track_paths {
                                        entry.pred_min = Some(PredArc::CombStep {
                                            cell: dcell.id,
                                            in_port: in_port.to_owned(),
                                            out_port: out_port.to_owned(),
                                            in_net: in_nid,
                                            cell_delay_ps: i64::from(cd.min.0),
                                            wire_delay_ps: i64::from(route_d.min.0),
                                        });
                                    }
                                }
                            }
                        }
                    }
                }
                if !is_endpoint && !has_net_input && !constrained_io_nets.contains(&nid) {
                    let from_matches =
                        compute_from_matches(None, Some(dcell.id), Some(out_port), nid, None);
                    let cid = intern_class(ClassKey {
                        kind: LaunchKind::IoUnconstrained,
                        clock: None,
                        from_matches,
                    });
                    seed_net(
                        &mut net_arrivals,
                        nid,
                        cid,
                        Some(0),
                        Some(0),
                        track_paths.then(|| PredArc::Startpoint {
                            cell: Some(dcell.id),
                            out_port: Some(out_port.to_owned()),
                            io_net: None,
                            delay_ps: 0,
                        }),
                        track_paths.then(|| PredArc::Startpoint {
                            cell: Some(dcell.id),
                            out_port: Some(out_port.to_owned()),
                            io_net: None,
                            delay_ps: 0,
                        }),
                    );
                } else {
                    for (cid, arr) in updates.drain(..) {
                        seed_net(
                            &mut net_arrivals,
                            nid,
                            cid,
                            arr.max,
                            arr.min,
                            arr.pred_max,
                            arr.pred_min,
                        );
                    }
                }
            } else if !constrained_io_nets.contains(&nid) && !net.users.is_empty() {
                // Undriven net feeding fabric (e.g., unconstrained primary input).
                let from_matches = compute_from_matches(None, None, None, nid, None);
                let cid = intern_class(ClassKey {
                    kind: LaunchKind::IoUnconstrained,
                    clock: None,
                    from_matches,
                });
                seed_net(
                    &mut net_arrivals,
                    nid,
                    cid,
                    Some(0),
                    Some(0),
                    track_paths.then_some(PredArc::Startpoint {
                        cell: None,
                        out_port: None,
                        io_net: None,
                        delay_ps: 0,
                    }),
                    track_paths.then_some(PredArc::Startpoint {
                        cell: None,
                        out_port: None,
                        io_net: None,
                        delay_ps: 0,
                    }),
                );
            }
        }

        // 3. Collect capture endpoints (registers + constrained/unconstrained outputs).
        let captures = collect_capture_endpoints(
            arch,
            netlist,
            &input_delays,
            &output_delays,
            &cell_pin_clock_info,
        );

        // Helper: evaluate SDC exceptions for `(class_id, capture)`.
        // Returns `None` if cut (async clock group or false path),
        // else `Some((n_setup, m_hold))`.
        let eval_exceptions = |cid: usize, cap: &CaptureEndpoint| -> Option<(u32, u32)> {
            let ck = &class_keys[cid];
            if let (Some(l_clk_name), Some(c_info)) = (&ck.clock, &cap.capture_clock)
                && let Some(l_info) = clock_infos.get(l_clk_name)
                && are_clocks_async(sdc, l_info, c_info)
            {
                return None;
            }
            let cap_clk_name = cap.capture_clock.as_ref().map(|c| c.name.as_str());
            let mut n_setup: u32 = 1;
            let mut setup_spec: u8 = 0;
            let mut has_setup_mc = false;
            let mut m_hold: u32 = 0;
            let mut hold_spec: u8 = 0;
            let mut has_hold_mc = false;

            for &(ei, from_spec) in &ck.from_matches {
                let exc = &sdc.exceptions[ei as usize];
                let pt = PointRef {
                    clock_name: cap_clk_name,
                    cell: cap.cell,
                    port: cap.in_port.as_deref(),
                    net: cap.net,
                    io_net: cap.io_net,
                };
                let Some(to_spec) = filter_list_matches(&exc.to, netlist, &idx, &pt) else {
                    continue;
                };
                let combined_spec = from_spec.saturating_add(to_spec);
                match exc.kind {
                    ExceptionKind::FalsePath => return None,
                    ExceptionKind::MulticycleSetup(n) => {
                        if !has_setup_mc || combined_spec >= setup_spec {
                            n_setup = n;
                            setup_spec = combined_spec;
                            has_setup_mc = true;
                        }
                    }
                    ExceptionKind::MulticycleHold(m) => {
                        if !has_hold_mc || combined_spec >= hold_spec {
                            m_hold = m;
                            hold_spec = combined_spec;
                            has_hold_mc = true;
                        }
                    }
                }
            }
            Some((n_setup, m_hold))
        };

        // 4. First pass over captures: determine whether physical reg paths or
        // constrained clocked setup paths exist.
        let mut has_reg_paths = false;
        let mut has_constrained_setup_paths = false;
        for cap in &captures {
            let check_max = cap.output_delay.is_none_or(|(_, _, hmax, _)| hmax);
            for &(cid, ref arr) in &net_arrivals[cap.net.0 as usize] {
                if eval_exceptions(cid, cap).is_none() {
                    continue;
                }
                let ck = &class_keys[cid];
                if !cap.is_io && ck.kind == LaunchKind::Reg {
                    has_reg_paths = true;
                }
                if check_max
                    && arr.max.is_some()
                    && ck.kind != LaunchKind::IoUnconstrained
                    && ck
                        .clock
                        .as_ref()
                        .is_some_and(|ln| clock_infos.contains_key(ln))
                    && cap.capture_clock.is_some()
                {
                    has_constrained_setup_paths = true;
                }
            }
        }

        let mut worst_path_max = 0i64;
        let mut worst_reg_max = 0i64;
        let mut worst_constrained_setup_slack: Option<i64> = None;
        let mut worst_fixable_setup_slack: Option<i64> = None;
        let mut worst_all_setup_slack: Option<i64> = None;
        let mut worst_hold_slack: Option<i64> = None;
        let mut unconstrained = 0usize;

        let mut ep_hold_slack_i64: BTreeMap<SinkPinKey, i64> = BTreeMap::new();
        let mut setup_candidates: Vec<PathCandidate> = Vec::new();
        let mut hold_candidates: Vec<PathCandidate> = Vec::new();
        struct DomainAcc {
            target_period_ps: i64,
            worst_period_ps: i64,
            wns_ps: Option<i64>,
            tns_ps: i64,
            endpoints: usize,
        }
        let mut domain_acc: BTreeMap<String, DomainAcc> = BTreeMap::new();

        struct EndpointReqSeed {
            class_id: usize,
            sym_key: Option<SymPinKey>,
            bare_net: Option<NetId>,
            has_clock: bool,
            /// Required time at the sink pin (for IOB outputs, already minus `io_cell_delay.max`).
            req_at_sink: i64,
            setup_offset_at_sink: i64,
            is_constrained: bool,
            is_same_clock: bool,
        }
        let mut endpoint_seeds: Vec<EndpointReqSeed> = Vec::with_capacity(captures.len());

        for cap in &captures {
            let route_d = if let Some(skey) = cap.sym_key {
                self.sink_route_delay_sym
                    .get(&skey)
                    .copied()
                    .unwrap_or_default()
            } else {
                DelayPair::default()
            };

            let mut any_arriving = false;
            let mut any_non_cut = false;
            let mut best_ep_hold_slack: Option<i64> = None;
            let mut ep_same_clk_worst: Option<(&str, i64, i64, i64)> = None;

            for &(cid, ref arr) in &net_arrivals[cap.net.0 as usize] {
                any_arriving = true;
                let Some((n_setup, m_hold)) = eval_exceptions(cid, cap) else {
                    continue;
                };
                any_non_cut = true;

                let ck = &class_keys[cid];
                let is_physical_reg_to_reg = !cap.is_io && ck.kind == LaunchKind::Reg;
                let launch_clk_info = ck.clock.as_ref().and_then(|ln| clock_infos.get(ln));
                let is_constrained_launch =
                    ck.kind != LaunchKind::IoUnconstrained && launch_clk_info.is_some();
                let (setup_off, hold_off, check_max, check_min) = match cap.output_delay {
                    Some((omax, omin, hmax, hmin)) => (omax, omin, hmax, hmin),
                    None => (
                        cap.setup_time_ps,
                        i64::from(DEFAULT_HOLD_TIME_PS),
                        true,
                        true,
                    ),
                };
                let io_cd_max = i64::from(cap.io_cell_delay.max.0);
                let io_cd_min = i64::from(cap.io_cell_delay.min.0);

                if let Some(drv_max) = arr.max
                    && check_max
                {
                    let pin_max = drv_max.saturating_add(i64::from(route_d.max.0));
                    let arr_max = pin_max.saturating_add(io_cd_max);
                    let eff_max = arr_max.saturating_add(setup_off);
                    worst_path_max = worst_path_max.max(eff_max);
                    let mut eff_reg_for_domain = 0i64;
                    if is_physical_reg_to_reg {
                        let raw_reg = pin_max.saturating_add(cap.setup_time_ps);
                        let eff_reg = if n_setup > 1 && raw_reg > 0 {
                            div_ceil_i128(i128::from(raw_reg), i128::from(n_setup))
                                .min(i128::from(i64::MAX)) as i64
                        } else {
                            raw_reg
                        };
                        eff_reg_for_domain = eff_reg;
                        worst_reg_max = worst_reg_max.max(eff_reg);
                    }
                    if let Some(c_info) = &cap.capture_clock {
                        if let Some(l_info) = launch_clk_info
                            && is_constrained_launch
                        {
                            let setup_edge = setup_edge_ps(l_info, c_info, n_setup)?;
                            let req_setup = setup_edge.saturating_sub(setup_off);
                            let slack = req_setup.saturating_sub(arr_max);

                            worst_all_setup_slack =
                                Some(worst_all_setup_slack.map_or(slack, |cur| cur.min(slack)));
                            worst_constrained_setup_slack = Some(
                                worst_constrained_setup_slack.map_or(slack, |cur| cur.min(slack)),
                            );
                            let min_clk_period = i64::from(l_info.period_ps.min(c_info.period_ps));
                            let is_fixable_clock_pair =
                                l_info.name == c_info.name || setup_edge >= min_clk_period / 10;
                            if is_fixable_clock_pair {
                                worst_fixable_setup_slack = Some(
                                    worst_fixable_setup_slack.map_or(slack, |cur| cur.min(slack)),
                                );
                            }
                            if l_info.name == c_info.name {
                                match &mut ep_same_clk_worst {
                                    Some((_, _, cur_slack, cur_reg)) => {
                                        *cur_slack = (*cur_slack).min(slack);
                                        *cur_reg = (*cur_reg).max(eff_reg_for_domain);
                                    }
                                    None => {
                                        ep_same_clk_worst = Some((
                                            c_info.name.as_str(),
                                            i64::from(c_info.period_ps),
                                            slack,
                                            eff_reg_for_domain,
                                        ));
                                    }
                                }
                            }
                            if max_paths > 0 {
                                setup_candidates.push(PathCandidate {
                                    check: CheckKind::Setup,
                                    slack_ps: slack,
                                    arrival_ps: arr_max,
                                    required_ps: req_setup,
                                    sink_key: cap.sink_key.clone(),
                                    endpoint_cell: cap.cell,
                                    endpoint_port: cap.in_port.clone(),
                                    endpoint_out_port: cap.io_out_port.clone(),
                                    endpoint_net: cap.net,
                                    endpoint_io_net: cap.io_net,
                                    endpoint_cell_delay_ps: io_cd_max,
                                    wire_delay_ps: i64::from(route_d.max.0),
                                    class_id: cid,
                                    capture_clock: Some(c_info.name.clone()),
                                });
                            }
                            endpoint_seeds.push(EndpointReqSeed {
                                class_id: cid,
                                sym_key: cap.sym_key,
                                bare_net: cap.cell.is_none().then_some(cap.net),
                                has_clock: true,
                                req_at_sink: req_setup.saturating_sub(io_cd_max),
                                setup_offset_at_sink: setup_off.saturating_add(io_cd_max),
                                is_constrained: true,
                                is_same_clock: l_info.name == c_info.name,
                            });
                        } else {
                            // Unclocked launch (unconstrained I/O or unclocked register)
                            // arriving at a clocked capture: only used if no constrained setup paths exist.
                            let setup_edge = setup_edge_ps(c_info, c_info, n_setup)?;
                            let req_setup = setup_edge.saturating_sub(setup_off);
                            let slack = req_setup.saturating_sub(arr_max);
                            worst_all_setup_slack =
                                Some(worst_all_setup_slack.map_or(slack, |cur| cur.min(slack)));
                            if !has_constrained_setup_paths && max_paths > 0 {
                                setup_candidates.push(PathCandidate {
                                    check: CheckKind::Setup,
                                    slack_ps: slack,
                                    arrival_ps: arr_max,
                                    required_ps: req_setup,
                                    sink_key: cap.sink_key.clone(),
                                    endpoint_cell: cap.cell,
                                    endpoint_port: cap.in_port.clone(),
                                    endpoint_out_port: cap.io_out_port.clone(),
                                    endpoint_net: cap.net,
                                    endpoint_io_net: cap.io_net,
                                    endpoint_cell_delay_ps: io_cd_max,
                                    wire_delay_ps: i64::from(route_d.max.0),
                                    class_id: cid,
                                    capture_clock: Some(c_info.name.clone()),
                                });
                            }
                            endpoint_seeds.push(EndpointReqSeed {
                                class_id: cid,
                                sym_key: cap.sym_key,
                                bare_net: cap.cell.is_none().then_some(cap.net),
                                has_clock: true,
                                req_at_sink: req_setup.saturating_sub(io_cd_max),
                                setup_offset_at_sink: setup_off.saturating_add(io_cd_max),
                                is_constrained: false,
                                is_same_clock: false,
                            });
                        }
                    } else {
                        endpoint_seeds.push(EndpointReqSeed {
                            class_id: cid,
                            sym_key: cap.sym_key,
                            bare_net: cap.cell.is_none().then_some(cap.net),
                            has_clock: false,
                            req_at_sink: 0,
                            setup_offset_at_sink: setup_off.saturating_add(io_cd_max),
                            is_constrained: false,
                            is_same_clock: false,
                        });
                    }
                }

                // Hold check: only on constrained clocked launch -> clocked capture.
                if let (Some(drv_min), Some(l_info), Some(c_info)) =
                    (arr.min, launch_clk_info, &cap.capture_clock)
                    && check_min
                    && is_constrained_launch
                {
                    let pin_min = drv_min.saturating_add(i64::from(route_d.min.0));
                    let arr_min = pin_min.saturating_add(io_cd_min);
                    let hold_edge = hold_edge_ps(l_info, c_info, n_setup, m_hold)?;
                    let req_hold = if cap.output_delay.is_some() {
                        hold_edge.saturating_sub(hold_off)
                    } else {
                        hold_edge.saturating_add(hold_off)
                    };
                    let hold_slack = arr_min.saturating_sub(req_hold);
                    best_ep_hold_slack =
                        Some(best_ep_hold_slack.map_or(hold_slack, |b| b.min(hold_slack)));
                    if max_paths > 0 {
                        hold_candidates.push(PathCandidate {
                            check: CheckKind::Hold,
                            slack_ps: hold_slack,
                            arrival_ps: arr_min,
                            required_ps: req_hold,
                            sink_key: cap.sink_key.clone(),
                            endpoint_cell: cap.cell,
                            endpoint_port: cap.in_port.clone(),
                            endpoint_out_port: cap.io_out_port.clone(),
                            endpoint_net: cap.net,
                            endpoint_io_net: cap.io_net,
                            endpoint_cell_delay_ps: io_cd_min,
                            wire_delay_ps: i64::from(route_d.min.0),
                            class_id: cid,
                            capture_clock: Some(c_info.name.clone()),
                        });
                    }
                }
            }

            if cap.capture_clock.is_none() && (!any_arriving || any_non_cut) {
                unconstrained += 1;
            }
            if let Some((clk_name, period_ps, ep_slack, ep_reg)) = ep_same_clk_worst {
                let entry = domain_acc
                    .entry(clk_name.to_owned())
                    .or_insert_with(|| DomainAcc {
                        target_period_ps: period_ps,
                        worst_period_ps: 0,
                        wns_ps: None,
                        tns_ps: 0,
                        endpoints: 0,
                    });
                entry.worst_period_ps = entry.worst_period_ps.max(ep_reg);
                entry.wns_ps = Some(entry.wns_ps.map_or(ep_slack, |cur| cur.min(ep_slack)));
                if ep_slack < 0 {
                    entry.tns_ps = entry.tns_ps.saturating_add(ep_slack);
                }
                entry.endpoints += 1;
            }
            if let Some(hs) = best_ep_hold_slack {
                worst_hold_slack = Some(worst_hold_slack.map_or(hs, |cur| cur.min(hs)));
                if need_details {
                    ep_hold_slack_i64
                        .entry(cap.sink_key.clone())
                        .and_modify(|cur| *cur = (*cur).min(hs))
                        .or_insert(hs);
                }
            }
        }

        let worst_slack = worst_constrained_setup_slack.or(worst_all_setup_slack);
        let wns_ps = worst_slack.map_or(0, clamp_i64_to_i32);
        let fixable_wns_ps = worst_fixable_setup_slack
            .or(worst_slack)
            .map_or(0, clamp_i64_to_i32);
        let clock_domains: BTreeMap<String, ClockDomainTiming> = domain_acc
            .into_iter()
            .map(|(name, acc)| {
                let fmax_mhz = if acc.worst_period_ps > 0 {
                    (1_000_000i64 / acc.worst_period_ps).clamp(0, i64::from(u32::MAX)) as u32
                } else {
                    0
                };
                (
                    name,
                    ClockDomainTiming {
                        target_period_ps: clamp_i64_to_i32(acc.target_period_ps),
                        worst_period_ps: clamp_i64_to_i32(acc.worst_period_ps),
                        fmax_mhz,
                        wns_ps: acc.wns_ps.map_or(0, clamp_i64_to_i32),
                        tns_ps: acc.tns_ps,
                        endpoints: acc.endpoints,
                    },
                )
            })
            .collect();
        let same_clock_wns_ps = clock_domains
            .values()
            .map(|d| d.wns_ps)
            .min()
            .unwrap_or(wns_ps);
        let same_clock_tns_ps: i64 = clock_domains
            .values()
            .fold(0i64, |acc, d| acc.saturating_add(d.tns_ps));

        let hold_wns_ps = clamp_i64_to_i32(worst_hold_slack.unwrap_or(0));
        let hold_tns_ps: i64 = if need_details {
            ep_hold_slack_i64
                .values()
                .filter(|&&s| s < 0)
                .fold(0i64, |acc, &s| acc.saturating_add(s))
        } else {
            0
        };
        let sink_hold_slack_ps: BTreeMap<SinkPinKey, i32> = if need_details {
            ep_hold_slack_i64
                .into_iter()
                .map(|(k, s)| (k, clamp_i64_to_i32(s)))
                .collect()
        } else {
            BTreeMap::new()
        };
        let whs_ps = hold_wns_ps;

        let reg_to_reg_fmax_mhz = if worst_reg_max > 0 {
            (1_000_000i64 / worst_reg_max).clamp(0, i64::from(u32::MAX)) as u32
        } else {
            0
        };
        let fmax_mhz = if reg_to_reg_fmax_mhz > 0 {
            reg_to_reg_fmax_mhz
        } else if worst_path_max > 0 {
            (1_000_000i64 / worst_path_max).clamp(0, i64::from(u32::MAX)) as u32
        } else {
            0
        };

        // 5. Exact reverse-topological backward setup required-time propagation
        // per launch class so cut/unclocked paths never pollute valid paths' criticality.
        let ref_period = if has_reg_paths {
            worst_reg_max.max(1)
        } else {
            worst_path_max.max(1)
        };
        let mut class_sink_req: FxHashMap<(usize, SymPinKey), i64> = FxHashMap::default();
        let mut bare_net_req: FxHashMap<(usize, NetId), i64> = FxHashMap::default();
        let mut constrained_endpoint_keys: FxHashSet<(usize, SymPinKey)> = FxHashSet::default();
        let mut constrained_bare_keys: FxHashSet<(usize, NetId)> = FxHashSet::default();

        let has_fallback_clocked_setup =
            !has_constrained_setup_paths && worst_all_setup_slack.is_some();
        let has_mixed_clock_domains = has_constrained_setup_paths
            && endpoint_seeds
                .iter()
                .any(|s| s.is_constrained && s.is_same_clock)
            && endpoint_seeds
                .iter()
                .any(|s| s.is_constrained && !s.is_same_clock);
        let mut same_clock_sink_req: FxHashMap<(usize, SymPinKey), i64> = FxHashMap::default();
        let mut same_clock_ep_keys: FxHashSet<(usize, SymPinKey)> = FxHashSet::default();

        for seed in &endpoint_seeds {
            if has_constrained_setup_paths {
                if !seed.is_constrained {
                    continue;
                }
            } else if has_fallback_clocked_setup {
                if !seed.has_clock {
                    continue;
                }
            } else if has_reg_paths && class_keys[seed.class_id].kind != LaunchKind::Reg {
                continue;
            }
            let req = if seed.has_clock {
                seed.req_at_sink
            } else {
                ref_period.saturating_sub(seed.setup_offset_at_sink)
            };
            if let Some(skey) = seed.sym_key {
                let k = (seed.class_id, skey);
                class_sink_req
                    .entry(k)
                    .and_modify(|r| *r = (*r).min(req))
                    .or_insert(req);
                if seed.has_clock && seed.is_constrained {
                    constrained_endpoint_keys.insert(k);
                    if has_mixed_clock_domains && seed.is_same_clock {
                        same_clock_sink_req
                            .entry(k)
                            .and_modify(|r| *r = (*r).min(req))
                            .or_insert(req);
                        same_clock_ep_keys.insert(k);
                    }
                }
            } else if let Some(bn) = seed.bare_net {
                let k = (seed.class_id, bn);
                bare_net_req
                    .entry(k)
                    .and_modify(|r| *r = (*r).min(req))
                    .or_insert(req);
                if seed.has_clock && seed.is_constrained {
                    constrained_bare_keys.insert(k);
                }
            }
        }

        // Propagate backward per class.
        for &nid in topo_nets.iter().rev() {
            let net = &netlist.nets[nid];
            let arrivals = &net_arrivals[nid.0 as usize];
            if arrivals.is_empty() {
                continue;
            }
            for &(cid, _) in arrivals {
                let mut best_req: Option<i64> = None;
                let mut best_same_req: Option<i64> = None;
                for u in &net.users {
                    let skey = (u.cell, u.port);
                    let wire_d = if class_sink_req.contains_key(&(cid, skey))
                        || (has_mixed_clock_domains
                            && same_clock_sink_req.contains_key(&(cid, skey)))
                    {
                        self.sink_route_delay_sym
                            .get(&skey)
                            .map_or(0i64, |d| i64::from(d.max.0))
                    } else {
                        continue;
                    };
                    if let Some(&sreq) = class_sink_req.get(&(cid, skey)) {
                        let cand = sreq.saturating_sub(wire_d);
                        best_req = Some(best_req.map_or(cand, |cur| cur.min(cand)));
                    }
                    if has_mixed_clock_domains
                        && let Some(&sreq) = same_clock_sink_req.get(&(cid, skey))
                    {
                        let cand = sreq.saturating_sub(wire_d);
                        best_same_req = Some(best_same_req.map_or(cand, |cur| cur.min(cand)));
                    }
                }
                if !bare_net_req.is_empty()
                    && let Some(&sreq) = bare_net_req.get(&(cid, nid))
                {
                    best_req = Some(best_req.map_or(sreq, |cur| cur.min(sreq)));
                }

                if (best_req.is_some() || best_same_req.is_some())
                    && let Some(drv) = &net.driver
                {
                    let dcell = &netlist.cells[drv.cell];
                    let d_is_endpoint = arch.is_timing_endpoint(netlist, dcell);
                    let dkind = netlist.interner.resolve(dcell.kind);
                    let out_port = netlist.interner.resolve(drv.port);
                    for p in &dcell.ports {
                        if p.dir == PortDir::Input
                            && let Signal::Net(in_nid) = p.signal
                            && (!d_is_endpoint
                                || arch.is_comb_arc_on_endpoint(
                                    dkind,
                                    netlist.interner.resolve(p.port),
                                    out_port,
                                ))
                            && class_arrival_get(&net_arrivals[in_nid.0 as usize], cid)
                                .is_some_and(|a| a.max.is_some())
                        {
                            let in_port = netlist.interner.resolve(p.port);
                            let cd = i64::from(arch.cell_delay(dkind, in_port, out_port).max.0);
                            let ikey = (cid, (dcell.id, p.port));
                            if let Some(br) = best_req {
                                let ireq = br.saturating_sub(cd);
                                class_sink_req
                                    .entry(ikey)
                                    .and_modify(|r| *r = (*r).min(ireq))
                                    .or_insert(ireq);
                            }
                            if let Some(bsr) = best_same_req {
                                let ireq = bsr.saturating_sub(cd);
                                same_clock_sink_req
                                    .entry(ikey)
                                    .and_modify(|r| *r = (*r).min(ireq))
                                    .or_insert(ireq);
                            }
                        }
                    }
                }
            }
        }

        let mut sink_to_net: FxHashMap<SymPinKey, NetId> =
            FxHashMap::with_capacity_and_hasher(class_sink_req.len(), Default::default());
        for net in &netlist.nets {
            for u in &net.users {
                sink_to_net.insert((u.cell, u.port), net.id);
            }
        }

        let mut sink_slack_sym: FxHashMap<SymPinKey, i64> =
            FxHashMap::with_capacity_and_hasher(class_sink_req.len(), Default::default());
        let mut same_clock_slack_sym: FxHashMap<SymPinKey, i64> = FxHashMap::default();
        let mut bare_out_slack: FxHashMap<NetId, i64> = FxHashMap::default();
        let mut min_all_slack: Option<i64> = None;
        let mut min_constrained_slack: Option<i64> = None;
        let mut min_same_clock_slack: Option<i64> = None;

        for (&(cid, bare_nid), &req) in &bare_net_req {
            let Some(drv_max) =
                class_arrival_get(&net_arrivals[bare_nid.0 as usize], cid).and_then(|a| a.max)
            else {
                continue;
            };
            let slack = req.saturating_sub(drv_max);
            min_all_slack = Some(min_all_slack.map_or(slack, |cur| cur.min(slack)));
            if constrained_bare_keys.contains(&(cid, bare_nid)) {
                min_constrained_slack =
                    Some(min_constrained_slack.map_or(slack, |cur| cur.min(slack)));
            }
            bare_out_slack
                .entry(bare_nid)
                .and_modify(|cur| *cur = (*cur).min(slack))
                .or_insert(slack);
        }

        for (&(cid, skey), &req) in &class_sink_req {
            let Some(&in_nid) = sink_to_net.get(&skey) else {
                continue;
            };
            let Some(drv_max) =
                class_arrival_get(&net_arrivals[in_nid.0 as usize], cid).and_then(|a| a.max)
            else {
                continue;
            };
            let wire_d = self
                .sink_route_delay_sym
                .get(&skey)
                .map_or(0i64, |d| i64::from(d.max.0));
            let arr = drv_max.saturating_add(wire_d);
            let slack = req.saturating_sub(arr);
            min_all_slack = Some(min_all_slack.map_or(slack, |cur| cur.min(slack)));
            if constrained_endpoint_keys.contains(&(cid, skey)) {
                min_constrained_slack =
                    Some(min_constrained_slack.map_or(slack, |cur| cur.min(slack)));
            }
            sink_slack_sym
                .entry(skey)
                .and_modify(|cur| *cur = (*cur).min(slack))
                .or_insert(slack);
        }

        if has_mixed_clock_domains {
            for (&(cid, skey), &req) in &same_clock_sink_req {
                let Some(&in_nid) = sink_to_net.get(&skey) else {
                    continue;
                };
                let Some(drv_max) =
                    class_arrival_get(&net_arrivals[in_nid.0 as usize], cid).and_then(|a| a.max)
                else {
                    continue;
                };
                let wire_d = self
                    .sink_route_delay_sym
                    .get(&skey)
                    .map_or(0i64, |d| i64::from(d.max.0));
                let arr = drv_max.saturating_add(wire_d);
                let slack = req.saturating_sub(arr);
                if same_clock_ep_keys.contains(&(cid, skey)) {
                    min_same_clock_slack =
                        Some(min_same_clock_slack.map_or(slack, |cur| cur.min(slack)));
                }
                same_clock_slack_sym
                    .entry(skey)
                    .and_modify(|cur| *cur = (*cur).min(slack))
                    .or_insert(slack);
            }
        }

        let slack_floor = min_constrained_slack.or(min_all_slack).unwrap_or(0);
        let norm_span = worst_reg_max.max(ref_period).max(1);
        let compute_crit_for = |slack: i64, floor: i64| -> u32 {
            let rel_slack = slack.saturating_sub(floor);
            if rel_slack <= 0 {
                1000
            } else if rel_slack >= norm_span {
                0
            } else {
                (((i128::from(norm_span) - i128::from(rel_slack)) * 1000) / i128::from(norm_span))
                    .clamp(0, 1000) as u32
            }
        };
        let compute_crit = |slack: i64| -> u32 { compute_crit_for(slack, slack_floor) };

        let mut sink_crit_sym: FxHashMap<SymPinKey, u32> =
            FxHashMap::with_capacity_and_hasher(sink_slack_sym.len(), Default::default());
        let mut sink_criticality: BTreeMap<SinkPinKey, u32> = BTreeMap::new();
        let mut sink_slack_ps: BTreeMap<SinkPinKey, i32> = BTreeMap::new();
        for (skey, slack) in sink_slack_sym {
            let mut crit = compute_crit(slack);
            if let (Some(same_floor), Some(&same_slack)) =
                (min_same_clock_slack, same_clock_slack_sym.get(&skey))
            {
                crit = crit.max(compute_crit_for(same_slack, same_floor));
            }
            sink_crit_sym.insert(skey, crit);
            let str_key = (skey.0, netlist.interner.resolve(skey.1).to_owned());
            sink_criticality.insert(str_key.clone(), crit);
            sink_slack_ps.insert(str_key, clamp_i64_to_i32(slack));
        }

        let mut net_criticality: BTreeMap<NetId, u32> = BTreeMap::new();
        for net in &netlist.nets {
            let mut max_c = 0u32;
            for u in &net.users {
                if let Some(&c) = sink_crit_sym.get(&(u.cell, u.port)) {
                    max_c = max_c.max(c);
                }
            }
            if let Some(&bslack) = bare_out_slack.get(&net.id) {
                max_c = max_c.max(compute_crit(bslack));
            }
            if max_c > 0 {
                net_criticality.insert(net.id, max_c);
            }
        }

        // 6. Reconstruct worst setup & hold paths with HDL provenance.
        let setup_paths = build_worst_paths(
            netlist,
            &class_keys,
            &net_arrivals,
            setup_candidates,
            max_paths,
        );
        let hold_paths = build_worst_paths(
            netlist,
            &class_keys,
            &net_arrivals,
            hold_candidates,
            max_paths,
        );

        let report = TimingReport {
            wns_ps,
            fixable_wns_ps,
            same_clock_wns_ps,
            same_clock_tns_ps,
            whs_ps,
            fmax_mhz,
            reg_to_reg_fmax_mhz,
            worst_reg_period_ps: clamp_i64_to_i32(worst_reg_max),
            clock_domains,
            unconstrained_endpoints: unconstrained,
            unmatched_clocks,
            derived_clocks,
            driver_arrival_max: self.driver_arrival_max.clone(),
            sink_arrival_max: self.sink_arrival_max.clone(),
            sink_arrival_min: self.sink_arrival_min.clone(),
            sink_slack_ps,
            sink_criticality,
            net_criticality,
        };
        let details = TimingDetails {
            hold_wns_ps,
            hold_tns_ps,
            sink_hold_slack_ps,
            setup_paths,
            hold_paths,
        };
        Ok((report, details))
    }
}

fn collect_capture_endpoints(
    arch: &dyn Arch,
    netlist: &Netlist,
    input_delays: &[ResolvedIoDelay],
    output_delays: &[ResolvedIoDelay],
    cell_pin_clock_info: &impl Fn(&siloom_ir::Cell, &str) -> Option<ClockInfo>,
) -> Vec<CaptureEndpoint> {
    let input_delay_nets: FxHashSet<NetId> = input_delays.iter().map(|id| id.net).collect();
    let output_delay_by_net: FxHashMap<NetId, &ResolvedIoDelay> =
        output_delays.iter().map(|od| (od.net, od)).collect();
    let mut matched_output_delay_nets: FxHashSet<NetId> = FxHashSet::default();
    let mut captures: Vec<CaptureEndpoint> = Vec::new();

    for cell in &netlist.cells {
        let kind = netlist.interner.resolve(cell.kind);
        if !arch.is_timing_endpoint(netlist, cell) {
            continue;
        }
        let is_io = arch.is_io_endpoint(netlist, cell);

        // Check if an I/O output cell's output/pad net has a `set_output_delay`.
        let pad_output_delay = if is_io {
            cell.ports.iter().find_map(|p| {
                if p.dir != PortDir::Input
                    && let Signal::Net(out_nid) = p.signal
                {
                    output_delay_by_net
                        .get(&out_nid)
                        .copied()
                        .map(|od| (od, netlist.interner.resolve(p.port).to_owned()))
                } else {
                    None
                }
            })
        } else {
            None
        };

        for p in &cell.ports {
            if p.dir == PortDir::Input {
                let pname = netlist.interner.resolve(p.port);
                if arch.is_clock_port(kind, pname) || arch.is_comb_input_on_endpoint(kind, pname) {
                    continue;
                }
                if let Signal::Net(nid) = p.signal {
                    // An input pad net feeding an input IOB is a launch point, not a capture endpoint.
                    if is_io && input_delay_nets.contains(&nid) {
                        continue;
                    }
                    let key = (cell.id, pname.to_owned());
                    let io_od = if is_io {
                        pad_output_delay.clone().or_else(|| {
                            output_delay_by_net
                                .get(&nid)
                                .copied()
                                .map(|od| (od, "PACKAGE_PIN".to_owned()))
                        })
                    } else {
                        None
                    };
                    if let Some((od, out_port_name)) = io_od {
                        matched_output_delay_nets.insert(od.net);
                        let io_cell_delay = arch.cell_delay(kind, pname, &out_port_name);
                        captures.push(CaptureEndpoint {
                            sink_key: key,
                            sym_key: Some((cell.id, p.port)),
                            cell: Some(cell.id),
                            in_port: Some(pname.to_owned()),
                            io_out_port: Some(out_port_name),
                            net: nid,
                            io_net: Some(od.net),
                            capture_clock: Some(od.clock_info.clone()),
                            is_io: true,
                            output_delay: Some((
                                i64::from(od.delay.max.0),
                                i64::from(od.delay.min.0),
                                od.has_max,
                                od.has_min,
                            )),
                            io_cell_delay,
                            setup_time_ps: 0,
                        });
                    } else {
                        let setup = i64::from(arch.setup_time(kind, pname).0);
                        captures.push(CaptureEndpoint {
                            sink_key: key,
                            sym_key: Some((cell.id, p.port)),
                            cell: Some(cell.id),
                            in_port: Some(pname.to_owned()),
                            io_out_port: None,
                            net: nid,
                            io_net: None,
                            capture_clock: cell_pin_clock_info(cell, pname),
                            is_io,
                            output_delay: None,
                            io_cell_delay: DelayPair::default(),
                            setup_time_ps: setup,
                        });
                    }
                }
            }
        }
    }

    // Bare top-level output ports with `set_output_delay` and no `IOB` cell.
    for od in output_delays {
        if !matched_output_delay_nets.contains(&od.net) {
            let port_name = netlist.nets[od.net].hier_name.clone();
            captures.push(CaptureEndpoint {
                sink_key: (CellId(u32::MAX), port_name),
                sym_key: None,
                cell: None,
                in_port: None,
                io_out_port: None,
                net: od.net,
                io_net: Some(od.net),
                capture_clock: Some(od.clock_info.clone()),
                is_io: true,
                output_delay: Some((
                    i64::from(od.delay.max.0),
                    i64::from(od.delay.min.0),
                    od.has_max,
                    od.has_min,
                )),
                io_cell_delay: DelayPair::default(),
                setup_time_ps: 0,
            });
        }
    }

    captures
}
