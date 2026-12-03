//! Configurable [`Arch`] mock that delegates every un-overridden method to [`MockArch`].

use siloom_ir::{Cell, Netlist};
use siloom_physdb::{Arch, DelayPair, DelayPs, MockArch};
use std::collections::BTreeMap;

type EndpointFn = Box<dyn Fn(&Netlist, &Cell) -> bool + Send + Sync>;
type PortPredFn = Box<dyn Fn(&str, &str) -> bool + Send + Sync>;
type GeneratedClocksFn = Box<
    dyn Fn(&str, &BTreeMap<String, String>) -> Vec<(&'static str, &'static str, u64, u64)>
        + Send
        + Sync,
>;
type SetupTimeFn = Box<dyn Fn(&str, &str) -> DelayPs + Send + Sync>;
type CellDelayFn = Box<dyn Fn(&str, &str, &str) -> DelayPair + Send + Sync>;
type BelAcceptsFn = Box<dyn Fn(&str, &str) -> bool + Send + Sync>;

/// Test-only [`Arch`] delegating to [`MockArch`] with selective per-method overrides.
pub struct TestArch {
    name: String,
    is_timing_endpoint: Option<EndpointFn>,
    is_io_endpoint: Option<EndpointFn>,
    is_clock_port: Option<PortPredFn>,
    is_comb_input_on_endpoint: Option<PortPredFn>,
    generated_clocks: Option<GeneratedClocksFn>,
    setup_time: Option<SetupTimeFn>,
    cell_delay: Option<CellDelayFn>,
    bel_accepts_cell: Option<BelAcceptsFn>,
}

impl TestArch {
    /// Start a mock architecture named `name` that delegates all methods to [`MockArch`].
    pub fn new(name: impl Into<String>) -> Self {
        Self {
            name: name.into(),
            is_timing_endpoint: None,
            is_io_endpoint: None,
            is_clock_port: None,
            is_comb_input_on_endpoint: None,
            generated_clocks: None,
            setup_time: None,
            cell_delay: None,
            bel_accepts_cell: None,
        }
    }

    pub fn with_timing_endpoint(
        mut self,
        f: impl Fn(&Netlist, &Cell) -> bool + Send + Sync + 'static,
    ) -> Self {
        self.is_timing_endpoint = Some(Box::new(f));
        self
    }

    pub fn with_io_endpoint(
        mut self,
        f: impl Fn(&Netlist, &Cell) -> bool + Send + Sync + 'static,
    ) -> Self {
        self.is_io_endpoint = Some(Box::new(f));
        self
    }

    pub fn with_clock_port(
        mut self,
        f: impl Fn(&str, &str) -> bool + Send + Sync + 'static,
    ) -> Self {
        self.is_clock_port = Some(Box::new(f));
        self
    }

    pub fn with_comb_input_on_endpoint(
        mut self,
        f: impl Fn(&str, &str) -> bool + Send + Sync + 'static,
    ) -> Self {
        self.is_comb_input_on_endpoint = Some(Box::new(f));
        self
    }

    pub fn with_generated_clocks(
        mut self,
        f: impl Fn(&str, &BTreeMap<String, String>) -> Vec<(&'static str, &'static str, u64, u64)>
        + Send
        + Sync
        + 'static,
    ) -> Self {
        self.generated_clocks = Some(Box::new(f));
        self
    }

    pub fn with_setup_time(
        mut self,
        f: impl Fn(&str, &str) -> DelayPs + Send + Sync + 'static,
    ) -> Self {
        self.setup_time = Some(Box::new(f));
        self
    }

    pub fn with_cell_delay(
        mut self,
        f: impl Fn(&str, &str, &str) -> DelayPair + Send + Sync + 'static,
    ) -> Self {
        self.cell_delay = Some(Box::new(f));
        self
    }

    pub fn with_bel_accepts_cell(
        mut self,
        f: impl Fn(&str, &str) -> bool + Send + Sync + 'static,
    ) -> Self {
        self.bel_accepts_cell = Some(Box::new(f));
        self
    }
}

impl Arch for TestArch {
    fn name(&self) -> &str {
        &self.name
    }

    fn is_timing_endpoint(&self, netlist: &Netlist, cell: &Cell) -> bool {
        self.is_timing_endpoint.as_ref().map_or_else(
            || MockArch.is_timing_endpoint(netlist, cell),
            |f| f(netlist, cell),
        )
    }

    fn is_io_endpoint(&self, netlist: &Netlist, cell: &Cell) -> bool {
        self.is_io_endpoint.as_ref().map_or_else(
            || MockArch.is_io_endpoint(netlist, cell),
            |f| f(netlist, cell),
        )
    }

    fn is_clock_port(&self, cell_kind: &str, port: &str) -> bool {
        self.is_clock_port.as_ref().map_or_else(
            || MockArch.is_clock_port(cell_kind, port),
            |f| f(cell_kind, port),
        )
    }

    fn clock_buffer_ports(&self, cell_kind: &str) -> Option<(&'static str, &'static str)> {
        MockArch.clock_buffer_ports(cell_kind)
    }

    fn is_comb_input_on_endpoint(&self, cell_kind: &str, port: &str) -> bool {
        self.is_comb_input_on_endpoint.as_ref().map_or_else(
            || MockArch.is_comb_input_on_endpoint(cell_kind, port),
            |f| f(cell_kind, port),
        )
    }

    fn generated_clocks(
        &self,
        cell_kind: &str,
        params: &BTreeMap<String, String>,
    ) -> Vec<(&'static str, &'static str, u64, u64)> {
        self.generated_clocks.as_ref().map_or_else(
            || MockArch.generated_clocks(cell_kind, params),
            |f| f(cell_kind, params),
        )
    }

    fn setup_time(&self, cell_kind: &str, port: &str) -> DelayPs {
        self.setup_time.as_ref().map_or_else(
            || MockArch.setup_time(cell_kind, port),
            |f| f(cell_kind, port),
        )
    }

    fn cell_delay(&self, cell_kind: &str, in_port: &str, out_port: &str) -> DelayPair {
        self.cell_delay.as_ref().map_or_else(
            || MockArch.cell_delay(cell_kind, in_port, out_port),
            |f| f(cell_kind, in_port, out_port),
        )
    }

    fn bel_accepts_cell(&self, bel_kind: &str, cell_kind: &str) -> bool {
        self.bel_accepts_cell.as_ref().map_or_else(
            || MockArch.bel_accepts_cell(bel_kind, cell_kind),
            |f| f(bel_kind, cell_kind),
        )
    }
}
