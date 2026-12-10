//! Configurable [`Arch`] mock that delegates every un-overridden method to [`MockArch`].

use siloom_ir::{Cell, CellId, Netlist};
use siloom_physdb::{
    Arch, BelId, DelayPair, DelayPs, DeviceView, MockArch, PackedDesign, RelativeCluster,
    TileBelIndex,
};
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
type IoPadPortFn = Box<dyn Fn(&str) -> Option<&'static str> + Send + Sync>;

/// Test-only [`Arch`] delegating to [`MockArch`] with selective per-method overrides.
pub struct TestArch {
    name: String,
    is_timing_endpoint: Option<EndpointFn>,
    is_io_endpoint: Option<EndpointFn>,
    io_pad_port: Option<IoPadPortFn>,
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
            io_pad_port: None,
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

    pub fn with_io_pad_port(
        mut self,
        f: impl Fn(&str) -> Option<&'static str> + Send + Sync + 'static,
    ) -> Self {
        self.io_pad_port = Some(Box::new(f));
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

    fn io_pad_port(&self, cell_kind: &str) -> Option<&'static str> {
        self.io_pad_port
            .as_ref()
            .map_or_else(|| MockArch.io_pad_port(cell_kind), |f| f(cell_kind))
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

/// [`Arch`] wrapper that fails closed on gaps in the timing model.
///
/// Delegates every method to `inner`, except that [`Arch::cell_delay`]
/// panics when `inner.timing_arc` reports an unmodeled arc instead of quietly
/// using the architecture's fallback delay. Run conformance and real-device
/// flows through it so a design that needs an uncharacterized arc fails CI.
///
/// Every `Arch` method is forwarded explicitly (enforced by
/// `clippy::missing_trait_methods`): relying on a trait default here would
/// silently change the wrapped architecture's behavior.
pub struct StrictTimingArch<'a> {
    inner: &'a dyn Arch,
}

impl<'a> StrictTimingArch<'a> {
    pub fn new(inner: &'a dyn Arch) -> Self {
        Self { inner }
    }
}

#[deny(clippy::missing_trait_methods)]
impl Arch for StrictTimingArch<'_> {
    fn name(&self) -> &str {
        self.inner.name()
    }
    fn is_timing_endpoint(&self, netlist: &Netlist, cell: &Cell) -> bool {
        self.inner.is_timing_endpoint(netlist, cell)
    }
    fn is_io_endpoint(&self, netlist: &Netlist, cell: &Cell) -> bool {
        self.inner.is_io_endpoint(netlist, cell)
    }
    fn io_pad_port(&self, cell_kind: &str) -> Option<&'static str> {
        self.inner.io_pad_port(cell_kind)
    }
    fn is_clock_port(&self, cell_kind: &str, port: &str) -> bool {
        self.inner.is_clock_port(cell_kind, port)
    }
    fn pin_clock_port(&self, cell_kind: &str, pin_name: &str) -> Option<&'static str> {
        self.inner.pin_clock_port(cell_kind, pin_name)
    }
    fn is_comb_input_on_endpoint(&self, cell_kind: &str, port: &str) -> bool {
        self.inner.is_comb_input_on_endpoint(cell_kind, port)
    }
    fn is_comb_arc_on_endpoint(&self, cell_kind: &str, in_port: &str, out_port: &str) -> bool {
        self.inner
            .is_comb_arc_on_endpoint(cell_kind, in_port, out_port)
    }
    fn is_comb_output_on_endpoint(&self, cell_kind: &str, out_port: &str) -> bool {
        self.inner.is_comb_output_on_endpoint(cell_kind, out_port)
    }
    fn allow_preroute_pin_swap(&self, cell_kind: &str) -> bool {
        self.inner.allow_preroute_pin_swap(cell_kind)
    }
    fn clock_buffer_ports(&self, cell_kind: &str) -> Option<(&'static str, &'static str)> {
        self.inner.clock_buffer_ports(cell_kind)
    }
    fn generated_clocks(
        &self,
        cell_kind: &str,
        params: &BTreeMap<String, String>,
    ) -> Vec<(&'static str, &'static str, u64, u64)> {
        self.inner.generated_clocks(cell_kind, params)
    }
    fn cell_delay(&self, cell_kind: &str, in_port: &str, out_port: &str) -> DelayPair {
        self.inner
            .timing_arc(cell_kind, in_port, out_port)
            .unwrap_or_else(|| {
                panic!(
                    "{} timing model has no arc `{cell_kind}`: `{in_port}` -> `{out_port}`",
                    self.inner.name()
                )
            })
    }
    fn timing_arc(&self, cell_kind: &str, in_port: &str, out_port: &str) -> Option<DelayPair> {
        self.inner.timing_arc(cell_kind, in_port, out_port)
    }
    fn setup_time(&self, cell_kind: &str, port: &str) -> DelayPs {
        self.inner.setup_time(cell_kind, port)
    }
    fn bel_accepts_cell(&self, bel_kind: &str, cell_kind: &str) -> bool {
        self.inner.bel_accepts_cell(bel_kind, cell_kind)
    }
    fn max_fabric_pip_span(&self) -> u16 {
        self.inner.max_fabric_pip_span()
    }
    fn is_dedicated_wire(&self, drv_kind: Option<&str>, sink_kind: &str, sink_port: &str) -> bool {
        self.inner.is_dedicated_wire(drv_kind, sink_kind, sink_port)
    }
    fn dedicated_wire_zero_delay_reach(&self) -> (u16, u16) {
        self.inner.dedicated_wire_zero_delay_reach()
    }
    fn cluster_lut_inputs_permutable(&self, nl: &Netlist, cluster: &RelativeCluster) -> bool {
        self.inner.cluster_lut_inputs_permutable(nl, cluster)
    }
    fn delay_seed_pin(&self, bel_kind: &str) -> Option<&'static str> {
        self.inner.delay_seed_pin(bel_kind)
    }
    fn check_placement_legality(
        &self,
        db: &dyn DeviceView,
        packed: &PackedDesign,
        cell_to_bel: &BTreeMap<CellId, BelId>,
    ) -> Result<(), String> {
        self.inner.check_placement_legality(db, packed, cell_to_bel)
    }
    fn check_move_legality(
        &self,
        db: &dyn DeviceView,
        packed: &PackedDesign,
        cell_to_bel: &[Option<BelId>],
        bel_to_cell: &[Option<CellId>],
        tile_bels: &TileBelIndex,
        moved: &[CellId],
    ) -> Result<(), String> {
        self.inner
            .check_move_legality(db, packed, cell_to_bel, bel_to_cell, tile_bels, moved)
    }
}

#[cfg(test)]
mod strict_tests {
    use super::*;

    /// Models only `LUT1 I0 -> F`.
    struct OneArc;

    impl Arch for OneArc {
        fn name(&self) -> &str {
            "one-arc"
        }
        fn is_timing_endpoint(&self, _netlist: &Netlist, _cell: &Cell) -> bool {
            false
        }
        fn is_clock_port(&self, _cell_kind: &str, _port: &str) -> bool {
            false
        }
        fn cell_delay(&self, cell_kind: &str, in_port: &str, out_port: &str) -> DelayPair {
            self.timing_arc(cell_kind, in_port, out_port)
                .unwrap_or(DelayPair::uniform(999))
        }
        fn timing_arc(&self, cell_kind: &str, in_port: &str, out_port: &str) -> Option<DelayPair> {
            (cell_kind == "LUT1" && in_port == "I0" && out_port == "F")
                .then_some(DelayPair::uniform(100))
        }
        fn bel_accepts_cell(&self, _bel_kind: &str, _cell_kind: &str) -> bool {
            true
        }
    }

    #[test]
    fn strict_arch_passes_modeled_arcs_through() {
        let strict = StrictTimingArch::new(&OneArc);
        assert_eq!(
            strict.cell_delay("LUT1", "I0", "F"),
            DelayPair::uniform(100)
        );
        assert_eq!(
            OneArc.cell_delay("LUT2", "I0", "F"),
            DelayPair::uniform(999)
        );
    }

    #[test]
    #[should_panic(expected = "one-arc timing model has no arc `LUT2`: `I0` -> `F`")]
    fn strict_arch_panics_on_unmodeled_arc() {
        StrictTimingArch::new(&OneArc).cell_delay("LUT2", "I0", "F");
    }
}
