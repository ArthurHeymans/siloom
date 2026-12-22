//! Instances that lowering keeps as cells, such as `rPLL`, `BUFG` or `GSR`.

use super::{Source, ValueBits, symbol_range};
use crate::blaster::Blaster;
use crate::{FrontendError, black_box_instances, format_sv_param};
use rustc_hash::{FxHashMap, FxHashSet};
use siloom_ir::{PortDir, Signal};
use svlang::netlist::{Netlist as SvNetlist, ValueId};
use svlang::semantic::elab_ir::{
    ElaboratedDesign, Instance, PortDir as SvPortDir, Symbol, SymbolId, SymbolKind,
};

pub(crate) struct BlackBoxes<'a> {
    design: &'a ElaboratedDesign,
    instances: Vec<&'a Instance>,
    values: FxHashMap<SymbolId, ValueId>,
}

impl<'a> BlackBoxes<'a> {
    /// The instances of `definitions` that are not inside another one.
    pub(crate) fn find(
        sv: &SvNetlist,
        design: &'a ElaboratedDesign,
        definitions: &[String],
    ) -> Self {
        let definitions: FxHashSet<&str> = definitions.iter().map(String::as_str).collect();
        Self {
            design,
            instances: black_box_instances(design, &definitions),
            values: sv.symbol_values.iter().copied().collect(),
        }
    }

    /// Ports of `inst` with a value, in declaration order.
    fn ports(
        &self,
        inst: &'a Instance,
    ) -> impl Iterator<Item = (SymbolId, &'a Symbol, PortDir, ValueId)> {
        let port = |&id: &SymbolId| {
            let symbol = self.design.symbol(id);
            let dir = match symbol.kind {
                SymbolKind::Port { dir, .. } => match dir {
                    SvPortDir::Output => PortDir::Output,
                    SvPortDir::Inout => PortDir::Inout,
                    _ => PortDir::Input,
                },
                _ => return None,
            };
            Some((id, symbol, dir, *self.values.get(&id)?))
        };
        inst.ports.iter().filter_map(port)
    }

    /// Values that the instances read.
    pub(crate) fn input_values(&self) -> Vec<ValueId> {
        self.instances
            .iter()
            .flat_map(|inst| self.ports(inst))
            .filter_map(|(_, _, dir, value)| (dir == PortDir::Input).then_some(value))
            .collect()
    }

    /// Add the nets that the instances drive.
    pub(super) fn add_output_nets(
        &self,
        b: &mut Blaster<'_>,
        src: Source<'_>,
    ) -> Result<FxHashMap<ValueId, Vec<Signal>>, FrontendError> {
        let wires = self.top_level_wires(src);
        let mut nets = FxHashMap::default();
        for inst in &self.instances {
            for (id, port, dir, value) in self.ports(inst) {
                if dir != PortDir::Output {
                    continue;
                }
                let (name, named_by) = match wires.get(&value) {
                    Some(&(name, wire)) => (name.to_owned(), wire),
                    None => (format!("{}.{}", inst.path, port.name), id),
                };
                let range = symbol_range(self.design, Some(named_by))?;
                let is_clock = src.opts.clock_output_ports.iter().any(|(kind, prefix)| {
                    kind == &inst.definition && port.name.starts_with(prefix.as_str())
                });
                let width = src.sv.values[value.0 as usize].width as usize;
                let bits = (0..width)
                    .map(|i| {
                        let net = b.nl.add_net(range.bit_name(&name, width, i));
                        b.nl.nets[net].is_clock |= is_clock;
                        Signal::Net(net)
                    })
                    .collect();
                nets.insert(value, bits);
            }
        }
        Ok(nets)
    }

    /// The shortest name that the top level has for each value (e.g. `clk`), so
    /// that SDC `get_nets {clk}` matches the output of a PLL. With pad buffers,
    /// the names of ports belong to the pad nets.
    fn top_level_wires(&self, src: Source<'a>) -> FxHashMap<ValueId, (&'a str, SymbolId)> {
        let Source { sv, opts, .. } = src;
        let mut pad_names: FxHashSet<&str> = FxHashSet::default();
        if opts.io_buffers.is_some() {
            pad_names.extend(sv.inputs.iter().map(|port| port.name.as_str()));
            pad_names.extend(sv.outputs.iter().map(|port| port.name.as_str()));
        }
        let mut wires: FxHashMap<ValueId, (&str, SymbolId)> = FxHashMap::default();
        let top = self.design.instances.iter().find(|i| i.path == sv.top);
        for &id in top.into_iter().flat_map(|top| &top.symbols) {
            let name = self.design.symbol(id).name.as_str();
            let Some(&value) = self.values.get(&id) else {
                continue;
            };
            if name.is_empty() || pad_names.contains(name) {
                continue;
            }
            let shortest = wires.entry(value).or_insert((name, id));
            if (name.len(), name) < (shortest.0.len(), shortest.0) {
                *shortest = (name, id);
            }
        }
        wires
    }

    pub(super) fn emit(&self, b: &mut Blaster<'_>, bits: &ValueBits) -> Result<(), FrontendError> {
        for inst in &self.instances {
            let cell = b.nl.add_cell(inst.path.clone(), &inst.definition);
            for (name, value) in &inst.params {
                if let Some(value) = value {
                    let params = &mut b.nl.cells[cell].params;
                    params.insert(name.clone(), format_sv_param(value));
                }
            }
            for (_, port, dir, value) in self.ports(inst) {
                let signals = &bits[value];
                for (i, &signal) in signals.iter().enumerate() {
                    if signals.len() == 1 {
                        b.connect(cell, &port.name, dir, signal)?;
                    } else {
                        b.connect(cell, &format!("{}[{i}]", port.name), dir, signal)?;
                    }
                }
            }
        }
        Ok(())
    }
}
