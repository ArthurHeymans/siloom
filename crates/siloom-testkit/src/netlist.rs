//! Netlist builders and structural queries for test assertions.

use siloom_ir::{CellId, NetId, Netlist, PortDir, Signal, TopPort};

/// Append a top-level port `name` driven by / driving `nets` (bit 0 first).
pub fn add_top_port(nl: &mut Netlist, name: &str, dir: PortDir, nets: &[NetId]) {
    nl.top_ports.push(TopPort {
        name: name.into(),
        dir,
        bits: nets.iter().copied().map(Signal::Net).collect(),
        range: Default::default(),
    });
}

/// New netlist `top` with an `n`-bit input port `x`; returns the input nets.
pub fn input_design(n: usize) -> (Netlist, Vec<NetId>) {
    let mut nl = Netlist::new("top");
    let inputs: Vec<_> = (0..n).map(|i| nl.add_net(format!("x{i}"))).collect();
    add_top_port(&mut nl, "x", PortDir::Input, &inputs);
    (nl, inputs)
}

/// Add a generic `LUT<n>` (`I0..`, output `F`, binary `INIT`) driving a new
/// net `<name>.out`.
pub fn add_lut(nl: &mut Netlist, name: &str, pins: &[NetId], init: &str) -> (CellId, NetId) {
    let cell = nl.add_cell(name, &format!("LUT{}", pins.len()));
    nl.cells[cell].params.insert("INIT".into(), init.into());
    for (i, &net) in pins.iter().enumerate() {
        nl.connect(cell, &format!("I{i}"), PortDir::Input, net)
            .expect("fresh LUT input");
    }
    let out = nl.add_net(format!("{name}.out"));
    nl.connect(cell, "F", PortDir::Output, out)
        .expect("fresh LUT output");
    (cell, out)
}

/// Number of cells whose kind satisfies `pred`.
pub fn count_cells(nl: &Netlist, pred: impl Fn(&str) -> bool) -> usize {
    nl.cells
        .iter()
        .filter(|c| pred(nl.interner.resolve(c.kind)))
        .count()
}

/// Number of cells of exactly `kind`.
pub fn count_kind(nl: &Netlist, kind: &str) -> usize {
    nl.cells_of_kind(kind).count()
}

/// LUT levels on the path into `net`: cells whose kind satisfies `is_lut`
/// count one level each; any other driver (or none) ends the path.
pub fn lut_depth(nl: &Netlist, net: NetId, is_lut: &impl Fn(&str) -> bool) -> usize {
    let Some(drv) = &nl.nets[net].driver else {
        return 0;
    };
    let cell = &nl.cells[drv.cell];
    if !is_lut(nl.interner.resolve(cell.kind)) {
        return 0;
    }
    1 + cell
        .ports
        .iter()
        .filter(|p| p.dir == PortDir::Input)
        .filter_map(|p| match p.signal {
            Signal::Net(n) => Some(lut_depth(nl, n, is_lut)),
            Signal::Const(_) => None,
        })
        .max()
        .unwrap_or(0)
}

/// Deepest [`lut_depth`] over all nets (memoized).
///
/// # Panics
/// On a combinational cycle made only of LUTs.
pub fn max_lut_depth(nl: &Netlist, is_lut: impl Fn(&str) -> bool) -> usize {
    fn visit(
        nl: &Netlist,
        net: NetId,
        is_lut: &dyn Fn(&str) -> bool,
        memo: &mut [Option<usize>],
        visiting: &mut [bool],
    ) -> usize {
        let idx = net.0 as usize;
        if let Some(d) = memo[idx] {
            return d;
        }
        assert!(
            !visiting[idx],
            "unexpected pure-LUT combinational cycle at net `{}`",
            nl.nets[net].hier_name
        );
        let depth = match &nl.nets[net].driver {
            Some(drv) if is_lut(nl.interner.resolve(nl.cells[drv.cell].kind)) => {
                visiting[idx] = true;
                let fanin = nl.cells[drv.cell]
                    .ports
                    .iter()
                    .filter(|p| p.dir == PortDir::Input)
                    .filter_map(|p| match p.signal {
                        Signal::Net(n) => Some(visit(nl, n, is_lut, memo, visiting)),
                        Signal::Const(_) => None,
                    })
                    .max()
                    .unwrap_or(0);
                visiting[idx] = false;
                fanin + 1
            }
            _ => 0,
        };
        memo[idx] = Some(depth);
        depth
    }
    let mut memo = vec![None; nl.nets.len()];
    let mut visiting = vec![false; nl.nets.len()];
    (0..nl.nets.len())
        .map(|i| visit(nl, NetId(i as u32), &is_lut, &mut memo, &mut visiting))
        .max()
        .unwrap_or(0)
}

/// Net bound to bit `bit` of top-level port `name`.
pub fn top_port_net(nl: &Netlist, name: &str, bit: usize) -> Option<NetId> {
    match nl
        .top_ports
        .iter()
        .find(|p| p.name == name)?
        .bits
        .get(bit)?
    {
        Signal::Net(n) => Some(*n),
        Signal::Const(_) => None,
    }
}
