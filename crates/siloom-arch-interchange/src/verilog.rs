//! Xilinx UNISIM technology library, generic-to-Xilinx lowering, and
//! deterministic structural Verilog emitter for Vivado handoff.
//!
//! Produces a self-contained structural Verilog-2001 netlist instantiating
//! Xilinx 7-Series / UltraScale+ / Versal UNISIM primitives (`LUT1`..`LUT6`,
//! `FDRE`/`FDSE`/`FDCE`/`FDPE`, `IBUF`/`OBUF`/`IOBUF`, `BUFG`/`BUFGCE`,
//! `VCC`/`GND`) that Vivado can ingest directly via `read_verilog` +
//! `link_design -top <top> -part <part>`.

use siloom_ir::param::{format_lut_init, parse_lut_init};
use siloom_ir::{CellId, ConstBit, NetId, Netlist, PortDir, Signal};
use siloom_synth::generic::{DffReset, GenericDff};
use siloom_synth::{CombCellSpec, FlopSchema, LUT_INPUTS, LutSpec, TechLibrary};
use std::collections::{BTreeMap, BTreeSet};
use std::fmt::Write;

/// Target Xilinx carry-chain primitive for lowering generic `ALU` cells.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum XilinxCarryKind {
    /// UltraScale / UltraScale+ / Versal 8-bit carry chain (`CARRY8`).
    #[default]
    Carry8,
    /// Xilinx 7-Series 4-bit carry chain (`CARRY4`).
    Carry4,
}

/// Technology library for Xilinx 7-Series / UltraScale+ / Versal (`LUT1`..`LUT6`,
/// `FDRE`/`FDSE`/`FDCE`/`FDPE`, `IBUF`/`OBUF`/`BUFG*`, `VCC`/`GND`, and hard
/// primitive boxes).
pub fn xilinx_tech_library() -> TechLibrary {
    TechLibrary {
        luts: vec![
            LutSpec {
                kind: "LUT1",
                arity: 1,
                output_port: "O",
                init_param: "INIT",
                family: "xilinx",
            },
            LutSpec {
                kind: "LUT2",
                arity: 2,
                output_port: "O",
                init_param: "INIT",
                family: "xilinx",
            },
            LutSpec {
                kind: "LUT3",
                arity: 3,
                output_port: "O",
                init_param: "INIT",
                family: "xilinx",
            },
            LutSpec {
                kind: "LUT4",
                arity: 4,
                output_port: "O",
                init_param: "INIT",
                family: "xilinx",
            },
            LutSpec {
                kind: "LUT5",
                arity: 5,
                output_port: "O",
                init_param: "INIT",
                family: "xilinx",
            },
            LutSpec {
                kind: "LUT6",
                arity: 6,
                output_port: "O",
                init_param: "INIT",
                family: "xilinx",
            },
        ],
        flops: vec![FlopSchema {
            kind_prefix: "FD",
            suffixes: &["RE", "SE", "CE", "PE"],
            allow_neg_prefix: false,
            clk_port: "C",
        }],
        comb_cells: vec![
            CombCellSpec {
                kind: "IBUF",
                inputs: &["I"],
                output: "O",
                table: 0b10,
            },
            CombCellSpec {
                kind: "OBUF",
                inputs: &["I"],
                output: "O",
                table: 0b10,
            },
            CombCellSpec {
                kind: "BUFG",
                inputs: &["I"],
                output: "O",
                table: 0b10,
            },
            CombCellSpec {
                kind: "VCC",
                inputs: &[],
                output: "P",
                table: 1,
            },
            CombCellSpec {
                kind: "GND",
                inputs: &[],
                output: "G",
                table: 0,
            },
        ],
        boxes: vec![
            "BUFGCE",
            "BUFGCTRL",
            "CARRY4",
            "CARRY8",
            "IOBUF",
            "RAMB18E1",
            "RAMB36E1",
            "RAMB18E2",
            "RAMB36E2",
            "URAM288",
            "DSP48E1",
            "DSP48E2",
            "MMCME2_ADV",
            "MMCME3_ADV",
            "MMCME4_ADV",
            "PLLE2_ADV",
            "PLLE3_ADV",
            "PLLE4_ADV",
        ],
        ..TechLibrary::generic()
    }
}

/// Lower a netlist containing generic `siloom_synth::generic` cells (`LUT1..4`
/// with `F`, `DFF*`, `ALU`, `VCC`/`GND`) into Xilinx UNISIM primitives
/// (`LUT1..6` with `O`, `FDRE`/`FDSE`/`FDCE`/`FDPE`, `CARRY8`, `VCC`/`GND`).
///
/// Cells that are already Xilinx primitives (e.g. `LUT6`, `FDRE`, `RAMB36E2`,
/// `DSP48E2`, `IBUF`, `OBUF`) are preserved verbatim.
pub fn lower_generic_to_xilinx(src: &Netlist) -> Result<Netlist, String> {
    lower_generic_to_xilinx_with_carry(src, XilinxCarryKind::Carry8)
}

/// Like [`lower_generic_to_xilinx`], choosing between `CARRY8` (UltraScale+/Versal)
/// and `CARRY4` (7-Series) for generic `ALU` carry chains.
pub fn lower_generic_to_xilinx_with_carry(
    src: &Netlist,
    carry_kind: XilinxCarryKind,
) -> Result<Netlist, String> {
    let mut out = Netlist::new(src.top_module.clone());
    out.top_ports = src.top_ports.clone();
    let mut net_map = Vec::with_capacity(src.nets.len());
    for net in &src.nets {
        let id = out.add_net(net.hier_name.clone());
        out.nets[id].is_clock = net.is_clock;
        net_map.push(id);
    }
    let map_sig = |sig: Signal| -> Signal {
        match sig {
            Signal::Net(n) => Signal::Net(net_map[n.0 as usize]),
            Signal::Const(c) => Signal::Const(c),
        }
    };

    let mut alu_cells: Vec<CellId> = Vec::new();
    for cell in &src.cells {
        let kind = src.interner.resolve(cell.kind);
        let find_pin = |name: &str| -> Option<Signal> {
            cell.ports
                .iter()
                .find(|p| src.interner.resolve(p.port) == name)
                .map(|p| map_sig(p.signal))
        };

        if let Some(arity) = lut_arity(kind) {
            let cid = out.add_cell(&cell.hier_name, kind);
            out.cells[cid].attrs = cell.attrs.clone();
            if let Some(init) = cell.params.get("INIT") {
                let tt = parse_lut_init(init, arity).ok_or_else(|| {
                    format!("{kind} `{}` has invalid INIT `{init}`", cell.hier_name)
                })?;
                out.cells[cid]
                    .params
                    .insert("INIT".to_owned(), format_lut_init(tt, arity));
            }
            for pin in &cell.ports {
                let pname = src.interner.resolve(pin.port);
                let mapped_port = if pin.dir == PortDir::Output && pname == "F" {
                    "O"
                } else {
                    pname
                };
                out.connect_signal(cid, mapped_port, pin.dir, map_sig(pin.signal))
                    .map_err(|e| e.to_string())?;
            }
            continue;
        }

        if let Some(dff) = GenericDff::parse(kind) {
            let (xkind, rst_port, default_init) = match dff.reset {
                DffReset::None => ("FDRE", "R", "0"),
                DffReset::SyncReset => ("FDRE", "R", "0"),
                DffReset::SyncSet => ("FDSE", "S", "1"),
                DffReset::AsyncClear => ("FDCE", "CLR", "0"),
                DffReset::AsyncPreset => ("FDPE", "PRE", "1"),
            };
            let clk = find_pin("CLK")
                .ok_or_else(|| format!("{kind} `{}` missing CLK port", cell.hier_name))?;
            let d = find_pin("D")
                .ok_or_else(|| format!("{kind} `{}` missing D port", cell.hier_name))?;
            let q = find_pin("Q")
                .ok_or_else(|| format!("{kind} `{}` missing Q port", cell.hier_name))?;
            let ce = if dff.enable {
                find_pin("CE")
                    .ok_or_else(|| format!("{kind} `{}` missing CE port", cell.hier_name))?
            } else {
                Signal::Const(ConstBit::One)
            };
            let rst = match dff.reset.port() {
                Some(p) => find_pin(p)
                    .ok_or_else(|| format!("{kind} `{}` missing {p} port", cell.hier_name))?,
                None => Signal::Const(ConstBit::Zero),
            };

            let cid = out.add_cell(&cell.hier_name, xkind);
            out.cells[cid].attrs = cell.attrs.clone();
            let init_val = cell.params.get("INIT").map_or(default_init, String::as_str);
            out.cells[cid]
                .params
                .insert("INIT".to_owned(), init_val.to_owned());
            if dff.negedge {
                out.cells[cid]
                    .params
                    .insert("IS_C_INVERTED".to_owned(), "1".to_owned());
            }
            out.connect_signal(cid, "C", PortDir::Input, clk)
                .map_err(|e| e.to_string())?;
            out.connect_signal(cid, "CE", PortDir::Input, ce)
                .map_err(|e| e.to_string())?;
            out.connect_signal(cid, "D", PortDir::Input, d)
                .map_err(|e| e.to_string())?;
            out.connect_signal(cid, rst_port, PortDir::Input, rst)
                .map_err(|e| e.to_string())?;
            out.connect_signal(cid, "Q", PortDir::Output, q)
                .map_err(|e| e.to_string())?;
            continue;
        }

        if kind == "VCC" {
            let cid = out.add_cell(&cell.hier_name, "VCC");
            out.cells[cid].attrs = cell.attrs.clone();
            for pin in &cell.ports {
                let pname = src.interner.resolve(pin.port);
                let mapped = if pname == "V" { "P" } else { pname };
                out.connect_signal(cid, mapped, pin.dir, map_sig(pin.signal))
                    .map_err(|e| e.to_string())?;
            }
            continue;
        }

        if kind == "ALU" {
            alu_cells.push(cell.id);
            continue;
        }

        // Pass through Xilinx primitives and black-box cells untouched.
        let cid = out.add_cell(&cell.hier_name, kind);
        out.cells[cid].attrs = cell.attrs.clone();
        out.cells[cid].params = cell.params.clone();
        for pin in &cell.ports {
            let pname = src.interner.resolve(pin.port);
            out.connect_signal(cid, pname, pin.dir, map_sig(pin.signal))
                .map_err(|e| e.to_string())?;
        }
    }

    if !alu_cells.is_empty() {
        lower_alu_chains_to_carry(src, &alu_cells, &net_map, carry_kind, &mut out)?;
    }

    Ok(out)
}

struct AluBit {
    name: String,
    a: Signal,
    b: Signal,
    cin: Signal,
    sum: Option<NetId>,
    cout: Option<NetId>,
    is_sub: bool,
}

/// Group generic 1-bit `ALU` cells into carry chains and lower each chain to
/// Xilinx `CARRY8` (width 8) or `CARRY4` (width 4) + `LUT2` propagate (`S`) cells.
fn lower_alu_chains_to_carry(
    src: &Netlist,
    alu_cells: &[CellId],
    net_map: &[NetId],
    carry_kind: XilinxCarryKind,
    out: &mut Netlist,
) -> Result<(), String> {
    let map_sig = |sig: Signal| -> Signal {
        match sig {
            Signal::Net(n) => Signal::Net(net_map[n.0 as usize]),
            Signal::Const(c) => Signal::Const(c),
        }
    };

    let mut bits: Vec<AluBit> = Vec::with_capacity(alu_cells.len());
    let mut cout_to_idx: BTreeMap<NetId, usize> = BTreeMap::new();
    for &cid in alu_cells {
        let cell = &src.cells[cid];
        let find_pin = |name: &str| -> Option<Signal> {
            cell.ports
                .iter()
                .find(|p| src.interner.resolve(p.port) == name)
                .map(|p| map_sig(p.signal))
        };
        let mode = cell
            .params
            .get("ALU_MODE")
            .map(String::as_str)
            .unwrap_or("0");
        let is_sub = match mode {
            "0" => false,
            "1" => true,
            other => {
                return Err(format!(
                    "ALU `{}` has unsupported ALU_MODE `{other}` (expected \"0\" or \"1\")",
                    cell.hier_name
                ));
            }
        };
        let a =
            find_pin("I0").ok_or_else(|| format!("ALU `{}` missing I0 port", cell.hier_name))?;
        let b =
            find_pin("I1").ok_or_else(|| format!("ALU `{}` missing I1 port", cell.hier_name))?;
        let cin =
            find_pin("CIN").ok_or_else(|| format!("ALU `{}` missing CIN port", cell.hier_name))?;
        let sum = match find_pin("SUM") {
            Some(Signal::Net(n)) => Some(n),
            _ => None,
        };
        let cout = match find_pin("COUT") {
            Some(Signal::Net(n)) => Some(n),
            _ => None,
        };
        let idx = bits.len();
        if let Some(cn) = cout {
            cout_to_idx.insert(cn, idx);
        }
        bits.push(AluBit {
            name: cell.hier_name.clone(),
            a,
            b,
            cin,
            sum,
            cout,
            is_sub,
        });
    }

    // Build predecessor/successor links along `COUT -> CIN` nets.
    let mut prev: Vec<Option<usize>> = vec![None; bits.len()];
    let mut next: Vec<Option<usize>> = vec![None; bits.len()];
    for (idx, bit) in bits.iter().enumerate() {
        if let Signal::Net(cin_net) = bit.cin
            && let Some(&p) = cout_to_idx.get(&cin_net)
            && p != idx
            && next[p].is_none()
        {
            prev[idx] = Some(p);
            next[p] = Some(idx);
        }
    }

    let width = match carry_kind {
        XilinxCarryKind::Carry8 => 8usize,
        XilinxCarryKind::Carry4 => 4usize,
    };
    let carry_cell_kind = match carry_kind {
        XilinxCarryKind::Carry8 => "CARRY8",
        XilinxCarryKind::Carry4 => "CARRY4",
    };

    let mut visited = vec![false; bits.len()];
    let mut chain_id = 0usize;
    let mut dummy_id = 0usize;
    let mut fresh_net = |out: &mut Netlist, prefix: &str| -> NetId {
        let name = format!("$carry${prefix}${dummy_id}");
        dummy_id += 1;
        out.add_net(name)
    };

    // Start from chain heads (`prev[i].is_none()`), then handle any remaining nodes.
    let order: Vec<usize> = (0..bits.len())
        .filter(|&i| prev[i].is_none())
        .chain((0..bits.len()).filter(|&i| prev[i].is_some()))
        .collect();

    for start in order {
        if visited[start] {
            continue;
        }
        let mut chain = Vec::new();
        let mut cur = Some(start);
        while let Some(idx) = cur {
            if visited[idx] {
                break;
            }
            visited[idx] = true;
            chain.push(idx);
            cur = next[idx];
        }

        let mut chunk_cin = bits[chain[0]].cin;
        for (chunk_idx, chunk) in chain.chunks(width).enumerate() {
            let cid = out.add_cell(
                format!("$carry${chain_id}_{chunk_idx}_{}", bits[chunk[0]].name),
                carry_cell_kind,
            );
            match carry_kind {
                XilinxCarryKind::Carry8 => {
                    out.cells[cid]
                        .params
                        .insert("CARRY_TYPE".to_owned(), "SINGLE_CY8".to_owned());
                    out.connect_signal(cid, "CI", PortDir::Input, chunk_cin)
                        .map_err(|e| e.to_string())?;
                    out.connect_signal(
                        cid,
                        "CI_TOP",
                        PortDir::Input,
                        Signal::Const(ConstBit::Zero),
                    )
                    .map_err(|e| e.to_string())?;
                }
                XilinxCarryKind::Carry4 => {
                    if chunk_idx == 0 {
                        out.connect_signal(
                            cid,
                            "CI",
                            PortDir::Input,
                            Signal::Const(ConstBit::Zero),
                        )
                        .map_err(|e| e.to_string())?;
                        out.connect_signal(cid, "CYINIT", PortDir::Input, chunk_cin)
                            .map_err(|e| e.to_string())?;
                    } else {
                        out.connect_signal(cid, "CI", PortDir::Input, chunk_cin)
                            .map_err(|e| e.to_string())?;
                        out.connect_signal(
                            cid,
                            "CYINIT",
                            PortDir::Input,
                            Signal::Const(ConstBit::Zero),
                        )
                        .map_err(|e| e.to_string())?;
                    }
                }
            }

            let mut last_cout_net = None;
            for lane in 0..width {
                let s_port = format!("S[{lane}]");
                let di_port = format!("DI[{lane}]");
                let o_port = format!("O[{lane}]");
                let co_port = format!("CO[{lane}]");

                if let Some(&bidx) = chunk.get(lane) {
                    let bit = &bits[bidx];
                    // ADD: S = a ^ b (INIT = 0110); SUB: S = ~(a ^ b) (INIT = 1001).
                    // DI = a in both modes (since when S == 0, a & b == a and a & ~b == a).
                    let s_net = fresh_net(out, "s");
                    let lut_cid = out.add_cell(format!("{}$s", bit.name), "LUT2");
                    out.cells[lut_cid].params.insert(
                        "INIT".to_owned(),
                        if bit.is_sub { "1001" } else { "0110" }.to_owned(),
                    );
                    out.connect_signal(lut_cid, "I0", PortDir::Input, bit.a)
                        .map_err(|e| e.to_string())?;
                    out.connect_signal(lut_cid, "I1", PortDir::Input, bit.b)
                        .map_err(|e| e.to_string())?;
                    out.connect(lut_cid, "O", PortDir::Output, s_net)
                        .map_err(|e| e.to_string())?;

                    let o_net = bit.sum.unwrap_or_else(|| fresh_net(out, "o"));
                    let co_net = bit.cout.unwrap_or_else(|| fresh_net(out, "co"));
                    out.connect(cid, &s_port, PortDir::Input, s_net)
                        .map_err(|e| e.to_string())?;
                    out.connect_signal(cid, &di_port, PortDir::Input, bit.a)
                        .map_err(|e| e.to_string())?;
                    out.connect(cid, &o_port, PortDir::Output, o_net)
                        .map_err(|e| e.to_string())?;
                    out.connect(cid, &co_port, PortDir::Output, co_net)
                        .map_err(|e| e.to_string())?;
                    last_cout_net = Some(co_net);
                } else {
                    let o_net = fresh_net(out, "ou");
                    let co_net = fresh_net(out, "cou");
                    out.connect_signal(cid, &s_port, PortDir::Input, Signal::Const(ConstBit::Zero))
                        .map_err(|e| e.to_string())?;
                    out.connect_signal(
                        cid,
                        &di_port,
                        PortDir::Input,
                        Signal::Const(ConstBit::Zero),
                    )
                    .map_err(|e| e.to_string())?;
                    out.connect(cid, &o_port, PortDir::Output, o_net)
                        .map_err(|e| e.to_string())?;
                    out.connect(cid, &co_port, PortDir::Output, co_net)
                        .map_err(|e| e.to_string())?;
                }
            }
            if let Some(co) = last_cout_net {
                chunk_cin = Signal::Net(co);
            }
        }
        chain_id += 1;
    }

    Ok(())
}

/// Emit a deterministic structural Verilog-2001 netlist suitable for Vivado
/// `read_verilog` + `link_design -top <top> -part <part>`.
pub fn emit_xilinx_verilog(nl: &Netlist) -> Result<String, String> {
    let mut s = String::new();
    writeln!(
        s,
        "// Generated by Siloom (Xilinx UNISIM structural Verilog)"
    )
    .unwrap();
    writeln!(s, "`timescale 1 ps / 1 ps").unwrap();

    // Assign deterministic, collision-free Verilog wire names to every NetId.
    let mut used_names: BTreeSet<String> = BTreeSet::new();
    for port in &nl.top_ports {
        used_names.insert(port.name.clone());
    }
    let mut net_names: Vec<String> = Vec::with_capacity(nl.nets.len());
    for (idx, net) in nl.nets.iter().enumerate() {
        let base = if net.hier_name.is_empty() {
            format!("_n{idx}")
        } else {
            sanitize_ident(&net.hier_name)
        };
        let mut candidate = base.clone();
        let mut suffix = 0usize;
        while !used_names.insert(candidate.clone()) {
            suffix += 1;
            candidate = format!("{base}_{suffix}");
        }
        net_names.push(candidate);
    }

    // Module header.
    let top = format_ident(&nl.top_module);
    write!(s, "module {top} (").unwrap();
    for (i, port) in nl.top_ports.iter().enumerate() {
        if i > 0 {
            write!(s, ", ").unwrap();
        }
        write!(s, "{}", format_ident(&port.name)).unwrap();
    }
    writeln!(s, ");").unwrap();

    // Port declarations.
    for port in &nl.top_ports {
        let dir = match port.dir {
            PortDir::Input => "input",
            PortDir::Output => "output",
            PortDir::Inout => "inout",
        };
        let width = port.bits.len();
        let pname = format_ident(&port.name);
        if width <= 1 {
            writeln!(s, "  {dir} wire {pname};").unwrap();
        } else {
            writeln!(s, "  {dir} wire [{}:0] {pname};", width - 1).unwrap();
        }
    }

    // Internal wire declarations.
    for name in &net_names {
        writeln!(s, "  wire {};", format_ident(name)).unwrap();
    }

    // Top-level port <-> internal net bindings.
    for port in &nl.top_ports {
        let pname = format_ident(&port.name);
        let multi = port.bits.len() > 1;
        for (bit_idx, &sig) in port.bits.iter().enumerate() {
            let lhs_port = if multi {
                format!("{pname}[{bit_idx}]")
            } else {
                pname.clone()
            };
            match port.dir {
                PortDir::Input => {
                    if let Signal::Net(nid) = sig {
                        let wname = format_ident(&net_names[nid.0 as usize]);
                        writeln!(s, "  assign {wname} = {lhs_port};").unwrap();
                    }
                }
                PortDir::Output => {
                    let rhs = format_signal(sig, &net_names);
                    writeln!(s, "  assign {lhs_port} = {rhs};").unwrap();
                }
                PortDir::Inout => {
                    if let Signal::Net(nid) = sig {
                        let wname = format_ident(&net_names[nid.0 as usize]);
                        writeln!(s, "  assign {lhs_port} = {wname};").unwrap();
                    }
                }
            }
        }
    }

    // Cell instantiations.
    let mut used_insts: BTreeSet<String> = BTreeSet::new();
    for (idx, cell) in nl.cells.iter().enumerate() {
        let kind = nl.interner.resolve(cell.kind);
        let inst_base = if cell.hier_name.is_empty() {
            format!("_u{idx}")
        } else {
            sanitize_ident(&cell.hier_name)
        };
        let mut inst_name = inst_base.clone();
        let mut suffix = 0usize;
        while !used_insts.insert(inst_name.clone()) || used_names.contains(&inst_name) {
            suffix += 1;
            inst_name = format!("{inst_base}_{suffix}");
        }

        let params = format_cell_params(kind, &cell.params)?;
        write!(s, "  {}", format_ident(kind)).unwrap();
        if !params.is_empty() {
            write!(s, " #(").unwrap();
            for (i, (k, v)) in params.iter().enumerate() {
                if i > 0 {
                    write!(s, ", ").unwrap();
                }
                write!(s, ".{k}({v})").unwrap();
            }
            write!(s, ")").unwrap();
        }
        writeln!(s, " {} (", format_ident(&inst_name)).unwrap();

        // Group indexed bus pins `base[i]` into Verilog vector connections
        // `.base({msb, ..., lsb})` so multi-bit black-box instances (e.g. SRAMs,
        // BRAMs, DSPs) emit valid Verilog-2001, and sort deterministically.
        let mut scalar_ports: Vec<(&str, Signal)> = Vec::new();
        let mut bus_ports: BTreeMap<&str, BTreeMap<usize, Signal>> = BTreeMap::new();
        for p in &cell.ports {
            let pname = nl.interner.resolve(p.port);
            if let Some((base, idx)) = split_bus_port(pname) {
                bus_ports.entry(base).or_default().insert(idx, p.signal);
            } else {
                scalar_ports.push((pname, p.signal));
            }
        }
        let mut port_conns: Vec<(&str, String)> =
            Vec::with_capacity(scalar_ports.len() + bus_ports.len());
        for (pname, sig) in scalar_ports {
            port_conns.push((pname, format_signal(sig, &net_names)));
        }
        for (base, bits) in bus_ports {
            let max_idx = bits.keys().next_back().copied().unwrap_or(0);
            let expr = if max_idx == 0 {
                format_signal(
                    bits.get(&0)
                        .copied()
                        .unwrap_or(Signal::Const(ConstBit::Zero)),
                    &net_names,
                )
            } else {
                let items: Vec<String> = (0..=max_idx)
                    .rev()
                    .map(|i| {
                        format_signal(
                            bits.get(&i)
                                .copied()
                                .unwrap_or(Signal::Const(ConstBit::Zero)),
                            &net_names,
                        )
                    })
                    .collect();
                format!("{{{}}}", items.join(", "))
            };
            port_conns.push((base, expr));
        }
        port_conns.sort_by(|(a, _), (b, _)| port_sort_key(a).cmp(&port_sort_key(b)));

        for (i, (pname, expr)) in port_conns.iter().enumerate() {
            let comma = if i + 1 < port_conns.len() { "," } else { "" };
            writeln!(s, "    .{}({expr}){comma}", format_ident(pname)).unwrap();
        }
        writeln!(s, "  );").unwrap();
    }

    writeln!(s, "endmodule").unwrap();
    Ok(s)
}

fn split_bus_port(name: &str) -> Option<(&str, usize)> {
    let open = name.find('[')?;
    let rest = name.strip_suffix(']')?;
    let idx_str = &rest[open + 1..];
    if idx_str.is_empty() || !idx_str.bytes().all(|b| b.is_ascii_digit()) {
        return None;
    }
    let idx = idx_str.parse::<usize>().ok()?;
    Some((&name[..open], idx))
}

fn lut_arity(kind: &str) -> Option<usize> {
    match kind {
        "LUT1" => Some(1),
        "LUT2" => Some(2),
        "LUT3" => Some(3),
        "LUT4" => Some(4),
        "LUT5" => Some(5),
        "LUT6" => Some(6),
        _ => None,
    }
}

fn port_sort_key(name: &str) -> (u8, usize, &str) {
    if let Some(pos) = LUT_INPUTS.iter().position(|&p| p == name) {
        return (0, pos, name);
    }
    if name == "O" || name == "Q" {
        return (2, 0, name);
    }
    (1, 0, name)
}

fn format_cell_params(
    kind: &str,
    params: &BTreeMap<String, String>,
) -> Result<Vec<(String, String)>, String> {
    let mut out = Vec::with_capacity(params.len());
    for (k, raw) in params {
        let formatted = if k == "INIT"
            && let Some(arity) = lut_arity(kind)
        {
            let tt = parse_lut_init(raw, arity)
                .ok_or_else(|| format!("{kind} has invalid INIT `{raw}`"))?;
            let bits = 1usize << arity;
            let hex_digits = bits.div_ceil(4);
            format!("{bits}'h{tt:0hex_digits$X}")
        } else if matches!(kind, "FDRE" | "FDSE" | "FDCE" | "FDPE")
            && (k == "INIT" || k == "IS_C_INVERTED")
        {
            let bit = u8::from(siloom_ir::param::is_one(raw));
            format!("1'b{bit}")
        } else {
            format_generic_param(raw)
        };
        out.push((k.clone(), formatted));
    }
    Ok(out)
}

fn format_generic_param(raw: &str) -> String {
    let t = raw.trim();
    if t.is_empty() {
        return "\"\"".to_owned();
    }
    if t.starts_with('"') && t.ends_with('"') && t.len() >= 2 {
        return t.to_owned();
    }
    if t.contains('\'') {
        return t.to_owned();
    }
    if t.bytes().all(|b| b == b'0' || b == b'1') {
        return format!("{}'b{t}", t.len());
    }
    if t.parse::<i64>().is_ok() {
        return t.to_owned();
    }
    format!("\"{t}\"")
}

fn format_signal(sig: Signal, net_names: &[String]) -> String {
    match sig {
        Signal::Net(NetId(id)) => format_ident(&net_names[id as usize]),
        Signal::Const(ConstBit::Zero) => "1'b0".to_owned(),
        Signal::Const(ConstBit::One) => "1'b1".to_owned(),
        Signal::Const(ConstBit::X) => "1'bx".to_owned(),
        Signal::Const(ConstBit::Z) => "1'bz".to_owned(),
    }
}

fn is_simple_verilog_ident(s: &str) -> bool {
    let mut bytes = s.bytes();
    let Some(first) = bytes.next() else {
        return false;
    };
    if !(first.is_ascii_alphabetic() || first == b'_') {
        return false;
    }
    bytes.all(|b| b.is_ascii_alphanumeric() || b == b'_' || b == b'$')
}

fn sanitize_ident(s: &str) -> String {
    if is_simple_verilog_ident(s) {
        return s.to_owned();
    }
    let mut out = String::with_capacity(s.len() + 1);
    for (i, ch) in s.chars().enumerate() {
        let ok = if i == 0 {
            ch.is_ascii_alphabetic() || ch == '_'
        } else {
            ch.is_ascii_alphanumeric() || ch == '_'
        };
        if ok {
            out.push(ch);
        } else {
            if i == 0 {
                out.push('_');
            }
            out.push('_');
        }
    }
    if out.is_empty() {
        out.push('_');
    }
    out
}

fn format_ident(s: &str) -> String {
    if is_simple_verilog_ident(s) {
        s.to_owned()
    } else {
        let cleaned: String = s
            .chars()
            .map(|c| if c.is_ascii_whitespace() { '_' } else { c })
            .collect();
        format!("\\{cleaned} ")
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use siloom_ir::TopPort;
    use siloom_synth::{
        AigLutMapper, ConeEquivOracle, EquivalenceOracle, EquivalenceResult, LogicPass,
    };

    fn add_port(nl: &mut Netlist, name: &str, dir: PortDir, net: NetId) {
        nl.top_ports.push(TopPort {
            name: name.to_owned(),
            dir,
            bits: vec![Signal::Net(net)],
        });
    }

    #[test]
    fn six_input_cone_maps_to_single_xilinx_lut6_and_emits_verilog() {
        // Build a 6-input AND chain using generic LUT2s, lower to Xilinx,
        // run 6-LUT AIG mapper, prove equivalence, and emit structural Verilog.
        let mut nl = Netlist::new("and6");
        let a = nl.add_net("a");
        let b = nl.add_net("b");
        let c = nl.add_net("c");
        let d = nl.add_net("d");
        let e = nl.add_net("e");
        let f = nl.add_net("f");
        let y = nl.add_net("y");
        for (name, net) in [("a", a), ("b", b), ("c", c), ("d", d), ("e", e), ("f", f)] {
            add_port(&mut nl, name, PortDir::Input, net);
        }
        add_port(&mut nl, "y", PortDir::Output, y);

        let mut cur = a;
        for (idx, rhs) in [b, c, d, e, f].into_iter().enumerate() {
            let out = if idx == 4 {
                y
            } else {
                nl.add_net(format!("t{idx}"))
            };
            let cid = nl.add_cell(format!("u_and_{idx}"), "LUT2");
            nl.cells[cid].params.insert("INIT".into(), "1000".into());
            nl.connect(cid, "I0", PortDir::Input, cur).unwrap();
            nl.connect(cid, "I1", PortDir::Input, rhs).unwrap();
            nl.connect(cid, "F", PortDir::Output, out).unwrap();
            cur = out;
        }

        let xnl = lower_generic_to_xilinx(&nl).unwrap();
        let mut mapped = xnl.clone();
        let lib = xilinx_tech_library();
        AigLutMapper::with_library(lib.clone())
            .run(&mut mapped)
            .unwrap();

        assert_eq!(mapped.cells.len(), 1);
        assert_eq!(mapped.interner.resolve(mapped.cells[0].kind), "LUT6");
        assert_eq!(
            ConeEquivOracle::default()
                .with_library(lib)
                .check_combinational(&xnl, &mapped),
            EquivalenceResult::Verified
        );

        let v = emit_xilinx_verilog(&mapped).unwrap();
        assert!(v.contains("module and6"));
        assert!(v.contains("LUT6 #(.INIT(64'h8000000000000000))"));
        assert!(v.contains(".I5("));
        assert!(v.contains(".O("));
    }

    #[test]
    fn generic_dff_lowers_to_fdre_fdce_with_negedge_inversion() {
        let mut nl = Netlist::new("ff_test");
        let clk = nl.add_net("clk");
        let rst = nl.add_net("rst");
        let d = nl.add_net("d");
        let q = nl.add_net("q");
        add_port(&mut nl, "clk", PortDir::Input, clk);
        add_port(&mut nl, "rst", PortDir::Input, rst);
        add_port(&mut nl, "d", PortDir::Input, d);
        add_port(&mut nl, "q", PortDir::Output, q);

        let cid = nl.add_cell("u_ff", "DFFNC");
        nl.connect(cid, "CLK", PortDir::Input, clk).unwrap();
        nl.connect(cid, "CLEAR", PortDir::Input, rst).unwrap();
        nl.connect(cid, "D", PortDir::Input, d).unwrap();
        nl.connect(cid, "Q", PortDir::Output, q).unwrap();

        let xnl = lower_generic_to_xilinx(&nl).unwrap();
        assert_eq!(xnl.interner.resolve(xnl.cells[0].kind), "FDCE");
        assert_eq!(
            xnl.cells[0].params.get("IS_C_INVERTED").map(String::as_str),
            Some("1")
        );
        let v = emit_xilinx_verilog(&xnl).unwrap();
        assert!(v.contains("FDCE #(.INIT(1'b0), .IS_C_INVERTED(1'b1))"));
        assert!(v.contains(".CLR("));
        assert!(v.contains(".CE(1'b1)"));
    }

    #[test]
    fn alu_chain_lowers_to_carry8_and_carry4_with_valid_verilog() {
        let mut nl = Netlist::new("add10");
        let mut a = Vec::new();
        let mut b = Vec::new();
        let mut s = Vec::new();
        for i in 0..10 {
            a.push(nl.add_net(format!("a{i}")));
            b.push(nl.add_net(format!("b{i}")));
            s.push(nl.add_net(format!("s{i}")));
        }
        nl.top_ports.push(TopPort {
            name: "a".into(),
            dir: PortDir::Input,
            bits: a.iter().copied().map(Signal::Net).collect(),
        });
        nl.top_ports.push(TopPort {
            name: "b".into(),
            dir: PortDir::Input,
            bits: b.iter().copied().map(Signal::Net).collect(),
        });
        nl.top_ports.push(TopPort {
            name: "s".into(),
            dir: PortDir::Output,
            bits: s.iter().copied().map(Signal::Net).collect(),
        });

        let mut cin = Signal::Const(ConstBit::Zero);
        for i in 0..10 {
            let cout = nl.add_net(format!("c{i}"));
            let cid = nl.add_cell(format!("alu_{i}"), "ALU");
            nl.cells[cid].params.insert("ALU_MODE".into(), "0".into());
            nl.connect(cid, "I0", PortDir::Input, a[i]).unwrap();
            nl.connect(cid, "I1", PortDir::Input, b[i]).unwrap();
            nl.connect_signal(cid, "CIN", PortDir::Input, cin).unwrap();
            nl.connect(cid, "SUM", PortDir::Output, s[i]).unwrap();
            nl.connect(cid, "COUT", PortDir::Output, cout).unwrap();
            cin = Signal::Net(cout);
        }

        let x8 = lower_generic_to_xilinx_with_carry(&nl, XilinxCarryKind::Carry8).unwrap();
        let c8_count = x8
            .cells
            .iter()
            .filter(|c| x8.interner.resolve(c.kind) == "CARRY8")
            .count();
        assert_eq!(c8_count, 2);
        let v8 = emit_xilinx_verilog(&x8).unwrap();
        assert!(v8.contains("CARRY8 #(.CARRY_TYPE(\"SINGLE_CY8\"))"));

        let x4 = lower_generic_to_xilinx_with_carry(&nl, XilinxCarryKind::Carry4).unwrap();
        let c4_count = x4
            .cells
            .iter()
            .filter(|c| x4.interner.resolve(c.kind) == "CARRY4")
            .count();
        assert_eq!(c4_count, 3);
        let v4 = emit_xilinx_verilog(&x4).unwrap();
        assert!(v4.contains("CARRY4 "));
    }
}
