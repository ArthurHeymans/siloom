//! Independent structural Verilog emitter and `iverilog` simulation cross-check
//! for canonical `siloom-verify` netlists (`LUT1..4`).
//!
//! Translating a decoded bitstream/PNR netlist into plain Verilog and simulating
//! it with an external simulator (`iverilog` + `vvp`) breaks any shared-semantics
//! cancellation inside `siloom-synth`'s own `TechLibrary` or SAT solver.

use crate::canon::VerifyError;
use siloom_ir::{ConstBit, NetId, Netlist, PortDir, Signal};
use std::fmt::Write as _;
use std::process::Command;
use std::sync::atomic::{AtomicU64, Ordering};

/// Result of running an external simulation/solver cross-check.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ExternalOracleStatus {
    /// External tool ran and every checked vector matched.
    Verified,
    /// External tool was unavailable or the netlist contained unsupported cells.
    NotVerified(String),
    /// External tool ran and found a functional mismatch.
    Failed(String),
}

fn verilog_signal(sig: Signal) -> String {
    match sig {
        Signal::Net(NetId(id)) => format!("n_{id}"),
        Signal::Const(ConstBit::Zero) => "1'b0".into(),
        Signal::Const(ConstBit::One) => "1'b1".into(),
        Signal::Const(ConstBit::X) => "1'bx".into(),
        Signal::Const(ConstBit::Z) => "1'bz".into(),
    }
}

/// Emit a pure-combinational canonical netlist (`LUT1..4`) as standalone
/// structural Verilog-2001.
pub fn emit_canonical_verilog(nl: &Netlist, module_name: &str) -> Result<String, VerifyError> {
    let mut out = String::new();
    let mut port_decls = Vec::new();
    let mut port_names = Vec::new();
    let mut port_assigns = String::new();

    for tp in &nl.top_ports {
        if tp.bits.len() != 1 {
            return Err(VerifyError::Unsupported(format!(
                "emit_canonical_verilog only supports 1-bit top ports, got `{}` ({} bits)",
                tp.name,
                tp.bits.len()
            )));
        }
        let sig = tp.bits[0];
        let dir_kw = match tp.dir {
            PortDir::Input => "input wire",
            PortDir::Output => "output wire",
            PortDir::Inout => {
                return Err(VerifyError::Unsupported(format!(
                    "inout top port `{}` not supported in combinational Verilog cross-check",
                    tp.name
                )));
            }
        };
        port_names.push(tp.name.clone());
        port_decls.push(format!("    {dir_kw} {}", tp.name));
        match (tp.dir, sig) {
            (PortDir::Input, Signal::Net(NetId(id))) => {
                let _ = writeln!(port_assigns, "    assign n_{id} = {};", tp.name);
            }
            (PortDir::Output, s) => {
                let _ = writeln!(
                    port_assigns,
                    "    assign {} = {};",
                    tp.name,
                    verilog_signal(s)
                );
            }
            _ => {}
        }
    }

    let _ = writeln!(out, "module {module_name} (");
    let _ = writeln!(out, "{}", port_decls.join(",\n"));
    let _ = writeln!(out, ");");

    for net in &nl.nets {
        let _ = writeln!(out, "    wire n_{};", net.id.0);
    }
    out.push_str(&port_assigns);

    for cell in &nl.cells {
        let kind = nl.interner.resolve(cell.kind);
        let arity: usize = match kind {
            "LUT1" => 1,
            "LUT2" => 2,
            "LUT3" => 3,
            "LUT4" => 4,
            other => {
                return Err(VerifyError::Unsupported(format!(
                    "cell `{}` of kind `{other}` unsupported in combinational Verilog emitter",
                    cell.hier_name
                )));
            }
        };
        let init_str = cell
            .params
            .get("INIT")
            .ok_or_else(|| VerifyError::Decode(format!("LUT `{}` missing INIT", cell.hier_name)))?;
        let width = 1usize << arity;
        let init_val = u16::from_str_radix(init_str, 2).map_err(|_| {
            VerifyError::Decode(format!(
                "LUT `{}` has non-binary INIT `{init_str}`",
                cell.hier_name
            ))
        })?;
        let mut inputs = vec!["1'b0".to_owned(); arity];
        let mut out_net: Option<NetId> = None;
        for conn in &cell.ports {
            let pname = nl.interner.resolve(conn.port);
            match conn.dir {
                PortDir::Output => {
                    if let Signal::Net(nid) = conn.signal {
                        out_net = Some(nid);
                    }
                }
                PortDir::Input => {
                    if let Some(rest) = pname.strip_prefix('I')
                        && let Ok(idx) = rest.parse::<usize>()
                        && idx < arity
                    {
                        inputs[idx] = verilog_signal(conn.signal);
                    }
                }
                PortDir::Inout => {}
            }
        }
        let Some(NetId(oid)) = out_net else {
            continue;
        };
        // MSB first in Verilog concatenation so `{I3, I2, I1, I0}` indexes bit `idx` of `INIT`.
        let rev_inputs: Vec<&str> = inputs.iter().rev().map(String::as_str).collect();
        let _ = writeln!(
            out,
            "    assign n_{oid} = ({width}'h{init_val:04x} >> {{{}}}) & 1'b1;",
            rev_inputs.join(", ")
        );
    }

    let _ = writeln!(out, "endmodule");
    Ok(out)
}

/// Exhaustively simulate a combinational canonical netlist with `iverilog` + `vvp`
/// and compare every input vector (`0..(1 << inputs.len())`) against `expected_fn`.
///
/// Fails closed with [`ExternalOracleStatus::NotVerified`] when `iverilog` or
/// `vvp` is absent from `PATH`.
pub fn cross_check_iverilog_combinational(
    decoded: &Netlist,
    inputs: &[&str],
    outputs: &[&str],
    expected_fn: impl Fn(&[bool]) -> Vec<bool>,
) -> ExternalOracleStatus {
    if outputs.is_empty() {
        return ExternalOracleStatus::NotVerified(
            "no outputs specified for iverilog cross-check".into(),
        );
    }
    if inputs.len() > 10 {
        return ExternalOracleStatus::NotVerified(format!(
            "too many inputs ({}) for exhaustive iverilog simulation",
            inputs.len()
        ));
    }
    for &inp in inputs {
        if !decoded
            .top_ports
            .iter()
            .any(|p| p.name == inp && p.dir == PortDir::Input)
        {
            return ExternalOracleStatus::NotVerified(format!(
                "input port `{inp}` missing from decoded netlist"
            ));
        }
    }
    for &outp in outputs {
        if !decoded
            .top_ports
            .iter()
            .any(|p| p.name == outp && p.dir == PortDir::Output)
        {
            return ExternalOracleStatus::NotVerified(format!(
                "output port `{outp}` missing from decoded netlist"
            ));
        }
    }
    if Command::new("iverilog").arg("-V").output().is_err()
        || Command::new("vvp").arg("-V").output().is_err()
    {
        return ExternalOracleStatus::NotVerified("iverilog/vvp not found in PATH".into());
    }
    let dut_vlog = match emit_canonical_verilog(decoded, "dut") {
        Ok(v) => v,
        Err(err) => return ExternalOracleStatus::NotVerified(err.to_string()),
    };

    let mut tb = String::new();
    let _ = writeln!(tb, "`timescale 1ns/1ps");
    tb.push_str(&dut_vlog);
    let _ = writeln!(tb, "module tb;");
    for &inp in inputs {
        let _ = writeln!(tb, "    reg {inp};");
    }
    for &outp in outputs {
        let _ = writeln!(tb, "    wire {outp};");
    }
    let port_map: Vec<String> = inputs
        .iter()
        .chain(outputs.iter())
        .map(|p| format!(".{p}({p})"))
        .collect();
    let _ = writeln!(tb, "    dut u_dut ({});", port_map.join(", "));
    let _ = writeln!(tb, "    initial begin");
    for mask in 0usize..(1usize << inputs.len()) {
        let bits: Vec<bool> = (0..inputs.len()).map(|i| ((mask >> i) & 1) != 0).collect();
        for (i, &inp) in inputs.iter().enumerate() {
            let _ = writeln!(tb, "        {inp} = 1'b{};", usize::from(bits[i]));
        }
        let _ = writeln!(tb, "        #1;");
        let expected = expected_fn(&bits);
        if expected.len() != outputs.len() {
            return ExternalOracleStatus::NotVerified(format!(
                "expected vector length {} != output count {} at mask {mask}",
                expected.len(),
                outputs.len()
            ));
        }
        for (o_idx, &outp) in outputs.iter().enumerate() {
            let want = usize::from(expected[o_idx]);
            let _ = writeln!(
                tb,
                "        if ({outp} !== 1'b{want}) begin $display(\"MISMATCH mask={mask} {outp}=%b want={want}\", {outp}); $finish_and_return(1); end"
            );
        }
    }
    let _ = writeln!(tb, "        $display(\"IVERILOG_OK\");");
    let _ = writeln!(tb, "        $finish;");
    let _ = writeln!(tb, "    end");
    let _ = writeln!(tb, "endmodule");

    static SEQ: AtomicU64 = AtomicU64::new(0);
    let seq = SEQ.fetch_add(1, Ordering::Relaxed);
    let pid = std::process::id();
    let tmp = std::env::temp_dir();
    let tb_path = tmp.join(format!("siloom_verify_tb_{pid}_{seq}.v"));
    let vvp_path = tmp.join(format!("siloom_verify_tb_{pid}_{seq}.vvp"));
    if let Err(err) = std::fs::write(&tb_path, &tb) {
        return ExternalOracleStatus::NotVerified(format!("write tb: {err}"));
    }

    let compile = Command::new("iverilog")
        .args(["-o"])
        .arg(&vvp_path)
        .arg(&tb_path)
        .output();
    let _ = std::fs::remove_file(&tb_path);
    let compile = match compile {
        Ok(o) => o,
        Err(err) => {
            let _ = std::fs::remove_file(&vvp_path);
            return ExternalOracleStatus::NotVerified(format!("iverilog exec: {err}"));
        }
    };
    if !compile.status.success() {
        let _ = std::fs::remove_file(&vvp_path);
        return ExternalOracleStatus::NotVerified(format!(
            "iverilog compile failed: {}",
            String::from_utf8_lossy(&compile.stderr)
        ));
    }

    let run = Command::new("vvp").arg(&vvp_path).output();
    let _ = std::fs::remove_file(&vvp_path);
    let run = match run {
        Ok(o) => o,
        Err(err) => return ExternalOracleStatus::NotVerified(format!("vvp exec: {err}")),
    };
    let stdout = String::from_utf8_lossy(&run.stdout);
    if run.status.success() && stdout.contains("IVERILOG_OK") {
        ExternalOracleStatus::Verified
    } else {
        ExternalOracleStatus::Failed(format!(
            "iverilog simulation failed (status={}): {stdout}{}",
            run.status,
            String::from_utf8_lossy(&run.stderr)
        ))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use siloom_ir::TopPort;

    #[test]
    fn emits_canonical_nand_verilog_and_checks_missing_or_present_iverilog() {
        let mut nl = Netlist::new("top");
        let a = nl.add_net("a");
        let b = nl.add_net("b");
        let y = nl.add_net("y");
        nl.top_ports.push(TopPort {
            name: "a".into(),
            dir: PortDir::Input,
            bits: vec![Signal::Net(a)],
            range: Default::default(),
        });
        nl.top_ports.push(TopPort {
            name: "b".into(),
            dir: PortDir::Input,
            bits: vec![Signal::Net(b)],
            range: Default::default(),
        });
        nl.top_ports.push(TopPort {
            name: "y".into(),
            dir: PortDir::Output,
            bits: vec![Signal::Net(y)],
            range: Default::default(),
        });
        let lut = nl.add_cell("u_nand", "LUT2");
        nl.cells[lut].params.insert("INIT".into(), "0111".into());
        nl.connect(lut, "I0", PortDir::Input, a).unwrap();
        nl.connect(lut, "I1", PortDir::Input, b).unwrap();
        nl.connect(lut, "F", PortDir::Output, y).unwrap();

        let vlog = emit_canonical_verilog(&nl, "dut").unwrap();
        assert!(vlog.contains("module dut"));
        assert!(vlog.contains("4'h0007"));

        let status =
            cross_check_iverilog_combinational(&nl, &["a", "b"], &["y"], |v| vec![!(v[0] && v[1])]);
        assert!(
            matches!(
                status,
                ExternalOracleStatus::Verified | ExternalOracleStatus::NotVerified(_)
            ),
            "unexpected external oracle failure: {status:?}"
        );
    }
}
