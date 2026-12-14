//! Gowin differential benchmarks. These commands never program hardware.
mod longwire;
mod primer;

use std::fmt::Write;
use std::{fs, path::Path, process::Command};

type Result<T> = std::result::Result<T, Box<dyn std::error::Error>>;

pub fn run(args: &[String]) -> Result<()> {
    match args {
        [cmd,db,json,cst] | [cmd,db,json,cst,_] if cmd=="longwire" => longwire::compare(db,json,cst,args.get(4)),
        [cmd,mode,db,work] if cmd=="primer" => primer::run(mode,db,Path::new(work)),
        _ => Err("usage: cargo xtask gowin <longwire DB JSON CST [OUT_DIR] | primer <sweep|check|auto|hardware> DB WORK>".into()),
    }
}

fn site(i: usize) -> (usize, usize) {
    let (row, col) = (i / 16, i % 16);
    (
        11 + row + usize::from(row >= 8),
        10 + if row.is_multiple_of(2) { col } else { 15 - col },
    )
}

fn shift_register(n: usize) -> String {
    format!(
        "module top(input clk, input d, input enable, output q);\nwire [{n}:0] x; wire ce; assign x[0]=d; assign q=x[{n}];\nDFF source (.CLK(clk),.D(enable),.Q(ce));\n// ENABLE_BANK\nendmodule\n"
    )
}

fn enable_bank(work: &Path, n: usize, template: &str, mut pins: String, fixed: bool) -> Result<()> {
    let mut bank = String::new();
    for i in 0..n {
        writeln!(
            bank,
            "DFFE sink{i} (.CLK(clk),.CE(ce),.D(x[{i}]),.Q(x[{}]));",
            i + 1
        )?;
        if fixed {
            let (r, c) = site(i);
            writeln!(pins, "INS_LOC \"sink{i}\" R{r}C{c}[0][A];")?;
        }
    }
    fs::create_dir_all(work)?;
    fs::write(
        work.join("top.v"),
        template.replace("// ENABLE_BANK\n", &bank),
    )?;
    fs::write(work.join("pins.cst"), pins)?;
    Ok(())
}

fn run_tool(work: &Path, name: &str, command: &mut Command) -> Result<String> {
    let out = command.current_dir(work).output()?;
    let mut log = String::from_utf8_lossy(&out.stdout).into_owned();
    log.push_str(&String::from_utf8_lossy(&out.stderr));
    let path = work.join(format!("{name}.log"));
    fs::write(&path, &log)?;
    if !out.status.success() {
        return Err(format!("{name} failed: see {}", path.display()).into());
    }
    Ok(log)
}

fn implement(work: &Path, device: &str, hardware: bool) -> Result<()> {
    fs::write(
        work.join("clk.sdc"),
        "create_clock -name clk -period 37.037 [get_ports {clk}]\n",
    )?;
    fs::write(
        work.join("build.tcl"),
        format!(
            "set_device -name {device}\nadd_file top.v\nadd_file pins.cst\nadd_file clk.sdc\nset_option -top_module top\nset_option -verilog_std v2001\nset_option -output_base_name probe\nrun syn\nrun pnr\n"
        ),
    )?;
    if !hardware {
        run_tool(work, "gowin", Command::new("gw_sh").arg("build.tcl"))?;
    }
    let synth = if hardware {
        "synth_gowin -family gw2a -noalu -nowidelut"
    } else {
        "synth_gowin"
    };
    run_tool(
        work,
        "yosys",
        Command::new("yosys").args(["-p", &format!("{synth} -top top -json top.json"), "top.v"]),
    )?;
    Ok(())
}
