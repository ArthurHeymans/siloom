//! Gowin differential benchmarks. These commands never program hardware.
mod calibrate;
mod compare;
mod fanout;
mod fixtures;
mod longwire;
mod primer;
mod silicon;

use std::fmt::Write;
use std::{fs, path::Path, process::Command};

type Result<T> = std::result::Result<T, Box<dyn std::error::Error>>;

#[derive(clap::Parser)]
#[command(name = "cargo xtask gowin")]
enum Benchmark {
    /// Compare a fixed bank on fabric and long wires.
    Longwire {
        db: String,
        json: String,
        cst: String,
        out_dir: Option<String>,
    },
    /// Characterize the GW2A-18C board.
    Primer {
        #[arg(value_parser=["sweep","check","auto","hardware"])]
        mode: String,
        db: String,
        work: std::path::PathBuf,
    },
    /// Compare matched setup and hold arcs on the Nano 9K.
    Calibrate(Nano),
    /// Compare registered enable trees at fixed and free placements.
    Fanout {
        #[command(flatten)]
        nano: Nano,
        #[arg(long,num_args=1..,default_values_t=[32usize,64,128,256])]
        fanout: Vec<usize>,
    },
    /// Compare two Siloom builds with cold, warm and corrupt caches.
    Compare(compare::Options),
    /// Compare native GW5A images with `gowin_pack` on Apicula's examples.
    Fixtures(fixtures::Options),
    /// Find the clock at which fixed paths fail on the Primer 20K.
    Silicon {
        #[command(subcommand)]
        step: silicon::Step,
    },
}

pub fn run(args: &[String]) -> Result<()> {
    use clap::Parser;
    match Benchmark::parse_from(std::iter::once("gowin").chain(args.iter().map(String::as_str))) {
        Benchmark::Longwire {
            db,
            json,
            cst,
            out_dir,
        } => longwire::compare(&db, &json, &cst, out_dir.as_ref()),
        Benchmark::Primer { mode, db, work } => primer::run(&mode, &db, &work),
        Benchmark::Calibrate(options) => calibrate::run(&options),
        Benchmark::Fanout { nano, fanout } => fanout::run(&nano, &fanout),
        Benchmark::Compare(options) => compare::run(options),
        Benchmark::Fixtures(options) => fixtures::run(options),
        Benchmark::Silicon { step } => silicon::run(step),
    }
}

#[derive(clap::Args)]
struct Nano {
    #[arg(long)]
    db: std::path::PathBuf,
    #[arg(long)]
    out: std::path::PathBuf,
    #[arg(long, default_value = "target/release/siloom")]
    siloom: std::path::PathBuf,
}

struct Reports {
    log: String,
    vendor: String,
    module: serde_json::Value,
}

impl Nano {
    fn start(&self) -> Result<()> {
        if let Some(parent) = self.out.parent() {
            fs::create_dir_all(parent)?;
        }
        fs::create_dir(&self.out)?;
        Ok(())
    }
    fn reports(&self, work: &Path, paths: usize, verify: bool) -> Result<Reports> {
        implement(work, "GW1NR-9C GW1NR-LV9QN88PC6/I5", false)?;
        let mut cmd = Command::new(self.siloom.canonicalize()?);
        cmd.args(["gowin", "--part", "GW1NR-LV9QN88PC6/I5", "--db"])
            .arg(self.db.canonicalize()?)
            .args([
                "--json",
                "top.json",
                "--cst",
                "pins.cst",
                "--sdc",
                "clk.sdc",
                "--pnr-json",
                "out.json",
                "--report-timing",
                &paths.to_string(),
            ]);
        if verify {
            cmd.args(["--verify", "--archive"])
                .arg(self.out.canonicalize()?.join("device.slmar"));
        }
        let log = run_tool(work, "siloom", &mut cmd)?;
        let mut doc: serde_json::Value = serde_json::from_slice(&fs::read(work.join("out.json"))?)?;
        let module = doc["modules"]
            .as_object_mut()
            .and_then(|m| m.values_mut().next())
            .ok_or("missing module")?
            .take();
        let html = fs::read_to_string(work.join("impl/pnr/probe_tr_content.html"))?;
        let vendor = regex::Regex::new("<[^>]*>")?
            .replace_all(&html, " ")
            .split_whitespace()
            .collect::<Vec<_>>()
            .join(" ");
        Ok(Reports {
            log,
            vendor,
            module,
        })
    }
}

fn ps(ns: &str) -> Result<i64> {
    Ok((ns.parse::<f64>()? * 1000.).round() as i64)
}
fn after<'a>(s: &'a str, marker: &str) -> Result<&'a str> {
    s.split_once(marker)
        .map(|(_, tail)| tail)
        .ok_or_else(|| format!("missing {marker}").into())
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
