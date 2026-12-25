//! Build Apicula's Tang Primer 25K examples and hardware tests with Siloom,
//! and compare each native image with `gowin_pack`'s for the same routes.
use super::{Result, run_tool};
use serde_json::Value;
use std::{
    collections::BTreeSet,
    fmt::Write,
    fs,
    path::{Path, PathBuf},
    process::Command,
    sync::atomic::{AtomicUsize, Ordering},
};

/// `examples/gw5a/<name>.v`.
const EXAMPLES: &str = "in-out in-inv-out in-or-inv-out lutram-rw femto-riscv-15 femto-riscv-16 \
    femto-riscv-18 adc-temp adc-loc-left adc-glo-right attosoc oddr-tlvds oser4 oser8 oser10 \
    ovideo iddr iddrc ides4 ivideo ides8 ides10 oser10-clkdiv-tlvds ioregs";
/// Tests in `examples/hil.v` that a GW5A can run.
const HARDWARE_TESTS: &str = "latch lut8 alu rom16 big-shift osc io-readback io-ddr io-startup \
    io-ser4 iob-ireg plla plla2 dcs bsram-rom bsram-rom2 bsram-sp bsram-sp2 bsram-sdp bsram-sdp2 \
    bsram-dp bsram-dp16 bsram-rom-bugs bsram-sp-bugs bsram-sdp-bugs bsram-dp-bugs dsp-mult12x12 \
    dsp-multaddalu12x12 dsp-multalu27x18 dsp-mult27x36 dsp-casisel carry-crt";
/// Batches of the tests above in one image, as in `examples/Makefile`.
const BATCHES: [(&str, &str); 3] = [
    (
        "gw5a-a",
        "latch lut8 alu rom16 big-shift osc io-readback io-ddr",
    ),
    (
        "gw5a-bsram",
        "bsram-rom bsram-rom2 bsram-sp bsram-sp2 bsram-sdp bsram-sdp2 bsram-dp bsram-dp16 \
         bsram-rom-bugs bsram-sp-bugs bsram-sdp-bugs bsram-dp-bugs",
    ),
    (
        "gw5a-dsp",
        "dsp-mult12x12 dsp-multaddalu12x12 dsp-multalu27x18 dsp-mult27x36 dsp-casisel",
    ),
];
/// Frame, and bit in that frame.
type Fuse = (usize, usize);
/// Designs that Siloom encodes like the vendor and Apicula `925206b` does not,
/// with the fuses that only Siloom sets, as frame and bit. The board fixes the
/// pads, so these do not move with placement.
const FIXED_LATER: [(&str, &[Fuse], &str); 6] = [
    ("hil-io-ddr", &[(8123, 471)], TRISTATE),
    ("hil-io-ser4", &[(12, 325)], TRISTATE),
    ("hil-gw5a-a", &[(8123, 471)], TRISTATE),
    (
        "oddr-tlvds",
        &[(12, 362), (15, 361), (81, 240), (88, 240)],
        "output enable and LVDS supply, fixed in Apicula 4cfa186 and 81d10fd",
    ),
    ("ovideo", &[(81, 240), (88, 240)], SUPPLY),
    ("oser10-clkdiv-tlvds", &[(81, 240), (88, 240)], SUPPLY),
];
const TRISTATE: &str = "output enable from I/O logic, fixed in Apicula 4cfa186";
const SUPPLY: &str = "supply of LVDS banks, fixed in Apicula 81d10fd";

#[derive(clap::Args)]
pub(super) struct Options {
    /// Apicula checkout at `925206b`, for its examples, database and packer.
    #[arg(long)]
    apicula: PathBuf,
    /// Work directory.
    #[arg(long, default_value = "target/gw5a-fixtures")]
    out: PathBuf,
    #[arg(long, default_value = "target/release/siloom")]
    siloom: PathBuf,
    #[arg(long, default_value_t = 4)]
    jobs: usize,
    /// Use netlists from an earlier run, for sources that did not change.
    #[arg(long)]
    reuse_synthesis: bool,
    /// Only these designs, such as `oser4` or `hil-bsram-dp`.
    designs: Vec<String>,
}

enum Outcome {
    Match,
    FixedLater(&'static str),
    Differs,
}

pub(super) fn run(options: Options) -> Result<()> {
    let designs = if options.designs.is_empty() {
        let examples = EXAMPLES.split_whitespace().map(str::to_owned);
        let tests = HARDWARE_TESTS
            .split_whitespace()
            .chain(BATCHES.iter().map(|(name, _)| *name));
        examples
            .chain(tests.map(|name| format!("hil-{name}")))
            .collect()
    } else {
        options.designs.clone()
    };
    fs::create_dir_all(&options.out)?;
    let bench = Bench {
        apicula: options.apicula.canonicalize()?,
        out: options.out.canonicalize()?,
        siloom: options.siloom.canonicalize()?,
        reuse_synthesis: options.reuse_synthesis,
    };
    let next = AtomicUsize::new(0);
    let [identical, fixed, failed] = [const { AtomicUsize::new(0) }; 3];
    std::thread::scope(|scope| {
        for _ in 0..options.jobs.max(1) {
            scope.spawn(|| {
                while let Some(design) = designs.get(next.fetch_add(1, Ordering::Relaxed)) {
                    let (count, label, detail) = match bench.check(design) {
                        Ok(Outcome::Match) => (&identical, "identical", String::new()),
                        Ok(Outcome::FixedLater(why)) => (&fixed, "fixed", why.to_owned()),
                        Ok(Outcome::Differs) => (&failed, "DIFFERS", String::new()),
                        Err(error) => (&failed, "FAILED", error.to_string()),
                    };
                    count.fetch_add(1, Ordering::Relaxed);
                    println!("{label:9} {design:24} {detail}");
                }
            });
        }
    });
    let failed = failed.into_inner();
    println!(
        "{} identical, {} differ only by a later Apicula fix, {failed} failed",
        identical.into_inner(),
        fixed.into_inner()
    );
    if failed != 0 {
        return Err(format!("{failed} designs failed").into());
    }
    Ok(())
}

struct Bench {
    apicula: PathBuf,
    out: PathBuf,
    siloom: PathBuf,
    reuse_synthesis: bool,
}

impl Bench {
    fn check(&self, design: &str) -> Result<Outcome> {
        let work = self.out.join(design);
        fs::create_dir_all(&work)?;
        if !(self.reuse_synthesis && work.join("synth.json").exists()) {
            self.synthesize(design, &work)?;
        }
        let netlist: Value = serde_json::from_slice(&fs::read(work.join("synth.json"))?)?;
        let (top, module) = netlist["modules"]
            .as_object()
            .and_then(|modules| {
                modules.iter().find(|(_, m)| {
                    m["attributes"]["top"]
                        .as_str()
                        .is_some_and(|t| t.ends_with('1'))
                })
            })
            .ok_or("no top module")?;
        let pins = fs::read_to_string(self.apicula.join("examples/gw5a/primer25k.cst"))?;
        fs::write(work.join("pins.cst"), constraints(&pins, module))?;
        run_tool(
            &work,
            "siloom",
            Command::new(&self.siloom)
                .args(["gowin", "--part", "GW5A-LV25MG121NC1/I0", "--db"])
                .arg(self.apicula.join("apycula/GW5A-25A.msgpack.xz"))
                .args(["--json", "synth.json", "--top", top, "--cst", "pins.cst"])
                .args(["--sspi-as-gpio", "--effort", "fast", "--threads", "2"])
                .args(["--pnr-json", "routed.json", "--fs", "native.fs"]),
        )?;
        run_tool(
            &work,
            "gowin_pack",
            Command::new("gowin_pack")
                .env("PYTHONPATH", &self.apicula)
                .args(["--sspi_as_gpio", "-d", "GW5A-25A", "-o", "reference.fs"])
                .arg("routed.json"),
        )?;
        let native = fs::read_to_string(work.join("native.fs"))?;
        let reference = fs::read_to_string(work.join("reference.fs"))?;
        if native == reference {
            return Ok(Outcome::Match);
        }
        let added = added_fuses(&native, &reference);
        Ok(FIXED_LATER
            .iter()
            .find(|(name, expected, _)| *name == design && added.as_deref() == Some(*expected))
            .map_or(Outcome::Differs, |(_, _, why)| Outcome::FixedLater(why)))
    }

    fn synthesize(&self, design: &str, work: &Path) -> Result<()> {
        let examples = self.apicula.join("examples");
        let mut flags = "-family gw5a -nolutram -setundef".to_owned();
        let (dir, sources) = if let Some(test) = design.strip_prefix("hil-") {
            let tests = BATCHES
                .iter()
                .find(|(name, _)| *name == test)
                .map_or(test, |(_, tests)| tests);
            let mut wrapper = String::new();
            for test in tests.split_whitespace() {
                writeln!(wrapper, "`define HIL_{}", test.replace('-', "_"))?;
            }
            wrapper.push_str("`include \"hil.v\"\n");
            fs::write(work.join("top.v"), wrapper)?;
            if test == "carry-crt" {
                flags.push_str(" -nodsp");
            }
            (examples, work.join("top.v").display().to_string())
        } else {
            let sources = match design {
                "attosoc" => "attosoc/attosoc.v attosoc/picorv32.v".to_owned(),
                _ => format!("{design}.v"),
            };
            (examples.join("gw5a"), sources)
        };
        // Write to another name first, so an interrupted run leaves no netlist.
        let script = format!(
            "read_verilog -I. {sources}; synth_gowin -json {} {flags}",
            work.join("partial.json").display()
        );
        let out = Command::new("yosys")
            .current_dir(dir)
            .args(["-q", "-D", "OSC_TYPE_OSCA", "-D", "CPU_FREQ=50"])
            .args(["-D", "BAUD_RATE=115200", "-D", "FAMILY_GW5A"])
            .args(["-D", "NUM_HCLK=4", "-D", "INV_BTN=1", "-D", "LEDS_NR=8"])
            .args(["-p", &script])
            .output()?;
        if !out.status.success() {
            return Err(format!("yosys: {}", String::from_utf8_lossy(&out.stderr).trim()).into());
        }
        fs::rename(work.join("partial.json"), work.join("synth.json"))?;
        Ok(())
    }
}

/// Logic fuses that only `native` sets, as frame and bit, or `None` if the
/// images differ in any other way. Checksums over those fuses do not count.
fn added_fuses(native: &str, reference: &str) -> Option<Vec<Fuse>> {
    // 469 fuses and 3 padding bits, then a CRC and idle bits.
    const PAYLOAD: usize = 472;
    const FRAME: usize = PAYLOAD + 64;
    let checksum = |line: &str| line.starts_with("//") || line.starts_with("00001010");
    if native.lines().count() != reference.lines().count() {
        return None;
    }
    let mut added = Vec::new();
    let mut frame = 0;
    for (a, b) in native.lines().zip(reference.lines()) {
        if a.len() != b.len() {
            return None;
        }
        if a.len() == FRAME {
            for (bit, pair) in a.bytes().zip(b.bytes()).take(PAYLOAD).enumerate() {
                match pair {
                    (x, y) if x == y => {}
                    (b'1', b'0') => added.push((frame, bit)),
                    _ => return None,
                }
            }
            frame += 1;
        } else if a != b && !(checksum(a) && checksum(b)) {
            return None;
        }
    }
    Some(added)
}

/// The lines of a board's constraint file that apply to one design. The file
/// names the same pin for several designs, which Siloom rejects.
fn constraints(board: &str, module: &Value) -> String {
    let mut ports = BTreeSet::new();
    for (name, port) in module["ports"].as_object().into_iter().flatten() {
        let bits = port["bits"].as_array().map_or(0, Vec::len);
        if bits == 1 {
            ports.insert(name.clone());
        }
        ports.extend((0..bits).map(|i| format!("{name}[{i}]")));
    }
    let has_adc = module["cells"]
        .as_object()
        .into_iter()
        .flatten()
        .any(|(_, cell)| cell["type"] == "ADC");
    let mut seen = BTreeSet::new();
    let mut lines = String::new();
    for line in board.lines() {
        let mut fields = line.split_whitespace();
        let keep = match (fields.next(), fields.next()) {
            (Some("USE_ADC_SRC"), _) => has_adc,
            (Some(key @ ("IO_LOC" | "IO_PORT")), Some(port)) => {
                ports.contains(port.trim_matches('"')) && seen.insert((key, port))
            }
            _ => false,
        };
        if keep {
            lines.push_str(line);
            lines.push('\n');
        }
    }
    lines
}
