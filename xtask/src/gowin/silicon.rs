//! Find the clock frequency at which fixed paths fail on the Tang Primer 20K
//! and compare it with the period Siloom predicts for the same routes.
use super::{Result, after, run_tool};
use regex::Regex;
use sha2::{Digest, Sha256};
use std::fmt::Write as _;
use std::io::Read;
use std::num::NonZeroUsize;
use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};
use std::{fs, process::Command};

const PART: &str = "GW2A-LV18PG256C8/I7";
/// Constraint on the swept clock. It stays the same for every PLL setting so
/// that all images share one placement and one set of routes.
const FCLK_PS: i64 = 10_000;
/// The fixture counts steps for `2**WINDOW` cycles of the 27 MHz oscillator.
const WINDOW: u32 = 18;
const SLOTS: [&str; 8] = [
    "[0][A]", "[0][B]", "[1][A]", "[1][B]", "[2][A]", "[2][B]", "[3][A]", "[3][B]",
];

#[derive(clap::Subcommand)]
pub(super) enum Step {
    /// Build one image per PLL frequency and predict every path.
    Build {
        db: PathBuf,
        work: PathBuf,
        #[arg(long, default_value = "target/release/siloom")]
        siloom: PathBuf,
        /// Lowest and highest clock in MHz.
        #[arg(long, num_args = 2, default_values_t = [60., 450.])]
        range: Vec<f64>,
        /// Smallest ratio between neighbouring frequencies.
        #[arg(long, default_value_t = 1.03)]
        step: f64,
    },
    /// Decode the frames of the loaded image into one CSV row.
    Capture {
        work: PathBuf,
        #[arg(long)]
        port: String,
        #[arg(long, default_value = "50")]
        frames: NonZeroUsize,
    },
    /// Compare captured rows with the predictions.
    Report {
        work: PathBuf,
        captures: PathBuf,
        /// Require complete monotone sweeps and a clean sample at least as fast as each prediction.
        #[arg(long)]
        check: bool,
    },
}

pub(super) fn run(step: Step) -> Result<()> {
    match step {
        Step::Build {
            db,
            work,
            siloom,
            range,
            step,
        } => build(&db, &work, &siloom, (range[0], range[1]), step),
        Step::Capture { work, port, frames } => capture(&work, &port, frames.get()),
        Step::Report {
            work,
            captures,
            check,
        } => report(&work, &captures, check),
    }
}

/// Direction and distance in tiles between the two tiles of a chain.
#[derive(Clone, Copy)]
enum Hop {
    Columns(usize),
    Rows(usize),
}

impl Hop {
    fn name(self) -> String {
        match self {
            Self::Columns(d) => format!("h{d}"),
            Self::Rows(d) => format!("v{d}"),
        }
    }
    fn from(self, (row, col): (usize, usize)) -> (usize, usize) {
        match self {
            Self::Columns(d) => (row, col + d),
            Self::Rows(d) => (row + d, col),
        }
    }
}

/// A launch register, `stages` LUT buffers alternating between the home tile
/// and one hop away, and a capture register. The tile left of home compares.
struct Chain {
    hop: Hop,
    stages: usize,
    home: (usize, usize),
}

/// Rows 11 to 18 and 20 to 27 are logic. Each chain gets its own tiles.
fn chains() -> Vec<Chain> {
    let mut all = Vec::new();
    for (i, d) in [1, 2, 4, 8].into_iter().enumerate() {
        for (j, stages) in [6, 12].into_iter().enumerate() {
            all.push(Chain {
                hop: Hop::Columns(d),
                stages,
                home: (11 + 2 * i + j, 12),
            });
        }
    }
    for (i, d) in [1, 2, 4].into_iter().enumerate() {
        for (j, stages) in [6, 12].into_iter().enumerate() {
            all.push(Chain {
                hop: Hop::Rows(d),
                stages,
                home: (20, 12 + 2 * (2 * i + j)),
            });
        }
    }
    all
}

impl Chain {
    fn name(&self) -> String {
        format!("{}_{}", self.hop.name(), self.stages)
    }

    fn emit(&self, index: usize, rtl: &mut String, pins: &mut String) -> Result<()> {
        let (name, n) = (self.name(), self.stages);
        if n == 0 || n % 2 != 0 || n > 12 {
            return Err(format!("{name}: expected an even number of stages up to 12").into());
        }
        let away = self.hop.from(self.home);
        let check = (self.home.0, self.home.1 - 1);
        let site = |(row, col): (usize, usize), slot: usize| format!("R{row}C{col}{}", SLOTS[slot]);
        let mut place = |cell: &str, at: String| writeln!(pins, "INS_LOC \"{name}_{cell}\" {at};");
        writeln!(
            rtl,
            "wire [{n}:0] {name}_x;\nwire {name}_q, {name}_r, {name}_n;"
        )?;
        writeln!(
            rtl,
            "DFF {name}_launch (.CLK(fclk), .D(prbs[0]), .Q({name}_x[0]));"
        )?;
        place("launch", site(self.home, 0))?;
        // Home slot 0 holds the launch register. Home slot 1 has a register too,
        // so the last LUT and the capture register share it.
        let (mut home_slot, mut away_slot) = (2, 0);
        for i in 0..n {
            let at = if i + 1 == n {
                site(self.home, 1)
            } else if i % 2 == 1 {
                home_slot += 1;
                site(self.home, home_slot - 1)
            } else {
                away_slot += 1;
                site(away, away_slot - 1)
            };
            writeln!(
                rtl,
                "LUT1 #(.INIT(2'b10)) {name}_l{i} (.I0({name}_x[{i}]), .F({name}_x[{}]));",
                i + 1
            )?;
            place(&format!("l{i}"), at)?;
        }
        writeln!(
            rtl,
            "DFF {name}_cap (.CLK(fclk), .D({name}_x[{n}]), .Q({name}_q));"
        )?;
        place("cap", site(self.home, 1))?;
        // The reference samples what the chain launched, so a late `prbs` only
        // changes which bits are tested. `cmp` is flag | (q ^ r). The enable and
        // the reset change twice per measurement and may arrive late.
        writeln!(
            rtl,
            "DFF {name}_ref (.CLK(fclk), .D({name}_x[0]), .Q({name}_r));\n\
             LUT3 #(.INIT(8'hf6)) {name}_cmp (.I0({name}_q), .I1({name}_r), .I2(failed[{index}]), .F({name}_n));\n\
             DFFRE {name}_flag (.CLK(fclk), .D({name}_n), .CE(run_s[1]), .RESET(clear_s[1]), .Q(failed[{index}]));"
        )?;
        // The two registers of a slice share one reset, and only the flag has one.
        place("ref", site(check, 0))?;
        place("cmp", site(check, 2))?;
        place("flag", site(check, 2))?;
        Ok(())
    }
}

/// Static rPLL dividers: `27 MHz * fbdiv / idiv`, with the VCO at `odiv` times that.
#[derive(Clone, Copy)]
struct Pll {
    idiv: u32,
    fbdiv: u32,
    odiv: u32,
}

impl Pll {
    fn mhz(self) -> f64 {
        27. * f64::from(self.fbdiv) / f64::from(self.idiv)
    }
    fn image(self) -> String {
        format!("{:07.3}", self.mhz())
    }
}

/// Frequencies at least `step` apart, each with the VCO nearest 800 MHz.
fn plan((from, to): (f64, f64), step: f64) -> Result<Vec<Pll>> {
    if step.partial_cmp(&1.) != Some(std::cmp::Ordering::Greater) {
        return Err("--step must exceed 1".into());
    }
    let mut all = Vec::new();
    // The phase detector needs at least 3 MHz, so the input divider stops at 9.
    // The native writer has no fuse entry for a feedback divider of 64.
    for idiv in 1..=9 {
        for fbdiv in 1..=63 {
            let pll = |odiv| Pll { idiv, fbdiv, odiv };
            let vco = |odiv: u32| pll(odiv).mhz() * f64::from(odiv);
            let odiv = [2, 4, 8, 16, 32, 48, 64, 80, 96, 112, 128]
                .into_iter()
                .filter(|&o| (500. ..=1250.).contains(&vco(o)))
                .min_by(|&a, &b| (vco(a) - 800.).abs().total_cmp(&(vco(b) - 800.).abs()));
            if let Some(odiv) = odiv
                && (from..=to).contains(&pll(odiv).mhz())
            {
                all.push(pll(odiv));
            }
        }
    }
    // Among equal frequencies the smallest input divider sorts first.
    all.sort_by(|a, b| a.mhz().total_cmp(&b.mhz()).then(a.idiv.cmp(&b.idiv)));
    let mut chosen: Vec<Pll> = Vec::new();
    for pll in all {
        if chosen
            .last()
            .is_none_or(|last| pll.mhz() >= last.mhz() * step)
        {
            chosen.push(pll);
        }
    }
    if chosen.is_empty() {
        return Err("no PLL setting in the requested range".into());
    }
    Ok(chosen)
}

/// The worst setup path into one endpoint on the swept clock.
struct SetupPath {
    endpoint: String,
    period_ps: i64,
    stages: Vec<Stage>,
}

struct Stage {
    cell: String,
    cell_ps: i64,
    wire_ps: i64,
}

fn setup_paths(log: &str) -> Result<Vec<SetupPath>> {
    let section = after(log, "worst setup path(s):")?
        .split("worst hold path(s):")
        .next()
        .unwrap();
    let head = Regex::new(r"slack=(-?\d+)ps [^(]*\(fclk -> fclk\) endpoint=(\S+)")?;
    let stage = Regex::new(r"\(\+(\d+)ps cell, \+(\d+)ps wire\) (\S+)")?;
    let mut paths = Vec::new();
    for block in section.split("\n  #").skip(1) {
        let Some(h) = head.captures(block) else {
            continue;
        };
        let stages = stage
            .captures_iter(block)
            .map(|s| {
                Ok(Stage {
                    cell: s[3].to_owned(),
                    cell_ps: s[1].parse()?,
                    wire_ps: s[2].parse()?,
                })
            })
            .collect::<Result<_>>()?;
        paths.push(SetupPath {
            endpoint: h[2].to_owned(),
            period_ps: FCLK_PS - h[1].parse::<i64>()?,
            stages,
        });
    }
    Ok(paths)
}

fn build(db: &Path, work: &Path, siloom: &Path, range: (f64, f64), step: f64) -> Result<()> {
    let (db, siloom) = (db.canonicalize()?, siloom.canonicalize()?);
    let plan = plan(range, step)?;
    let chains = chains();
    let (mut body, mut pins) = (String::new(), String::new());
    pins.push_str(
        "IO_LOC \"clk\" H11;\nIO_PORT \"clk\" IO_TYPE=LVCMOS33 PULL_MODE=NONE;\n\
         IO_LOC \"uart_tx\" M11;\nIO_PORT \"uart_tx\" IO_TYPE=LVCMOS33 PULL_MODE=NONE DRIVE=8;\n",
    );
    for (i, chain) in chains.iter().enumerate() {
        chain.emit(i, &mut body, &mut pins)?;
    }
    let template = include_str!("../../../benchmarks/hw_selftest/primer_timing.v.in")
        .replace("// PATHS\n", &body);
    let sdc = format!(
        "create_clock -name clk -period 37.037 [get_ports {{clk}}]\n\
         create_clock -name fclk -period {} [get_nets {{fclk}}]\n\
         set_clock_groups -asynchronous -group [get_clocks {{clk}}] -group [get_clocks {{fclk}}]\n",
        FCLK_PS as f64 / 1000.
    );
    fs::create_dir_all(work)?;
    let implement = |pll: Pll| -> std::result::Result<(String, serde_json::Value), String> {
        let dir = work.join(pll.image());
        let run = || -> Result<_> {
            fs::create_dir_all(&dir)?;
            let Pll { idiv, fbdiv, odiv } = pll;
            let parameters = format!(
                "localparam PATHS = {}, IDIV = {idiv}, FBDIV = {fbdiv}, ODIV = {odiv};\n\
                 localparam WINDOW = {WINDOW}, PERIOD = {};\n",
                chains.len(),
                WINDOW + 1
            );
            fs::write(
                dir.join("top.v"),
                template.replace("// PARAMETERS\n", &parameters),
            )?;
            fs::write(dir.join("pins.cst"), &pins)?;
            fs::write(dir.join("clk.sdc"), &sdc)?;
            run_tool(
                &dir,
                "yosys",
                Command::new("yosys").args(["-p", "synth_gowin -top top -json top.json", "top.v"]),
            )?;
            // The verifier has no rPLL model, so `--verify` cannot be used here.
            let log = run_tool(
                &dir,
                "siloom",
                Command::new(&siloom)
                    .args(["gowin", "--part", PART, "--threads", "2", "--db"])
                    .arg(&db)
                    .args([
                        "--json", "top.json", "--cst", "pins.cst", "--sdc", "clk.sdc",
                    ])
                    .args(["--fs", "top.fs", "--pnr-json", "routed.json"])
                    .args(["--report-timing", "100000"]),
            )?;
            let mut routed: serde_json::Value =
                serde_json::from_slice(&fs::read(dir.join("routed.json"))?)?;
            routed["modules"]["top"]["cells"]["pll"]["parameters"].take();
            Ok((log, routed))
        };
        run().map_err(|e| format!("{}: {e}", dir.display()))
    };
    let mut built = Vec::new();
    for group in plan.chunks(8) {
        let results: Vec<_> = std::thread::scope(|s| {
            let jobs: Vec<_> = group
                .iter()
                .map(|&pll| s.spawn(move || implement(pll)))
                .collect();
            jobs.into_iter().map(|job| job.join().unwrap()).collect()
        });
        for result in results {
            built.push(result?);
        }
    }
    let (log, routed) = &built[0];
    if let Some(i) = built.iter().position(|(_, other)| other != routed) {
        return Err(format!(
            "{} and {} differ outside the PLL dividers",
            plan[0].image(),
            plan[i].image()
        )
        .into());
    }

    let paths = setup_paths(log)?;
    let mut table =
        String::from("hop,stages,period_ps,clock_to_q_ps,lut_ps,wire_ps,setup_and_skew_ps\n");
    for chain in &chains {
        let (name, n) = (chain.name(), chain.stages);
        let path = paths
            .iter()
            .find(|p| p.endpoint == format!("{name}_cap/D"))
            .ok_or_else(|| format!("no timing path into {name}_cap"))?;
        let expected = std::iter::once(format!("{name}_launch"))
            .chain((0..n).map(|i| format!("{name}_l{i}")))
            .chain([format!("{name}_cap")]);
        if !path
            .stages
            .iter()
            .map(|s| &s.cell)
            .eq(expected.collect::<Vec<_>>().iter())
        {
            return Err(format!("{name}: the worst path does not follow the chain").into());
        }
        let clock_to_q = path.stages[0].cell_ps;
        let luts: i64 = path.stages[1..].iter().map(|s| s.cell_ps).sum();
        let wires: i64 = path.stages.iter().map(|s| s.wire_ps).sum();
        writeln!(
            table,
            "{},{n},{},{clock_to_q},{luts},{wires},{}",
            chain.hop.name(),
            path.period_ps,
            path.period_ps - clock_to_q - luts - wires
        )?;
    }
    // A flag is only as good as the launch, reference and compare paths of its chain.
    let compare = paths
        .iter()
        .filter(|p| {
            ["_launch/D", "_ref/D", "_flag/D"]
                .iter()
                .any(|pin| p.endpoint.ends_with(pin))
        })
        .map(|p| p.period_ps)
        .max()
        .ok_or("no compare path on fclk")?;
    let fastest = plan[plan.len() - 1];
    if compare as f64 >= 1e6 / fastest.mhz() {
        return Err(format!(
            "the launch and compare logic needs {compare} ps, too slow for {} MHz",
            fastest.image()
        )
        .into());
    }
    fs::write(work.join("paths.csv"), &table)?;
    let mut images = String::from("mhz,idiv,fbdiv,odiv,image\n");
    for pll in &plan {
        let Pll { idiv, fbdiv, odiv } = *pll;
        writeln!(
            images,
            "{:.4},{idiv},{fbdiv},{odiv},{}/top.fs",
            pll.mhz(),
            pll.image()
        )?;
    }
    fs::write(work.join("images.csv"), images)?;
    print!("{table}");
    println!(
        "{} images from {:.1} to {:.1} MHz share one routed design; the launch and compare logic needs {compare} ps",
        plan.len(),
        plan[0].mhz(),
        fastest.mhz()
    );
    Ok(())
}

/// One row of `paths.csv`.
struct Prediction {
    hop: String,
    stages: usize,
    period_ps: f64,
}

impl Prediction {
    fn name(&self) -> String {
        format!("{}_{}", self.hop, self.stages)
    }
}

/// The predictions of a build and a digest that names it in capture rows.
fn predictions(work: &Path) -> Result<(String, Vec<Prediction>)> {
    let table = fs::read_to_string(work.join("paths.csv"))?;
    let build: String = Sha256::digest(&table)[..4]
        .iter()
        .map(|b| format!("{b:02x}"))
        .collect();
    let paths = table
        .lines()
        .skip(1)
        .map(|line| {
            let f: Vec<_> = line.split(',').collect();
            if f.len() != 7 {
                return Err(format!("malformed prediction: {line}").into());
            }
            let period_ps: f64 = f[2].parse()?;
            if !period_ps.is_finite() || period_ps <= 0. {
                return Err(format!("invalid period: {line}").into());
            }
            Ok(Prediction {
                hop: f[0].to_owned(),
                stages: f[1].parse()?,
                period_ps,
            })
        })
        .collect::<Result<_>>()?;
    Ok((build, paths))
}

/// Steps the fixture's `x^31 + x^28 + 1` register took to reach `state` from 1.
fn steps(state: u32) -> Option<u32> {
    let mut s = 1u32;
    (0..1 << 25).find(|_| {
        let hit = s == state;
        s = ((s << 1) | ((s >> 30 ^ s >> 27) & 1)) & 0x7fff_ffff;
        hit
    })
}

fn capture(work: &Path, port: &str, frames: usize) -> Result<()> {
    let (build, paths) = predictions(work)?;
    let len = 7 + paths.len().div_ceil(8);
    let mut uart = crate::hw_selftest::open_serial(port, 115_200)?;
    let mut buf = [0u8; 4096];
    // Discard whatever an earlier image left in the receive queue.
    let start = Instant::now();
    while start.elapsed() < Duration::from_millis(500) && uart.read(&mut buf)? > 0 {}
    let mut stream = Vec::new();
    let (mut mhz, mut unlocked) = (Vec::new(), 0);
    let mut failed = vec![0usize; paths.len()];
    let deadline = Instant::now() + Duration::from_secs(5 + frames as u64 / 10);
    while mhz.len() < frames {
        if Instant::now() > deadline {
            return Err(format!("{port}: {} of {frames} frames", mhz.len()).into());
        }
        let n = uart.read(&mut buf)?;
        stream.extend_from_slice(&buf[..n]);
        while stream.len() >= len && mhz.len() < frames {
            let frame = &stream[..len];
            let sum = frame[..len - 1].iter().fold(0, |a, b| a ^ b);
            if frame[..2] != [0xa5, 0x5a] || sum != frame[len - 1] {
                stream.remove(0);
                continue;
            }
            let word = u32::from_le_bytes(frame[2..6].try_into().unwrap());
            // The step register itself fails first when the clock is too fast.
            let count = steps(word & 0x7fff_ffff).ok_or("step register out of range")?;
            mhz.push(f64::from(count) * 27. / f64::from(1u32 << WINDOW));
            unlocked += usize::from(word >> 31 == 0);
            for (i, count) in failed.iter_mut().enumerate() {
                *count += usize::from(frame[6 + i / 8] >> (i % 8) & 1);
            }
            stream.drain(..len);
        }
    }
    mhz.sort_by(f64::total_cmp);
    let median = mhz[mhz.len() / 2];
    if mhz[mhz.len() - 1] - mhz[0] > median * 0.002 {
        return Err(format!(
            "clock moved from {:.3} to {:.3} MHz",
            mhz[0],
            mhz[mhz.len() - 1]
        )
        .into());
    }
    let counts: Vec<_> = failed.iter().map(usize::to_string).collect();
    println!(
        "{build},{median:.4},{frames},{unlocked},{}",
        counts.join(",")
    );
    Ok(())
}

/// A value known only to lie between two bounds.
#[derive(Clone, Copy)]
struct Interval {
    lo: f64,
    hi: f64,
}

impl Interval {
    fn mid(self) -> f64 {
        (self.lo + self.hi) / 2.
    }
    fn half(self) -> f64 {
        (self.hi - self.lo) / 2.
    }
    /// `value` divided by a positive interval.
    fn under(self, value: f64) -> Self {
        Self {
            lo: value / self.hi,
            hi: value / self.lo,
        }
    }
}

#[test]
fn primer_sweep_requires_evidence_at_every_frequency() -> Result<()> {
    let work = Path::new(env!("CARGO_MANIFEST_DIR")).join("../benchmarks/hw_selftest/primer_sweep");
    let captures = work.join("captures.csv");
    report(&work, &captures, true)?;
    let observed = fs::read_to_string(captures)?;
    let partial = tempfile::NamedTempFile::new()?;
    fs::write(partial.path(), observed.split_once('\n').unwrap().1)?;
    assert!(report(&work, partial.path(), true).is_err());
    Ok(())
}

/// One captured image: its measured clock and the failing frames of each path.
struct Row {
    mhz: f64,
    failed: Vec<usize>,
}

fn report(work: &Path, captures: &Path, check: bool) -> Result<()> {
    let (build, paths) = predictions(work)?;
    if check
        && !paths
            .iter()
            .map(Prediction::name)
            .eq(chains().iter().map(Chain::name))
    {
        return Err("predictions do not cover the expected Primer paths in capture order".into());
    }
    let nominal: Vec<f64> = fs::read_to_string(work.join("images.csv"))?
        .lines()
        .skip(1)
        .map(|line| Ok(line.split(',').next().unwrap().parse()?))
        .collect::<Result<_>>()?;
    let mut rows = Vec::new();
    for line in fs::read_to_string(captures)?.lines() {
        let f: Vec<_> = line.split(',').collect();
        if f.len() != 4 + paths.len() {
            return Err(format!("expected {} path columns: {line}", paths.len()).into());
        }
        // Routes and predictions belong to one build.
        if f[0] != build {
            return Err(format!("captured from build {}, not {build}: {line}", f[0]).into());
        }
        let mhz: f64 = f[1].parse()?;
        // The fixture measures its own clock, so a row names its image.
        if !nominal.iter().any(|n| (n - mhz).abs() < n * 0.003) {
            return Err(format!("{mhz} MHz matches no image").into());
        }
        if f[3] != "0" {
            return Err(format!("{mhz} MHz: PLL lost lock").into());
        }
        let frames: NonZeroUsize = f[2].parse()?;
        let failed = f[4..]
            .iter()
            .map(|c| Ok(c.parse()?))
            .collect::<Result<Vec<usize>>>()?;
        if failed.iter().any(|&count| count > frames.get()) {
            return Err(format!("{mhz} MHz: more failures than frames").into());
        }
        rows.push(Row { mhz, failed });
    }
    rows.sort_by(|a, b| a.mhz.total_cmp(&b.mhz));
    if check
        && (rows.len() != nominal.len()
            || !nominal.iter().all(|n| {
                rows.iter()
                    .filter(|r| (r.mhz - n).abs() < n * 0.003)
                    .count()
                    == 1
            }))
    {
        return Err("need exactly one capture for every planned PLL image".into());
    }
    if let Some(pair) = rows
        .windows(2)
        .find(|w| w[1].mhz - w[0].mhz < w[0].mhz * 0.003)
    {
        return Err(format!("{} MHz was captured twice", pair[0].mhz).into());
    }
    println!(
        "path,predicted_ps,pass_mhz,fail_mhz,measured_ps,measured_error_ps,predicted_over_measured,ratio_error"
    );
    let mut measured = Vec::new();
    for (i, path) in paths.iter().enumerate() {
        let (name, predicted) = (path.name(), path.period_ps);
        let fail = rows.iter().find(|row| row.failed[i] > 0);
        let pass = rows.iter().take_while(|row| row.failed[i] == 0).last();
        let (Some(pass), Some(fail)) = (pass, fail) else {
            if check {
                return Err(format!("{name}: need both a clean and a failing sample").into());
            }
            println!("{name},{predicted},,,,,,");
            measured.push(None);
            continue;
        };
        // A late capture of a pseudo-random bit is wrong in half the cycles, so
        // a path cannot work again at a higher frequency.
        for clean in rows.iter().filter(|r| r.mhz > fail.mhz && r.failed[i] == 0) {
            if check {
                return Err(format!("{name}: non-monotone sweep at {} MHz", clean.mhz).into());
            }
            eprintln!(
                "warning: {name} fails from {:.2} MHz but shows no failure at {:.2} MHz",
                fail.mhz, clean.mhz
            );
        }
        // The minimum period lies between the two captured rows.
        let period = Interval {
            lo: 1e6 / fail.mhz,
            hi: 1e6 / pass.mhz,
        };
        if check && predicted < period.hi {
            return Err(format!(
                "{name}: {predicted} ps prediction not covered by fastest clean sample {:.1} ps",
                period.hi
            )
            .into());
        }
        let ratio = period.under(predicted);
        println!(
            "{name},{predicted},{:.2},{:.2},{:.0},{:.0},{:.3},{:.3}",
            pass.mhz,
            fail.mhz,
            period.mid(),
            period.half(),
            ratio.mid(),
            ratio.half()
        );
        measured.push(Some(period));
    }
    // Two lengths of one hop share clock-to-Q and setup, so the difference is
    // mostly the added stages.
    println!(
        "hop,added_stages,predicted_ps_per_stage,measured_ps_per_stage,measured_error_ps,predicted_over_measured,ratio_error"
    );
    for (i, short) in paths.iter().enumerate() {
        for (j, long) in paths.iter().enumerate() {
            if long.hop != short.hop || long.stages <= short.stages {
                continue;
            }
            let (Some(a), Some(b)) = (measured[i], measured[j]) else {
                continue;
            };
            let added = (long.stages - short.stages) as f64;
            let model = (long.period_ps - short.period_ps) / added;
            let stage = Interval {
                lo: (b.lo - a.hi) / added,
                hi: (b.hi - a.lo) / added,
            };
            print!(
                "{},{added},{model:.0},{:.0},{:.0},",
                short.hop,
                stage.mid(),
                stage.half()
            );
            // Rows too far apart cannot tell the two lengths apart.
            if stage.lo > 0. {
                let ratio = stage.under(model);
                println!("{:.3},{:.3}", ratio.mid(), ratio.half());
            } else {
                println!(",");
            }
        }
    }
    Ok(())
}
