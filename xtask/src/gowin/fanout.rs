//! Measure the same enable tree under three placement policies.
use super::{Nano, Reports, Result, after, enable_bank, ps, shift_register, site};
use regex::Regex;
use std::{fs, path::Path};

fn siloom(reports: &Reports, n: usize, placement: &str) -> Result<String> {
    let cells = &reports.module["cells"];
    let source = cells["source"]["attributes"]["NEXTPNR_BEL"]
        .as_str()
        .ok_or("missing source")?;
    if placement == "fixed" && source != "X17Y17/DFF2" {
        return Err(format!("unexpected driver: {source}").into());
    }
    let setup = reports.log.split("worst hold").next().unwrap();
    let sink = Regex::new(r"endpoint=sink(\d+)/CE ")?;
    let delay = Regex::new(r"\+(\d+)ps wire\) sink(\d+) \(DFFE\) .CE")?;
    let mut wires = vec![None; n];
    for path in setup.split("  #").skip(1) {
        let Some(endpoint) = sink.captures(path) else {
            continue;
        };
        let i: usize = endpoint[1].parse()?;
        let (r, c) = site(i);
        if placement != "free"
            && cells[format!("sink{i}")]["attributes"]["NEXTPNR_BEL"]
                != format!("X{}Y{}/DFF0", c - 1, r - 1)
        {
            return Err(format!("unexpected sink{i} site").into());
        }
        let arc = delay.captures(path).ok_or("missing CE delay")?;
        if !path.contains("source (DFF) .Q") || arc[2].parse::<usize>()? != i || i >= n {
            return Err(format!("unexpected enable path: {path}").into());
        }
        wires[i] = Some(arc[1].parse::<usize>()?);
    }
    let max = wires
        .into_iter()
        .collect::<Option<Vec<_>>>()
        .ok_or("missing CE paths")?
        .into_iter()
        .max()
        .ok_or("empty bank")?;
    let pips = reports.module["netnames"]["ce"]["attributes"]["ROUTING"]
        .as_str()
        .ok_or("missing CE routing")?
        .split(';')
        .skip(1)
        .step_by(3)
        .filter(|p| !p.is_empty())
        .count();
    let mhz = Regex::new(r"reg_fmax=(\d+)MHz")?
        .captures(setup)
        .ok_or("missing Fmax")?;
    Ok(format!("{source},{pips},{max},{}", &mhz[1]))
}

fn vendor(work: &Path, reports: &Reports, n: usize, placement: &str) -> Result<String> {
    let rpt = fs::read_to_string(work.join("impl/pnr/probe.rpt.txt"))?;
    let lw = if Regex::new(r"(?m)^\s*ce\s+\|\s*LW\s*\|")?.is_match(&rpt) {
        "True"
    } else {
        "False"
    };
    let mhz = Regex::new(r"1 clk [\d.]+\(MHz\) ([\d.]+)\(MHz\)")?
        .captures(&reports.vendor)
        .ok_or("missing vendor Fmax")?[1]
        .parse::<f64>()?;
    let setup = after(
        &reports.vendor,
        "Setup Analysis Report Report Command:report_timing",
    )?
    .split("Hold Analysis Report")
    .next()
    .unwrap();
    let driver = Regex::new(r"tC2Q \w+ (\d+) (\S+) source/Q")?;
    let sink = Regex::new(r"([\d.]+) tNET \w+ 1 (\S+) sink(\d+)/CE")?;
    let mut wires = Vec::new();
    for path in setup.split("Data Arrival Path:").skip(1) {
        let data = path.split("Data Required Path:").next().unwrap();
        if !data.contains("/CE ") {
            continue;
        }
        let src = driver.captures(data).ok_or("missing vendor driver")?;
        let dst = sink.captures(data).ok_or("missing vendor sink")?;
        let (r, c) = site(dst[3].parse()?);
        if src[1].parse::<usize>()? != n
            || (placement == "fixed" && &src[2] != "R18C18[1][A]")
            || (placement != "free" && dst[2] != format!("R{r}C{c}[0][A]"))
        {
            return Err(format!("unexpected vendor enable path: {data}").into());
        }
        wires.push(ps(&dst[1])?);
    }
    // Gowin may report only data paths in its top 25. Leave delay blank.
    let max = wires
        .iter()
        .max()
        .map(ToString::to_string)
        .unwrap_or_default();
    Ok(format!("{lw},{},{max},{mhz}", wires.len()))
}

pub(super) fn run(options: &Nano, fanouts: &[usize]) -> Result<()> {
    if fanouts
        .iter()
        .any(|n| !matches!(n, 32 | 64 | 128 | 256 | 512 | 1024))
    {
        return Err("expected a power of two from 32 to 1024".into());
    }
    options.start()?;
    println!(
        "fanout,placement,siloom_source,siloom_ce_pips,siloom_max_ce_ps,siloom_mhz,gowin_lw,gowin_ce_paths,gowin_max_reported_ce_ps,gowin_mhz"
    );
    for &n in fanouts {
        for placement in ["fixed", "move-source", "free"] {
            if n > 256 && placement != "free" {
                continue;
            }
            let work = options.out.join(format!("{placement}-{n}"));
            let mut pins = String::from(
                "IO_LOC \"clk\" 52;\nIO_LOC \"q\" 10;\nIO_LOC \"d\" 3;\nIO_LOC \"enable\" 4;\n",
            );
            if placement == "fixed" {
                pins.push_str("INS_LOC \"source\" R18C18[1][A];\n");
            }
            enable_bank(&work, n, &shift_register(n), pins, placement != "free")?;
            let reports = options.reports(&work, 2 * n + 8, true)?;
            println!(
                "{n},{placement},{},{}",
                siloom(&reports, n, placement)?,
                vendor(&work, &reports, n, placement)?
            );
        }
    }
    Ok(())
}
