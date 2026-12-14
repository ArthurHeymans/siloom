//! Compare individual stages only after confirming the same launch and capture sites.
use super::{Nano, Reports, Result, after, ps};
use regex::Regex;
use std::{fmt::Write, fs, path::Path};

const SITES: [(usize, usize); 4] = [(16, 11), (17, 14), (18, 18), (20, 26)];
type Paths = [Option<[i64; 5]>; 4];

fn fixture(work: &Path, shared: bool) -> Result<()> {
    let mut rtl = String::from(
        "module top(input clk, input [3:0] d, output q);\nwire [3:0] a,b,c;\nLUT4 #(.INIT(16'h6996)) combine (.I0(c[0]),.I1(c[1]),.I2(c[2]),.I3(c[3]),.F(q));\n",
    );
    let mut pins = String::from("IO_LOC \"clk\" 52;\nIO_LOC \"q\" 10;\n");
    for (i, (row, col)) in SITES.into_iter().enumerate() {
        writeln!(pins, "IO_LOC \"d[{i}]\" {};", [3, 4, 18, 17][i])?;
        if !shared || i == 0 {
            writeln!(rtl, "DFF source{i} (.D(d[{i}]),.CLK(clk),.Q(a[{i}]));")?;
            writeln!(pins, "INS_LOC \"source{i}\" R{row}C10[0][A];")?;
        }
        // Distinct functions prevent the four shared gates from merging.
        let init = if shared {
            ["6996", "8000", "fffe", "b428"][i]
        } else {
            "6996"
        };
        let start = usize::from(shared);
        writeln!(
            rtl,
            "LUT4 #(.INIT(16'h{init})) gate{i} (.I0(a[{}]),.I1(d[{start}]),.I2(d[{}]),.I3(d[{}]),.F(b[{i}]));",
            if shared { 0 } else { i },
            start + 1,
            start + 2
        )?;
        writeln!(rtl, "DFF sink{i} (.D(b[{i}]),.CLK(clk),.Q(c[{i}]));")?;
        writeln!(pins, "INS_LOC \"gate{i}\" R{row}C{col}[0][A];")?;
    }
    rtl.push_str("endmodule\n");
    fs::create_dir(work)?;
    fs::write(work.join("top.v"), rtl)?;
    fs::write(work.join("pins.cst"), pins)?;
    Ok(())
}

fn vendor(reports: &Reports, shared: bool, setup: bool) -> Result<Paths> {
    let (kind, arc) = if setup {
        ("Setup", "tSu")
    } else {
        ("Hold", "tHld")
    };
    let section = after(
        &reports.vendor,
        &format!("{kind} Analysis Report Report Command:report_timing"),
    )?
    .split("Analysis Report Report Command:")
    .next()
    .unwrap();
    let stage = Regex::new(
        r"([\d.]+) t(?:C2Q|NET|INS) \w+ \d+ (R\d+C\d+\[\d+\]\[\w\]) ((?:source|gate|sink)\d+/\w+)",
    )?;
    let adjust = Regex::new(&format!(r"(-?[\d.]+) {arc} "))?;
    let mut paths = [None; 4];
    for path in section.split("Data Arrival Path:").skip(1) {
        let (data, rest) = path
            .split_once("Data Required Path:")
            .ok_or("missing required path")?;
        let chain: Vec<_> = stage
            .captures_iter(data)
            .filter(|c| !c[3].ends_with("/CLK"))
            .collect();
        let [q, wire, lut, d] = chain.as_slice() else {
            return Err(format!("unexpected vendor stages: {data}").into());
        };
        let i: usize = d[3]
            .strip_prefix("sink")
            .and_then(|s| s.strip_suffix("/D"))
            .ok_or("missing sink")?
            .parse()?;
        let &(row, col) = SITES.get(i).ok_or("unknown sink")?;
        let src = if shared { 0 } else { i };
        let capture = format!("R{row}C{col}[0][A]");
        if paths[i].is_some()
            || q[2] != format!("R{}C10[0][A]", SITES[src].0)
            || q[3] != format!("source{src}/Q")
            || [&wire[2], &lut[2], &d[2]] != [capture.as_str(); 3]
            || wire[3] != format!("gate{i}/I0")
            || lut[3] != format!("gate{i}/F")
            || !rest.contains("Clock Skew 0.000 ")
        {
            return Err(format!("unexpected Gowin path: {path}").into());
        }
        let delta = adjust
            .captures(rest.split("Path Statistics:").next().unwrap())
            .ok_or("missing timing adjustment")?;
        paths[i] = Some([
            ps(&q[1])?,
            ps(&wire[1])?,
            ps(&lut[1])?,
            ps(&d[1])?,
            -ps(&delta[1])?,
        ]);
    }
    Ok(paths)
}

fn siloom(reports: &Reports, shared: bool, check: &str) -> Result<Paths> {
    let section = after(&reports.log, &format!("worst {check} path(s):"))?
        .split("siloom ")
        .next()
        .unwrap();
    let stage = Regex::new(r"\(\+(\d+)ps cell, \+(\d+)ps wire\) (\w+)")?;
    let endpoint = Regex::new(r"endpoint=sink(\d+)/D")?;
    let required = Regex::new(r"required=(-?\d+)ps")?;
    let mut paths = [None; 4];
    for path in section.split("  #").skip(1) {
        let i: usize = endpoint.captures(path).ok_or("missing endpoint")?[1].parse()?;
        let &(row, col) = SITES.get(i).ok_or("unknown sink")?;
        let src = if shared { 0 } else { i };
        let xy = format!("X{}Y{}", col - 1, row - 1);
        let expected = [
            (
                format!("source{src}"),
                format!("X9Y{}/DFF0", SITES[src].0 - 1),
            ),
            (format!("gate{i}"), format!("{xy}/LUT0")),
            (format!("sink{i}"), format!("{xy}/DFF0")),
        ];
        let chain: Vec<_> = stage.captures_iter(path).collect();
        let [q, gate, d] = chain.as_slice() else {
            return Err("unexpected Siloom stages".into());
        };
        if paths[i].is_some()
            || chain.iter().zip(expected).any(|(s, (name, bel))| {
                s[3] != name || reports.module["cells"][name]["attributes"]["NEXTPNR_BEL"] != bel
            })
        {
            return Err(format!("unexpected Siloom path: {path}").into());
        }
        let edge = if check == "setup" { 37037 } else { 0 };
        let delta =
            edge - required.captures(path).ok_or("missing required time")?[1].parse::<i64>()?;
        paths[i] = Some([
            q[1].parse()?,
            gate[2].parse()?,
            gate[1].parse()?,
            d[2].parse()?,
            delta,
        ]);
    }
    Ok(paths)
}

pub(super) fn run(options: &Nano) -> Result<()> {
    options.start()?;
    println!("check,fanout,endpoint,tool,clk_q_ps,wire_ps,lut_ps,local_ps,adjust_ps,total_ps");
    for (shared, n) in [(false, 1), (true, 4)] {
        let work = options.out.join(format!("fanout{n}"));
        fixture(&work, shared)?;
        let reports = options.reports(&work, 4, false)?;
        for check in ["setup", "hold"] {
            for (tool, paths) in [
                ("gowin", vendor(&reports, shared, check == "setup")?),
                ("siloom", siloom(&reports, shared, check)?),
            ] {
                for (i, path) in paths.into_iter().enumerate() {
                    let [q, w, l, d, a] =
                        path.ok_or_else(|| format!("missing {tool} {check} sink{i}"))?;
                    println!(
                        "{check},{n},sink{i},{tool},{q},{w},{l},{d},{a},{}",
                        q + w + l + d + a
                    );
                }
            }
        }
    }
    Ok(())
}
