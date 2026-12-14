//! Independently check selected switch groups against Education 1.9.11.03.
use super::{Result, enable_bank, implement, longwire, run_tool, shift_register, site};
use rmpv::Value;
use std::{collections::BTreeSet, fs, path::Path, process::Command};

const PART: &str = "GW2A-LV18PG256C8/I7";

fn fixture(work: &Path, n: usize, col: usize, hardware: bool) -> Result<()> {
    let mut pins = format!(
        "IO_LOC \"clk\" H11;\nIO_PORT \"clk\" IO_TYPE=LVCMOS33 PULL_MODE=NONE;\nINS_LOC \"source\" R27C{col}[1][A];\n"
    );
    let template = if hardware {
        pins.push_str("IO_LOC \"uart_tx\" M11;\nIO_PORT \"uart_tx\" IO_TYPE=LVCMOS33 PULL_MODE=NONE DRIVE=8;\n");
        include_str!("../../../benchmarks/hw_selftest/primer_longwire.v.in").to_owned()
    } else {
        pins.push_str("IO_LOC \"q\" N16;\nIO_LOC \"d\" T13;\nIO_LOC \"enable\" T2;\n");
        shift_register(n)
    };
    enable_bank(work, n, &template, pins, true)?;
    implement(work, &format!("GW2A-18C {PART}"), hardware)
}

// Read raw uncompressed frames, not the emitter's reconstructed fuse map.
fn frames(text: &str) -> Result<Vec<&[u8]>> {
    let mut lines = text.lines().skip_while(|line| line.starts_with("//"));
    let command = lines
        .find(|line| line.starts_with("0011101110000000"))
        .ok_or("missing frame count")?;
    if u32::from_str_radix(command, 2)? != 0x3b800000 + 1342 {
        return Err("expected 1342 GW2A logic frames".into());
    }
    (0..1342)
        .map(|_| {
            let line = lines.next().ok_or("truncated FS")?;
            if line.len() != 3440 || !line.bytes().all(|b| matches!(b, b'0' | b'1')) {
                return Err("invalid GW2A frame".into());
            }
            Ok(&line.as_bytes()[..3376])
        })
        .collect()
}

fn check(db: &Value, work: &Path, n: usize, column: usize, native: &Path) -> Result<()> {
    let vendor = fs::read_to_string(work.join("impl/pnr/probe.fs"))?;
    let native = fs::read_to_string(native)?;
    let images = [("vendor", frames(&vendor)?), ("native", frames(&native)?)];
    let mut groups = BTreeSet::new();
    let tiles = db["tiles"].as_map().ok_or("missing tiles")?;
    let tile = |x: usize, y: usize| {
        tiles
            .iter()
            .find(|(id, _)| id == &db["grid"][y][x])
            .map(|(_, t)| t)
            .ok_or("missing tile")
    };
    let mut mux = |x: usize, y: usize, dest: &str, src: &str, enabled: bool| -> Result<()> {
        if !groups.insert((x, y, dest.to_owned())) {
            return Ok(());
        }
        let t = tile(x, y)?;
        let table = [&t["clock_pips"][dest], &t["pips"][dest]]
            .into_iter()
            .find(|m| !m[src].is_nil())
            .ok_or_else(|| format!("missing {dest}/{src}"))?;
        let mut left = 0;
        let mut top = 0;
        for i in 0..x {
            left += tile(i, y)?["width"].as_u64().ok_or("tile width")? as usize;
        }
        for j in 0..y {
            top += tile(0, j)?["height"].as_u64().ok_or("tile height")? as usize;
        }
        let expected = table[src].as_array().ok_or("missing switch bits")?;
        for (_, bits) in table.as_map().ok_or("missing mux")? {
            for b in bits.as_array().ok_or("invalid bits")? {
                let r = top + b[0].as_u64().ok_or("row")? as usize;
                let c = left + b[1].as_u64().ok_or("column")? as usize;
                for (name, rows) in &images {
                    let bit = rows
                        .get(r)
                        .and_then(|row| row.iter().rev().nth(c))
                        .ok_or("invalid fuse address")?;
                    if (*bit == b'1') != (enabled && expected.contains(b)) {
                        return Err(format!(
                            "{}: {name} X{x}Y{y}/{dest}/{src} mismatch at {r},{c}",
                            work.display()
                        )
                        .into());
                    }
                }
            }
        }
        Ok(())
    };
    let ch = usize::from(column == 28);
    let spine = format!("LWT{ch}");
    mux(
        27,
        27,
        &spine,
        if ch == 1 { "UNK157" } else { "UNK164" },
        true,
    )?;
    mux(27, 0, &format!("LWSPINEBL{ch}"), &spine, true)?;
    mux(27, 0, &format!("LWSPINETR{ch}"), &spine, false)?;
    mux(27, 17, &format!("UNK{}", 1049 + ch), &spine, true)?;
    mux(27, 17, &format!("LWSPINEB1R{ch}"), &spine, n <= 128)?;
    for i in 0..n {
        let (r, c) = site(i);
        let (x, y) = (c - 1, r - 1);
        let tap = if ch == 1 {
            ((x - 1) / 4) * 4 + 2
        } else {
            ((x + 2) / 4) * 4 - 1
        };
        let (edge, dst) = if y < 18 { (0, "LT02") } else { (18, "LT00") };
        mux(tap, edge, dst, "SS00", true)?;
        mux(tap, y, "LBO0", "LT01", true)?;
        mux(x, y, "CE0", &format!("LB{ch}1"), true)?;
    }
    println!(
        "{}: {} matching switch groups on LW{ch}",
        work.display(),
        groups.len()
    );
    Ok(())
}

pub fn run(mode: &str, db: &str, root: &Path) -> Result<()> {
    if !matches!(mode, "sweep" | "hardware" | "auto" | "check") {
        return Err("expected sweep, hardware, auto or check".into());
    }
    let mut raw = Vec::new();
    lzma_rs::xz_decompress(&mut fs::read(db)?.as_slice(), &mut raw)?;
    let data = rmpv::decode::read_value(&mut raw.as_slice())?;
    let hardware = mode == "hardware";
    for n in [64, 128, 256] {
        for column in [12, 28] {
            if hardware && (n, column) != (256, 28) {
                continue;
            }
            let work = root.join(if hardware {
                "uart".into()
            } else {
                format!("{n}-{column}")
            });
            match mode {
                "sweep" | "hardware" => {
                    fixture(&work, n, column, hardware)?;
                    let path = |file: &str| work.join(file).to_string_lossy().into_owned();
                    longwire::compare(
                        db,
                        &path("top.json"),
                        &path("pins.cst"),
                        Some(&path("pair")),
                    )?;
                }
                "auto" => {
                    let log = run_tool(
                        &work,
                        "auto",
                        Command::new(fs::canonicalize("target/release/siloom")?)
                            .args(["gowin", "--part", PART, "--db"])
                            .arg(fs::canonicalize(db)?)
                            .args([
                                "--json",
                                "top.json",
                                "--cst",
                                "pins.cst",
                                "--sdc",
                                "clk.sdc",
                                "--verify",
                                "--fs",
                                "automatic.fs",
                            ]),
                    )?;
                    let expected = match (n, column) {
                        (_, 28) => "LW1",
                        (256, _) => "LW0",
                        _ => "fabric",
                    };
                    if !log.contains(&format!("selected {expected} for {n} enable sinks")) {
                        return Err(format!("expected {expected}: {log}").into());
                    }
                    if expected == "fabric" {
                        println!("{}: retained fabric", work.display());
                    } else {
                        check(&data, &work, n, column, &work.join("automatic.fs"))?;
                    }
                }
                _ => check(
                    &data,
                    &work,
                    n,
                    column,
                    &work.join(format!("pair/LW{}.fs", usize::from(column == 28))),
                )?,
            }
        }
    }
    Ok(())
}
