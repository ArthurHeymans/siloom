//! Pure-Rust Tang Nano 9K UART + 2048x8 BSRAM challenge-response self-test verifier.
//!
//! Matches `benchmarks/hw_selftest/tangnano9k_selftest.sv`:
//! - `PING`:  `['P', n0, n1, n2]`     -> `['p', !n0, !n1, 0x91]`
//! - `WR`:    `['W', ah, al, d]`      -> `['w', ah & 7, al, d]`
//! - `RD`:    `['R', ah, al, 0x00]`   -> `['r', ah & 7, al, mem[{ah[2:0], al}]]`
//! - `XOR`:   `['X', seed, b2, b3]`   -> `['x', seed, b2, rotl8_xor_all(seed)]`
//! - `other`: `[op, b1, b2, b3]`      -> `['?', op, b2, b3]`

use serde::Serialize;
use std::fs::{self, OpenOptions};
use std::io::{self, Read, Write};
use std::process::Command;

pub const BRAM_DEPTH: usize = 2048;
pub const PROTOCOL_VERSION: u8 = 0x91;

/// Compute the order-sensitive rotated XOR digest over all 2048 BSRAM bytes.
pub fn rotl8_xor_all(seed: u8, mem: &[u8; BRAM_DEPTH]) -> u8 {
    mem.iter().fold(seed, |acc, &b| acc.rotate_left(1) ^ b)
}

/// Deterministic test byte for address `addr` (`0..2048`).
pub const fn pattern_byte(addr: usize) -> u8 {
    ((addr.wrapping_mul(37) ^ (addr >> 3) ^ 0x5A) & 0xFF) as u8
}

pub trait Transport {
    fn exchange(&mut self, req: [u8; 4]) -> io::Result<[u8; 4]>;
}

/// Byte-exact in-memory model of `tangnano9k_selftest.sv` for `--dry-run` and CI tests.
pub struct MockTransport {
    mem: [u8; BRAM_DEPTH],
    fault_addr: Option<usize>,
}

impl Default for MockTransport {
    fn default() -> Self {
        Self::new(None)
    }
}

impl MockTransport {
    pub fn new(fault_addr: Option<usize>) -> Self {
        Self {
            mem: [0u8; BRAM_DEPTH],
            fault_addr,
        }
    }
}

impl Transport for MockTransport {
    fn exchange(&mut self, req: [u8; 4]) -> io::Result<[u8; 4]> {
        let [op, b1, b2, b3] = req;
        let reply = match op {
            b'P' => [b'p', !b1, !b2, PROTOCOL_VERSION],
            b'W' => {
                let addr = (((b1 & 0x07) as usize) << 8) | (b2 as usize);
                let mut val = b3;
                if self.fault_addr == Some(addr) {
                    val ^= 0x01;
                }
                self.mem[addr] = val;
                [b'w', b1 & 0x07, b2, b3]
            }
            b'R' => {
                let addr = (((b1 & 0x07) as usize) << 8) | (b2 as usize);
                [b'r', b1 & 0x07, b2, self.mem[addr]]
            }
            b'X' => {
                let digest = rotl8_xor_all(b1, &self.mem);
                [b'x', b1, b2, digest]
            }
            other => [b'?', other, b2, b3],
        };
        Ok(reply)
    }
}

/// Pure-std Linux serial transport configured via `stty` (zero `unsafe`).
pub struct SerialTransport {
    file: fs::File,
}

impl SerialTransport {
    pub fn open(port: &str, baud: u32) -> io::Result<Self> {
        let status = Command::new("stty")
            .args([
                "-F",
                port,
                &baud.to_string(),
                "cs8",
                "-cstopb",
                "-parenb",
                "raw",
                "-echo",
                "min",
                "0",
                "time",
                "20",
            ])
            .status()?;
        if !status.success() {
            return Err(io::Error::other(format!(
                "stty failed configuring serial port `{port}` at {baud} baud"
            )));
        }
        let file = OpenOptions::new().read(true).write(true).open(port)?;
        Ok(Self { file })
    }
}

impl Transport for SerialTransport {
    fn exchange(&mut self, req: [u8; 4]) -> io::Result<[u8; 4]> {
        self.file.write_all(&req)?;
        self.file.flush()?;
        let mut resp = [0u8; 4];
        let mut got = 0usize;
        while got < resp.len() {
            let n = self.file.read(&mut resp[got..])?;
            if n == 0 {
                return Err(io::Error::new(
                    io::ErrorKind::TimedOut,
                    format!(
                        "serial read timed out after {got}/{} bytes for opcode 0x{:02x}",
                        resp.len(),
                        req[0]
                    ),
                ));
            }
            got += n;
        }
        Ok(resp)
    }
}

#[derive(Debug, Clone, Serialize)]
pub struct SelftestReport {
    pub board: &'static str,
    pub part: &'static str,
    pub dry_run: bool,
    pub hardware_verified: bool,
    pub hardware_oracle: &'static str,
    pub ping_ok: bool,
    pub bram_writes: usize,
    pub bram_spot_reads: usize,
    pub xor_checks_ok: bool,
    pub unknown_op_ok: bool,
    pub passed: bool,
}

fn check_reply(step: &str, got: [u8; 4], expected: [u8; 4]) -> Result<(), String> {
    if got != expected {
        return Err(format!(
            "{step}: expected {:02x?}, got {:02x?}",
            expected, got
        ));
    }
    Ok(())
}

/// Execute the full deterministic UART + 2048x8 BSRAM challenge sequence.
pub fn run_challenge(
    transport: &mut dyn Transport,
    dry_run: bool,
) -> Result<SelftestReport, String> {
    // 1. PING with non-trivial nonces (defeats passive TX/RX loopback).
    let ping = transport
        .exchange([b'P', 0xA5, 0x3C, 0x00])
        .map_err(|e| format!("PING I/O error: {e}"))?;
    check_reply("PING", ping, [b'p', !0xA5, !0x3C, PROTOCOL_VERSION])?;

    // 2. Write all 2048 BSRAM bytes with an address-dependent pattern.
    let mut expected_mem = [0u8; BRAM_DEPTH];
    for (addr, slot) in expected_mem.iter_mut().enumerate() {
        let ah = ((addr >> 8) & 0x07) as u8;
        let al = (addr & 0xFF) as u8;
        let val = pattern_byte(addr);
        *slot = val;
        let wr = transport
            .exchange([b'W', ah, al, val])
            .map_err(|e| format!("WR@{addr} I/O error: {e}"))?;
        check_reply(&format!("WR@{addr}"), wr, [b'w', ah, al, val])?;
    }

    // 3. Spot-check reads across page boundaries.
    let spot_addrs = [0usize, 1, 255, 256, 511, 512, 1023, 1024, 1535, 2047];
    for &addr in &spot_addrs {
        let ah = ((addr >> 8) & 0x07) as u8;
        let al = (addr & 0xFF) as u8;
        let rd = transport
            .exchange([b'R', ah, al, 0x00])
            .map_err(|e| format!("RD@{addr} I/O error: {e}"))?;
        check_reply(
            &format!("RD@{addr}"),
            rd,
            [b'r', ah, al, expected_mem[addr]],
        )?;
    }

    // 4. Full-memory order-sensitive XOR digest with two distinct seeds.
    for seed in [0x5Au8, 0xA5u8] {
        let want = rotl8_xor_all(seed, &expected_mem);
        let xr = transport
            .exchange([b'X', seed, 0x11, 0x22])
            .map_err(|e| format!("XOR({seed:#04x}) I/O error: {e}"))?;
        check_reply(&format!("XOR({seed:#04x})"), xr, [b'x', seed, 0x11, want])?;
    }

    // 5. Unknown opcode must reply with '?'.
    let unk = transport
        .exchange([b'Z', 0x01, 0x02, 0x03])
        .map_err(|e| format!("UNKNOWN I/O error: {e}"))?;
    check_reply("UNKNOWN", unk, [b'?', b'Z', 0x02, 0x03])?;

    Ok(SelftestReport {
        board: "tangnano9k",
        part: "GW1NR-LV9QN88PC6/I5",
        dry_run,
        hardware_verified: !dry_run,
        hardware_oracle: if dry_run { "not_verified" } else { "verified" },
        ping_ok: true,
        bram_writes: BRAM_DEPTH,
        bram_spot_reads: spot_addrs.len(),
        xor_checks_ok: true,
        unknown_op_ok: true,
        passed: true,
    })
}

pub fn run_hw_selftest(
    args: impl Iterator<Item = String>,
) -> Result<(), Box<dyn std::error::Error>> {
    let mut dry_run = false;
    let mut port: Option<String> = None;
    let mut baud: u32 = 115_200;
    let mut report_out: Option<String> = None;

    let mut iter = args.peekable();
    while let Some(arg) = iter.next() {
        match arg.as_str() {
            "--dry-run" => dry_run = true,
            "--port" => {
                port = Some(iter.next().ok_or("missing value for --port")?);
            }
            "--baud" => {
                let raw = iter.next().ok_or("missing value for --baud")?;
                baud = raw.parse()?;
            }
            "--report" => {
                report_out = Some(iter.next().ok_or("missing value for --report")?);
            }
            other => {
                return Err(format!(
                    "unknown flag `{other}` (expected --dry-run | --port <dev> [--baud <n>] [--report <path>])"
                )
                .into());
            }
        }
    }

    if dry_run && port.is_some() {
        return Err("cannot combine --dry-run and --port".into());
    }
    if !dry_run && port.is_none() {
        return Err("pass --dry-run (mock protocol test) or --port /dev/ttyUSB*".into());
    }

    let report = if dry_run {
        let mut mock = MockTransport::default();
        run_challenge(&mut mock, true)?
    } else {
        let p = port.as_deref().ok_or("missing --port")?;
        let mut serial = SerialTransport::open(p, baud)?;
        run_challenge(&mut serial, false)?
    };

    let json = serde_json::to_string_pretty(&report)?;
    if let Some(path) = report_out {
        fs::write(&path, &json)?;
    }
    println!("{json}");
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn mock_dry_run_passes_full_challenge() {
        let mut mock = MockTransport::default();
        let report = run_challenge(&mut mock, true).expect("dry-run challenge should pass");
        assert!(report.passed);
        assert!(!report.hardware_verified);
        assert_eq!(report.hardware_oracle, "not_verified");
        assert_eq!(report.bram_writes, BRAM_DEPTH);
    }

    #[test]
    fn mock_fault_injection_is_caught_by_xor_or_readback() {
        // Inject a 1-bit flip at address 777 (not in spot_addrs, so caught by XOR!).
        let mut mock = MockTransport::new(Some(777));
        let err = run_challenge(&mut mock, true).unwrap_err();
        assert!(err.contains("XOR"), "expected XOR mismatch, got: {err}");
    }

    #[test]
    fn rotl8_xor_is_order_sensitive() {
        let mut a = [0u8; BRAM_DEPTH];
        let mut b = [0u8; BRAM_DEPTH];
        a[10] = 0x12;
        a[11] = 0x34;
        b[10] = 0x34;
        b[11] = 0x12;
        assert_ne!(rotl8_xor_all(0x5A, &a), rotl8_xor_all(0x5A, &b));
    }
}
