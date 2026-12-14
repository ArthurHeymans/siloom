//! Correct the one known omission in gowin_pack 0.36. Derive REGn_SD from
//! Apycula's raw tables, not Siloom's emitter. Compare *every* byte afterward.
use crc::{CRC_16_ARC, Crc};
use rmpv::Value;
use std::collections::BTreeSet;

fn lookup<'a>(table: &'a Value, key: &Value) -> &'a Value {
    &table
        .as_map()
        .unwrap()
        .iter()
        .find(|(k, _)| k == key)
        .expect("missing Apycula key")
        .1
}

fn pair(a: u64, b: u64) -> Value {
    Value::Array(vec![a.into(), b.into()])
}

fn selects(raw: &[u8], json: &str) -> BTreeSet<(usize, usize)> {
    let mut bytes = Vec::new();
    lzma_rs::xz_decompress(&mut &raw[..], &mut bytes).unwrap();
    let db = rmpv::decode::read_value(&mut bytes.as_slice()).unwrap();
    let tile = |x: usize, y: usize| lookup(&db["tiles"], &db["grid"][y][x]);
    let doc: serde_json::Value = serde_json::from_str(json).unwrap();
    let modules = doc["modules"].as_object().unwrap();
    assert_eq!(modules.len(), 1);
    let mut result = BTreeSet::new();
    for net in modules.values().next().unwrap()["netnames"]
        .as_object()
        .unwrap()
        .values()
    {
        let routing = net["attributes"]["ROUTING"].as_str().unwrap();
        for pip in routing.split(';').skip(1).step_by(3) {
            let Some((site, ports)) = pip.split_once("/DI") else {
                continue;
            };
            let Some((lane, src)) = ports.split_once("/OF") else {
                continue;
            };
            if lane != src || !matches!(lane, "0" | "1" | "2" | "3" | "4" | "5") {
                continue;
            }
            let lane = lane.parse::<u64>().unwrap();
            let (x, y) = site.strip_prefix('X').unwrap().split_once('Y').unwrap();
            let (x, y) = (x.parse::<usize>().unwrap(), y.parse::<usize>().unwrap());
            // Apycula cls_attrids REG0_SD=11, REG1_SD=12; cls_attrvals["0"]=1.
            let feature = lookup(&db["logicinfo"]["SLICE"], &pair(11 + lane % 2, 1))
                .as_u64()
                .unwrap();
            let cls = format!("CLS{}", lane / 2);
            let table = &lookup(&db["shortval"], &db["grid"][y][x])[cls.as_str()];
            let top: u64 = (0..y).map(|j| tile(0, j)["height"].as_u64().unwrap()).sum();
            let left: u64 = (0..x).map(|i| tile(i, y)["width"].as_u64().unwrap()).sum();
            for bit in lookup(table, &pair(feature, 0)).as_array().unwrap() {
                result.insert((
                    (top + bit[0].as_u64().unwrap()) as usize,
                    (left + bit[1].as_u64().unwrap()) as usize,
                ));
            }
        }
    }
    result
}

pub fn corrected(raw: &[u8], json: &str, packed: &str) -> String {
    let mut lines: Vec<String> = packed.lines().map(String::from).collect();
    let start = lines
        .iter()
        .position(|l| l.starts_with("0011101110000000"))
        .unwrap()
        + 1;
    let count = usize::from_str_radix(&lines[start - 1][16..], 2).unwrap();
    let mut sum =
        u16::from_str_radix(lines[0].strip_prefix("//CheckSum: 0x").unwrap(), 16).unwrap();
    let crc = Crc::<u16>::new(&CRC_16_ARC);
    for (row, col) in selects(raw, json) {
        assert!(row < 712 && col < 2836);
        let frame = &mut lines[start + row];
        assert_eq!(frame.len(), 2840 + 64);
        let bit = 2839 - col;
        if frame.as_bytes()[bit] == b'1' {
            continue;
        }
        frame.replace_range(bit..bit + 1, "1");
        // CRC-16/ARC is linear: XOR the CRC of the changed payload bit
        // into the vendor CRC. Preserve the command prefix, padding and RAM.
        let mut delta = [0u8; 355];
        delta[bit / 8] = 128 >> (bit % 8);
        let old = u16::from_str_radix(&frame[2840..2856], 2).unwrap();
        let new = old ^ crc.checksum(&delta).swap_bytes();
        frame.replace_range(2840..2856, &format!("{new:016b}"));
        sum = sum.wrapping_add(1 << (15 - (row * 2836 + bit - 4) % 16));
    }
    lines[0] = format!("//CheckSum: 0x{sum:04X}");
    lines[1] = format!("//UserCode: 0x{sum:08X}");
    lines[start + count + 1].replace_range(48..64, &format!("{sum:016b}"));
    lines.push(String::new());
    lines.join("\n")
}
