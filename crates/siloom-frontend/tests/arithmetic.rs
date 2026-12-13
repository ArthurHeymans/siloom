//! Check lowered cells against integer arithmetic, independently of the mapper.
use siloom_frontend::{FrontendOptions, elaborate_sv_source};
use siloom_ir::{ConstBit, Netlist, PortDir, Signal};

fn check(nl: &Netlist, width: usize, a: u64, b: u64) {
    let mut nets = vec![None; nl.nets.len()];
    let value = |nets: &[Option<bool>], sig| match sig {
        Signal::Net(n) => nets[n.0 as usize].unwrap(),
        Signal::Const(ConstBit::One) => true,
        Signal::Const(ConstBit::Zero) => false,
        _ => panic!("unexpected X/Z"),
    };
    for p in &nl.top_ports {
        if p.dir == PortDir::Input {
            let x = if p.name == "a" { a } else { b };
            for (i, &sig) in p.bits.iter().enumerate() {
                let Signal::Net(n) = sig else { panic!() };
                nets[n.0 as usize] = Some(x >> i & 1 == 1);
            }
        }
    }
    // The frontend emits these purely combinational cells in dependency order.
    for cell in &nl.cells {
        let mut row = 0;
        let mut carry = 0;
        for p in &cell.ports {
            if p.dir == PortDir::Input && value(&nets, p.signal) {
                match nl.interner.resolve(p.port) {
                    "CIN" => carry = 1,
                    pin => row |= 1 << pin[1..].parse::<usize>().unwrap(),
                }
            }
        }
        for p in &cell.ports {
            if p.dir != PortDir::Output {
                continue;
            }
            let Signal::Net(n) = p.signal else { panic!() };
            let bit = if let Some(init) = cell.params.get("INIT") {
                init.as_bytes()[init.len() - 1 - row] == b'1'
            } else {
                let sub = match cell.params["ALU_MODE"].as_str() {
                    "0" => 0,
                    "1" => 1,
                    "2" => usize::from(row & 8 == 0),
                    _ => panic!(),
                };
                let sum = (row & 1) + (((row >> 1) & 1) ^ sub) + carry;
                match nl.interner.resolve(p.port) {
                    "SUM" => sum & 1 != 0,
                    "COUT" => sum >= 2,
                    _ => panic!(),
                }
            };
            nets[n.0 as usize] = Some(bit);
        }
    }
    for p in &nl.top_ports {
        if p.dir != PortDir::Output {
            continue;
        }
        let actual = p
            .bits
            .iter()
            .rev()
            .fold(0u64, |acc, &sig| acc * 2 + u64::from(value(&nets, sig)));
        let expected = match p.name.as_str() {
            "prod" => a.wrapping_mul(b),
            "dense" => a.wrapping_mul(255),
            "runs" => a.wrapping_mul(0x77),
            "pop" => a.count_ones() as u64,
            "one" => (a.count_ones() == 1) as u64,
            "few" => (a.count_ones() <= 1) as u64,
            "sum" | "rev" => a + b,
            "diff" => a.wrapping_sub(b),
            "double_a" => a + a,
            "lt" => (a < b) as u64,
            "id" => a,
            "zero" => 0,
            _ => panic!(),
        };
        assert_eq!(
            actual,
            expected & ((1u64 << p.bits.len()) - 1),
            "{} width {width}, a={a} b={b}",
            p.name
        );
    }
}

#[test]
fn carry_chains_are_shared_only_for_commutative_operations() {
    let mut opts = FrontendOptions::default();
    opts.target.alu_carry_chains = std::num::NonZeroUsize::new(7);
    for (expr, expected) in [
        ("{a+b,b+a}", 32),
        ("{a-b,b-a}", 64),
        ("a*255", 32),
        ("$countones(a)", 0),
        ("{a-a,a+a}", 0),
        ("{a<a,a<=a}", 0),
    ] {
        let width = if expr.starts_with('{') { 64 } else { 32 };
        let source = format!(
            "module top(input logic [31:0] a,b,output logic [{}:0] y); assign y={expr}; endmodule",
            width - 1
        );
        let nl = elaborate_sv_source("top.sv", &source, &opts).unwrap();
        assert_eq!(
            nl.cells
                .iter()
                .filter(|c| nl.interner.resolve(c.kind) == "ALU")
                .count(),
            expected,
            "{expr}"
        );
    }
}

#[test]
fn binary_arithmetic_matches_integer_results() {
    for width in [4, 9, 17, 32] {
        let src = format!("module top(input logic [{0}:0] a,b, output logic [{0}:0] prod,dense,runs,sum,rev,diff,double_a,id,zero, output logic [31:0] pop, output logic one,few,lt);
        assign prod=a*b; assign dense=a*255; assign runs=a*119; assign sum=a+b; assign rev=b+a;
        assign diff=a-b; assign double_a=a+a; assign id=~~(a&a); assign zero=(a-a)|(a&~a)|(a^a);
        assign pop=$countones(a); assign one=$onehot(a); assign few=$onehot0(a); assign lt=a<b; endmodule",width-1);
        for min in [None, std::num::NonZeroUsize::new(7)] {
            let mut opts = FrontendOptions::default();
            opts.target.alu_carry_chains = min;
            let nl = elaborate_sv_source("top.sv", &src, &opts).unwrap();
            let mask = (1u64 << width) - 1;
            for i in 0..256u64 {
                let (a, b) = if width == 4 {
                    (i >> 4, i & 15)
                } else if i < width as u64 {
                    (1 << i, mask)
                } else {
                    (
                        i.wrapping_mul(0x9e3779b9) & mask,
                        i.wrapping_mul(0x85ebca6b).rotate_left(7) & mask,
                    )
                };
                check(&nl, width, a, b);
            }
            check(&nl, width, 0, 0);
            check(&nl, width, mask, mask);
        }
    }
}
