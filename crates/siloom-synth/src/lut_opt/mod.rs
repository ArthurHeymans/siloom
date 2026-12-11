//! Post-mapping 4-LUT optimization: unified truth tables, checked editing
//! session, MFFC decomposition, and windowed ODC/SDC resubstitution
//! (`pack_luts` and `optimize_mfs2`).

mod decomp;
mod moves;
mod pack;
mod session;
pub(crate) mod tt;
mod window;

pub use pack::{
    Mfs2Outcome, optimize_mfs2, optimize_mfs2_with_protected, pack_luts, pack_luts_with_protected,
};

#[cfg(test)]
mod tests {
    use super::*;
    use crate::EquivalenceResult;
    use crate::cone::parse_lut4;
    use crate::equiv::ConeEquivOracle;
    use crate::{TechLibrary, splitmix64};
    use siloom_ir::{CellId, NetId, Netlist, PortDir, Signal, TopPort};

    fn make_lut(nl: &mut Netlist, name: &str, ins: &[NetId], out: NetId, tt: u16) -> CellId {
        let k = ins.len();
        let kind = match k {
            1 => "LUT1",
            2 => "LUT2",
            3 => "LUT3",
            4 => "LUT4",
            _ => unreachable!(),
        };
        let c = nl.add_cell(name, kind);
        let width = 1usize << k;
        nl.cells[c]
            .params
            .insert("INIT".into(), format!("{tt:0width$b}"));
        for (i, &n) in ins.iter().enumerate() {
            nl.connect(c, &format!("I{i}"), PortDir::Input, n).unwrap();
        }
        nl.connect(c, "F", PortDir::Output, out).unwrap();
        c
    }

    fn eval_comb_netlist(
        nl: &Netlist,
        lib: &TechLibrary,
        pis: &[NetId],
        po: NetId,
        vals: u32,
    ) -> bool {
        let mut net_val: Vec<Option<bool>> = vec![None; nl.nets.len()];
        for (i, &n) in pis.iter().enumerate() {
            net_val[n.0 as usize] = Some(((vals >> i) & 1) != 0);
        }
        for _ in 0..=nl.cells.len() {
            let mut progress = false;
            for c in &nl.cells {
                let Ok(Some((_, g))) = parse_lut4(nl, c, lib) else {
                    continue;
                };
                if net_val[g.output.0 as usize].is_some() {
                    continue;
                }
                let mut row = 0usize;
                let mut ready = true;
                for (bit, &sig) in g.inputs.iter().enumerate() {
                    let v = match sig {
                        Signal::Const(siloom_ir::ConstBit::Zero) => false,
                        Signal::Const(siloom_ir::ConstBit::One) => true,
                        Signal::Net(n) => match net_val[n.0 as usize] {
                            Some(b) => b,
                            None => {
                                ready = false;
                                break;
                            }
                        },
                        _ => unreachable!(),
                    };
                    if v {
                        row |= 1 << bit;
                    }
                }
                if ready {
                    net_val[g.output.0 as usize] = Some(((g.table >> row) & 1) != 0);
                    progress = true;
                }
            }
            if !progress {
                break;
            }
        }
        net_val[po.0 as usize].expect("PO evaluated")
    }

    #[test]
    fn collapses_reconvergent_5var_lut_pair_into_single_lut4() {
        let lib = TechLibrary::generic();
        let mut nl = Netlist::new("reconv");
        let a = nl.add_net("a");
        let b = nl.add_net("b");
        let c = nl.add_net("c");
        let d = nl.add_net("d");
        let t = nl.add_net("t");
        let y = nl.add_net("y");
        for (name, net) in [("a", a), ("b", b), ("c", c), ("d", d)] {
            nl.top_ports.push(TopPort {
                name: name.into(),
                dir: PortDir::Input,
                bits: vec![Signal::Net(net)],
                range: Default::default(),
            });
        }
        nl.top_ports.push(TopPort {
            name: "y".into(),
            dir: PortDir::Output,
            bits: vec![Signal::Net(y)],
            range: Default::default(),
        });
        // t = a & b, y = (t | c) ^ d -> 4 essential vars {a, b, c, d}.
        make_lut(&mut nl, "u_t", &[a, b], t, 0b1000);
        make_lut(&mut nl, "u_y", &[t, c, d], y, 0b0001_1110);
        let before = nl.clone();
        let removed = pack_luts(&mut nl, &lib);
        assert_eq!(removed, 1);
        assert_eq!(
            ConeEquivOracle::default()
                .with_library(lib)
                .check_combinational(&before, &nl),
            EquivalenceResult::Verified
        );
    }

    #[test]
    fn resubs_fanout1_child_using_existing_divisor() {
        let lib = TechLibrary::generic();
        let mut nl = Netlist::new("local_resub");
        let a = nl.add_net("a");
        let b = nl.add_net("b");
        let c = nl.add_net("c");
        let d = nl.add_net("d");
        let e = nl.add_net("e");
        let div = nl.add_net("div");
        let ch = nl.add_net("ch");
        let y = nl.add_net("y");
        for (name, net) in [("a", a), ("b", b), ("c", c), ("d", d), ("e", e)] {
            nl.top_ports.push(TopPort {
                name: name.into(),
                dir: PortDir::Input,
                bits: vec![Signal::Net(net)],
                range: Default::default(),
            });
        }
        for (name, net) in [("div", div), ("y", y)] {
            nl.top_ports.push(TopPort {
                name: name.into(),
                dir: PortDir::Output,
                bits: vec![Signal::Net(net)],
                range: Default::default(),
            });
        }
        // div = a & b (observed), ch = !(a & b) (fanout-1), y = (!ch) ^ c ^ d ^ e.
        make_lut(&mut nl, "u_div", &[a, b], div, 0b1000);
        make_lut(&mut nl, "u_ch", &[a, b], ch, 0b0111);
        make_lut(&mut nl, "u_y", &[ch, c, d, e], y, 0b1001_0110_0110_1001);
        let before = nl.clone();
        let removed = pack_luts(&mut nl, &lib);
        assert!(removed >= 1);
        assert_eq!(
            ConeEquivOracle::default()
                .with_library(lib)
                .check_combinational(&before, &nl),
            EquivalenceResult::Verified
        );
    }

    #[test]
    fn decomposes_3lut_6var_mffc_into_2luts() {
        let lib = TechLibrary::generic();
        let mut nl = Netlist::new("mffc3");
        let xs: Vec<NetId> = (0..6).map(|i| nl.add_net(format!("x{i}"))).collect();
        for (i, &n) in xs.iter().enumerate() {
            nl.top_ports.push(TopPort {
                name: format!("x{i}"),
                dir: PortDir::Input,
                bits: vec![Signal::Net(n)],
                range: Default::default(),
            });
        }
        let n1 = nl.add_net("n1");
        let n2 = nl.add_net("n2");
        let y = nl.add_net("y");
        nl.top_ports.push(TopPort {
            name: "y".into(),
            dir: PortDir::Output,
            bits: vec![Signal::Net(y)],
            range: Default::default(),
        });
        // n1 = x0 & x1, n2 = x2 & x3, y = (n1 & n2) | (x4 & x5)
        // Re-decomposes into G(x0,x1,x2,x3) = x0&x1&x2&x3, H(G,x4,x5) = G | (x4&x5) (2 LUTs).
        make_lut(&mut nl, "u1", &[xs[0], xs[1]], n1, 0b1000);
        make_lut(&mut nl, "u2", &[xs[2], xs[3]], n2, 0b1000);
        make_lut(&mut nl, "uy", &[n1, n2, xs[4], xs[5]], y, 0xFFF8);
        let before = nl.clone();
        let removed = pack_luts(&mut nl, &lib);
        assert_eq!(removed, 1);
        for v in 0..64u32 {
            assert_eq!(
                eval_comb_netlist(&before, &lib, &xs, y, v),
                eval_comb_netlist(&nl, &lib, &xs, y, v)
            );
        }
    }

    #[test]
    fn mfs2_eliminates_redundant_deep_sdc_child_and_verifies_equiv() {
        let lib = TechLibrary::generic();
        let mut nl = Netlist::new("mfs2_deep_sdc");
        let pis: Vec<NetId> = (0..12).map(|i| nl.add_net(format!("x{i}"))).collect();
        for (i, &n) in pis.iter().enumerate() {
            nl.top_ports.push(TopPort {
                name: format!("x{i}"),
                dir: PortDir::Input,
                bits: vec![Signal::Net(n)],
                range: Default::default(),
            });
        }
        let a = nl.add_net("a");
        let b = nl.add_net("b");
        let c = nl.add_net("c");
        let u = nl.add_net("u");
        let y = nl.add_net("y");
        nl.top_ports.push(TopPort {
            name: "y".into(),
            dir: PortDir::Output,
            bits: vec![Signal::Net(y)],
            range: Default::default(),
        });
        make_lut(&mut nl, "l_a", &[pis[0], pis[1], pis[2], pis[3]], a, 0x8000);
        make_lut(&mut nl, "l_b", &[pis[4], pis[5], pis[6], pis[7]], b, 0x8000);
        make_lut(&mut nl, "l_c", &[a, b, pis[8], pis[9]], c, 0x8000);
        make_lut(&mut nl, "l_u", &[c, a, pis[10], pis[11]], u, 0xF0FA);
        make_lut(&mut nl, "l_y", &[u, b, pis[0], pis[4]], y, 0x0808);

        let before = nl.clone();
        let removed = optimize_mfs2(&mut nl, &lib);
        assert!(removed >= 1, "expected mfs2 to remove redundant LUT");
        assert_eq!(
            ConeEquivOracle::default()
                .with_library(lib)
                .check_combinational(&before, &nl),
            EquivalenceResult::Verified
        );
    }

    #[test]
    fn pack_luts_and_mfs2_fuzz_verified_by_cone_equiv_oracle() {
        let lib = TechLibrary::generic();
        let mut pack_removed = 0usize;
        let mut mfs2_removed = 0usize;

        for seed in 1..=30u64 {
            let mut rng = seed.wrapping_mul(0x9E37_79B9_7F4A_7C15);
            let mut next = || {
                rng = splitmix64(rng);
                rng
            };
            let mut nl = Netlist::new(format!("fuzz_{seed}"));
            let mut pool: Vec<NetId> = Vec::new();
            for i in 0..8 {
                let n = nl.add_net(format!("x{i}"));
                nl.top_ports.push(TopPort {
                    name: format!("x{i}"),
                    dir: PortDir::Input,
                    bits: vec![Signal::Net(n)],
                    range: Default::default(),
                });
                pool.push(n);
            }
            for gi in 0..24 {
                let k = ((next() % 3) + 2) as usize;
                let mut ins = Vec::with_capacity(k);
                while ins.len() < k {
                    let cand = pool[(next() as usize) % pool.len()];
                    if !ins.contains(&cand) {
                        ins.push(cand);
                    }
                }
                let out = nl.add_net(format!("n{gi}"));
                let mask = (1u32 << (1usize << k)) - 1;
                let tt = ((next() as u32) & mask) as u16;
                make_lut(&mut nl, &format!("g{gi}"), &ins, out, tt);
                pool.push(out);
            }
            for (oi, &out) in pool.iter().rev().take(3).enumerate() {
                nl.top_ports.push(TopPort {
                    name: format!("y{oi}"),
                    dir: PortDir::Output,
                    bits: vec![Signal::Net(out)],
                    range: Default::default(),
                });
            }

            let mut nl_pack = nl.clone();
            pack_removed += pack_luts(&mut nl_pack, &lib);
            assert_eq!(
                ConeEquivOracle::default()
                    .with_library(lib.clone())
                    .check_combinational(&nl, &nl_pack),
                EquivalenceResult::Verified,
                "pack_luts failed equivalence on seed {seed}"
            );

            let mut nl_mfs2 = nl.clone();
            mfs2_removed += optimize_mfs2(&mut nl_mfs2, &lib);
            assert_eq!(
                ConeEquivOracle::default()
                    .with_library(lib.clone())
                    .check_combinational(&nl, &nl_mfs2),
                EquivalenceResult::Verified,
                "mfs2 failed equivalence on seed {seed}"
            );
        }
        assert!(
            pack_removed > 0,
            "expected fuzz suite to exercise pack_luts"
        );
        assert!(mfs2_removed > 0, "expected fuzz suite to exercise mfs2");
    }

    #[test]
    fn odc_bypass_does_not_form_cycle_through_non_lut_cell() {
        let mut lib = TechLibrary::generic();
        lib.comb_cells.push(crate::CombCellSpec {
            kind: "BUF",
            inputs: &["I"],
            output: "O",
            table: 0b10,
        });
        let mut nl = Netlist::new("cycle_guard");
        let a = nl.add_net("a");
        let b = nl.add_net("b");
        for (name, n) in [("a", a), ("b", b)] {
            nl.top_ports.push(TopPort {
                name: name.into(),
                dir: PortDir::Input,
                bits: vec![Signal::Net(n)],
                range: Default::default(),
            });
        }
        let u_out = nl.add_net("u_out");
        let buf_out = nl.add_net("buf_out");
        let w_out = nl.add_net("w_out");
        nl.top_ports.push(TopPort {
            name: "w_out".into(),
            dir: PortDir::Output,
            bits: vec![Signal::Net(w_out)],
            range: Default::default(),
        });
        make_lut(&mut nl, "u", &[a, b], u_out, 0b1000);
        let buf = nl.add_cell("u_buf", "BUF");
        nl.connect(buf, "I", PortDir::Input, u_out).unwrap();
        nl.connect(buf, "O", PortDir::Output, buf_out).unwrap();
        make_lut(&mut nl, "w", &[u_out, buf_out, a], w_out, 0b1000_0000);

        let has_cycle = |nl: &Netlist| -> bool {
            fn dfs(nl: &Netlist, n: NetId, state: &mut [u8]) -> bool {
                match state[n.0 as usize] {
                    1 => return true,
                    2 => return false,
                    _ => {}
                }
                state[n.0 as usize] = 1;
                if let Some(drv) = &nl.nets[n].driver {
                    for p in &nl.cells[drv.cell].ports {
                        if p.dir == PortDir::Input
                            && let Signal::Net(in_n) = p.signal
                            && dfs(nl, in_n, state)
                        {
                            return true;
                        }
                    }
                }
                state[n.0 as usize] = 2;
                false
            }
            let mut state = vec![0u8; nl.nets.len()];
            (0..nl.nets.len()).any(|i| dfs(nl, NetId(i as u32), &mut state))
        };

        let mut nl_pack = nl.clone();
        pack_luts(&mut nl_pack, &lib);
        assert!(!has_cycle(&nl_pack));

        let mut nl_mfs2 = nl.clone();
        optimize_mfs2(&mut nl_mfs2, &lib);
        assert!(!has_cycle(&nl_mfs2));
    }
}
