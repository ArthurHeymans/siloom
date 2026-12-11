//! Pure MFFC LUT4 decomposition over [`Tt`]:
//! - Ashenhurst-Curtis 2-LUT (`5..=7` variables, disjoint or shared free vars),
//! - Ashenhurst-Curtis 3-LUT (`5..=9` variables),
//! - Shannon 3-LUT (`5..=9` variables, `MUX2_LUT5`-friendly).

use siloom_ir::Signal;

use super::tt::{Tt, reduce_lut4_inputs};

/// Specification of a single decomposed 4-LUT.
#[derive(Clone, Debug)]
pub(crate) struct LutDef {
    pub(crate) inputs: Vec<Signal>,
    pub(crate) table: u16,
}

/// 2-LUT Ashenhurst-Curtis decomposition: `H(G(g.inputs), h_free[0..3])`.
#[derive(Clone, Debug)]
pub(crate) struct TwoLutPlan {
    pub(crate) g: LutDef,
    pub(crate) h_free: [Signal; 3],
    pub(crate) h_table: u16,
}

/// 3-LUT Ashenhurst-Curtis decomposition: `H2(H1(G(...), ...), h2_free[0..3])`.
#[derive(Clone, Debug)]
pub(crate) struct ThreeLutPlan {
    pub(crate) g: LutDef,
    pub(crate) h1: LutDef,
    pub(crate) h2_free: [Signal; 3],
    pub(crate) h2_table: u16,
}

/// 3-LUT Shannon decomposition: `MUX(sel ? hi : lo)`.
#[derive(Clone, Debug)]
pub(crate) struct ShannonPlan {
    pub(crate) lo: LutDef,
    pub(crate) hi: LutDef,
    pub(crate) sel: Signal,
}

/// Exact Ashenhurst-Curtis 2-LUT decomposition of `f` (`5..=7` variables)
/// into `H(G(bound), free[0..3])` with depth `<= max_level`.
pub(crate) fn ashenhurst_2lut(
    f: &Tt,
    vars: &[Signal],
    var_levels: &[u16],
    max_level: u16,
) -> Option<TwoLutPlan> {
    let n = vars.len();
    if !(5..=7).contains(&n) {
        return None;
    }

    for f0 in 0..n {
        for f1 in (f0 + 1)..n {
            for f2 in (f1 + 1)..n {
                let mut strict_bound = [0usize; 4];
                let mut sb_len = 0usize;
                for v in 0..n {
                    if v != f0 && v != f1 && v != f2 {
                        strict_bound[sb_len] = v;
                        sb_len += 1;
                    }
                }
                // `shared_count = 4 - sb_len`: 0 for n=7, 1 for n=6, 2 for n=5.
                let shared_choices: &[([usize; 2], usize, [usize; 3], usize)] = match n {
                    7 => &[([0, 0], 0, [f0, f1, f2], 3)],
                    6 => &[
                        ([f0, 0], 1, [f1, f2, 0], 2),
                        ([f1, 0], 1, [f0, f2, 0], 2),
                        ([f2, 0], 1, [f0, f1, 0], 2),
                    ],
                    _ => &[
                        ([f0, f1], 2, [f2, 0, 0], 1),
                        ([f0, f2], 2, [f1, 0, 0], 1),
                        ([f1, f2], 2, [f0, 0, 0], 1),
                    ],
                };

                for &(sh_arr, sh_len, uf_arr, uf_len) in shared_choices {
                    let mut bound = [0usize; 4];
                    bound[..sb_len].copy_from_slice(&strict_bound[..sb_len]);
                    bound[sb_len..(sb_len + sh_len)].copy_from_slice(&sh_arr[..sh_len]);

                    let g_lvl = bound
                        .iter()
                        .map(|&v| var_levels[v])
                        .max()
                        .unwrap_or(0)
                        .saturating_add(1);
                    let h_lvl = g_lvl
                        .max(var_levels[f0])
                        .max(var_levels[f1])
                        .max(var_levels[f2])
                        .saturating_add(1);
                    if h_lvl > max_level {
                        continue;
                    }

                    let mut g_tt = 0u16;
                    let mut h_tt = 0u16;
                    let mut ok = true;

                    for sh_val in 0..(1usize << sh_len) {
                        let mut sh_idx = 0usize;
                        for (b, &v) in sh_arr[..sh_len].iter().enumerate() {
                            if ((sh_val >> b) & 1) != 0 {
                                sh_idx |= 1 << v;
                            }
                        }

                        let mut pat0: Option<u8> = None;
                        let mut pat1: Option<u8> = None;
                        for r in 0..(1usize << sb_len) {
                            let mut r_idx = sh_idx;
                            for (b, &v) in strict_bound[..sb_len].iter().enumerate() {
                                if ((r >> b) & 1) != 0 {
                                    r_idx |= 1 << v;
                                }
                            }
                            let mut pat = 0u8;
                            for uf_val in 0..(1usize << uf_len) {
                                let mut idx = r_idx;
                                for (b, &v) in uf_arr[..uf_len].iter().enumerate() {
                                    if ((uf_val >> b) & 1) != 0 {
                                        idx |= 1 << v;
                                    }
                                }
                                if f.get_bit(idx) {
                                    pat |= 1 << uf_val;
                                }
                            }
                            let g_bit = match (pat0, pat1) {
                                (None, _) => {
                                    pat0 = Some(pat);
                                    0u16
                                }
                                (Some(p0), _) if p0 == pat => 0u16,
                                (Some(_), None) => {
                                    pat1 = Some(pat);
                                    1u16
                                }
                                (Some(_), Some(p1)) if p1 == pat => 1u16,
                                _ => {
                                    ok = false;
                                    break;
                                }
                            };
                            let g_row = r | (sh_val << sb_len);
                            g_tt |= g_bit << g_row;
                        }
                        if !ok {
                            break;
                        }
                        let p0 = pat0.unwrap_or(0);
                        let p1 = pat1.unwrap_or(p0);
                        for uf_val in 0..(1usize << uf_len) {
                            let base_row = (sh_val << 1) | (uf_val << (1 + sh_len));
                            if ((p0 >> uf_val) & 1) != 0 {
                                h_tt |= 1 << base_row;
                            }
                            if ((p1 >> uf_val) & 1) != 0 {
                                h_tt |= 1 << (base_row | 1);
                            }
                        }
                    }

                    if !ok {
                        continue;
                    }

                    let g_raw_in = [
                        vars[bound[0]],
                        vars[bound[1]],
                        vars[bound[2]],
                        vars[bound[3]],
                    ];
                    let (g_in, g_red_tt) = reduce_lut4_inputs(&g_raw_in, g_tt);
                    let mut h_free = [vars[f0], vars[f1], vars[f2]];
                    for (slot, &v) in h_free
                        .iter_mut()
                        .zip(sh_arr[..sh_len].iter().chain(uf_arr[..uf_len].iter()))
                    {
                        *slot = vars[v];
                    }
                    return Some(TwoLutPlan {
                        g: LutDef {
                            inputs: g_in,
                            table: g_red_tt,
                        },
                        h_free,
                        h_table: h_tt,
                    });
                }
            }
        }
    }
    None
}

/// Exact 3-LUT Ashenhurst-Curtis decomposition of `f` (`5..=9` variables) by
/// peeling one disjoint 3- or 4-variable bound LUT `G` and decomposing the
/// remaining `<= 6`-variable quotient with [`ashenhurst_2lut`].
pub(crate) fn ashenhurst_3lut(
    f: &Tt,
    vars: &[Signal],
    var_levels: &[u16],
    g_out_sig: Signal,
    max_level: u16,
) -> Option<ThreeLutPlan> {
    let n = vars.len();
    if !(5..=9).contains(&n) {
        return None;
    }

    let try_bound = |bound: &[usize]| -> Option<ThreeLutPlan> {
        let b_len = bound.len();
        let f_len = n - b_len;
        if f_len + 1 > 6 {
            return None;
        }
        let g_lvl = bound
            .iter()
            .map(|&v| var_levels[v])
            .max()
            .unwrap_or(0)
            .saturating_add(1);
        if g_lvl >= max_level {
            return None;
        }
        let mut free = [0usize; 5];
        let mut fi = 0usize;
        for v in 0..n {
            if !bound.contains(&v) {
                free[fi] = v;
                fi += 1;
            }
        }
        let col_mask = if b_len >= 4 {
            u16::MAX
        } else {
            (1u16 << (1usize << b_len)) - 1
        };
        let mut g_col: Option<u16> = None;
        let mut h_tt = Tt::zero(f_len + 1);
        for fy in 0..(1usize << f_len) {
            let mut base = 0usize;
            for (bit, &fv) in free.iter().enumerate().take(f_len) {
                if ((fy >> bit) & 1) != 0 {
                    base |= 1 << fv;
                }
            }
            let mut col = 0u16;
            for bm in 0..(1usize << b_len) {
                let mut m = base;
                for (bit, &bv) in bound.iter().enumerate() {
                    if ((bm >> bit) & 1) != 0 {
                        m |= 1 << bv;
                    }
                }
                if f.get_bit(m) {
                    col |= 1u16 << bm;
                }
            }
            let (h0, h1) = if col == 0 {
                (false, false)
            } else if col == col_mask {
                (true, true)
            } else {
                let g = *g_col.get_or_insert(col);
                if col == g {
                    (false, true)
                } else if col == (g ^ col_mask) {
                    (true, false)
                } else {
                    return None;
                }
            };
            if h0 {
                h_tt.set_bit(fy << 1);
            }
            if h1 {
                h_tt.set_bit((fy << 1) | 1);
            }
        }
        let g_raw_in: Vec<Signal> = bound.iter().map(|&v| vars[v]).collect();
        let (g_in, g_red_tt) = reduce_lut4_inputs(&g_raw_in, g_col.unwrap_or(0));
        let mut h_vars = Vec::with_capacity(f_len + 1);
        let mut h_lvls = Vec::with_capacity(f_len + 1);
        h_vars.push(g_out_sig);
        h_lvls.push(g_lvl);
        for &fv in free.iter().take(f_len) {
            h_vars.push(vars[fv]);
            h_lvls.push(var_levels[fv]);
        }
        let two = ashenhurst_2lut(&h_tt, &h_vars, &h_lvls, max_level)?;
        Some(ThreeLutPlan {
            g: LutDef {
                inputs: g_in,
                table: g_red_tt,
            },
            h1: two.g,
            h2_free: two.h_free,
            h2_table: two.h_table,
        })
    };

    for a in 0..n {
        for b in (a + 1)..n {
            for c in (b + 1)..n {
                for d in (c + 1)..n {
                    if let Some(res) = try_bound(&[a, b, c, d]) {
                        return Some(res);
                    }
                }
            }
        }
    }
    if n <= 8 {
        for a in 0..n {
            for b in (a + 1)..n {
                for c in (b + 1)..n {
                    if let Some(res) = try_bound(&[a, b, c]) {
                        return Some(res);
                    }
                }
            }
        }
    }
    None
}

/// Exact 3-LUT Shannon decomposition of `f` (`5..=9` variables): find a select
/// variable `s` whose cofactors each have `<= 4` essential variables.
pub(crate) fn shannon_3lut(
    f: &Tt,
    vars: &[Signal],
    var_levels: &[u16],
    max_level: u16,
) -> Option<ShannonPlan> {
    let n = vars.len();
    if !(5..=9).contains(&n) {
        return None;
    }
    let total = 1usize << n;
    let cofactor_leaf = |s: usize, pol: bool| -> Option<(Vec<Signal>, u16, u16)> {
        let s_bit = 1usize << s;
        let mut ess = [0usize; 4];
        let mut n_ess = 0usize;
        for v in 0..n {
            if v == s {
                continue;
            }
            let step = 1usize << v;
            let mut dep = false;
            for m in 0..total {
                let s_ok = ((m & s_bit) != 0) == pol;
                if s_ok && (m & step) == 0 && f.get_bit(m) != f.get_bit(m | step) {
                    dep = true;
                    break;
                }
            }
            if dep {
                if n_ess >= 4 {
                    return None;
                }
                ess[n_ess] = v;
                n_ess += 1;
            }
        }
        let lvl = ess[..n_ess]
            .iter()
            .map(|&v| var_levels[v])
            .max()
            .unwrap_or(0)
            .saturating_add(1);
        let base = if pol { s_bit } else { 0 };
        let mut tt = 0u16;
        for r in 0..(1usize << n_ess) {
            let mut m = base;
            for (bit, &v) in ess[..n_ess].iter().enumerate() {
                if ((r >> bit) & 1) != 0 {
                    m |= 1 << v;
                }
            }
            if f.get_bit(m) {
                tt |= 1u16 << r;
            }
        }
        let sigs = ess[..n_ess].iter().map(|&v| vars[v]).collect();
        Some((sigs, tt, lvl))
    };

    for s in 0..n {
        let Some((s0, t0, l0_lvl)) = cofactor_leaf(s, false) else {
            continue;
        };
        let Some((s1, t1, l1_lvl)) = cofactor_leaf(s, true) else {
            continue;
        };
        let top_level = l0_lvl.max(l1_lvl).max(var_levels[s]).saturating_add(1);
        if top_level > max_level {
            continue;
        }
        return Some(ShannonPlan {
            lo: LutDef {
                inputs: s0,
                table: t0,
            },
            hi: LutDef {
                inputs: s1,
                table: t1,
            },
            sel: vars[s],
        });
    }
    None
}
