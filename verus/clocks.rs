//! Unbounded Verus proofs for the 128-bit rational clock math in
//! `crates/siloom-sta/src/clocks.rs`.
//!
//! Run with (Rust `1.100.1-x86_64-unknown-linux-gnu` via rustup):
//! `verus verus/clocks.rs`
//!
//! Keep the exec function bodies in sync with `crates/siloom-sta/src/clocks.rs`.
//! Assumptions / differences from production:
//! - `div_ceil_i128` requires `den > 0` (checked via `debug_assert!` in production).
//! - Semantically equivalent rewrites: `clamp` -> explicit branches,
//!   `i128::rem_euclid` -> `rem_euclid_i128`, `try_from` -> range checks,
//!   `n_setup.saturating_sub(1)` -> `if n_setup > 0 { n_setup - 1 } else { 0 }`
//!   (so `n_setup == 0` is treated identically to `n_setup == 1`, matching production).
//! - `None` branches of `scaled_rational`, `common_edge_basis`, `setup_edge_raw`,
//!   and `hold_edge_raw` cover zero-period inputs and intermediate overflow
//!   (not yet specified as exact iff overflow predicates).
//! - `spec_edge_basis` restates `common_edge_basis` over unbounded `int`, so
//!   `setup_edge_raw`/`hold_edge_raw` prove overflow-free exact floor/ceil rounding
//!   against that formula rather than minimality of `base_num / d`.

use vstd::arithmetic::div_mod::{lemma_fundamental_div_mod_converse, lemma_mod_multiples_basic};
use vstd::prelude::*;

verus! {

/// Mathematical GCD defined recursively for nonnegative integers.
spec fn spec_gcd(a: nat, b: nat) -> nat
    decreases b,
{
    if b == 0 {
        a
    } else {
        spec_gcd(b, a % b)
    }
}

proof fn lemma_gcd_divides(a: nat, b: nat)
    ensures
        a > 0 || b > 0 ==> spec_gcd(a, b) > 0,
        spec_gcd(a, b) > 0 ==> a % spec_gcd(a, b) == 0 && b % spec_gcd(a, b) == 0,
    decreases b,
{
    if b == 0 {
        if a > 0 {
            assert(a % a == 0);
            assert(0nat % a == 0);
        }
    } else {
        lemma_gcd_divides(b, a % b);
        let g = spec_gcd(b, a % b);
        assert(g > 0);
        assert(b % g == 0 && (a % b) % g == 0);
        let q = a / b;
        let r = a % b;
        assert(a == b * q + r) by (nonlinear_arith)
            requires
                b > 0,
                q == a / b,
                r == a % b,
        ;
        let kb = b / g;
        let kr = r / g;
        assert(b == g * kb && r == g * kr) by (nonlinear_arith)
            requires
                g > 0,
                b % g == 0,
                r % g == 0,
                kb == b / g,
                kr == r / g,
        ;
        let m = kb * q + kr;
        assert(a == g * m) by (nonlinear_arith)
            requires
                a == b * q + r,
                b == g * kb,
                r == g * kr,
                m == kb * q + kr,
        ;
        lemma_mod_multiples_basic(m as int, g as int);
        assert(a % g == 0);
    }
}

proof fn lemma_gcd_maximal(a: nat, b: nat, d: nat)
    requires
        d > 0,
        a % d == 0,
        b % d == 0,
    ensures
        spec_gcd(a, b) % d == 0,
    decreases b,
{
    if b == 0 {
    } else {
        let q = a / b;
        let r = a % b;
        let ka = a / d;
        let kb = b / d;
        assert(a == d * ka && b == d * kb) by (nonlinear_arith)
            requires
                d > 0,
                a % d == 0,
                b % d == 0,
                ka == a / d,
                kb == b / d,
        ;
        assert(a == b * q + r) by (nonlinear_arith)
            requires
                b > 0,
                q == a / b,
                r == a % b,
        ;
        assert(r == d * (ka - kb * q)) by (nonlinear_arith)
            requires
                a == b * q + r,
                a == d * ka,
                b == d * kb,
        ;
        assert(ka >= kb * q) by (nonlinear_arith)
            requires
                d > 0,
                r >= 0,
                r == d * (ka - kb * q),
        ;
        let m = (ka - kb * q) as nat;
        assert(r == d * m);
        lemma_mod_multiples_basic(m as int, d as int);
        assert(r % d == 0);
        lemma_gcd_maximal(b, r, d);
    }
}

/// Mirrors `crates/siloom-sta/src/clocks.rs::gcd_u128` (source 541b9c2a9e2bac28).
fn gcd_u128(mut a: u128, mut b: u128) -> (g: u128)
    ensures
        a == 0 && b == 0 ==> g == 1,
        a > 0 || b > 0 ==> {
            &&& g as nat == spec_gcd(a as nat, b as nat)
            &&& g >= 1
            &&& a % g == 0
            &&& b % g == 0
            &&& forall|d: nat| d > 0 && #[trigger] ((a as nat) % d) == 0 && #[trigger] ((b as nat) % d) == 0 ==> (g as nat) % d == 0
        },
{
    let ghost orig_a = a as nat;
    let ghost orig_b = b as nat;
    while b != 0
        invariant
            spec_gcd(a as nat, b as nat) == spec_gcd(orig_a, orig_b),
        decreases b,
    {
        let r = a % b;
        a = b;
        b = r;
    }
    let res = if a >= 1 { a } else { 1 };
    proof {
        if orig_a > 0 || orig_b > 0 {
            lemma_gcd_divides(orig_a, orig_b);
            assert(a as nat == spec_gcd(orig_a, orig_b));
            assert forall|d: nat| d > 0 && #[trigger] (orig_a % d) == 0 && #[trigger] (orig_b % d) == 0 implies (res as nat) % d == 0 by {
                lemma_gcd_maximal(orig_a, orig_b, d);
            };
        }
    }
    res
}

/// Mirrors `crates/siloom-sta/src/clocks.rs::lcm_u128` (source 2a00a912d88a0399).
fn lcm_u128(a: u128, b: u128) -> (res: Option<u128>)
    ensures
        match res {
            Some(l) => {
                &&& a == 0 || b == 0 ==> l == 0
                &&& a > 0 && b > 0 ==> l > 0 && l % a == 0 && l % b == 0
                &&& (l as int) * (gcd_spec_pos(a as nat, b as nat) as int) == (a as int) * (b as int)
            },
            None => ((a as nat) / gcd_spec_pos(a as nat, b as nat)) * (b as nat) > u128::MAX as nat,
        },
{
    let g = gcd_u128(a, b);
    let q = a / g;
    let res = q.checked_mul(b);
    proof {
        if let Some(l) = res {
            if a == 0 || b == 0 {
                assert(l == 0);
                assert((l as int) * (gcd_spec_pos(a as nat, b as nat) as int) == (a as int) * (b as int)) by (nonlinear_arith)
                    requires
                        l == 0,
                        a == 0 || b == 0,
                ;
            } else {
                assert(a % g == 0 && b % g == 0);
                assert(a == g * q) by (nonlinear_arith)
                    requires
                        g > 0,
                        a % g == 0,
                        q == a / g,
                ;
                assert(q > 0 && l > 0) by (nonlinear_arith)
                    requires
                        a > 0,
                        b > 0,
                        g > 0,
                        a == g * q,
                        l == q * b,
                ;
                assert((l as int) * (g as int) == (a as int) * (b as int)) by (nonlinear_arith)
                    requires
                        l == q * b,
                        a == g * q,
                ;
                let kb = b / g;
                assert(b == g * kb) by (nonlinear_arith)
                    requires
                        g > 0,
                        b % g == 0,
                        kb == b / g,
                ;
                assert(l == kb * a) by (nonlinear_arith)
                    requires
                        l == q * b,
                        a == g * q,
                        b == g * kb,
                ;
                lemma_mod_multiples_basic(kb as int, a as int);
                assert(l % a == 0);
                lemma_mod_multiples_basic(q as int, b as int);
                assert(l % b == 0);
            }
        }
    }
    res
}

spec fn gcd_spec_pos(a: nat, b: nat) -> nat {
    if a == 0 && b == 0 {
        1
    } else {
        spec_gcd(a, b)
    }
}

/// Mirrors `crates/siloom-sta/src/clocks.rs::div_ceil_i128` (source c3a8261d49b3dbe3).
fn div_ceil_i128(num: i128, den: i128) -> (q: i128)
    requires
        den > 0,
    ensures
        num <= (q as int) * (den as int),
        ((q as int) - 1) * (den as int) < num,
{
    let q = num / den;
    let r = num % den;
    proof {
        if num >= 0 {
            assert(num == (q as int) * (den as int) + (r as int)) by (nonlinear_arith)
                requires
                    num >= 0,
                    den > 0,
                    q as int == (num as int) / (den as int),
                    r as int == (num as int) % (den as int),
            ;
            assert(0 <= r && r < den) by (nonlinear_arith)
                requires
                    num >= 0,
                    den > 0,
                    r as int == (num as int) % (den as int),
            ;
            if r > 0 {
                assert(q < i128::MAX) by (nonlinear_arith)
                    requires
                        den > 0,
                        r > 0,
                        num <= i128::MAX,
                        num == (q as int) * (den as int) + (r as int),
                ;
            }
        } else {
            // Verus models exec signed `/` and `%` as truncated toward zero:
            // for `num < 0 < den`, `q = -((-num) / den)` and `r = -((-num) % den) <= 0`.
            let p: int = -(num as int);
            assert(q as int == -(p / (den as int)));
            assert(r as int == -(p % (den as int)));
            assert(p == (p / (den as int)) * (den as int) + (p % (den as int))) by (nonlinear_arith)
                requires
                    p > 0,
                    den > 0,
            ;
            assert(0 <= p % (den as int) && p % (den as int) < den as int) by (nonlinear_arith)
                requires
                    p > 0,
                    den > 0,
            ;
            assert(num == (q as int) * (den as int) + (r as int)) by (nonlinear_arith)
                requires
                    p == -(num as int),
                    q as int == -(p / (den as int)),
                    r as int == -(p % (den as int)),
                    p == (p / (den as int)) * (den as int) + (p % (den as int)),
            ;
            assert(-(den as int) < r as int && r as int <= 0);
        }
    }
    if r > 0 {
        let res = q + 1;
        proof {
            assert(num <= (res as int) * (den as int)) by (nonlinear_arith)
                requires
                    res == q + 1,
                    r > 0,
                    r < den,
                    num == (q as int) * (den as int) + (r as int),
            ;
            assert(((res as int) - 1) * (den as int) < num) by (nonlinear_arith)
                requires
                    res == q + 1,
                    r > 0,
                    num == (q as int) * (den as int) + (r as int),
            ;
        }
        res
    } else {
        proof {
            assert(num <= (q as int) * (den as int)) by (nonlinear_arith)
                requires
                    r <= 0,
                    num == (q as int) * (den as int) + (r as int),
            ;
            assert(((q as int) - 1) * (den as int) < num) by (nonlinear_arith)
                requires
                    r > -den,
                    num == (q as int) * (den as int) + (r as int),
            ;
        }
        q
    }
}

/// Mirrors `crates/siloom-sta/src/clocks.rs::clamp_i64_to_i32` (source 709cfb63adf25a7c).
fn clamp_i64_to_i32(v: i64) -> (c: i32)
    ensures
        v < i32::MIN as i64 ==> c == i32::MIN,
        v > i32::MAX as i64 ==> c == i32::MAX,
        i32::MIN as i64 <= v && v <= i32::MAX as i64 ==> c as i64 == v,
{
    let lo = i32::MIN as i64;
    let hi = i32::MAX as i64;
    let clamped = if v < lo {
        lo
    } else if v > hi {
        hi
    } else {
        v
    };
    clamped as i32
}

/// Mirrors `crates/siloom-sta/src/clocks.rs::half_cycle_offset` (source 7a803c46af573d78).
fn half_cycle_offset(p_num: u128, rise_num: u128) -> (fall_num: u128)
    requires
        p_num > 0,
        p_num % 2 == 0,
        rise_num < p_num,
    ensures
        fall_num < p_num,
        fall_num as int == ((rise_num as int) + (p_num as int) / 2) % (p_num as int),
{
    let half = p_num / 2;
    let fall_num = if rise_num >= half {
        rise_num - half
    } else {
        rise_num + half
    };
    proof {
        assert(fall_num as int == ((rise_num as int) + (p_num as int) / 2) % (p_num as int)) by (nonlinear_arith)
            requires
                p_num > 0,
                p_num % 2 == 0,
                rise_num < p_num,
                half == p_num / 2,
                fall_num == if rise_num >= half { rise_num - half } else { rise_num + half },
        ;
    }
    fall_num
}

/// Mirrors `crates/siloom-sta/src/clocks.rs::ClockInfo::scaled_rational` (source ebd21935128ab39e).
fn scaled_rational(
    period_num: u128,
    period_den: u128,
    rise_num: u128,
    mul: u64,
    den: u64,
) -> (res: Option<(u128, u128, u128, u128, i32)>)
    ensures
        period_num == 0 || period_den == 0 || mul == 0 || den == 0 ==> res is None,
        match res {
            Some((np, nd, nr, nf, ps)) => {
                let raw_ps = ((period_num as int) * (den as int)) / ((period_den as int) * (mul as int));
                &&& np >= 1
                &&& nd >= 1
                &&& nr < np
                &&& nf < np
                &&& ps >= 1
                // Clamped integer period in picoseconds.
                &&& raw_ps < 1 ==> ps == 1
                &&& raw_ps > i32::MAX as int ==> ps == i32::MAX
                &&& 1 <= raw_ps && raw_ps <= i32::MAX as int ==> ps as int == raw_ps
                // Exact 50% duty cycle preserved in reduced form: 2 * |nf - nr| == np.
                &&& (if nf >= nr { (nf - nr) as int } else { (nr - nf) as int }) * 2 == np as int
                // Reduced rational period equals (period_num / period_den) * (den / mul).
                &&& (np as int) * (period_den as int) * (mul as int)
                    == (period_num as int) * (den as int) * (nd as int)
                // Rising-edge alignment: (nr / nd) == (rise_num / period_den) mod (np / nd).
                &&& ((rise_num as int) * (nd as int)) % ((np as int) * (period_den as int))
                    == (nr as int) * (period_den as int)
            },
            None => true,
        },
{
    if period_num == 0 || period_den == 0 || mul == 0 || den == 0 {
        return None;
    }
    let raw_num = period_num.checked_mul(den as u128)?;
    let raw_den = period_den.checked_mul(mul as u128)?;
    let g = gcd_u128(raw_num, raw_den);
    let mut p_num = raw_num / g;
    let mut p_den = raw_den / g;
    proof {
        assert(raw_num > 0 && raw_den > 0) by (nonlinear_arith)
            requires
                period_num > 0,
                den > 0,
                period_den > 0,
                mul > 0,
                raw_num == period_num * den,
                raw_den == period_den * mul,
        ;
        assert(raw_num == g * p_num) by (nonlinear_arith)
            requires g > 0, raw_num % g == 0, p_num == raw_num / g;
        assert(raw_den == g * p_den) by (nonlinear_arith)
            requires g > 0, raw_den % g == 0, p_den == raw_den / g;
        assert(p_num >= 1 && p_den >= 1) by (nonlinear_arith)
            requires raw_num > 0, raw_den > 0, raw_num == g * p_num, raw_den == g * p_den;
        assert((p_num as int) * (period_den as int) * (mul as int)
            == (period_num as int) * (den as int) * (p_den as int)) by (nonlinear_arith)
            requires
                g > 0,
                raw_num == g * p_num,
                raw_den == g * p_den,
                raw_num == period_num * den,
                raw_den == period_den * mul,
        ;
        assert((p_num as int) / (p_den as int)
            == ((period_num as int) * (den as int)) / ((period_den as int) * (mul as int))) by (nonlinear_arith)
            requires
                g > 0,
                p_den > 0,
                raw_den > 0,
                raw_num == g * p_num,
                raw_den == g * p_den,
                raw_num == period_num * den,
                raw_den == period_den * mul,
        ;
    }
    let raw_ps = p_num / p_den;
    let period_ps = if raw_ps < 1 {
        1i32
    } else if raw_ps > i32::MAX as u128 {
        i32::MAX
    } else {
        raw_ps as i32
    };
    let ghost p_num0 = p_num;
    let ghost p_den0 = p_den;
    if p_num % 2 != 0 {
        p_num = p_num.checked_mul(2)?;
        p_den = p_den.checked_mul(2)?;
        proof {
            assert((p_num as int) * (p_den0 as int) == (p_num0 as int) * (p_den as int)) by (nonlinear_arith)
                requires p_num == p_num0 * 2, p_den == p_den0 * 2;
        }
    }
    let ghost p_num1 = p_num;
    let ghost p_den1 = p_den;
    let new_rise_num = if rise_num == 0 {
        0u128
    } else {
        let d = lcm_u128(period_den, p_den)?;
        let scale_new = d / p_den;
        let scale_old = d / period_den;
        p_num = p_num.checked_mul(scale_new)?;
        p_den = d;
        let r = rise_num.checked_mul(scale_old)?;
        proof {
            assert(d > 0 && d % p_den1 == 0 && d % period_den == 0);
            assert(d == scale_new * p_den1) by (nonlinear_arith)
                requires p_den1 > 0, d % p_den1 == 0, scale_new == d / p_den1;
            assert(d == scale_old * period_den) by (nonlinear_arith)
                requires period_den > 0, d % period_den == 0, scale_old == d / period_den;
            assert(scale_new >= 1) by (nonlinear_arith)
                requires d > 0, d == scale_new * p_den1;
            let h1 = p_num1 / 2;
            let m2 = h1 * scale_new;
            assert(p_num == m2 * 2) by (nonlinear_arith)
                requires p_num1 % 2 == 0, h1 == p_num1 / 2, p_num == p_num1 * scale_new, m2 == h1 * scale_new;
            lemma_mod_multiples_basic(m2 as int, 2);
            assert(p_num % 2 == 0);
            assert(p_num >= 2) by (nonlinear_arith)
                requires p_num1 >= 1, scale_new >= 1, p_num == p_num1 * scale_new, p_num % 2 == 0;
            assert((p_num as int) * (p_den1 as int) == (p_num1 as int) * (p_den as int)) by (nonlinear_arith)
                requires p_num == p_num1 * scale_new, p_den == d, d == scale_new * p_den1;
            let q = r / p_num;
            let rem = r % p_num;
            assert(r == q * p_num + rem) by (nonlinear_arith)
                requires p_num > 0, q == r / p_num, rem == r % p_num;
            assert((rise_num as int) * (p_den as int)
                == (q as int) * ((p_num as int) * (period_den as int)) + (rem as int) * (period_den as int))
                by (nonlinear_arith)
                requires
                    r == rise_num * scale_old,
                    p_den == scale_old * period_den,
                    r == q * p_num + rem;
            assert(0 <= (rem as int) * (period_den as int)
                && (rem as int) * (period_den as int) < (p_num as int) * (period_den as int))
                by (nonlinear_arith)
                requires p_num > 0, period_den > 0, rem < p_num;
            lemma_fundamental_div_mod_converse(
                (rise_num as int) * (p_den as int),
                (p_num as int) * (period_den as int),
                q as int,
                (rem as int) * (period_den as int),
            );
        }
        r % p_num
    };
    let fall_num = half_cycle_offset(p_num, new_rise_num);
    let g_all = gcd_u128(gcd_u128(p_num, p_den), gcd_u128(new_rise_num, fall_num));
    let np = p_num / g_all;
    let nd = p_den / g_all;
    let nr = new_rise_num / g_all;
    let nf = fall_num / g_all;
    proof {
        let gp = spec_gcd(p_num as nat, p_den as nat);
        let go = spec_gcd(new_rise_num as nat, fall_num as nat);
        assert(gp > 0 && (p_num as nat) % gp == 0 && (p_den as nat) % gp == 0) by {
            lemma_gcd_divides(p_num as nat, p_den as nat);
        };
        assert(new_rise_num > 0 || fall_num > 0) by (nonlinear_arith)
            requires
                p_num >= 2,
                p_num % 2 == 0,
                new_rise_num < p_num,
                fall_num as int == ((new_rise_num as int) + (p_num as int) / 2) % (p_num as int);
        assert(go > 0 && (new_rise_num as nat) % go == 0 && (fall_num as nat) % go == 0) by {
            lemma_gcd_divides(new_rise_num as nat, fall_num as nat);
        };
        assert(g_all as nat == spec_gcd(gp, go));
        assert((gp as nat) % (g_all as nat) == 0 && (go as nat) % (g_all as nat) == 0) by {
            lemma_gcd_divides(gp, go);
        };
        lemma_div_trans(p_num as nat, gp, g_all as nat);
        lemma_div_trans(p_den as nat, gp, g_all as nat);
        lemma_div_trans(new_rise_num as nat, go, g_all as nat);
        lemma_div_trans(fall_num as nat, go, g_all as nat);
        assert(p_num == g_all * np) by (nonlinear_arith)
            requires g_all > 0, (p_num as nat) % (g_all as nat) == 0, np == p_num / g_all;
        assert(p_den == g_all * nd) by (nonlinear_arith)
            requires g_all > 0, (p_den as nat) % (g_all as nat) == 0, nd == p_den / g_all;
        assert(new_rise_num == g_all * nr) by (nonlinear_arith)
            requires g_all > 0, (new_rise_num as nat) % (g_all as nat) == 0, nr == new_rise_num / g_all;
        assert(fall_num == g_all * nf) by (nonlinear_arith)
            requires g_all > 0, (fall_num as nat) % (g_all as nat) == 0, nf == fall_num / g_all;
        assert(np >= 1 && nd >= 1 && nr < np && nf < np) by (nonlinear_arith)
            requires
                g_all > 0, p_num > 0, p_den > 0,
                new_rise_num < p_num, fall_num < p_num,
                p_num == g_all * np, p_den == g_all * nd,
                new_rise_num == g_all * nr, fall_num == g_all * nf;
        assert((if nf >= nr { (nf - nr) as int } else { (nr - nf) as int }) * 2 == np as int) by (nonlinear_arith)
            requires
                g_all > 0, p_num % 2 == 0,
                fall_num as int == ((new_rise_num as int) + (p_num as int) / 2) % (p_num as int),
                new_rise_num < p_num, fall_num < p_num,
                p_num == g_all * np, new_rise_num == g_all * nr, fall_num == g_all * nf;
        assert((np as int) * (period_den as int) * (mul as int)
            == (period_num as int) * (den as int) * (nd as int)) by (nonlinear_arith)
            requires
                g_all > 0, p_den0 > 0, p_den1 > 0,
                p_num == g_all * np, p_den == g_all * nd,
                (p_num as int) * (p_den1 as int) == (p_num1 as int) * (p_den as int),
                (p_num1 as int) * (p_den0 as int) == (p_num0 as int) * (p_den1 as int),
                (p_num0 as int) * (period_den as int) * (mul as int)
                    == (period_num as int) * (den as int) * (p_den0 as int);
        if rise_num == 0 {
            assert(nr == 0);
            assert(((0int) * (nd as int)) % ((np as int) * (period_den as int)) == 0int) by (nonlinear_arith)
                requires np >= 1, period_den >= 1;
        } else {
            let lhs_big = (rise_num as int) * (p_den as int);
            let mod_big = (p_num as int) * (period_den as int);
            let q = lhs_big / mod_big;
            assert(mod_big > 0) by (nonlinear_arith)
                requires g_all > 0, np >= 1, period_den >= 1, p_num == g_all * np, mod_big == (p_num as int) * (period_den as int);
            assert(lhs_big == q * mod_big + (new_rise_num as int) * (period_den as int)) by (nonlinear_arith)
                requires
                    mod_big > 0,
                    q == lhs_big / mod_big,
                    lhs_big % mod_big == (new_rise_num as int) * (period_den as int);
            assert((rise_num as int) * (nd as int)
                == q * ((np as int) * (period_den as int)) + (nr as int) * (period_den as int))
                by (nonlinear_arith)
                requires
                    g_all > 0,
                    lhs_big == (rise_num as int) * (p_den as int),
                    mod_big == (p_num as int) * (period_den as int),
                    p_num == g_all * np,
                    p_den == g_all * nd,
                    new_rise_num == g_all * nr,
                    lhs_big == q * mod_big + (new_rise_num as int) * (period_den as int);
            assert(0 <= (nr as int) * (period_den as int)
                && (nr as int) * (period_den as int) < (np as int) * (period_den as int))
                by (nonlinear_arith)
                requires np >= 1, period_den >= 1, nr < np;
            lemma_fundamental_div_mod_converse(
                (rise_num as int) * (nd as int),
                (np as int) * (period_den as int),
                q,
                (nr as int) * (period_den as int),
            );
        }
    }
    Some((np, nd, nr, nf, period_ps))
}

proof fn lemma_div_trans(x: nat, y: nat, z: nat)
    requires
        y > 0,
        z > 0,
        x % y == 0,
        y % z == 0,
    ensures
        x % z == 0,
{
    let kx = x / y;
    let ky = y / z;
    assert(x == y * kx) by (nonlinear_arith) requires y > 0, x % y == 0, kx == x / y;
    assert(y == z * ky) by (nonlinear_arith) requires z > 0, y % z == 0, ky == y / z;
    let k = ky * kx;
    assert(x == k * z) by (nonlinear_arith) requires x == y * kx, y == z * ky, k == ky * kx;
    lemma_mod_multiples_basic(k as int, z as int);
    assert(x % z == 0);
}

#[derive(Clone, Copy)]
struct ClockEdgeRatio {
    period_num: u128,
    period_den: u128,
    off_num: u128,
}

/// Euclidean remainder matching `i128::rem_euclid` for `den > 0`.
fn rem_euclid_i128(num: i128, den: i128) -> (res: i128)
    requires
        den > 0,
    ensures
        0 <= res < den,
        res as int == (num as int) % (den as int),
{
    let r = num % den;
    proof {
        if num >= 0 {
            assert(0 <= r && r < den);
            assert(r as int == (num as int) % (den as int));
        } else {
            let p: int = -(num as int);
            let qp: int = p / (den as int);
            let rp: int = p % (den as int);
            assert(r as int == -rp);
            assert(0 <= rp < den as int);
            assert(p == qp * (den as int) + rp) by (nonlinear_arith)
                requires p > 0, den > 0, qp == p / (den as int), rp == p % (den as int);
            if rp == 0 {
                let qn = -qp;
                assert(num as int == qn * (den as int) + 0) by (nonlinear_arith)
                    requires p == -(num as int), p == qp * (den as int), qn == -qp;
                lemma_fundamental_div_mod_converse(num as int, den as int, qn, 0);
                assert(0 == (num as int) % (den as int));
            } else {
                let qn = -qp - 1;
                let rn = (den as int) - rp;
                assert(0 <= rn < den as int);
                assert(num as int == (den as int) * qn + rn) by (nonlinear_arith)
                    requires
                        p == -(num as int),
                        p == qp * (den as int) + rp,
                        qn == -qp - 1,
                        rn == (den as int) - rp;
                lemma_fundamental_div_mod_converse(num as int, den as int, qn, rn);
                assert(rn == (num as int) % (den as int));
            }
        }
    }
    if r < 0 { r + den } else { r }
}

spec fn spec_edge_basis(launch: ClockEdgeRatio, capture: ClockEdgeRatio) -> (int, int, int, int, int) {
    let d = (launch.period_den as nat) / gcd_spec_pos(launch.period_den as nat, capture.period_den as nat) * (capture.period_den as nat);
    let l_scale = d / (launch.period_den as nat);
    let c_scale = d / (capture.period_den as nat);
    let l_num = (launch.period_num as nat) * l_scale;
    let c_num = (capture.period_num as nat) * c_scale;
    let g = gcd_spec_pos(l_num, c_num) as int;
    let diff = (capture.off_num as int) * (c_scale as int) - (launch.off_num as int) * (l_scale as int);
    let diff_mod = diff % g;
    let base_num = if diff_mod == 0 { g } else { diff_mod };
    (d as int, l_num as int, c_num as int, g, base_num)
}

/// Mirrors `crates/siloom-sta/src/clocks.rs::common_edge_basis` (source 83b0176d96d92ae3).
fn common_edge_basis(
    launch: ClockEdgeRatio,
    capture: ClockEdgeRatio,
) -> (res: Option<(u128, u128, u128, u128, u128)>)
    ensures
        launch.period_num == 0 || launch.period_den == 0
            || capture.period_num == 0 || capture.period_den == 0 ==> res is None,
        match res {
            Some((d, l_num, c_num, g, base_num)) => {
                &&& d >= 1
                &&& l_num >= 1
                &&& c_num >= 1
                &&& g >= 1
                &&& l_num % g == 0
                &&& c_num % g == 0
                &&& 1 <= base_num && base_num <= g
                &&& (d as int, l_num as int, c_num as int, g as int, base_num as int)
                    == spec_edge_basis(launch, capture)
            },
            None => true,
        },
{
    if launch.period_num == 0
        || launch.period_den == 0
        || capture.period_num == 0
        || capture.period_den == 0
    {
        return None;
    }
    let d = lcm_u128(launch.period_den, capture.period_den)?;
    let l_scale = d / launch.period_den;
    let c_scale = d / capture.period_den;
    let l_num = launch.period_num.checked_mul(l_scale)?;
    let c_num = capture.period_num.checked_mul(c_scale)?;
    let l_off = launch.off_num.checked_mul(l_scale)?;
    let c_off = capture.off_num.checked_mul(c_scale)?;
    let g = gcd_u128(l_num, c_num);
    let g_i: i128 = if g <= i128::MAX as u128 { g as i128 } else { return None };
    let l_off_i: i128 = if l_off <= i128::MAX as u128 { l_off as i128 } else { return None };
    let c_off_i: i128 = if c_off <= i128::MAX as u128 { c_off as i128 } else { return None };
    let diff = c_off_i.checked_sub(l_off_i)?;
    let diff_mod = rem_euclid_i128(diff, g_i);
    let base_num = if diff_mod == 0 { g } else { diff_mod as u128 };
    proof {
        assert(d == l_scale * launch.period_den) by (nonlinear_arith)
            requires launch.period_den > 0, d % launch.period_den == 0, l_scale == d / launch.period_den;
        assert(d == c_scale * capture.period_den) by (nonlinear_arith)
            requires capture.period_den > 0, d % capture.period_den == 0, c_scale == d / capture.period_den;
        assert(l_scale >= 1 && c_scale >= 1 && l_num >= 1 && c_num >= 1) by (nonlinear_arith)
            requires
                d >= 1, launch.period_num >= 1, capture.period_num >= 1,
                d == l_scale * launch.period_den, d == c_scale * capture.period_den,
                l_num == launch.period_num * l_scale, c_num == capture.period_num * c_scale;
        lemma_gcd_divides(launch.period_den as nat, capture.period_den as nat);
        assert(d as int == spec_edge_basis(launch, capture).0) by (nonlinear_arith)
            requires
                (d as int) * (gcd_spec_pos(launch.period_den as nat, capture.period_den as nat) as int)
                    == (launch.period_den as int) * (capture.period_den as int),
                launch.period_den > 0,
                capture.period_den > 0,
                gcd_spec_pos(launch.period_den as nat, capture.period_den as nat) > 0,
                (launch.period_den as nat) % gcd_spec_pos(launch.period_den as nat, capture.period_den as nat) == 0,
        ;
    }
    Some((d, l_num, c_num, g, base_num))
}

/// Mirrors `crates/siloom-sta/src/clocks.rs::setup_edge_raw` (source c24f615779e6adf2).
fn setup_edge_raw(launch: ClockEdgeRatio, capture: ClockEdgeRatio, n_setup: u32) -> (res: Option<i64>)
    ensures
        launch.period_num == 0 || launch.period_den == 0
            || capture.period_num == 0 || capture.period_den == 0 ==> res is None,
        match res {
            Some(se) => {
                let (d, _l_num, c_num, g, base_num) = spec_edge_basis(launch, capture);
                let n1 = (if n_setup > 0 { n_setup - 1 } else { 0 }) as int;
                &&& d >= 1 && c_num >= 1 && g >= 1 && 1 <= base_num && base_num <= g
                &&& se >= 0
                &&& (se as int) * d <= base_num + n1 * c_num
                &&& base_num + n1 * c_num < ((se as int) + 1) * d
            },
            None => true,
        },
{
    let (d, _l_num, c_num, _g, base_num) = common_edge_basis(launch, capture)?;
    let n_minus_1: u32 = if n_setup > 0 { n_setup - 1 } else { 0 };
    let extra = (n_minus_1 as u128).checked_mul(c_num)?;
    let edge_num = base_num.checked_add(extra)?;
    let ps = edge_num / d;
    if ps <= i64::MAX as u128 {
        proof {
            assert((ps as int) * (d as int) <= edge_num as int
                && (edge_num as int) < ((ps as int) + 1) * (d as int)) by (nonlinear_arith)
                requires d >= 1, ps == edge_num / d;
            assert((edge_num as int) == (base_num as int) + (n_minus_1 as int) * (c_num as int));
        }
        Some(ps as i64)
    } else {
        None
    }
}

/// Mirrors `crates/siloom-sta/src/clocks.rs::hold_edge_raw` (source 72275d2f8cb1f139).
fn hold_edge_raw(
    launch: ClockEdgeRatio,
    capture: ClockEdgeRatio,
    n_setup: u32,
    m_hold: u32,
) -> (res: Option<i64>)
    ensures
        launch.period_num == 0 || launch.period_den == 0
            || capture.period_num == 0 || capture.period_den == 0 ==> res is None,
        match res {
            Some(he) => {
                let (d, l_num, c_num, g, setup_base) = spec_edge_basis(launch, capture);
                let n1 = (if n_setup > 0 { n_setup - 1 } else { 0 }) as int;
                let num = (setup_base - g) + n1 * c_num - (m_hold as int) * l_num;
                &&& d >= 1 && l_num >= 1 && c_num >= 1 && g >= 1
                &&& ((he as int) - 1) * d < num
                &&& num <= (he as int) * d
            },
            None => true,
        },
{
    let (d, l_num, c_num, g, setup_base_num) = common_edge_basis(launch, capture)?;
    let d_i: i128 = if d <= i128::MAX as u128 { d as i128 } else { return None };
    let l_i: i128 = if l_num <= i128::MAX as u128 { l_num as i128 } else { return None };
    let c_i: i128 = if c_num <= i128::MAX as u128 { c_num as i128 } else { return None };
    let g_i: i128 = if g <= i128::MAX as u128 { g as i128 } else { return None };
    let setup_base_i: i128 = if setup_base_num <= i128::MAX as u128 { setup_base_num as i128 } else { return None };
    let hold_base_i = setup_base_i.checked_sub(g_i)?;
    let n_minus_1: u32 = if n_setup > 0 { n_setup - 1 } else { 0 };
    let term_c = (n_minus_1 as i128).checked_mul(c_i)?;
    let term_l = (m_hold as i128).checked_mul(l_i)?;
    let num = hold_base_i.checked_add(term_c)?.checked_sub(term_l)?;
    let q = div_ceil_i128(num, d_i);
    if i64::MIN as i128 <= q && q <= i64::MAX as i128 {
        Some(q as i64)
    } else {
        None
    }
}

/// For any `m_hold >= 0`, the exact rational hold numerator is strictly less
/// than the setup numerator (`hold_num < setup_num`), so rounded `he <= se + 1`
/// (and `he <= se` when `g >= d` or `setup_num % d == 0`).
proof fn lemma_hold_le_setup_plus_one(
    d: int,
    g: int,
    l_num: int,
    m_hold: int,
    setup_num: int,
    hold_num: int,
    se: int,
    he: int,
)
    requires
        d >= 1,
        g >= 1,
        l_num >= 1,
        m_hold >= 0,
        hold_num == setup_num - g - m_hold * l_num,
        setup_num < (se + 1) * d,
        (he - 1) * d < hold_num,
    ensures
        hold_num < setup_num,
        he <= se + 1,
{
    assert(m_hold * l_num >= 0) by (nonlinear_arith)
        requires m_hold >= 0, l_num >= 1;
    assert(hold_num < setup_num);
    assert((he - 1) * d < (se + 1) * d);
    assert(he - 1 < se + 1) by (nonlinear_arith)
        requires d >= 1, (he - 1) * d < (se + 1) * d;
}

/// Connects `setup_edge_raw` and `hold_edge_raw` to `lemma_hold_le_setup_plus_one`.
fn check_hold_le_setup_plus_one(
    launch: ClockEdgeRatio,
    capture: ClockEdgeRatio,
    n_setup: u32,
    m_hold: u32,
) -> (res: (Option<i64>, Option<i64>))
    ensures
        match res {
            (Some(se), Some(he)) => (he as int) <= (se as int) + 1,
            _ => true,
        },
{
    let s = setup_edge_raw(launch, capture, n_setup);
    let h = hold_edge_raw(launch, capture, n_setup, m_hold);
    proof {
        if let (Some(se), Some(he)) = (s, h) {
            let (d, l_num, c_num, g, base) = spec_edge_basis(launch, capture);
            let n1 = (if n_setup > 0 { n_setup - 1 } else { 0 }) as int;
            let setup_num = base + n1 * c_num;
            let hold_num = (base - g) + n1 * c_num - (m_hold as int) * l_num;
            lemma_hold_le_setup_plus_one(d, g, l_num, m_hold as int, setup_num, hold_num, se as int, he as int);
        }
    }
    (s, h)
}

fn main() {}

} // verus!
