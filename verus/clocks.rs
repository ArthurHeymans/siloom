//! Unbounded Verus proofs for the 128-bit rational clock math in
//! `crates/siloom-sta/src/clocks.rs`.
//!
//! Run with (Rust `1.100.1-x86_64-unknown-linux-gnu` via rustup):
//! `verus verus/clocks.rs`
//!
//! Keep the exec function bodies in sync with `crates/siloom-sta/src/clocks.rs`.
//! Assumptions / gaps:
//! - `div_ceil_i128` requires `den > 0` (checked via `debug_assert!` in production).
//! - `clamp_i64_to_i32` uses an explicit branch chain equivalent to `v.clamp(...)`.
//! - `ClockInfo::scaled_rational`, `setup_edge_raw`, and `hold_edge_raw` are not yet mirrored.

use vstd::arithmetic::div_mod::lemma_mod_multiples_basic;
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

/// Mirrors `crates/siloom-sta/src/clocks.rs::gcd_u128`.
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

/// Mirrors `crates/siloom-sta/src/clocks.rs::lcm_u128`.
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

/// Mirrors `crates/siloom-sta/src/clocks.rs::div_ceil_i128`.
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

/// Mirrors `crates/siloom-sta/src/clocks.rs::clamp_i64_to_i32`.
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

/// Mirrors `crates/siloom-sta/src/clocks.rs::half_cycle_offset`.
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

fn main() {}

} // verus!
