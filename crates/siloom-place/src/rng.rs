/// Deterministic `xorshift64*` PRNG (placement must not depend on platform RNGs).
pub(crate) struct XorShift64(u64);

impl XorShift64 {
    pub(crate) fn new(seed: u64) -> Self {
        Self(seed ^ 0x9E37_79B9_7F4A_7C15 | 1)
    }
    fn next_u64(&mut self) -> u64 {
        let mut x = self.0;
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        self.0 = x;
        x.wrapping_mul(0x2545_F491_4F6C_DD1D)
    }
    pub(crate) fn next_u32(&mut self) -> u32 {
        (self.next_u64() >> 32) as u32
    }
    pub(crate) fn below(&mut self, n: u64) -> u64 {
        self.next_u64() % n.max(1)
    }
}

/// `exp(-x) * 2^32` for `x = ratio_q8 / 256`, integer-only (bit-exact everywhere).
pub(crate) fn exp_neg_q8(ratio_q8: u64) -> u64 {
    const E_NEG1_Q32: u64 = 1_580_030_169; // exp(-1) * 2^32
    let int = ratio_q8 >> 8;
    if int >= 24 {
        return 0;
    }
    let mut v: u64 = 1 << 32;
    for _ in 0..int {
        v = (v * E_NEG1_Q32) >> 32;
    }
    // exp(-f) for f in [0, 1) via 4th-order Taylor series in Q16.
    let f = (ratio_q8 & 0xff) << 8; // Q16
    let one = 1u64 << 16;
    let f2 = (f * f) >> 16;
    let f3 = (f2 * f) >> 16;
    let f4 = (f3 * f) >> 16;
    let frac = (one + f2 / 2 + f4 / 24).saturating_sub(f + f3 / 6);
    (v * frac) >> 16
}
