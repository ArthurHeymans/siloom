//! Placement seeds to try when a placement does not route.

use std::time::Instant;

/// Fresh placement seeds [`place_route_and_refine`] may try after every
/// initially placed seed fails. A single placement can be too congested to
/// route, so try a few more before giving up.
pub(crate) const MAX_FALLBACK_SEEDS: u64 = 3;

/// Placements to try, in order: the ranked initial placements, then the fresh
/// seeds, which the caller picks to follow the initial ones so the retry
/// sequence is deterministic and never repeats a seed.
pub(crate) struct SeedSource<P> {
    ranked: std::collections::VecDeque<P>,
    fresh: std::vec::IntoIter<u64>,
    /// Fresh seeds placed so far (including ones that failed to place).
    fresh_seeds: u64,
    pub(crate) fallback_place: std::time::Duration,
    pub(crate) diagnostics: Vec<String>,
}

impl<P> SeedSource<P> {
    pub(crate) fn new(ranked: Vec<P>, fresh: Vec<u64>) -> Self {
        Self {
            ranked: ranked.into(),
            fresh: fresh.into_iter(),
            fresh_seeds: 0,
            fallback_place: std::time::Duration::ZERO,
            diagnostics: Vec::new(),
        }
    }

    /// The best-ranked initial placement.
    pub(crate) fn first(&mut self) -> P {
        self.ranked
            .pop_front()
            .expect("at least one initial placement")
    }

    /// The placement to try after the current one hit `failure`: the next
    /// ranked placement, else (if `reseed`; false for failures no placement
    /// can fix) a freshly placed seed. A fresh seed that fails to place is
    /// recorded and skipped. `None` once the budget is spent.
    pub(crate) fn next<E: std::fmt::Display>(
        &mut self,
        failure: &str,
        reseed: bool,
        place: &mut impl FnMut(u64) -> Result<P, E>,
    ) -> Option<P> {
        if let Some(next) = self.ranked.pop_front() {
            self.diagnostics.push(format!(
                "placement {failure}; trying the next-ranked placement"
            ));
            return Some(next);
        }
        if !reseed {
            return None;
        }
        for seed in self.fresh.by_ref() {
            self.fresh_seeds += 1;
            self.diagnostics.push(format!(
                "placement {failure}; retrying with placement seed {seed}"
            ));
            let t = Instant::now();
            let placed = place(seed);
            self.fallback_place += t.elapsed();
            match placed {
                Ok(state) => return Some(state),
                Err(err) => self
                    .diagnostics
                    .push(format!("placement seed {seed} failed ({err})")),
            }
        }
        None
    }

    /// The error to return once no placement is left: `last`, noting how many
    /// fresh seeds were tried so a slow failure is explained.
    pub(crate) fn exhausted(&self, last: crate::FlowError) -> crate::FlowError {
        if self.fresh_seeds == 0 {
            last
        } else {
            crate::FlowError::PlacementsExhausted {
                fresh_seeds: self.fresh_seeds,
                last: Box::new(last),
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::SeedSource;
    use crate::FlowError;

    fn failure(msg: &str) -> FlowError {
        siloom_synth::SynthError::Failed(msg.into()).into()
    }

    /// Fake placer: "places" seed `s` as `s * 10`, failing for seeds in `bad`.
    fn placer(bad: &'static [u64], calls: &mut Vec<u64>) -> impl FnMut(u64) -> Result<u64, String> {
        move |seed| {
            calls.push(seed);
            if bad.contains(&seed) {
                Err(format!("no sites for seed {seed}"))
            } else {
                Ok(seed * 10)
            }
        }
    }

    #[test]
    fn ranked_placements_are_used_before_any_fresh_seed() {
        let mut calls = Vec::new();
        let mut place = placer(&[], &mut calls);
        let mut seeds = SeedSource::new(vec![30, 10, 20], vec![4, 5, 6]);
        assert_eq!(seeds.first(), 30);
        assert_eq!(seeds.next("did not route", true, &mut place), Some(10));
        assert_eq!(seeds.next("did not route", true, &mut place), Some(20));
        // Fresh seeds continue after the initial `1..=3`.
        assert_eq!(seeds.next("did not route", true, &mut place), Some(40));
        drop(place);
        assert_eq!(calls, [4]);
    }

    #[test]
    fn fresh_seeds_are_bounded_skip_failed_placements_and_explain_exhaustion() {
        let mut calls = Vec::new();
        let mut place = placer(&[3], &mut calls);
        let mut seeds = SeedSource::new(vec![10], vec![2, 3, 4]);
        assert_eq!(seeds.first(), 10);
        assert_eq!(seeds.next("did not route", true, &mut place), Some(20));
        // Seed 3 fails to place: skipped, but it counts against the budget.
        assert_eq!(seeds.next("did not route", true, &mut place), Some(40));
        assert_eq!(seeds.next("did not route", true, &mut place), None);
        assert_eq!(seeds.next("did not route", true, &mut place), None);
        drop(place);
        assert_eq!(calls, [2, 3, 4]);
        assert_eq!(seeds.diagnostics.len(), 4, "{:?}", seeds.diagnostics);
        assert!(seeds.diagnostics[2].contains("placement seed 3 failed"));
        let err = seeds.exhausted(failure("failed to route net")).to_string();
        assert!(err.contains("including 3 extra placement seed(s)"), "{err}");
    }

    #[test]
    fn no_fresh_seeds_for_failures_no_placement_can_fix() {
        let mut calls = Vec::new();
        let mut place = placer(&[], &mut calls);
        let mut seeds = SeedSource::new(vec![10, 20], vec![3, 4, 5]);
        seeds.first();
        // Already-placed ranked seeds are still tried.
        assert_eq!(seeds.next("missing pin", false, &mut place), Some(20));
        assert_eq!(seeds.next("missing pin", false, &mut place), None);
        drop(place);
        assert!(calls.is_empty());
        // Without fresh seeds the original error is returned unchanged.
        assert_eq!(
            seeds.exhausted(failure("missing pin")).to_string(),
            "synthesis pass failed: missing pin"
        );
    }
}
