//! Deterministic multi-pass Yosys JSON delta-reducer (`NetlistReducer`).

use crate::anonymize::{RenameMap, anonymize_inputs, build_sta_bit_maps};
use crate::bundle::ReproInputs;
use crate::constraints::{RemovedRefs, trim_pin_constraints, trim_sdc_constraints};
use crate::error::ReproError;
use crate::yosys::{
    count_module_items, droppable_ports, module_obj, parse_yosys_doc, remove_cells_and_tie_off,
    remove_ports_and_sweep, resolve_top_module, resolve_top_module_from_doc, serialize_yosys_doc,
    sorted_cell_names, strip_non_top_and_metadata, sweep_module_netnames,
};
use serde::{Deserialize, Serialize};
use serde_json::Value;
use siloom_ir::Netlist;
use std::collections::{BTreeMap, BTreeSet};

/// Configuration for [`NetlistReducer`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ReducerConfig {
    /// Run Pass 2 unused port & dead netname pruning.
    pub prune_ports: bool,
    /// Trim pin/SDC constraint lines for ports, nets, and cell pins removed during reduction.
    pub trim_constraints: bool,
    /// Run Pass 3 identifier anonymization (`c0`, `p0`, `n0`, `m0`) if the oracle still reproduces.
    pub anonymize: bool,
    /// Optional cap on post-baseline trial oracle evaluations (excluding the initial baseline check).
    pub max_oracle_calls: Option<usize>,
}

impl Default for ReducerConfig {
    fn default() -> Self {
        Self {
            prune_ports: true,
            trim_constraints: true,
            anonymize: false,
            max_oracle_calls: None,
        }
    }
}

/// Summary statistics emitted by [`NetlistReducer`].
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ReductionStats {
    pub original_cells: usize,
    pub reduced_cells: usize,
    pub original_nets: usize,
    pub reduced_nets: usize,
    pub original_ports: usize,
    pub reduced_ports: usize,
    pub original_bytes: usize,
    pub reduced_bytes: usize,
    pub oracle_calls: usize,
    pub invalid_candidates: usize,
    pub anonymized: bool,
    pub preserved_signature: bool,
    pub budget_exhausted: bool,
}

/// Result of a reduction run.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ReductionResult {
    pub inputs: ReproInputs,
    pub stats: ReductionStats,
    pub rename_map: Option<RenameMap>,
}

/// Deterministic multi-pass Yosys JSON delta-reducer.
#[derive(Debug, Clone, Default)]
pub struct NetlistReducer {
    pub config: ReducerConfig,
}

enum TrialOutcome {
    Accepted,
    Rejected,
    BudgetExhausted,
}

struct EvalState<'a, F> {
    oracle: F,
    require_valid_ir: bool,
    max_trial_calls: Option<usize>,
    baseline_calls: usize,
    trial_calls: usize,
    invalid_candidates: usize,
    budget_exhausted: bool,
    _marker: std::marker::PhantomData<&'a ()>,
}

impl<'a, F: FnMut(&ReproInputs) -> bool> EvalState<'a, F> {
    fn new(oracle: F, require_valid_ir: bool, max_trial_calls: Option<usize>) -> Self {
        Self {
            oracle,
            require_valid_ir,
            max_trial_calls,
            baseline_calls: 0,
            trial_calls: 0,
            invalid_candidates: 0,
            budget_exhausted: false,
            _marker: std::marker::PhantomData,
        }
    }

    fn total_oracle_calls(&self) -> usize {
        self.baseline_calls + self.trial_calls
    }

    fn has_trial_budget(&self) -> bool {
        self.max_trial_calls
            .is_none_or(|limit| self.trial_calls < limit)
    }

    fn test(&mut self, cand: &ReproInputs) -> TrialOutcome {
        if self.require_valid_ir
            && Netlist::from_yosys_json(&cand.netlist_json, cand.top.as_deref()).is_err()
        {
            self.invalid_candidates += 1;
            return TrialOutcome::Rejected;
        }
        if !self.has_trial_budget() {
            self.budget_exhausted = true;
            return TrialOutcome::BudgetExhausted;
        }
        self.trial_calls += 1;
        if (self.oracle)(cand) {
            TrialOutcome::Accepted
        } else {
            TrialOutcome::Rejected
        }
    }
}

struct LiveRefs {
    ports: BTreeSet<String>,
    timing_targets: BTreeMap<String, u64>,
    cells: BTreeSet<String>,
}

/// Collect physical top ports, STA-resolvable timing targets (with resolved numeric bit),
/// and cell names in `top`.
fn collect_live_refs(doc: &Value, top: &str) -> Result<LiveRefs, ReproError> {
    let module = module_obj(doc, top)?;
    let mut ports = BTreeSet::new();
    let mut cells = BTreeSet::new();

    if let Some(port_map) = module.get("ports").and_then(Value::as_object) {
        for (name, port_val) in port_map {
            ports.insert(name.clone());
            if let Some(bits) = port_val.get("bits").and_then(Value::as_array)
                && bits.len() > 1
            {
                for idx in 0..bits.len() {
                    ports.insert(format!("{name}[{idx}]"));
                }
            }
        }
    }

    let (timing_targets, _) = build_sta_bit_maps(module);

    if let Some(cell_map) = module.get("cells").and_then(Value::as_object) {
        for (name, cell_val) in cell_map {
            if cell_val.get("type").and_then(Value::as_str) != Some("$scopeinfo") {
                cells.insert(name.clone());
            }
        }
    }

    Ok(LiveRefs {
        ports,
        timing_targets,
        cells,
    })
}

/// Compute which ports, timing targets (disappeared OR retargeted to a different bit), and cells
/// changed between `before` and `after`.
fn diff_removed_refs(before: &LiveRefs, after: &LiveRefs) -> RemovedRefs {
    let mut timing_targets = BTreeSet::new();
    let mut surviving_timing_targets = BTreeSet::new();
    for (name, before_bit) in &before.timing_targets {
        if after.timing_targets.get(name) == Some(before_bit) {
            surviving_timing_targets.insert(name.clone());
        } else {
            timing_targets.insert(name.clone());
        }
    }
    RemovedRefs {
        ports: before.ports.difference(&after.ports).cloned().collect(),
        timing_targets,
        surviving_timing_targets,
        cells: before.cells.difference(&after.cells).cloned().collect(),
    }
}

/// Build a candidate `ReproInputs` from `base_inputs` + `cand_doc`, atomically trimming any
/// constraints whose target disappeared (or retargeted to a different bit) when enabled.
fn build_candidate_inputs(
    base_inputs: &ReproInputs,
    base_refs: &LiveRefs,
    cand_doc: &Value,
    top: &str,
    trim_constraints: bool,
) -> Result<ReproInputs, ReproError> {
    let mut cand_inputs = base_inputs.clone();
    cand_inputs.netlist_json = serialize_yosys_doc(cand_doc)?;
    if trim_constraints {
        let cand_refs = collect_live_refs(cand_doc, top)?;
        let removed = diff_removed_refs(base_refs, &cand_refs);
        if !removed.is_empty() {
            cand_inputs.pins = cand_inputs
                .pins
                .as_ref()
                .map(|p| trim_pin_constraints(p, &removed));
            cand_inputs.sdc = cand_inputs
                .sdc
                .as_deref()
                .map(|s| trim_sdc_constraints(s, &removed));
        }
    }
    Ok(cand_inputs)
}

/// Complement-only deterministic `ddmin` over `items`, calling `try_keep` with the subset
/// of items to retain. Stops when 1-minimal or when `BudgetExhausted` is returned.
fn ddmin_keep<T: Clone>(items: &[T], mut try_keep: impl FnMut(&[T]) -> TrialOutcome) -> Vec<T> {
    let mut kept: Vec<T> = items.to_vec();
    if kept.is_empty() {
        return kept;
    }

    // Fast path: try removing all items at once.
    match try_keep(&[]) {
        TrialOutcome::Accepted => return Vec::new(),
        TrialOutcome::BudgetExhausted => return kept,
        TrialOutcome::Rejected => {}
    }
    if kept.len() == 1 {
        return kept;
    }

    let mut chunk_size = kept.len().div_ceil(2);
    loop {
        let mut made_progress = false;
        let mut offset = 0usize;
        while offset < kept.len() {
            let end = (offset + chunk_size).min(kept.len());
            if offset == 0 && end == kept.len() {
                break;
            }
            let mut candidate = Vec::with_capacity(kept.len() - (end - offset));
            candidate.extend_from_slice(&kept[..offset]);
            candidate.extend_from_slice(&kept[end..]);

            match try_keep(&candidate) {
                TrialOutcome::Accepted => {
                    kept = candidate;
                    made_progress = true;
                    if kept.is_empty() {
                        return kept;
                    }
                    if chunk_size > kept.len() {
                        chunk_size = kept.len().div_ceil(2);
                    }
                }
                TrialOutcome::Rejected => {
                    offset = end;
                }
                TrialOutcome::BudgetExhausted => {
                    return kept;
                }
            }
        }

        if chunk_size <= 1 {
            if !made_progress {
                break;
            }
        } else {
            chunk_size = (chunk_size / 2).max(1);
        }
    }
    kept
}

impl NetlistReducer {
    /// Create a reducer with the given configuration.
    pub fn new(config: ReducerConfig) -> Self {
        Self { config }
    }

    /// Convenience wrapper for netlist-only reduction with a `FnMut(&str) -> bool` oracle.
    pub fn reduce_json(
        &self,
        netlist_json: &str,
        top: Option<&str>,
        mut oracle: impl FnMut(&str) -> bool,
    ) -> Result<ReductionResult, ReproError> {
        let inputs = ReproInputs {
            netlist_json: netlist_json.to_owned(),
            top: top.map(str::to_owned),
            pins: None,
            sdc: None,
        };
        self.reduce(&inputs, |cand| oracle(&cand.netlist_json))
    }

    /// Deterministically shrink `inputs` while preserving `oracle(candidate) == true`.
    ///
    /// Every accepted candidate is validated by `Netlist::from_yosys_json` (when the baseline
    /// imports cleanly) and confirmed by `oracle`. When `max_oracle_calls` is `None`, a final
    /// recheck is also executed on the exact returned inputs and returns `ReproError::FlakyOracle`
    /// if the oracle disagrees.
    pub fn reduce(
        &self,
        inputs: &ReproInputs,
        oracle: impl FnMut(&ReproInputs) -> bool,
    ) -> Result<ReductionResult, ReproError> {
        let orig_doc = parse_yosys_doc(&inputs.netlist_json)?;
        let ir_loads = Netlist::from_yosys_json(&inputs.netlist_json, inputs.top.as_deref());
        let require_valid_ir = ir_loads.is_ok();
        let top = match ir_loads {
            Ok(nl) => nl.top_module,
            Err(_) => resolve_top_module_from_doc(&orig_doc, inputs.top.as_deref())?,
        };

        let orig_counts = count_module_items(&orig_doc, &top)?;
        let original_bytes = inputs.netlist_json.len();

        let mut eval = EvalState::new(oracle, require_valid_ir, self.config.max_oracle_calls);

        // Baseline check on exact unmodified inputs (excluded from post-baseline trial budget).
        eval.baseline_calls += 1;
        if !(eval.oracle)(inputs) {
            return Err(ReproError::BaselineNotReproduced);
        }

        let mut best_inputs = inputs.clone();
        let mut best_doc: Value = orig_doc;
        let mut current_top = top;

        // Step 0: try stripping non-top blackbox modules, `$scopeinfo` cells, and `creator`.
        if eval.has_trial_budget() {
            let stripped_doc = strip_non_top_and_metadata(&best_doc, &current_top)?;
            if stripped_doc != best_doc {
                let base_refs = collect_live_refs(&best_doc, &current_top)?;
                let cand = build_candidate_inputs(
                    &best_inputs,
                    &base_refs,
                    &stripped_doc,
                    &current_top,
                    self.config.trim_constraints,
                )?;
                if matches!(eval.test(&cand), TrialOutcome::Accepted) {
                    best_inputs = cand;
                    best_doc = stripped_doc;
                }
            }
        } else if self.config.max_oracle_calls == Some(0) {
            eval.budget_exhausted = true;
        }

        // Pass 1: ddmin chunked cell removal + dangling fanout tie-off to `"0"` + dead netname
        // sweep + atomic constraint trimming.
        if !eval.budget_exhausted {
            let initial_cells = sorted_cell_names(&best_doc, &current_top)?;
            let base_doc = best_doc.clone();
            let base_inputs = best_inputs.clone();
            let base_refs = collect_live_refs(&base_doc, &current_top)?;
            let all_cells: BTreeSet<String> = initial_cells.iter().cloned().collect();

            ddmin_keep(&initial_cells, |keep_slice| {
                let keep_set: BTreeSet<&str> = keep_slice.iter().map(String::as_str).collect();
                let remove_set: BTreeSet<String> = all_cells
                    .iter()
                    .filter(|c| !keep_set.contains(c.as_str()))
                    .cloned()
                    .collect();
                let Ok(cand_doc) = remove_cells_and_tie_off(&base_doc, &current_top, &remove_set)
                else {
                    return TrialOutcome::Rejected;
                };
                let Ok(cand_inputs) = build_candidate_inputs(
                    &base_inputs,
                    &base_refs,
                    &cand_doc,
                    &current_top,
                    self.config.trim_constraints,
                ) else {
                    return TrialOutcome::Rejected;
                };
                let outcome = eval.test(&cand_inputs);
                if matches!(outcome, TrialOutcome::Accepted) {
                    best_doc = cand_doc;
                    best_inputs = cand_inputs;
                }
                outcome
            });
        }

        // Pass 2: unused port pruning & dead netname sweep (atomically trimmed with constraints).
        if !eval.budget_exhausted && self.config.prune_ports {
            let droppable = droppable_ports(&best_doc, &current_top)?;
            if !droppable.is_empty() {
                let base_doc = best_doc.clone();
                let base_inputs = best_inputs.clone();
                let base_refs = collect_live_refs(&base_doc, &current_top)?;
                let all_droppable: BTreeSet<String> = droppable.iter().cloned().collect();

                ddmin_keep(&droppable, |keep_slice| {
                    let keep_set: BTreeSet<&str> = keep_slice.iter().map(String::as_str).collect();
                    let drop_set: BTreeSet<String> = all_droppable
                        .iter()
                        .filter(|p| !keep_set.contains(p.as_str()))
                        .cloned()
                        .collect();
                    let Ok(cand_doc) = remove_ports_and_sweep(&base_doc, &current_top, &drop_set)
                    else {
                        return TrialOutcome::Rejected;
                    };
                    let Ok(cand_inputs) = build_candidate_inputs(
                        &base_inputs,
                        &base_refs,
                        &cand_doc,
                        &current_top,
                        self.config.trim_constraints,
                    ) else {
                        return TrialOutcome::Rejected;
                    };
                    let outcome = eval.test(&cand_inputs);
                    if matches!(outcome, TrialOutcome::Accepted) {
                        best_doc = cand_doc;
                        best_inputs = cand_inputs;
                    }
                    outcome
                });
            }

            // Sweep any remaining dead netnames atomically with constraint trimming.
            if !eval.budget_exhausted {
                let swept_doc = sweep_module_netnames(&best_doc, &current_top)?;
                if swept_doc != best_doc {
                    let base_refs = collect_live_refs(&best_doc, &current_top)?;
                    let cand_inputs = build_candidate_inputs(
                        &best_inputs,
                        &base_refs,
                        &swept_doc,
                        &current_top,
                        self.config.trim_constraints,
                    )?;
                    if matches!(eval.test(&cand_inputs), TrialOutcome::Accepted) {
                        best_doc = swept_doc;
                        best_inputs = cand_inputs;
                    }
                }
            }
        }

        // Pass 3: optional fail-closed identifier anonymization (oracle-guarded).
        let mut anonymized = false;
        let mut rename_map = None;
        if !eval.budget_exhausted
            && self.config.anonymize
            && let Ok(anon) = anonymize_inputs(&best_inputs)
            && matches!(eval.test(&anon.inputs), TrialOutcome::Accepted)
        {
            current_top = resolve_top_module(&anon.inputs.netlist_json, anon.inputs.top.as_deref())
                .unwrap_or_else(|_| anon.rename_map.top_module.1.clone());
            best_doc = parse_yosys_doc(&anon.inputs.netlist_json)?;
            best_inputs = anon.inputs;
            rename_map = Some(anon.rename_map);
            anonymized = true;
        }

        // Final verification: if budget allows (or unbounded), recheck exact returned inputs
        // and fail loudly on a flaky oracle. When budget is exhausted, `best_inputs` was already
        // verified when it was accepted (or at baseline).
        if eval.has_trial_budget() {
            eval.trial_calls += 1;
            if !(eval.oracle)(&best_inputs) {
                return Err(ReproError::FlakyOracle);
            }
        }

        let final_counts = count_module_items(&best_doc, &current_top)?;
        let reduced_bytes = best_inputs.netlist_json.len();

        Ok(ReductionResult {
            inputs: best_inputs,
            stats: ReductionStats {
                original_cells: orig_counts.cells,
                reduced_cells: final_counts.cells,
                original_nets: orig_counts.netnames,
                reduced_nets: final_counts.netnames,
                original_ports: orig_counts.ports,
                reduced_ports: final_counts.ports,
                original_bytes,
                reduced_bytes,
                oracle_calls: eval.total_oracle_calls(),
                invalid_candidates: eval.invalid_candidates,
                anonymized,
                preserved_signature: true,
                budget_exhausted: eval.budget_exhausted,
            },
            rename_map,
        })
    }
}
