//! Facts that sequential passes proved and used: registers that are constant,
//! or always equal or complementary to another register.
//!
//! The map holds claims, not proofs: [`crate::ConeEquivOracle::check_sequential`]
//! proves all of them together by induction. A pass must therefore record every
//! fact it relied on, including those about registers it kept.

use std::collections::BTreeMap;

/// What a pass found out about one register.
#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) enum RegisterFact {
    /// The register always holds this value.
    Constant(bool),
    /// The register always equals (or, if `inverted`, complements) `other`.
    Same { other: String, inverted: bool },
}

/// Claims about registers, by instance name.
#[derive(Debug, Clone, Default)]
pub struct RegisterMap(Vec<(String, RegisterFact)>);

/// Registers claimed to hold one common value, each possibly inverted.
#[derive(Debug, Default)]
pub(crate) struct RegisterClass {
    /// Value of the class if it never changes.
    pub(crate) constant: Option<bool>,
    /// Members, and whether each one holds the complement of the class value.
    pub(crate) members: BTreeMap<String, bool>,
}

impl RegisterMap {
    pub(crate) fn record(&mut self, name: &str, fact: RegisterFact) {
        self.0.push((name.to_owned(), fact));
    }

    /// Group the claims into classes. Fails if they contradict each other.
    pub(crate) fn classes(&self) -> Result<Vec<RegisterClass>, String> {
        let mut classes = Classes::default();
        for (name, fact) in &self.0 {
            let (class, inverted) = classes.find(name);
            let consistent = match fact {
                RegisterFact::Constant(value) => classes.fix(class, value ^ inverted),
                RegisterFact::Same {
                    other,
                    inverted: complement,
                } => {
                    let (into, other_inverted) = classes.find(other);
                    classes.merge(class, into, inverted ^ other_inverted ^ complement)
                }
            };
            if !consistent {
                return Err(format!("contradictory claims about `{name}`"));
            }
        }
        Ok(classes
            .classes
            .into_iter()
            .filter(|c| !c.members.is_empty())
            .collect())
    }
}

#[derive(Default)]
struct Classes {
    classes: Vec<RegisterClass>,
    index: BTreeMap<String, usize>,
}

impl Classes {
    /// Class of `name` and its polarity there, starting a new one if needed.
    fn find(&mut self, name: &str) -> (usize, bool) {
        if let Some(&class) = self.index.get(name) {
            return (class, self.classes[class].members[name]);
        }
        self.index.insert(name.to_owned(), self.classes.len());
        self.classes.push(RegisterClass {
            constant: None,
            members: BTreeMap::from([(name.to_owned(), false)]),
        });
        (self.classes.len() - 1, false)
    }

    /// Set the constant value of `class`; `false` if it already has the other one.
    fn fix(&mut self, class: usize, value: bool) -> bool {
        *self.classes[class].constant.get_or_insert(value) == value
    }

    /// Move `from`, whose value is `into`'s complemented if `inverted`, into `into`.
    fn merge(&mut self, from: usize, into: usize, inverted: bool) -> bool {
        if from == into {
            return !inverted;
        }
        let moved = std::mem::take(&mut self.classes[from]);
        for (name, polarity) in moved.members {
            self.index.insert(name.clone(), into);
            self.classes[into].members.insert(name, polarity ^ inverted);
        }
        moved.constant.is_none_or(|v| self.fix(into, v ^ inverted))
    }
}
