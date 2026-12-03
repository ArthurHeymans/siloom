//! Dense vectors indexed by typed IDs.

use serde::{Deserialize, Serialize};
use std::marker::PhantomData;
use std::ops::{Deref, DerefMut, Index, IndexMut};
use std::slice::SliceIndex;

/// A dense, zero-based ID such as [`crate::CellId`] or [`crate::NetId`].
pub trait DenseId: Copy {
    fn index(self) -> usize;
}

/// `Vec<T>` that can be indexed directly by its typed ID (`cells[cell_id]`).
///
/// It dereferences to `Vec<T>`, so plain `usize` indexing, slicing, iteration,
/// and all `Vec` methods keep working.
#[derive(Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(transparent)]
pub struct IdVec<I, T> {
    items: Vec<T>,
    #[serde(skip)]
    _id: PhantomData<fn(I) -> I>,
}

impl<I, T> IdVec<I, T> {
    pub const fn new() -> Self {
        Self {
            items: Vec::new(),
            _id: PhantomData,
        }
    }

    pub fn into_vec(self) -> Vec<T> {
        self.items
    }
}

impl<I, T> Default for IdVec<I, T> {
    fn default() -> Self {
        Self::new()
    }
}

impl<I, T: std::fmt::Debug> std::fmt::Debug for IdVec<I, T> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        self.items.fmt(f)
    }
}

impl<I, T> From<Vec<T>> for IdVec<I, T> {
    fn from(items: Vec<T>) -> Self {
        Self {
            items,
            _id: PhantomData,
        }
    }
}

impl<I, T> FromIterator<T> for IdVec<I, T> {
    fn from_iter<It: IntoIterator<Item = T>>(iter: It) -> Self {
        Vec::from_iter(iter).into()
    }
}

impl<I, T> Deref for IdVec<I, T> {
    type Target = Vec<T>;
    fn deref(&self) -> &Vec<T> {
        &self.items
    }
}

impl<I, T> DerefMut for IdVec<I, T> {
    fn deref_mut(&mut self) -> &mut Vec<T> {
        &mut self.items
    }
}

/// Typed-ID indexing (`cells[cell_id]`).
impl<I: DenseId, T> Index<I> for IdVec<I, T> {
    type Output = T;
    fn index(&self, id: I) -> &T {
        &self.items[id.index()]
    }
}

impl<I: DenseId, T> IndexMut<I> for IdVec<I, T> {
    fn index_mut(&mut self, id: I) -> &mut T {
        &mut self.items[id.index()]
    }
}

/// Raw position indexing (`cells[0]`, `cells[1..]`).
macro_rules! slice_index {
    ($($idx:ty),*) => {$(
        impl<I, T> Index<$idx> for IdVec<I, T> {
            type Output = <$idx as SliceIndex<[T]>>::Output;
            fn index(&self, idx: $idx) -> &Self::Output {
                &self.items[idx]
            }
        }
        impl<I, T> IndexMut<$idx> for IdVec<I, T> {
            fn index_mut(&mut self, idx: $idx) -> &mut Self::Output {
                &mut self.items[idx]
            }
        }
    )*};
}
slice_index!(
    usize,
    std::ops::Range<usize>,
    std::ops::RangeFrom<usize>,
    std::ops::RangeTo<usize>,
    std::ops::RangeInclusive<usize>,
    std::ops::RangeFull
);

impl<I, T> IntoIterator for IdVec<I, T> {
    type Item = T;
    type IntoIter = std::vec::IntoIter<T>;
    fn into_iter(self) -> Self::IntoIter {
        self.items.into_iter()
    }
}

impl<'a, I, T> IntoIterator for &'a IdVec<I, T> {
    type Item = &'a T;
    type IntoIter = std::slice::Iter<'a, T>;
    fn into_iter(self) -> Self::IntoIter {
        self.items.iter()
    }
}

impl<'a, I, T> IntoIterator for &'a mut IdVec<I, T> {
    type Item = &'a mut T;
    type IntoIter = std::slice::IterMut<'a, T>;
    fn into_iter(self) -> Self::IntoIter {
        self.items.iter_mut()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::CellId;

    #[test]
    fn indexes_by_typed_id_and_by_position() {
        let mut v: IdVec<CellId, &str> = vec!["a", "b", "c"].into();
        assert_eq!(v[CellId(1)], "b");
        assert_eq!(v[2], "c");
        assert_eq!(&v[..2], &["a", "b"]);
        v[CellId(0)] = "z";
        assert_eq!(v.iter().copied().collect::<Vec<_>>(), ["z", "b", "c"]);
        let json = serde_json::to_string(&v).unwrap();
        assert_eq!(json, r#"["z","b","c"]"#);
    }
}
