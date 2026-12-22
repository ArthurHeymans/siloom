//! Keep the hand-written copies in `verus/` tied to the code they stand for.
//!
//! Verus cannot check the production functions directly, so each proof has a
//! rewritten copy, marked
//! `` Mirrors `path/to/file.rs::Type::function` (source 0123456789abcdef) ``.
//! The fingerprint covers the signature and body of that function. When it
//! changes, the copy has to be compared again before the new one is recorded.
//! Types, constants and helpers that the function uses are covered only if they
//! are functions with a marker of their own.

use quote::ToTokens;
use regex::Regex;
use sha2::{Digest, Sha256};
use std::collections::BTreeMap;
use std::fs;
use std::path::Path;

/// Report every copy in `verus/` whose production function is not the one it
/// was compared with.
pub(crate) fn check(
    root: &Path,
    violations: &mut Vec<String>,
) -> Result<(), Box<dyn std::error::Error>> {
    let marker = Regex::new(r"Mirrors `([^`]+\.rs)::([\w:]+)`(?: \(source ([0-9a-f]{16})\))?")?;
    let mut sources: BTreeMap<String, syn::File> = BTreeMap::new();
    for entry in fs::read_dir(root.join("verus"))? {
        let proof = entry?.path();
        let text = fs::read_to_string(&proof)?;
        let proof = proof.strip_prefix(root)?.display().to_string();
        let before = violations.len();
        let mut mirrors = 0;
        for found in marker.captures_iter(&text) {
            mirrors += 1;
            let (path, item) = (&found[1], &found[2]);
            if !sources.contains_key(path) {
                let file = syn::parse_file(&fs::read_to_string(root.join(path))?)?;
                sources.insert(path.to_owned(), file);
            }
            let Some(current) = fingerprint(&sources[path], item) else {
                violations.push(format!("{proof}: `{path}::{item}` does not exist"));
                continue;
            };
            if found.get(3).map(|m| m.as_str()) != Some(current.as_str()) {
                violations.push(format!(
                    "{proof}: `{path}::{item}` changed since its copy was compared with it; \
                     update the proof, then record `(source {current})`"
                ));
            }
        }
        if mirrors == 0 && violations.len() == before {
            violations.push(format!("{proof}: does not say which functions it mirrors"));
        }
    }
    Ok(())
}

/// Hash of the signature and body of `name` (`function` or `Type::function`),
/// ignoring comments, attributes, visibility and formatting.
fn fingerprint(file: &syn::File, name: &str) -> Option<String> {
    let (sig, block) = match name.split_once("::") {
        None => file.items.iter().find_map(|item| match item {
            syn::Item::Fn(f) if f.sig.ident == name => Some((&f.sig, &*f.block)),
            _ => None,
        }),
        Some((ty, method)) => file.items.iter().find_map(|item| {
            let syn::Item::Impl(imp) = item else {
                return None;
            };
            let syn::Type::Path(path) = &*imp.self_ty else {
                return None;
            };
            (imp.trait_.is_none() && path.path.segments.last()?.ident == ty).then_some(())?;
            imp.items.iter().find_map(|item| match item {
                syn::ImplItem::Fn(f) if f.sig.ident == method => Some((&f.sig, &f.block)),
                _ => None,
            })
        }),
    }?;
    let tokens = format!("{} {}", sig.to_token_stream(), block.to_token_stream());
    let hash = Sha256::digest(tokens.as_bytes());
    Some(hash[..8].iter().map(|b| format!("{b:02x}")).collect())
}
