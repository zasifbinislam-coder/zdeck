//! Compare two parameter sets (vehicle vs file, vehicle vs default profile, file vs file).
use super::files::{fmt_value, ParamFile};
use super::value::values_equal;
use serde::Serialize;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum DiffKind {
    Changed,
    OnlyInLeft,
    OnlyInRight,
}

#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct DiffEntry {
    pub name: String,
    pub kind: DiffKind,
    /// Formatted values (strings avoid f32→f64 noise like 0.10000000149 in the UI).
    pub left: Option<String>,
    pub right: Option<String>,
}

/// Sorted by name. `left` is normally the vehicle, `right` the file/defaults.
pub fn diff(left: &ParamFile, right: &ParamFile) -> Vec<DiffEntry> {
    let mut out = Vec::new();
    for (name, l) in &left.entries {
        let lt = l.ptype;
        match right.entries.get(name) {
            Some(r) if values_equal(l.value, r.value) => {}
            Some(r) => out.push(DiffEntry {
                name: name.clone(),
                kind: DiffKind::Changed,
                left: Some(fmt_value(l.value, lt)),
                right: Some(fmt_value(r.value, lt.or(r.ptype))),
            }),
            None => out.push(DiffEntry {
                name: name.clone(),
                kind: DiffKind::OnlyInLeft,
                left: Some(fmt_value(l.value, lt)),
                right: None,
            }),
        }
    }
    for (name, r) in &right.entries {
        if !left.entries.contains_key(name) {
            out.push(DiffEntry {
                name: name.clone(),
                kind: DiffKind::OnlyInRight,
                left: None,
                right: Some(fmt_value(r.value, r.ptype)),
            });
        }
    }
    out.sort_by(|a, b| a.name.cmp(&b.name));
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn classifies() {
        let a = ParamFile::parse("A,1\nB,0.1\nC,5\n").unwrap();
        let b = ParamFile::parse("A,2\nB,0.100000001\nD,7\n").unwrap();
        let d = diff(&a, &b);
        let kinds: Vec<_> = d.iter().map(|e| (e.name.as_str(), e.kind)).collect();
        assert_eq!(
            kinds,
            vec![("A", DiffKind::Changed), ("C", DiffKind::OnlyInLeft), ("D", DiffKind::OnlyInRight)]
        );
    }
}
