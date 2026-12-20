//! Locate each module and func of a project inside its lowered machine.
//!
//!   provenance PROJECT.toml PROFILE > units.tsv
//!
//! The compiler lays out each call's NORs as one contiguous run. Lowering a
//! declaration alone gives the same gates up to the operands it receives, so
//! a declaration of n gates occupies [start, start + n) wherever its gate
//! pattern (internal operands as relative offsets, inputs as wildcards)
//! matches. Output lines: name, n, comma-separated starts. Small or very
//! common declarations are omitted: their matches are not distinctive.
#[allow(dead_code)]
#[path = "../src/source.rs"]
mod source;
use ncg22ncg2dlut_core::{NorGate, Wire};
use std::path::Path;

const MIN_GATES: usize = 32;
const MAX_HITS: usize = 8;

type Op = (u8, i64);
fn op(i: usize, w: Wire) -> Op {
    match w {
        Wire::Gate(k) => (0, i as i64 - k as i64),
        Wire::Constant(b) => (1, b as i64),
        Wire::Input(_) => (2, 0),
    }
}
fn pattern(gates: &[NorGate]) -> Vec<[Op; 2]> {
    gates
        .iter()
        .enumerate()
        .map(|(i, g)| [op(i, g.left), op(i, g.right)])
        .collect()
}
fn fits(part: [Op; 2], full: [Op; 2]) -> bool {
    (0..2).all(|s| part[s].0 == 2 || part[s] == full[s])
}

/// `::namespace::name` of every module and func, by a token scan.
fn declarations(text: &str) -> Vec<String> {
    let mut space = String::new();
    let mut out = Vec::new();
    let mut words = text.split(|c: char| c.is_whitespace() || c == '(' || c == ')');
    while let Some(w) = words.next() {
        let next = || words.clone().find(|s| !s.is_empty()).map(str::to_owned);
        match w {
            "namespace" => space = next().unwrap_or_default(),
            "module" | "func" => {
                if let Some(name) = next() {
                    out.push(format!("::{space}::{name}"));
                }
            }
            _ => {}
        }
    }
    out
}

fn main() -> Result<(), String> {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let [project, profile] = args.as_slice() else {
        return Err("usage: provenance PROJECT.toml PROFILE".into());
    };
    let path = Path::new(project);
    let (_, full) = source::read_profile(path, Some(profile))?;
    let whole = pattern(&full.net.gates);
    #[derive(serde::Deserialize)]
    struct Project {
        sources: Vec<String>,
    }
    let text = std::fs::read_to_string(path).map_err(|e| e.to_string())?;
    let config: Project = toml::from_str(&text).map_err(|e| e.to_string())?;
    let root = path.parent().ok_or("invalid project path")?;
    let texts = config
        .sources
        .iter()
        .map(|s| std::fs::read_to_string(root.join(s)).map_err(|e| format!("{s}: {e}")))
        .collect::<Result<Vec<_>, _>>()?;
    let refs: Vec<&str> = texts.iter().map(String::as_str).collect();
    let mut names: Vec<String> = texts.iter().flat_map(|t| declarations(t)).collect();
    names.dedup();
    println!("#total\t{}\t0", whole.len());
    for name in names {
        let Ok(m) = source::lower_vm(&refs, &name) else {
            continue;
        };
        let part = pattern(&m.net.gates);
        let n = part.len();
        if n < MIN_GATES || n > whole.len() {
            continue;
        }
        let anchor = (0..n).find(|&j| part[j] != [(2, 0); 2]).unwrap_or(0);
        let mut starts = Vec::new();
        for i in anchor..=whole.len() - (n - anchor) {
            let start = i - anchor;
            if fits(part[anchor], whole[i]) && (0..n).all(|j| fits(part[j], whole[start + j])) {
                starts.push(start);
                if starts.len() > MAX_HITS {
                    break;
                }
            }
        }
        if !starts.is_empty() && starts.len() <= MAX_HITS {
            let list: Vec<String> = starts.iter().map(usize::to_string).collect();
            println!("{name}\t{n}\t{}", list.join(","));
        }
    }
    Ok(())
}
