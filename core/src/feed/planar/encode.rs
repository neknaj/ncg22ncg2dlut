//! Factor repeated control inputs out of small multi-level logic cones.
use super::super::{Cone, Signal};
use alloc::{collections::BTreeMap, vec, vec::Vec};

const AXES: [u64; 6] = [
    0xaaaa_aaaa_aaaa_aaaa,
    0xcccc_cccc_cccc_cccc,
    0xf0f0_f0f0_f0f0_f0f0,
    0xff00_ff00_ff00_ff00,
    0xffff_0000_ffff_0000,
    0xffff_ffff_0000_0000,
];

fn evaluate(g: &Cone, mut value: impl FnMut(usize) -> u64) -> u64 {
    let mut terms = [0; 4];
    for (v, &(s, _)) in terms.iter_mut().zip(&g.terms) {
        *v = value(s);
    }
    let mut result = 0;
    for row in 0..1 << g.terms.len() {
        if g.table.unwrap() >> row & 1 == 0 {
            continue;
        }
        let mut mask = !0;
        for (k, &v) in terms[..g.terms.len()].iter().enumerate() {
            mask &= if row >> k & 1 == 1 { v } else { !v };
        }
        result |= mask;
    }
    result
}

// One bit per boundary assignment. Propagate possible 0/1 values through
// nearby LUTs in both directions. Only eliminate rows with a contradiction.
// Stopping early keeps extra rows, which is conservative for equivalence.
fn feasible(n: usize, gates: &[Cone], pins: &[usize]) -> u64 {
    let mut wires = pins.to_vec();
    let mut relations = Vec::new();
    let mut first = 0;
    for _ in 0..2 {
        let end = wires.len();
        for p in first..end {
            let Some(i) = wires[p].checked_sub(n) else {
                continue;
            };
            let g = &gates[i];
            let mut indices = vec![p];
            for &(s, _) in &g.terms {
                let k = wires.iter().position(|&x| x == s).unwrap_or_else(|| {
                    wires.push(s);
                    wires.len() - 1
                });
                indices.push(k);
            }
            relations.push((indices, g.table.unwrap()));
        }
        first = end;
    }
    let mut allowed = vec![[u64::MAX; 2]; wires.len()];
    for (p, a) in allowed[..pins.len()].iter_mut().enumerate() {
        *a = [!AXES[p], AXES[p]];
    }
    for _ in 0..3 {
        for (indices, t) in &relations {
            let mut next = [[0u64; 2]; 5];
            for row in 0..1usize << (indices.len() - 1) {
                let bits = row * 2 + usize::from(t >> row & 1);
                let mut mask = !0;
                for (k, &p) in indices.iter().enumerate() {
                    mask &= allowed[p][bits >> k & 1];
                }
                for (k, a) in next[..indices.len()].iter_mut().enumerate() {
                    a[bits >> k & 1] |= mask;
                }
            }
            for (&p, a) in indices.iter().zip(next) {
                allowed[p] = a;
            }
        }
    }
    allowed.iter().fold(!0, |m, a| m & (a[0] | a[1]))
}

#[derive(PartialEq, Eq, PartialOrd, Ord, Clone, Copy)]
struct Key {
    controls: [usize; 3],
    codes: [u16; 2],
}
struct Rewrite {
    key: Key,
    data: [usize; 2],
    table: u16,
}

// Assign a two-bit code to each distinct cofactor of the three controls.
fn factor(controls: [usize; 3], data: &[usize], truth: u64, valid: u64) -> Option<Rewrite> {
    for a in 0..data.len() {
        'pair: for b in a + 1..data.len() {
            let mut functions = Vec::new();
            let mut codes = [0u16; 2];
            for c in 0..8 {
                let mut seen = [0u8; 2];
                for d in 0..1usize << data.len() {
                    let row = c + 8 * d;
                    if valid >> row & 1 == 0 {
                        continue;
                    }
                    let x = (d >> a & 1) + 2 * (d >> b & 1);
                    seen[(truth >> row & 1) as usize] |= 1 << x;
                }
                if seen[0] & seen[1] != 0 {
                    continue 'pair;
                }
                // Unreachable control combinations may reuse code zero.
                if seen == [0, 0] {
                    continue;
                }
                let code = functions
                    .iter()
                    .position(|&f| f == seen[1])
                    .unwrap_or_else(|| {
                        functions.push(seen[1]);
                        functions.len() - 1
                    });
                if code > 3 {
                    continue 'pair;
                }
                for (k, bits) in codes.iter_mut().enumerate() {
                    *bits |= (((code >> k) & 1) as u16) << c;
                }
            }
            let table = functions
                .iter()
                .rev()
                .fold(0u16, |v, &f| (v << 4) | u16::from(f));
            return Some(Rewrite {
                key: Key {
                    controls,
                    codes: codes.map(|t| t | (t << 8)),
                },
                data: [data[a], data[b]],
                table,
            });
        }
    }
    None
}

pub(super) fn encode(n: usize, gates: &mut Vec<Cone>, outputs: &mut [Signal]) -> usize {
    let mut uses = vec![0; n + gates.len()];
    for g in gates.iter() {
        for &(s, _) in &g.terms {
            uses[s] += 1;
        }
    }
    for &(s, _) in outputs.iter() {
        if let Some(i) = s {
            uses[i] += 1;
        }
    }
    let mut candidates = Vec::new();
    let mut counts = BTreeMap::new();
    for (j, g) in gates.iter().enumerate() {
        let mut pins = Vec::new();
        for &(s, _) in &g.terms {
            if s >= n && uses[s] == 1 {
                pins.extend(gates[s - n].terms.iter().map(|x| x.0));
            } else {
                pins.push(s);
            }
        }
        pins.sort_unstable();
        pins.dedup();
        if !(5..=6).contains(&pins.len()) {
            continue;
        }
        let mut choices = Vec::new();
        for a in 0..pins.len() {
            for b in a + 1..pins.len() {
                for c in b + 1..pins.len() {
                    let key = [pins[a], pins[b], pins[c]];
                    if key.iter().all(|&s| uses[s] >= 4) {
                        *counts.entry(key).or_insert(0usize) += 1;
                        choices.push(key);
                    }
                }
            }
        }
        if !choices.is_empty() {
            candidates.push((j, pins, choices));
        }
    }
    let mut groups = BTreeMap::new();
    let mut edits = BTreeMap::new();
    for (j, pins, choices) in candidates {
        for controls in choices {
            if counts[&controls] < 4 {
                continue;
            }
            let data: Vec<_> = pins
                .iter()
                .copied()
                .filter(|s| !controls.contains(s))
                .collect();
            let all: Vec<_> = controls.iter().chain(&data).copied().collect();
            let axis = |s| all.iter().position(|&v| v == s).map(|i| AXES[i]);
            let truth = evaluate(&gates[j], |s| {
                axis(s).unwrap_or_else(|| evaluate(&gates[s - n], |x| axis(x).unwrap()))
            });
            let valid = if data.len() == 3 {
                feasible(n, gates, &all)
            } else {
                !0
            };
            if let Some(edit) = factor(controls, &data, truth, valid) {
                groups
                    .entry(edit.key)
                    .or_insert_with(Vec::new)
                    .push((j, edit));
            }
        }
    }
    let mut groups: Vec<_> = groups.into_values().collect();
    groups.sort_by_key(|v| core::cmp::Reverse(v.len()));
    for group in groups {
        if group.iter().filter(|(j, _)| !edits.contains_key(j)).count() >= 4 {
            for (j, edit) in group {
                edits.entry(j).or_insert(edit);
            }
        }
    }
    if edits.is_empty() {
        return 0;
    }
    let mut ids: Vec<_> = (0..n).collect();
    let mut shared = BTreeMap::new();
    for (j, mut g) in core::mem::take(gates).into_iter().enumerate() {
        if let Some(edit) = edits.get(&j) {
            let code = shared.entry(edit.key).or_insert_with(|| {
                edit.key.codes.map(|table| {
                    let id = n + gates.len();
                    gates.push(Cone {
                        origin: g.origin,
                        terms: edit.key.controls.iter().map(|&s| (ids[s], false)).collect(),
                        table: Some(table),
                    });
                    id
                })
            });
            g.terms = vec![
                (ids[edit.data[0]], false),
                (ids[edit.data[1]], false),
                (code[0], false),
                (code[1], false),
            ];
            g.table = Some(edit.table);
            // Reuse the data producer's placement group. The encoder is
            // shared across many lanes and makes a poor spatial anchor.
            if let Some(parent) = g.terms[..2]
                .iter()
                .rev()
                .find_map(|(i, _)| i.checked_sub(n))
            {
                g.origin = gates[parent].origin;
            }
        } else {
            for (s, _) in &mut g.terms {
                *s = ids[*s];
            }
        }
        ids.push(n + gates.len());
        gates.push(g);
    }
    for (s, _) in outputs.iter_mut() {
        *s = s.map(|x| ids[x]);
    }
    super::distribute::simplify(n, gates, outputs);
    edits.len()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cone(inputs: &[usize], table: u16) -> Cone {
        Cone {
            origin: 0,
            terms: inputs.iter().map(|&i| (i, false)).collect(),
            table: Some(table),
        }
    }

    fn run(gates: &[Cone], out: &[Signal], pattern: usize) -> Vec<bool> {
        let mut values: Vec<_> = (0..15).map(|i| pattern >> i & 1).collect();
        for g in gates {
            let addr: usize = g
                .terms
                .iter()
                .enumerate()
                .map(|(k, &(i, _))| values[i] << k)
                .sum();
            values.push(usize::from(g.table.unwrap() >> addr & 1));
        }
        out.iter()
            .map(|&(s, inv)| inv ^ s.is_some_and(|i| values[i] == 1))
            .collect()
    }

    #[test]
    fn conditional_aliases_and_shared_encoder() {
        // On c, operand and immediate agree. Otherwise the third
        // data wire must remain independent of the other two.
        let mut gates = Vec::new();
        let mut out = Vec::new();
        for a in (3..15).step_by(3) {
            let b = 15 + gates.len();
            gates.push(cone(&[2, a + 2, a + 1], 0xe4e4));
            gates.push(cone(&[a, 0, 1, b], 0x47df));
            gates.push(cone(&[a, a + 1], 0x6666));
            gates.push(cone(&[2, b + 2, b + 1], 0x7272));
            out.extend([(Some(b), false), (Some(b + 3), false)]);
        }
        let old = gates.clone();
        let old_out = out.clone();
        assert_eq!(encode(15, &mut gates, &mut out), 4);
        assert_eq!(gates.len(), 10);
        for pattern in 0..32768 {
            assert_eq!(run(&old, &old_out, pattern), run(&gates, &out, pattern));
        }
    }

    #[test]
    fn independent_inputs_cannot_be_assumed_equal() {
        let t = (AXES[3] & AXES[4]) ^ AXES[5];
        assert!(factor([0, 1, 2], &[3, 4, 5], t, !0).is_none());
    }
}
