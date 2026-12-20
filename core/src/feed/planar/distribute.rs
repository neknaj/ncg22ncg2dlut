use super::super::{Cone, Signal};
use alloc::{vec, vec::Vec};

// Specialize downstream LUTs at compile time, keeping exported constants
// as physical drivers. Remove dead cones after support reduction.
pub(super) fn simplify(n: usize, gates: &mut Vec<Cone>, outputs: &mut [Signal]) {
    let mut constants = vec![None; n];
    for g in gates.iter_mut() {
        let mut t = g.table.unwrap();
        for k in (0..g.terms.len()).rev() {
            let b = 1usize << k;
            let fixed = constants[g.terms[k].0];
            let low = [0x5555, 0x3333, 0x0f0f, 0x00ff][k];
            if fixed.is_none() && (t ^ (t >> b)) & low != 0 {
                continue;
            }
            g.terms.remove(k);
            let mut next = 0;
            for i in 0..16 {
                let j =
                    (i & (b - 1)) | ((i & !(b - 1)) << 1) | if fixed == Some(true) { b } else { 0 };
                next |= ((t >> (j & 15)) & 1) << i;
            }
            t = next;
        }
        g.table = Some(t);
        constants.push(g.terms.is_empty().then_some(t & 1 != 0));
    }
    let mut live = vec![false; constants.len()];
    for &(s, _) in outputs.iter() {
        if let Some(i) = s {
            live[i] = true;
        }
    }
    for (j, g) in gates.iter().enumerate().rev() {
        if live[n + j] {
            for &(i, _) in &g.terms {
                live[i] = true;
            }
        }
    }
    let mut remap: Vec<_> = (0..live.len()).collect();
    let mut old = n;
    let mut new = n;
    gates.retain_mut(|g| {
        let keep = live[old];
        if keep {
            remap[old] = new;
            new += 1;
            for (i, _) in &mut g.terms {
                *i = remap[*i];
            }
        }
        old += 1;
        keep
    });
    for (s, _) in outputs {
        *s = s.map(|i| remap[i]);
    }
}

// A shared selector separates two data signals if, for each selector
// value, the output is independent of at least one of them.
fn separates(t: u16, control: usize, a: usize, b: usize) -> bool {
    let masks = [0xaaaa, 0xcccc, 0xf0f0, 0xff00];
    let depends = |k: usize, side: u16| (t ^ (t >> (1usize << k))) & !masks[k] & side != 0;
    let m = masks[control];
    (!depends(a, m) && !depends(b, !m)) || (!depends(b, m) && !depends(a, !m))
}

fn fanout(n: usize, gates: &[Cone], outputs: &[Signal]) -> Vec<usize> {
    let mut uses = vec![0; n + gates.len()];
    for g in gates {
        for &(i, _) in &g.terms {
            uses[i] += 1;
        }
    }
    for &(s, _) in outputs {
        if let Some(i) = s {
            uses[i] += 1;
        }
    }
    uses
}

const AXIS: [u16; 4] = [0xaaaa, 0xcccc, 0xf0f0, 0xff00];

// Compute each selected contribution at its producer. Fuse the OR with
// the other producer, so only the partial result crosses the data path.
pub(super) fn fuse(n: usize, gates: &mut [Cone], outputs: &[Signal]) -> usize {
    let uses = fanout(n, gates, outputs);
    let mut count = 0;
    for j in 0..gates.len() {
        let (before, rest) = gates.split_at_mut(j);
        let g = &mut rest[0];
        if g.terms.len() != 3 {
            continue;
        }
        let t = g.table.unwrap();
        for (k, &axis) in AXIS[..3].iter().enumerate() {
            let ctrl = g.terms[k].0;
            let a = (k + 1) % 3;
            let b = (k + 2) % 3;
            if uses[ctrl] < 4 || !separates(t, k, a, b) {
                continue;
            }
            let x = g.terms[a].0;
            let y = g.terms[b].0;
            if x < n || y < n || uses[x] != 1 || uses[y] != 1 || ctrl >= x.min(y) {
                continue;
            }
            let mask = if (t ^ (t >> (1 << a))) & !AXIS[a] & axis != 0 {
                axis
            } else {
                !axis
            };
            let ix = (t & mask & !AXIS[a]) != 0;
            let iy = (t & !mask & !AXIS[b]) != 0;
            // Exact check also excludes conditional constants.
            let polarity = |inv| if inv { u16::MAX } else { 0 };
            if t != ((AXIS[a] ^ polarity(ix)) & mask | (AXIS[b] ^ polarity(iy)) & !mask) {
                continue;
            }
            let mut left = before[x - n].clone();
            let mut right = before[y - n].clone();
            let enable = |p: &mut Cone, high: bool, inv: bool| {
                let pin = p
                    .terms
                    .iter()
                    .position(|v| v.0 == ctrl)
                    .unwrap_or(p.terms.len());
                if pin >= 4 {
                    return false;
                }
                if pin == p.terms.len() {
                    p.terms.push((ctrl, false));
                }
                p.table = Some((p.table.unwrap() ^ polarity(inv)) & (AXIS[pin] ^ polarity(!high)));
                true
            };
            if !enable(&mut left, mask == axis, ix) || !enable(&mut right, mask != axis, iy) {
                continue;
            }
            let (driver, merge, source) =
                if right.terms.len() < 4 && (left.terms.len() == 4 || y > x) {
                    (left, right, x)
                } else if left.terms.len() < 4 {
                    (right, left, y)
                } else {
                    continue;
                };
            before[source - n] = driver;
            g.origin = merge.origin;
            g.terms = merge.terms;
            g.table = Some(merge.table.unwrap() | AXIS[g.terms.len()]);
            g.terms.push((source, false));
            count += 1;
            break;
        }
    }
    count
}

pub(super) fn distribute(
    n: usize,
    gates: &[Cone],
    outputs: &[Signal],
    cells: &mut Vec<Cone>,
    ids: &mut [usize],
) {
    let uses = fanout(n, gates, outputs);
    let mut owners = vec![0; cells.len()];
    for &id in ids.iter() {
        owners[id] += 1;
    }
    for (j, g) in gates.iter().enumerate() {
        if owners[ids[j]] != 1 {
            continue;
        }
        let mut best = None;
        for (k, &(ctrl, _)) in g.terms.iter().enumerate() {
            if uses[ctrl] < 4 {
                continue;
            }
            for (a, &(src, _)) in g.terms.iter().enumerate() {
                if a == k || src < n || uses[src] != 1 {
                    continue;
                }
                if (0..g.terms.len())
                    .any(|b| b != a && b != k && separates(g.table.unwrap(), k, a, b))
                {
                    let anchor = cells[ids[src - n]].origin;
                    best = Some(best.map_or(anchor, |v: usize| v.max(anchor)));
                }
            }
        }
        if let Some(anchor) = best {
            cells[ids[j]].origin = anchor;
        }
    }
    // Put a single-use enabled tap at its consumer. Raw data can then
    // reach many taps on one tree. Keep shared cells and exports intact.
    for (j, g) in gates.iter().enumerate().rev() {
        for &(src, _) in &g.terms {
            if src < n || uses[src] != 1 || owners[ids[src - n]] != 1 {
                continue;
            }
            let tap = &gates[src - n];
            if tap.terms.len() != 2 || !matches!((tap.table.unwrap() & 15).count_ones(), 1 | 3) {
                continue;
            }
            let a = uses[tap.terms[0].0];
            let b = uses[tap.terms[1].0];
            if a.min(b) >= 2 && a.max(b) >= 4 {
                cells[ids[src - n]].origin = cells[ids[j]].origin;
            }
        }
    }
    // Keep the logical DAG topological. Only the physical slots change order.
    let mut order: Vec<_> = (0..cells.len()).collect();
    order.sort_by_key(|&i| cells[i].origin);
    let mut inverse = vec![0; cells.len()];
    for (j, &i) in order.iter().enumerate() {
        inverse[i] = j;
    }
    for id in ids {
        *id = inverse[*id];
    }
    *cells = order.into_iter().map(|i| cells[i].clone()).collect();
}

#[cfg(test)]
mod tests {
    use super::*;

    fn gate(origin: usize, table: u16, inputs: &[usize]) -> Cone {
        Cone {
            origin,
            terms: inputs.iter().map(|&i| (i, false)).collect(),
            table: Some(table),
        }
    }

    #[test]
    fn constants_at_every_pin_preserve_truth_table_and_exports() {
        for bit in 0..4 {
            for high in [false, true] {
                let mut pins = vec![0, 1, 2];
                pins.insert(bit, 3);
                let mut gates = vec![
                    gate(0, if high { 0xffff } else { 0 }, &[0]),
                    gate(1, 0x6996, &pins),
                ];
                let mut outputs = [(Some(4), false), (Some(3), false)];
                simplify(3, &mut gates, &mut outputs);
                assert!(gates[0].terms.is_empty());
                assert_eq!(gates[1].terms.len(), 3);
                for i in 0u32..8 {
                    assert_eq!(
                        (gates[1].table.unwrap() >> i) & 1,
                        ((i.count_ones() as u16) & 1) ^ high as u16
                    );
                }
            }
        }
    }

    #[test]
    fn dead_constant_removed_and_signal_renumbered() {
        let mut gates = vec![
            gate(0, 0, &[0]),
            gate(1, 0x6666, &[0, 1]),
            gate(2, 0xeeee, &[2, 3]),
        ];
        let mut outputs = [(Some(4), false)];
        simplify(2, &mut gates, &mut outputs);
        assert_eq!(gates.len(), 2);
        assert_eq!(outputs[0].0, Some(3));
        assert_eq!(gates[1].terms, [(2, false)]);
        assert_eq!(gates[1].table, Some(0xaaaa));
    }

    #[test]
    fn selector_polarities_and_control_positions() {
        for ctrl in 0..3 {
            for inv in 0..8 {
                let mut pins = vec![4, 5];
                pins.insert(ctrl, 0);
                let mut table = 0;
                for i in 0..16 {
                    let read = |pin| (i >> pins.iter().position(|&p| p == pin).unwrap()) & 1usize;
                    let bit = if read(0) == inv & 1 {
                        read(4) ^ (inv >> 1 & 1)
                    } else {
                        read(5) ^ (inv >> 2 & 1)
                    };
                    table |= (bit as u16) << i;
                }
                let mut gates = vec![
                    gate(0, 0x6666, &[1, 2]),
                    gate(1, 0x8888, &[2, 3]),
                    gate(2, table, &pins),
                ];
                let mut outputs = [
                    (Some(6), false),
                    (Some(0), false),
                    (Some(0), false),
                    (Some(0), false),
                ];
                assert_eq!(fuse(4, &mut gates, &outputs), 1);
                simplify(4, &mut gates, &mut outputs);
                assert_eq!(gates.len(), 2);
                for pattern in 0..16usize {
                    let mut values: Vec<_> = (0..4).map(|i| pattern >> i & 1).collect();
                    let left = values[1] ^ values[2];
                    let right = values[2] & values[3];
                    let expected = if values[0] == inv & 1 {
                        left ^ (inv >> 1 & 1)
                    } else {
                        right ^ (inv >> 2 & 1)
                    };
                    for g in &gates {
                        let addr: usize = g
                            .terms
                            .iter()
                            .enumerate()
                            .map(|(k, &(s, _))| values[s] << k)
                            .sum();
                        values.push(usize::from(g.table.unwrap() >> addr & 1));
                    }
                    assert_eq!(values[outputs[0].0.unwrap()], expected);
                }
            }
        }
    }

    #[test]
    fn shared_producer_is_preserved() {
        let mut gates = vec![
            gate(0, 0x6666, &[1, 2]),
            gate(1, 0x8888, &[2, 3]),
            gate(2, 0xe4e4, &[0, 4, 5]),
        ];
        let outputs = [
            (Some(6), false),
            (Some(4), false),
            (Some(0), false),
            (Some(0), false),
            (Some(0), false),
        ];
        assert_eq!(fuse(4, &mut gates, &outputs), 0);
    }

    #[test]
    fn distributed_selection_keeps_logical_order_and_ignores_parity() {
        assert!(separates(0xe4e4, 0, 1, 2));
        assert!(!separates(0x9696, 0, 1, 2));
        let mut gates = Vec::new();
        for i in 0..4 {
            gates.push(gate(i, 0x6666, &[1 + i, 5 + i]));
        }
        for i in 0..4 {
            gates.push(gate(i + 4, 0xe4e4, &[0, 9 + i, 5 + i]));
        }
        let mut cells = gates.clone();
        let mut ids: Vec<_> = (0..8).collect();
        distribute(9, &gates, &[], &mut cells, &mut ids);
        assert_eq!(ids, [0, 2, 4, 6, 1, 3, 5, 7]);
        for (j, &id) in ids.iter().enumerate() {
            assert_eq!(cells[id].terms, gates[j].terms);
        }
    }
}
