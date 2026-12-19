//! Combinational bit slices. Each cell uses both horizontal edges in both
//! directions. An optional shared input propagates down the column.
use crate::{E, N, Netlist, S, W, Wire, compact::pack, route};
use alloc::{collections::BTreeMap, vec, vec::Vec};

#[derive(Debug)]
pub struct Slices {
    /// LUTs from top to bottom in a one-cell-wide grid.
    pub rows: Vec<u64>,
    /// Indexed by original input number. Each pair is (zero-based row, edge mask).
    pub inputs: Vec<(u32, u8)>,
    /// Indexed by original output number, with the same port convention.
    pub outputs: Vec<(u32, u8)>,
    /// Hold the entire input vector for this many ticks before sampling.
    pub ticks: u32,
}

// At most three distinct input wires can reach any slice. Keeping the truth
// table at each gate avoids re-evaluating the whole circuit for every slice.
#[derive(Clone, Copy)]
struct Cone {
    ids: [usize; 3],
    table: u8,
}
const NONE: usize = usize::MAX;
impl Cone {
    fn read(w: Wire, gates: &[Option<Self>]) -> Option<Self> {
        match w {
            Wire::Gate(i) => gates[i],
            Wire::Input(i) => Some(Self {
                ids: [i, NONE, NONE],
                table: 0xaa,
            }),
            Wire::Constant(b) => Some(Self {
                ids: [NONE; 3],
                table: if b { 255 } else { 0 },
            }),
        }
    }
    fn eval(self, high: impl Fn(usize) -> bool) -> bool {
        let mut idx = 0;
        for (i, id) in self.ids.into_iter().enumerate() {
            if id != NONE && high(id) {
                idx |= 1usize << i;
            }
        }
        (self.table >> idx) & 1 != 0
    }
    fn nor(self, other: Self) -> Option<Self> {
        let mut ids = self.ids;
        for id in other.ids {
            if id != NONE && !ids.contains(&id) {
                *ids.iter_mut().find(|v| **v == NONE)? = id;
            }
        }
        let mut table = 0;
        for word in 0..8 {
            let high = |id| {
                ids.iter()
                    .enumerate()
                    .any(|(i, &v)| id == v && word & (1 << i) != 0)
            };
            if !(self.eval(high) || other.eval(high)) {
                table |= 1 << word;
            }
        }
        Some(Self { ids, table })
    }
}

/// Detect disjoint groups of at most two local inputs and outputs, optionally
/// sharing one additional input. Reject feedback and unordered gate lists.
pub fn function(net: &Netlist) -> Option<Slices> {
    net.layout().ok()?;
    if net.outputs.is_empty() || net.inputs > net.outputs.len().saturating_mul(2).saturating_add(1)
    {
        return None;
    }
    let mut gates = Vec::with_capacity(net.gates.len());
    for (i, g) in net.gates.iter().enumerate() {
        if [g.left, g.right]
            .iter()
            .any(|w| matches!(w, Wire::Gate(j) if *j >= i))
        {
            return None;
        }
        gates.push(Cone::read(g.left, &gates).and_then(|l| l.nor(Cone::read(g.right, &gates)?)));
    }
    let cones = net
        .outputs
        .iter()
        .map(|&w| Cone::read(w, &gates))
        .collect::<Option<Vec<_>>>()?;
    if let Some(layout) = place(net.inputs, &cones, NONE) {
        return Some(layout);
    }
    // A shared bit must occur in every three-input cone. For two-input
    // designs try the most widely used input (e.g. a word enable).
    if let Some(c) = cones.iter().find(|c| !c.ids.contains(&NONE)) {
        return c.ids.iter().find_map(|&id| place(net.inputs, &cones, id));
    }
    let mut counts = BTreeMap::new();
    for id in cones.iter().flat_map(|c| c.ids).filter(|&id| id != NONE) {
        *counts.entry(id).or_insert(0usize) += 1;
    }
    let (&id, _) = counts.iter().max_by_key(|(_, count)| **count)?;
    place(net.inputs, &cones, id)
}

fn place(n: usize, cones: &[Cone], shared: usize) -> Option<Slices> {
    let mut inputs = vec![(0, 0); n];
    if shared != NONE {
        inputs[shared] = (0, N);
    }
    let mut outputs = vec![(0, 0); cones.len()];
    let mut groups: Vec<[Option<Cone>; 2]> = Vec::new();
    // Place constrained pairs first. Reserve room for repeated singleton
    // outputs before packing unrelated unary functions into a single cell.
    let mut uses = vec![0usize; n];
    for cone in cones {
        for id in cone.ids {
            if id != NONE && id != shared {
                uses[id] += 1;
            }
        }
    }
    let mut used = Vec::new();
    for phase in (0..=3).rev() {
        let mut free = 0;
        for (out, &cone) in cones.iter().enumerate() {
            let local = || {
                cone.ids
                    .into_iter()
                    .filter(|&id| id != shared && id != NONE)
            };
            let class = match local().count() {
                0 => 0,
                1 if uses[local().next()?] == 1 => 1,
                1 => 2,
                2 => 3,
                _ => return None,
            };
            if class != phase {
                continue;
            }
            let y = if let Some(id) = local().find(|&id| inputs[id].1 != 0) {
                inputs[id].0 as usize
            } else {
                if phase < 2 {
                    while free < groups.len()
                        && (groups[free][1].is_some() || (phase == 1 && used[free] == (W | E)))
                    {
                        free += 1;
                    }
                }
                if phase >= 2 || free == groups.len() {
                    groups.push([None; 2]);
                    used.push(0u8);
                    groups.len() - 1
                } else {
                    free
                }
            };
            let slot = groups[y].iter().position(Option::is_none)?;
            for id in local() {
                if inputs[id].1 == 0 {
                    let mask = [W, E].into_iter().find(|m| used[y] & m == 0)?;
                    used[y] |= mask;
                    inputs[id] = (y as u32, mask);
                } else if inputs[id].0 != y as u32 {
                    return None;
                }
            }
            groups[y][slot] = Some(cone);
            outputs[out] = (y as u32, [W, E][slot]);
        }
    }
    let mut spare = 0;
    for port in &mut inputs {
        if port.1 == 0 {
            while spare < used.len() && used[spare] & (W | E) == W | E {
                spare += 1;
            }
            let mask = if *used.get(spare)? & W == 0 { W } else { E };
            used[spare] |= mask;
            *port = (spare as u32, mask);
        }
    }
    let ticks = if shared == NONE {
        1
    } else {
        groups.len() as u32
    };
    let rows = groups
        .into_iter()
        .map(|group| {
            pack(|word| {
                let mut out = if shared == NONE { 0 } else { route(word, N, S) };
                for (i, cone) in group.into_iter().enumerate() {
                    if cone.is_some_and(|c| c.eval(|id| word & inputs[id].1 != 0)) {
                        out |= [W, E][i];
                    }
                }
                out
            })
        })
        .collect();
    Some(Slices {
        rows,
        inputs,
        outputs,
        ticks,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::NorGate;
    fn nor(net: &mut Netlist, left: Wire, right: Wire) -> Wire {
        net.gates.push(NorGate { left, right });
        Wire::Gate(net.gates.len() - 1)
    }
    fn simulate(layout: &Slices, word: usize) -> usize {
        let mut cells = vec![0u8; layout.rows.len()];
        for _ in 0..layout.ticks {
            let mut north = 0;
            for (y, cell) in cells.iter_mut().enumerate() {
                let mut input = north;
                for (i, &(row, mask)) in layout.inputs.iter().enumerate() {
                    if row as usize == y && (word >> i) & 1 != 0 {
                        input |= mask;
                    }
                }
                north = route(*cell, S, N);
                *cell = ((layout.rows[y] >> (4 * input)) & 15) as u8;
            }
        }
        layout
            .outputs
            .iter()
            .enumerate()
            .fold(0, |out, (i, &(row, mask))| {
                out | (usize::from(cells[row as usize] & mask != 0) << i)
            })
    }

    #[test]
    fn and_xor_pairs() {
        let mut net = Netlist {
            inputs: 8,
            gates: vec![],
            outputs: vec![],
        };
        let mut parity = Vec::new();
        for i in 0..4 {
            let (a, b) = (Wire::Input(i), Wire::Input(i + 4));
            let na = nor(&mut net, a, a);
            let nb = nor(&mut net, b, b);
            let both = nor(&mut net, na, nb);
            let neither = nor(&mut net, a, b);
            net.outputs.push(both);
            parity.push(nor(&mut net, both, neither));
        }
        net.outputs.extend(parity);
        let s = function(&net).unwrap();
        assert_eq!((s.rows.len(), s.ticks), (4, 1));
        for word in 0..256 {
            let (a, b) = (word & 15, word >> 4);
            assert_eq!(simulate(&s, word), (a & b) | ((a ^ b) << 4));
        }
    }

    #[test]
    fn shared_mux_select() {
        let mut net = Netlist {
            inputs: 9,
            gates: vec![],
            outputs: vec![],
        };
        let sel = Wire::Input(0);
        let inv = nor(&mut net, sel, sel);
        for i in 0..4 {
            let a = nor(&mut net, Wire::Input(i + 1), sel);
            let b = nor(&mut net, Wire::Input(i + 5), inv);
            let out = nor(&mut net, a, b);
            net.outputs.push(out);
        }
        let s = function(&net).unwrap();
        assert_eq!((s.rows.len(), s.ticks), (4, 4));
        for word in 0..512 {
            assert_eq!(
                simulate(&s, word),
                (word >> if word & 1 == 0 { 1 } else { 5 }) & 15
            );
        }
    }
}
