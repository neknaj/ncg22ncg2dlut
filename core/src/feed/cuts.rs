//! Priority cuts over the NOR DAG, before enforcing any call boundaries.
use super::{Cone, Netlist, Signal, Wire};
use alloc::{vec, vec::Vec};

#[derive(Clone)]
struct Cut {
    leaves: Vec<usize>,
    table: u16,
    flow: u64,
    depth: u32,
}
impl Cut {
    fn leaf(id: usize) -> Self {
        Self {
            leaves: vec![id],
            table: 2,
            flow: 0,
            depth: 0,
        }
    }
    fn extend(&self, vars: &[usize]) -> u16 {
        let mut mask = 0;
        let axes = [0xaaaau16, 0xcccc, 0xf0f0, 0xff00];
        let mut mapped = [0; 4];
        for (i, v) in self.leaves.iter().enumerate() {
            mapped[i] = axes[vars.iter().position(|x| x == v).unwrap()];
        }
        for j in 0..(1 << self.leaves.len()) {
            if self.table >> j & 1 == 0 {
                continue;
            }
            let mut row = u16::MAX;
            for (k, &axis) in mapped[..self.leaves.len()].iter().enumerate() {
                row &= if j >> k & 1 == 0 { !axis } else { axis };
            }
            mask |= row;
        }
        mask
    }
}

/// Keep the unit cut as an alternative at every source. A shared child
/// can thus be used as a wire or recomputed inside any parent LUT.
pub(super) fn map(net: &Netlist) -> (Vec<Cone>, Vec<Signal>) {
    let n = net.inputs;
    let end = n + net.gates.len();
    let id = |w| match w {
        Wire::Input(j) => j,
        Wire::Gate(j) => j + n,
        Wire::Constant(v) => end + usize::from(v),
    };
    let mut refs = vec![0u64; end + 2];
    for w in net
        .gates
        .iter()
        // NOR(x,x) consumes one routed signal at one destination.
        .flat_map(|g| core::iter::once(g.left).chain((g.left != g.right).then_some(g.right)))
        .chain(net.outputs.iter().copied())
    {
        refs[id(w)] += 1;
    }
    let mut all: Vec<Vec<Cut>> = (0..end + 2).map(|j| vec![Cut::leaf(j)]).collect();
    for v in 0..2 {
        all[end + v][0].leaves.clear();
        all[end + v][0].table = v as u16;
    }
    for (j, g) in net.gates.iter().enumerate() {
        let mut pool = Vec::<Cut>::new();
        for a in &all[id(g.left)] {
            for b in &all[id(g.right)] {
                let mut vars = a.leaves.clone();
                for &v in &b.leaves {
                    if !vars.contains(&v) {
                        vars.push(v);
                    }
                }
                if vars.len() > 4 {
                    continue;
                }
                vars.sort_unstable();
                if pool.iter().any(|c| c.leaves == vars) {
                    continue;
                }
                let table = !(a.extend(&vars) | b.extend(&vars));
                let mut flow = if vars.len() == 4 { 1536 } else { 1024 };
                let mut depth = 1;
                for &i in &vars {
                    let best = &all[i][0];
                    flow += best.flow / refs[i].max(1);
                    depth = depth.max(1 + best.depth);
                }
                pool.push(Cut {
                    leaves: vars,
                    table,
                    flow,
                    depth,
                });
            }
        }
        pool.sort_by_key(|c| (c.flow, c.depth, c.leaves.len()));
        pool.truncate(7);
        pool.push(Cut::leaf(n + j));
        all[n + j] = pool;
    }
    let mut live = vec![false; end + 2];
    for &w in &net.outputs {
        live[id(w)] = true;
    }
    for i in (n..end).rev() {
        if live[i] {
            for &s in &all[i][0].leaves {
                live[s] = true;
            }
        }
    }
    let mut remap: Vec<_> = (0..end).collect();
    let mut gates = Vec::new();
    for i in n..end {
        if !live[i] {
            continue;
        }
        let best = &all[i][0];
        remap[i] = n + gates.len();
        gates.push(Cone {
            origin: i - n,
            terms: best.leaves.iter().map(|&s| (remap[s], false)).collect(),
            table: Some(best.table),
        });
    }
    let out = net
        .outputs
        .iter()
        .map(|&w| match w {
            Wire::Constant(v) => (None, v),
            _ => (Some(remap[id(w)]), false),
        })
        .collect();
    (gates, out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{NorGate, Wire::*};

    #[test]
    fn parent_can_absorb_both_calls_or_keep_a_shared_output() {
        let nor = |left, right| NorGate { left, right };
        let mut net = Netlist {
            inputs: 5,
            gates: vec![
                nor(Input(0), Input(1)),
                nor(Input(2), Input(3)),
                nor(Gate(0), Gate(1)),
                nor(Gate(2), Input(4)),
            ],
            outputs: vec![Gate(3)],
        };
        let (cover, _) = map(&net);
        assert_eq!(cover.len(), 2);
        assert_eq!(cover[0].origin, 2);
        assert_eq!(cover[0].terms.len(), 4);
        net.outputs.push(Gate(0));
        let (shared, pins) = map(&net);
        assert_eq!(pins[1], (Some(5), false));
        assert_eq!(shared[0].origin, 0);
    }

    #[test]
    fn inversion_after_four_input_function_stays_in_one_cell() {
        let nor = |left, right| NorGate { left, right };
        let net = Netlist {
            inputs: 4,
            gates: vec![
                nor(Input(0), Input(1)),
                nor(Input(2), Input(3)),
                nor(Gate(0), Gate(1)),
                nor(Gate(2), Gate(2)),
            ],
            outputs: vec![Gate(3)],
        };
        let (cover, _) = map(&net);
        assert_eq!(cover.len(), 1);
        assert_eq!(cover[0].table, Some(0x111f));
    }
}
