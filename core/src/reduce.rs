//! Reduce a synchronous NOR network with all gate outputs initially LOW.
//! Equivalence means identical values at *every* tick, including reset.
use crate::{Error, Netlist, NorGate, Wire};
use alloc::{collections::BTreeMap, vec, vec::Vec};

struct Partition {
    blocks: Vec<Vec<usize>>,
    class: Vec<usize>,
    position: Vec<usize>,
    pending: Vec<bool>,
    work: Vec<usize>,
}

impl Partition {
    fn push(&mut self, members: Vec<usize>) -> usize {
        let id = self.blocks.len();
        for (pos, &g) in members.iter().enumerate() {
            self.class[g] = id;
            self.position[g] = pos;
        }
        self.blocks.push(members);
        self.pending.push(false);
        id
    }

    fn schedule(&mut self, id: usize) {
        self.pending[id] = true;
        self.work.push(id);
    }

    fn split(&mut self, id: usize, subset: Vec<usize>) {
        let rest = &mut self.blocks[id];
        if rest.len() == subset.len() {
            return;
        }
        for &g in &subset {
            let pos = self.position[g];
            rest.swap_remove(pos);
            if pos < rest.len() {
                self.position[rest[pos]] = pos;
            }
        }
        // If the original count is already known, the count for one half
        // determines the other. Schedule only the smaller half in that case.
        let use_new = self.pending[id] || subset.len() <= rest.len();
        let new = self.push(subset);
        self.schedule(if use_new { new } else { id });
    }
}

/// Keep the observable cone and quotient by equality of unordered NOR operands.
/// A NOR with a HIGH operand is LOW from reset. A NOR of two LOW operands
/// must remain clocked: replacing it by HIGH would change tick zero.
pub fn reduce(net: &Netlist) -> Result<Netlist, Error> {
    quotient(net, false).map(|(n, _)| n)
}

/// `reduce`, plus for each reduced gate the smallest source gate it merges.
pub fn reduce_with_origins(net: &Netlist) -> Result<(Netlist, Vec<usize>), Error> {
    quotient(net, false)
}

/// Choose a synchronous gate order using actual track allocation.
/// All outputs (including storage drives) retain their original indices.
pub fn for_layout(net: &Netlist) -> Result<Netlist, Error> {
    quotient(net, true).map(|(n, _)| n)
}

fn quotient(net: &Netlist, optimize: bool) -> Result<(Netlist, Vec<usize>), Error> {
    let n = net.gates.len();
    let mut low = vec![false; n];
    let check = |wire| match wire {
        Wire::Input(i) if i >= net.inputs => Err(Error::InvalidWire(wire)),
        Wire::Gate(i) if i >= n => Err(Error::InvalidWire(wire)),
        _ => Ok(()),
    };
    for (i, g) in net.gates.iter().enumerate() {
        check(g.left)?;
        check(g.right)?;
        low[i] = [g.left, g.right].contains(&Wire::Constant(true));
    }
    let simplify = |wire| match wire {
        Wire::Gate(i) if low[i] => Wire::Constant(false),
        _ => wire,
    };
    let operands = |i: usize| {
        let g = net.gates[i];
        match (simplify(g.left), simplify(g.right)) {
            (Wire::Constant(false), x) | (x, Wire::Constant(false)) => [x, x],
            (a, b) => [a, b],
        }
    };
    let mut stack = Vec::new();
    for &wire in &net.outputs {
        check(wire)?;
        stack.push(simplify(wire));
    }
    let mut live = vec![false; n];
    let mut users = vec![Vec::new(); n];
    let mut groups = BTreeMap::<_, Vec<usize>>::new();
    while let Some(wire) = stack.pop() {
        let Wire::Gate(i) = wire else { continue };
        if live[i] {
            continue;
        }
        live[i] = true;
        // External inputs remain distinct. Gate identities start undistinguished.
        let mut key = operands(i).map(|x| match x {
            Wire::Gate(j) => {
                users[j].push(i);
                stack.push(x);
                (0, 0)
            }
            Wire::Input(j) => (1, j),
            Wire::Constant(v) => (2, usize::from(v)),
        });
        key.sort_unstable();
        groups.entry(key).or_default().push(i);
    }

    let mut p = Partition {
        blocks: Vec::new(),
        class: vec![0; n],
        position: vec![0; n],
        pending: Vec::new(),
        work: Vec::new(),
    };
    for members in groups.into_values() {
        let id = p.push(members);
        p.schedule(id);
    }
    // Split each affected class by the number of operands in the splitter.
    // Collect counts before mutating blocks: feedback can split the splitter.
    let mut counts = vec![0u8; n];
    let mut touched = Vec::new();
    while let Some(id) = p.work.pop() {
        p.pending[id] = false;
        for &g in &p.blocks[id] {
            for &user in &users[g] {
                if counts[user] == 0 {
                    touched.push(user);
                }
                counts[user] += 1;
            }
        }
        let mut cuts = BTreeMap::<_, Vec<usize>>::new();
        for g in touched.drain(..) {
            cuts.entry((p.class[g], counts[g])).or_default().push(g);
            counts[g] = 0;
        }
        for ((block, _), subset) in cuts {
            p.split(block, subset);
        }
    }
    let remap = |wire| match simplify(wire) {
        Wire::Gate(i) => Wire::Gate(p.class[i]),
        x => x,
    };
    let base = Netlist {
        inputs: net.inputs,
        outputs: net.outputs.iter().copied().map(remap).collect(),
        gates: p
            .blocks
            .iter()
            .map(|block| {
                let [left, right] = operands(block[0]).map(remap);
                NorGate { left, right }
            })
            .collect(),
    };
    let origins = || {
        p.blocks
            .iter()
            .map(|b| b.iter().min().copied().unwrap_or(0))
    };
    if !optimize {
        return Ok((base, origins().collect()));
    }
    let mut order: Vec<_> = (0..base.gates.len()).collect();
    order.sort_unstable_by_key(|&i| p.blocks[i].iter().min().copied());
    let cost = |n: &Netlist| {
        let t = crate::tracks::assign(n);
        (t.width, t.start)
    };
    let mut score = cost(&base);
    let mut best = None;
    for trial in 0..3 {
        if trial != 0 {
            // Place each output's dependencies together. Mark on entry to
            // break feedback cycles, emit on exit to keep users near drivers.
            order.clear();
            let mut seen = vec![false; base.gates.len()];
            let mut work: Vec<_> = base.outputs.iter().map(|&w| (w, false)).collect();
            if trial == 1 {
                work.reverse();
            }
            while let Some((w, exit)) = work.pop() {
                let Wire::Gate(i) = w else { continue };
                if exit {
                    order.push(i);
                } else if !seen[i] {
                    seen[i] = true;
                    let g = base.gates[i];
                    work.extend([(w, true), (g.right, false), (g.left, false)]);
                }
            }
        }
        debug_assert_eq!(order.len(), base.gates.len());
        let mut pos = vec![0; order.len()];
        for (i, &j) in order.iter().enumerate() {
            pos[j] = i;
        }
        let rename = |w| match w {
            Wire::Gate(i) => Wire::Gate(pos[i]),
            x => x,
        };
        let alt = Netlist {
            inputs: base.inputs,
            outputs: base.outputs.iter().copied().map(rename).collect(),
            gates: order
                .iter()
                .map(|&i| {
                    let g = base.gates[i];
                    NorGate {
                        left: rename(g.left),
                        right: rename(g.right),
                    }
                })
                .collect(),
        };
        let s = cost(&alt);
        if s < score {
            let from: Vec<_> = origins().collect();
            best = Some((alt, order.iter().map(|&i| from[i]).collect()));
            score = s;
        }
    }
    Ok(best.unwrap_or_else(|| (base, origins().collect())))
}

/// Share identical NORs and prune unreachable gates in topological functions.
/// Returns the number of synchronous evaluations until all outputs settle.
pub fn function(net: &Netlist) -> Option<(Netlist, usize)> {
    let (base, depth, _) = ordered(net)?;
    let mut width = base.layout().ok()?.width();
    let mut best = None;
    for mode in 0..4 {
        let alt = cluster(&base, mode & 1 != 0, mode & 2 != 0);
        let w = alt.layout().ok()?.width();
        if w < width {
            width = w;
            best = Some(alt);
        }
    }
    Some((best.unwrap_or(base), depth))
}

pub(crate) fn ordered(net: &Netlist) -> Option<(Netlist, usize, Vec<usize>)> {
    net.layout().ok()?;
    let mut ids = BTreeMap::new();
    let mut map = Vec::new();
    let mut gates = Vec::new();
    let lookup = |w, table: &[Wire]| match w {
        Wire::Gate(i) => table.get(i).copied(),
        _ => Some(w),
    };
    let mut original = Vec::new();
    for (index, g) in net.gates.iter().enumerate() {
        let mut a = lookup(g.left, &map)?;
        let mut b = lookup(g.right, &map)?;
        if b < a {
            core::mem::swap(&mut a, &mut b);
        }
        if b == Wire::Constant(false) {
            b = a;
        }
        let j = *ids.entry((a, b)).or_insert_with(|| {
            original.push(index);
            gates.push(NorGate { left: a, right: b });
            gates.len() - 1
        });
        map.push(Wire::Gate(j));
    }
    let mut outputs: Vec<_> = net
        .outputs
        .iter()
        .map(|&w| lookup(w, &map))
        .collect::<Option<_>>()?;
    let mut live = vec![false; gates.len()];
    let mark = |w, live: &mut [bool]| {
        if let Wire::Gate(i) = w {
            live[i] = true
        }
    };
    for &w in &outputs {
        mark(w, &mut live);
    }
    for (j, g) in gates.iter().enumerate().rev() {
        if live[j] {
            mark(g.left, &mut live);
            mark(g.right, &mut live);
        }
    }
    map.clear();
    let mut kept = Vec::new();
    let mut depths = Vec::new();
    let mut origins = Vec::new();
    for ((g, used), index) in gates.into_iter().zip(live).zip(original) {
        if used {
            let left = lookup(g.left, &map)?;
            let right = lookup(g.right, &map)?;
            let depth = |w| match w {
                Wire::Gate(j) => depths[j],
                _ => 0usize,
            };
            depths.push(1 + depth(left).max(depth(right)));
            map.push(Wire::Gate(kept.len()));
            origins.push(index);
            kept.push(NorGate { left, right });
        } else {
            map.push(Wire::Constant(false));
        }
    }
    for w in &mut outputs {
        *w = lookup(*w, &map)?;
    }
    let base = Netlist {
        inputs: net.inputs,
        gates: kept,
        outputs,
    };
    Some((base, depths.into_iter().max().unwrap_or(1), origins))
}

/// Place producers close to their consumers by walking the output cones.
/// The source is a validated acyclic function from function().
fn cluster(net: &Netlist, reverse: bool, swap: bool) -> Netlist {
    let mut stack = net.outputs.clone();
    if !reverse {
        stack.reverse();
    }
    let mut gates = Vec::new();
    let mut map = vec![None; net.gates.len()];
    let remap = |w, map: &[Option<Wire>]| match w {
        Wire::Gate(j) => map[j],
        _ => Some(w),
    };
    while let Some(w) = stack.pop() {
        let Wire::Gate(j) = w else { continue };
        if map[j].is_some() {
            continue;
        }
        let g = net.gates[j];
        if let (Some(left), Some(right)) = (remap(g.left, &map), remap(g.right, &map)) {
            map[j] = Some(Wire::Gate(gates.len()));
            gates.push(NorGate { left, right });
        } else {
            stack.push(w);
            stack.extend(if swap {
                [g.left, g.right]
            } else {
                [g.right, g.left]
            });
        }
    }
    Netlist {
        inputs: net.inputs,
        gates,
        outputs: net
            .outputs
            .iter()
            .map(|&w| remap(w, &map).unwrap())
            .collect(),
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    use Wire::{Constant, Gate, Input};

    fn nor(left: Wire, right: Wire) -> NorGate {
        NorGate { left, right }
    }

    #[test]
    fn feedback_and_reset() {
        let net = Netlist {
            inputs: 1,
            gates: vec![
                nor(Gate(0), Input(0)),
                nor(Input(0), Gate(2)),
                nor(Gate(1), Input(0)),
                nor(Constant(false), Constant(false)),
                nor(Constant(true), Gate(5)),
                nor(Gate(5), Gate(5)),
            ],
            outputs: vec![Gate(0), Gate(1), Gate(2), Gate(3), Gate(4)],
        };
        let r = reduce(&net).unwrap();
        assert_eq!(r.gates.len(), 2);
        assert_eq!(r.outputs[0], r.outputs[1]);
        assert_eq!(r.outputs[1], r.outputs[2]);
        assert!(matches!(r.outputs[3], Gate(_)));
        assert_eq!(r.outputs[4], Constant(false));
    }

    #[test]
    fn distinct_delays() {
        let mut net = Netlist {
            inputs: 1,
            gates: Vec::new(),
            outputs: vec![Input(0)],
        };
        for i in 0..4096 {
            let x = net.outputs[0];
            net.gates.push(nor(x, x));
            net.outputs[0] = Gate(i);
        }
        assert_eq!(reduce(&net).unwrap().gates.len(), 4096);
        net.outputs[0] = Gate(4096);
        assert_eq!(reduce(&net).unwrap_err(), Error::InvalidWire(Gate(4096)));
    }
    fn observe(net: &Netlist, state: &mut Vec<bool>, input: u32) -> Vec<bool> {
        let read = |wire| match wire {
            Constant(v) => v,
            Gate(i) => state[i],
            Input(i) => input & (1 << i) != 0,
        };
        let outputs = net.outputs.iter().copied().map(read).collect();
        *state = net
            .gates
            .iter()
            .map(|g| !(read(g.left) || read(g.right)))
            .collect();
        outputs
    }

    #[test]
    fn shared_function_preserves_order_and_settles_at_depth() {
        let gate = |left, right| NorGate { left, right };
        let net = Netlist {
            inputs: 3,
            gates: vec![
                gate(Input(0), Input(1)),
                gate(Input(1), Input(0)),
                gate(Gate(0), Input(2)),
                gate(Input(2), Gate(1)),
                gate(Gate(3), Gate(2)),
                gate(Gate(4), Gate(1)),
            ],
            outputs: vec![Gate(4), Gate(3), Gate(0), Input(2)],
        };
        let (alt, depth) = function(&net).unwrap();
        assert_eq!((alt.gates.len(), depth), (3, 3));
        let mut old = vec![false; 6];
        let mut new = vec![false; 3];
        for input in 0..8 {
            for _ in 0..depth {
                observe(&net, &mut old, input);
                observe(&alt, &mut new, input);
            }
            assert_eq!(
                observe(&net, &mut old, input),
                observe(&alt, &mut new, input)
            );
        }
    }

    #[test]
    fn cyclic_traces_match_from_reset() {
        let mut seed = 19u32;
        let mut random = || {
            seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
            seed >> 8
        };
        for _ in 0..100 {
            let mut wire = || match random() % 37 {
                0 => Constant(false),
                1 => Constant(true),
                n @ 2..=4 => Input(n as usize - 2),
                n => Gate(n as usize - 5),
            };
            let net = Netlist {
                inputs: 3,
                gates: (0..32).map(|_| nor(wire(), wire())).collect(),
                outputs: (0..32).map(Gate).collect(),
            };
            let base = reduce(&net).unwrap();
            let reduced = for_layout(&net).unwrap();
            assert!(reduced.layout().unwrap().width() <= base.layout().unwrap().width());
            let mut a = vec![false; net.gates.len()];
            let mut b = vec![false; reduced.gates.len()];
            for _ in 0..64 {
                let input = random();
                assert_eq!(
                    observe(&net, &mut a, input),
                    observe(&reduced, &mut b, input)
                );
            }
        }
    }
}
