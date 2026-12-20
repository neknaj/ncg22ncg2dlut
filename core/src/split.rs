//! Storage-separated logic. A settled block is valid only for stable inputs;
//! its settling bound is not a replacement for the source clock.
use crate::{E, N, Netlist, NorGate, S, W, Wire, compact::pack, feed::planar::Planar, route};
use alloc::{collections::BTreeMap, vec, vec::Vec};

pub struct Block {
    /// Original net wires in local pin order.
    pub inputs: Vec<Wire>,
    pub outputs: Vec<Wire>,
    pub logic: Netlist,
    /// Net gate index of each local gate.
    pub gates: Vec<usize>,
}
pub struct Split {
    pub blocks: Vec<Block>,
    /// Gate outputs whose old values must be supplied to break cycles.
    pub feedback: Vec<Wire>,
}
// Minimize distinct input and output pins over contiguous topological
// intervals. For a fixed end, moving the start backwards can turn a
// previously imported signal into an internal one. Feedback stays external.
fn boundaries(net: &Netlist, order: &[usize], cut: &[bool], limit: usize) -> Vec<usize> {
    let len = order.len();
    let mut last = vec![0; net.gates.len()];
    for (k, &i) in order.iter().enumerate() {
        let g = net.gates[i];
        for w in [g.left, g.right] {
            if let Wire::Gate(j) = w {
                last[j] = last[j].max(k + 1);
            }
        }
    }
    for &w in &net.outputs {
        if let Wire::Gate(i) = w {
            last[i] = len + 1;
        }
    }
    let mut marked = vec![0; net.inputs + net.gates.len()];
    let mut cost = vec![usize::MAX; len + 1];
    let mut prev = vec![0; len + 1];
    cost[0] = 0;
    for end in 1..=len {
        let mut pins = 0;
        for start in (end.saturating_sub(limit)..end).rev() {
            let j = order[start];
            if !cut[j] && marked[net.inputs + j] == end {
                pins -= 1;
            }
            if cut[j] || last[j] > end {
                pins += 1;
            }
            let g = net.gates[j];
            for w in [g.left, g.right] {
                let k = match w {
                    Wire::Input(i) => i,
                    Wire::Gate(i) => net.inputs + i,
                    _ => continue,
                };
                if marked[k] != end {
                    marked[k] = end;
                    pins += 1;
                }
            }
            let value = cost[start] + pins + 2;
            if value <= cost[end] {
                cost[end] = value;
                prev[end] = start;
            }
        }
    }
    let mut result = vec![len];
    let mut i = len;
    while i > 0 {
        i = prev[i];
        result.push(i);
    }
    result.reverse();
    result
}
impl Split {
    /// The net includes storage reads in inputs and storage drives in outputs.
    pub fn new(net: &Netlist, limit: usize) -> Option<Self> {
        if limit == 0 {
            return None;
        }
        let mut seen = vec![0; net.gates.len()];
        let mut cut = vec![false; seen.len()];
        let mut order = Vec::new();
        let mut stack = Vec::new();
        for &root in &net.outputs {
            stack.push((root, false));
            while let Some((w, exit)) = stack.pop() {
                if let Wire::Input(i) = w
                    && i >= net.inputs
                {
                    return None;
                }
                let Wire::Gate(i) = w else { continue };
                let g = *net.gates.get(i)?;
                if exit {
                    seen[i] = 2;
                    order.push(i);
                } else if seen[i] == 1 {
                    cut[i] = true;
                } else if seen[i] == 0 {
                    seen[i] = 1;
                    stack.extend([(w, true), (g.right, false), (g.left, false)]);
                }
            }
        }
        let mut region = vec![usize::MAX; seen.len()];
        let bounds = boundaries(net, &order, &cut, limit);
        for (k, pair) in bounds.windows(2).enumerate() {
            for &i in &order[pair[0]..pair[1]] {
                region[i] = k;
            }
        }
        let mut export = cut.clone();
        for &w in &net.outputs {
            if let Wire::Gate(i) = w {
                export[i] = true;
            }
        }
        for &i in &order {
            let g = net.gates[i];
            for w in [g.left, g.right] {
                if let Wire::Gate(j) = w
                    && region[i] != region[j]
                {
                    export[j] = true;
                }
            }
        }
        let mut blocks = Vec::new();
        for pair in bounds.windows(2) {
            let ids = &order[pair[0]..pair[1]];
            let mut inputs = Vec::new();
            let mut outputs = Vec::new();
            let mut pins = BTreeMap::new();
            let mut gates = Vec::new();
            let mut out = Vec::new();
            for &i in ids {
                let g = net.gates[i];
                let mut pin = |w| match w {
                    Wire::Constant(_) => w,
                    _ => *pins.entry(w).or_insert_with(|| {
                        inputs.push(w);
                        Wire::Input(inputs.len() - 1)
                    }),
                };
                gates.push(NorGate {
                    left: pin(g.left),
                    right: pin(g.right),
                });
                let local = Wire::Gate(gates.len() - 1);
                if !cut[i] {
                    pins.insert(Wire::Gate(i), local);
                }
                if export[i] {
                    out.push(local);
                    outputs.push(Wire::Gate(i));
                }
            }
            blocks.push(Block {
                logic: Netlist {
                    inputs: inputs.len(),
                    gates,
                    outputs: out,
                },
                inputs,
                outputs,
                gates: ids.to_vec(),
            });
        }
        Some(Self {
            blocks,
            feedback: order
                .into_iter()
                .filter(|&i| cut[i])
                .map(Wire::Gate)
                .collect(),
        })
    }
}
impl Block {
    pub fn place(&self) -> Option<Planar> {
        let n = &self.logic;
        if let Some(tile) = Planar::single(n) {
            return Some(tile);
        }
        if let Some(p) = Planar::lanes(n) {
            return Some(p);
        }
        let side = (n.gates.len() * 4)
            .isqrt()
            .max(n.inputs.max(n.outputs.len()).div_ceil(4))
            .max(4);
        let mut best = None;
        let mut score = (u128::MAX, u64::MAX);
        let mut consider = |p: Planar| {
            let area = u64::from(p.width) * u64::from(p.height);
            let key = (u128::from(area) * u128::from(p.ticks), area);
            if key < score {
                score = key;
                best = Some(p);
            }
        };
        // A bus needs a separate terminal per lane; a general layout can use
        // all four sides. Avoid oversized trial canvases on high-fanout blocks.
        let w = n.inputs.max(n.outputs.len()).max(4);
        let h = (n.outputs.len() * 2).max(4);
        if w * h <= side * side * 2 {
            for generate in [
                Planar::hybrid_channels,
                Planar::bus_channels,
                Planar::return_channels,
            ] {
                if let Some(p) = generate(n, &[], w, h, 16) {
                    consider(p);
                }
            }
        }
        let mut last = 0;
        for d in [
            side * 2 / 3,
            side * 5 / 6,
            side,
            side * 5 / 4,
            side * 3 / 2,
            side * 2,
            side * 3,
            side * 4,
        ] {
            if d < 4 || d == last {
                continue;
            }
            last = d;
            if d > 1024 {
                break;
            }
            let mut found = false;
            if let Some(p) = Planar::encoded_channels(n, &[], d, d, 16) {
                consider(p);
                found = true;
            }
            if let Some(p) = Planar::new(n, &[], d, d) {
                consider(p);
                found = true;
            }
            if found {
                break;
            }
        }
        best
    }
}
/// Two rows. Each column stores one bit. Drive north data and assert west
/// enable for two ticks. At column x capture data at x and x+1. The south
/// output is stable from x+2. Both phases of the feedback loop then agree.
pub fn latch_cell(row: usize) -> u64 {
    match row {
        0 => pack(|v| route(v, W, E) | route(v, if v & W != 0 { N } else { S }, S)),
        1 => pack(|v| route(v, N, N | S)),
        _ => 0,
    }
}
