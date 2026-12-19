//! Exact synthesis for small transducers, with block-boundary observations.
use crate::{Netlist, Wire};
use alloc::{vec, vec::Vec};

/// External inputs and outputs start at north and continue clockwise.
/// The logic cell is at the top right. West and south echo state bits.
#[derive(Debug)]
pub struct Tile {
    pub width: u32,
    pub height: u32,
    pub m: u8,
    pub n: u8,
    pub logic: u64,
    pub ripple: bool,
    /// Original output zero is Cout; sum bits follow in ascending order.
    pub carry_first: bool,
}
pub fn pack(f: impl Fn(u8) -> u8) -> u64 {
    (0..16).fold(0, |lut, i| lut | (u64::from(f(i) & 15) << (4 * i)))
}
impl Tile {
    pub fn lut(&self, x: u32, y: u32) -> u64 {
        if x >= self.width || y >= self.height {
            return 0;
        }
        if self.ripple {
            return adder_slice()[y as usize % 2];
        }
        match (x + 1 == self.width, y) {
            (true, 0) => self.logic,
            (false, 0) => pack(|i| i & 2),
            (true, 1) => pack(|i| i & 1),
            _ => 0,
        }
    }
}
fn read(w: Wire, input: u8, state: &[bool]) -> bool {
    match w {
        Wire::Constant(b) => b,
        Wire::Input(i) => input & (1 << i) != 0,
        Wire::Gate(j) => state[j],
    }
}
fn output(net: &Netlist, input: u8, state: &[bool]) -> u8 {
    net.outputs
        .iter()
        .enumerate()
        .fold(0, |v, (i, &w)| v | (u8::from(read(w, input, state)) << i))
}

// Cut at each verified carry gate. Unknown inputs stay unknown; every
// accepted sum and carry is exact for all local assignments.
fn stages(net: &Netlist, k: usize, first: bool) -> bool {
    let mut carries = vec![false; net.gates.len()];
    let mut values = vec![None; net.gates.len()];
    for bit in 0..k {
        let read = |w: Wire, values: &[Option<u8>]| {
            if (bit == 0 && w == Wire::Input(2 * k)) || matches!(w,Wire::Gate(j) if carries[j]) {
                return Some(0xf0);
            }
            match w {
                Wire::Input(j) if j == bit => Some(0xaa),
                Wire::Input(j) if j == k + bit => Some(0xcc),
                Wire::Constant(v) => Some(if v { 255 } else { 0 }),
                Wire::Gate(j) => values[j],
                _ => None,
            }
        };
        for (j, g) in net.gates.iter().enumerate() {
            values[j] = read(g.left, &values)
                .zip(read(g.right, &values))
                .map(|(a, b)| !(a | b));
        }
        let c = if bit > 0 || net.inputs > 2 * k {
            0xf0
        } else {
            0
        };
        let sum = 0x66 ^ c;
        let next = 0x88 | (0x66 & c);
        if read(net.outputs[bit + usize::from(first)], &values) != Some(sum) {
            return false;
        }
        if bit + 1 == k {
            return net.outputs.len() == k
                || read(net.outputs[if first { 0 } else { k }], &values) == Some(next);
        }
        for (flag, value) in carries.iter_mut().zip(&values) {
            *flag = *value == Some(next);
        }
    }
    false
}
fn ripple(net: &Netlist) -> Option<Tile> {
    let k = net.inputs / 2;
    if !(2..=64).contains(&k) || !(k..=k + 1).contains(&net.outputs.len()) || net.gates.len() > 4096
    {
        return None;
    }
    let carry_first = if stages(net, k, false) {
        false
    } else if net.outputs.len() > k && stages(net, k, true) {
        true
    } else if k <= 8 && exhaustive(net, k, false).is_some() {
        false
    } else if k <= 8 && net.outputs.len() > k && exhaustive(net, k, true).is_some() {
        true
    } else {
        return None;
    };
    Some(Tile {
        width: 1,
        height: (2 * k) as u32,
        m: 1,
        n: (2 * k + 1) as u8,
        logic: adder_slice()[0],
        ripple: true,
        carry_first,
    })
}

fn exhaustive(net: &Netlist, k: usize, first: bool) -> Option<()> {
    let mut gates = vec![0u64; net.gates.len()];
    for block in 0..(1usize << net.inputs).div_ceil(64) {
        let inputs: [u64; 17] = core::array::from_fn(|j| match j {
            0 => 0xaaaaaaaaaaaaaaaa,
            1 => 0xcccccccccccccccc,
            2 => 0xf0f0f0f0f0f0f0f0,
            3 => 0xff00ff00ff00ff00,
            4 => 0xffff0000ffff0000,
            5 => 0xffffffff00000000,
            _ => {
                if block >> (j - 6) & 1 != 0 {
                    u64::MAX
                } else {
                    0
                }
            }
        });
        let get = |w, values: &[u64]| match w {
            Wire::Input(i) => inputs[i],
            Wire::Gate(i) => values[i],
            Wire::Constant(b) => {
                if b {
                    u64::MAX
                } else {
                    0
                }
            }
        };
        for (j, g) in net.gates.iter().enumerate() {
            gates[j] = !(get(g.left, &gates) | get(g.right, &gates));
        }
        let mut carry = if net.inputs == 2 * k + 1 {
            inputs[2 * k]
        } else {
            0
        };
        for i in 0..k {
            let (a, b) = (inputs[i], inputs[k + i]);
            if get(net.outputs[i + usize::from(first)], &gates) != a ^ b ^ carry {
                return None;
            }
            carry = (a & b) | ((a ^ b) & carry);
        }
        if net.outputs.len() > k && get(net.outputs[if first { 0 } else { k }], &gates) != carry {
            return None;
        }
    }
    Some(())
}

/// Compile an acyclic, topologically ordered function in one LUT tick.
pub fn function(net: &Netlist) -> Option<Tile> {
    net.layout().ok()?;
    if net.inputs > 129 || net.outputs.len() > 65 {
        return None;
    }
    for (j, g) in net.gates.iter().enumerate() {
        if [g.left, g.right]
            .iter()
            .any(|w| matches!(w,Wire::Gate(i) if *i>=j))
        {
            return None;
        }
    }
    if net.inputs > 4 || net.outputs.len() > 4 {
        return ripple(net);
    }
    let logic = pack(|i| {
        let mut state = Vec::with_capacity(net.gates.len());
        for g in &net.gates {
            state.push(!(read(g.left, i, &state) || read(g.right, i, &state)))
        }
        output(net, i, &state)
    });
    Some(Tile {
        width: 1,
        height: 1,
        m: 1,
        n: 1,
        logic,
        ripple: false,
        carry_first: false,
    })
}

/// Exhaust reachable states, then refine classes by observable output and
/// successor class for every possible m-frame input block. No heuristic merges.
pub fn clocked(net: &Netlist, m: u8) -> Option<Tile> {
    net.layout().ok()?;
    if m == 0 || net.gates.len() > 8 || net.inputs > 4 || net.outputs.len() > 4 {
        return None;
    }
    let bits = net.inputs * usize::from(m);
    if bits > 4 {
        return None;
    }
    let alphabet = 1usize << bits;
    let mut states = vec![0u8];
    let mut edges = Vec::new();
    let mut index = [None; 256];
    index[0] = Some(0usize);
    let mut pos = 0;
    while pos < states.len() {
        for word in 0..alphabet {
            let mut s = states[pos];
            let mut out = 0;
            for t in 0..usize::from(m) {
                let input = (word >> (net.inputs * t)) as u8;
                let old: [bool; 8] = core::array::from_fn(|i| s & (1 << i) != 0);
                s = 0;
                for (j, g) in net.gates.iter().enumerate() {
                    let value = !(read(g.left, input, &old) || read(g.right, input, &old));
                    s |= u8::from(value) << j;
                }
                let new: [bool; 8] = core::array::from_fn(|i| s & (1 << i) != 0);
                out = output(net, input, &new);
            }
            let next = *index[s as usize].get_or_insert_with(|| {
                states.push(s);
                states.len() - 1
            });
            edges.push((out, next));
        }
        pos += 1;
    }
    let mut class = vec![0usize; states.len()];
    let reps = loop {
        let mut reps: Vec<usize> = Vec::new();
        let mut refined = Vec::new();
        for a in 0..states.len() {
            let id = reps
                .iter()
                .position(|&b| {
                    (0..alphabet).all(|w| {
                        let (x, p) = edges[a * alphabet + w];
                        let (y, q) = edges[b * alphabet + w];
                        x == y && class[p] == class[q]
                    })
                })
                .unwrap_or_else(|| {
                    reps.push(a);
                    reps.len() - 1
                });
            if id >= 4 {
                return None;
            }
            refined.push(id);
        }
        if class == refined {
            break reps;
        }
        class = refined;
    };
    let memory = match reps.len() {
        1 => 0,
        2 => 1,
        _ => 2,
    };
    if bits.max(net.outputs.len()) + memory > 4 {
        return None;
    }
    let logic = pack(|i| {
        let c = usize::from(i) >> (4 - memory);
        let Some(&state) = reps.get(c) else { return 0 };
        let (out, next) = edges[state * alphabet + (usize::from(i) & (alphabet - 1))];
        out | ((class[next] as u8) << (4 - memory))
    });
    Some(Tile {
        width: 1 + u32::from(memory > 0),
        height: 1 + u32::from(memory > 1),
        m,
        n: if memory == 0 { 1 } else { 2 },
        logic,
        ripple: false,
        carry_first: false,
    })
}

/// A full adder and an independent pair of crossing wires, as a vertical slice.
pub fn adder_slice() -> [u64; 2] {
    [
        pack(|i| {
            let count = (i & 0b1101).count_ones();
            ((count as u8 & 1) << 3) | (u8::from(count >= 2) << 2)
        }),
        pack(|i| ((i & 8) >> 3) | ((i & 1) << 2)),
    ]
}
