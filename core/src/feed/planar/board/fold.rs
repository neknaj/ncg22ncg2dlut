//! Fuse equal-age NOR layers. Store the time history only on the output.
//! A gate used at differing depths is a boundary, so this also works for pulses.
use super::*;
use crate::{Netlist, NorGate};

pub struct Cone {
    pub root: usize,
    pub gates: usize,
    pub data: Vec<Wire>,
    pub depth: usize,
    pub truth: u16,
    pub startup: u16,
}
const MASKS: [u8; 4] = [N, W, E, S];

fn pair(g: NorGate) -> [Wire; 2] {
    [g.left, g.right]
}
fn make(net: &Netlist, levels: &[Vec<usize>], data: Vec<Wire>) -> Cone {
    let d = levels.len();
    let eval = |steps: usize, input: u8| {
        let mut vals = BTreeMap::new();
        for level in levels[..steps].iter().rev() {
            for &i in level {
                let get = |w| match w {
                    Wire::Constant(b) => b,
                    _ => vals.get(&w).copied().unwrap_or_else(|| {
                        steps == d
                            && data
                                .iter()
                                .position(|&s| s == w)
                                .is_some_and(|k| input & MASKS[k] != 0)
                    }),
                };
                let g = net.gates[i];
                let value = !(get(g.left) || get(g.right));
                vals.insert(Wire::Gate(i), value);
            }
        }
        vals[&Wire::Gate(levels[0][0])]
    };
    let truth = (0..16).fold(0, |a, i| a | ((eval(d, i) as u16) << i));
    let startup = (1..d).fold(0, |a, i| a | ((eval(i, 0) as u16) << i));
    Cone {
        root: levels[0][0],
        gates: levels.iter().map(Vec::len).sum(),
        depth: d,
        data,
        truth,
        startup,
    }
}
pub fn cover(net: &Netlist) -> Vec<Cone> {
    let mut uses = vec![0; net.gates.len()];
    let mut todo = Vec::new();
    for &g in &net.gates {
        for w in pair(g) {
            if let Wire::Gate(i) = w {
                uses[i] += 1;
            }
        }
    }
    for &w in &net.outputs {
        if let Wire::Gate(i) = w {
            uses[i] += 1;
            todo.push(i);
        }
    }
    let mut done = vec![false; uses.len()];
    let mut cones = Vec::new();
    for start in 0..=uses.len() {
        if start != 0 {
            todo.push(start - 1);
        }
        while let Some(root) = todo.pop() {
            if done[root] {
                continue;
            }
            done[root] = true;
            let mut levels = vec![vec![root]];
            let mut leaves = Vec::new();
            loop {
                let mut refs = BTreeMap::new();
                for &id in levels.last().unwrap() {
                    for w in pair(net.gates[id]) {
                        if !matches!(w, Wire::Constant(_)) {
                            *refs.entry(w).or_insert(0usize) += 1;
                        }
                    }
                }
                if refs.len() > 4 {
                    for i in levels.pop().unwrap() {
                        done[i] = false;
                    }
                    break;
                }
                leaves = refs.keys().copied().collect();
                if refs.is_empty()
                    || levels.len() >= 8
                    || !refs
                        .iter()
                        .all(|(&w, &n)| matches!(w,Wire::Gate(i) if !done[i] && uses[i]==n))
                {
                    break;
                }
                let mut next = Vec::new();
                for w in &leaves {
                    if let Wire::Gate(i) = *w {
                        next.push(i);
                        done[i] = true;
                    }
                }
                levels.push(next);
            }
            for &w in &leaves {
                if let Wire::Gate(i) = w {
                    todo.push(i);
                }
            }
            cones.push(make(net, &levels, leaves));
        }
    }
    cones.sort_by_key(|c| c.root);
    cones
}
impl Cone {
    pub fn tile(&self, net: &Netlist, clocks: [Wire; 2]) -> Tile {
        let out = Wire::Gate(self.root);
        if self.depth == 1 {
            let g = net.gates[self.root];
            return Tile::clocked_nor(g.left, g.right, out, clocks);
        }
        let width = 2 * self.depth - 1;
        let mut luts = vec![0; 6 * width];
        let port = |side, offset| Port { side, offset };
        let mut inputs = vec![
            (port(Side::West, 2), clocks[0]),
            (port(Side::West, 4), clocks[1]),
        ];
        for (i, &w) in self.data.iter().enumerate() {
            let pin = [
                port(Side::North, 0),
                port(Side::West, 0),
                port(Side::East, 0),
                port(Side::East, 1),
            ][i];
            inputs.push((pin, w));
        }
        if self.data.is_empty() {
            inputs.push((port(Side::North, 0), Wire::Constant(false)));
        }
        inputs.rotate_right(1);
        luts[0] = pack(|v| if self.truth >> v & 1 != 0 { S } else { 0 });
        luts[width] = pack(|v| route(v, N, S) | route(v, E, N));
        for x in 1..width {
            for row in 0..2 {
                luts[row * width + x] = pack(|v| route(v, E, W));
            }
        }
        for stage in 0..self.depth {
            let x = stage * 2;
            let k = self.depth - stage;
            // Encode the initial output sequence as successive XOR differences.
            let inv = ((self.startup >> k) ^ (self.startup >> (k - 1))) & 1 != 0;
            if x > 0 {
                luts[x] |= pack(|v| route(v, W, S));
                luts[width + x] |= pack(|v| route(v, N, S));
            }
            luts[2 * width + x] = pack(|v| {
                route(v, W, E)
                    | if if v & W != 0 {
                        (v & N != 0) ^ inv
                    } else {
                        v & S != 0
                    } {
                        S
                    } else {
                        0
                    }
            });
            luts[3 * width + x] = crate::split::latch_cell(1);
            luts[4 * width + x] = crate::split::latch_cell(0);
            if x + 1 == width {
                luts[5 * width + x] = crate::split::latch_cell(1);
                break;
            }
            luts[5 * width + x] = pack(|v| route(v, N, N | E));
            luts[5 * width + x + 1] = pack(|v| route(v, W, N));
            for y in 1..5 {
                luts[y * width + x + 1] |=
                    pack(|v| route(v, S, N) | if y == 2 || y == 4 { route(v, W, E) } else { 0 });
            }
            luts[x + 1] |= pack(|v| route(v, S, E));
        }
        Tile {
            width,
            luts,
            inputs,
            outputs: vec![(port(Side::South, width - 1), out)],
            ticks: (width + 3) as u64,
        }
    }
}
