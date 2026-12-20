//! Factor independent bit lanes by their shared inputs. Only settled
//! combinational functions are eligible. No instruction names are used.
use super::{Netlist, Planar, Port, Side};
use crate::{E, N, S, W, Wire, compact::pack, route};
use alloc::{vec, vec::Vec};

type Tables = [u64; 4];
const ON: u64 = u64::MAX;

fn variable(i: usize) -> u64 {
    (0..64).fold(0, |a, b| a | (((b >> i) & 1) << b))
}
fn pin(side: Side, offset: usize) -> Port {
    Port { side, offset }
}

// For a fixed pair of private bits, a stage sees one control bit and
// one prior result. Its cofactors must be constants, equal or complements.
fn encode(v: u64, prior: u64) -> Option<u8> {
    if v == 0 {
        Some(0)
    } else if v == ON {
        Some(3)
    } else if v == prior {
        Some(2)
    } else if v == !prior {
        Some(1)
    } else {
        None
    }
}
fn peel(t: &[Tables], controls: usize) -> Option<Vec<(usize, Vec<u64>)>> {
    if controls == 0 {
        return Some(Vec::new());
    }
    for bit in 0..6 {
        if controls & (1 << bit) == 0 {
            continue;
        }
        let mask = variable(bit);
        let mut rest = Vec::new();
        let mut row = Vec::new();
        for lane in t {
            let mut prev = [0; 4];
            let mut lookup = [0u8; 4];
            for (i, &v) in lane.iter().enumerate() {
                let lo = v & !mask;
                let hi = v & mask;
                let a = lo | (lo << (1 << bit));
                let b = hi | (hi >> (1 << bit));
                let p = if a != 0 && a != ON {
                    a
                } else if b != ON {
                    b
                } else {
                    0
                };
                let (Some(x), Some(y)) = (encode(a, p), encode(b, p)) else {
                    break;
                };
                lookup[i] = x | (y << 2);
                prev[i] = p;
                if i == 3 {
                    rest.push(prev);
                    row.push(pack(|v| {
                        let ab = ((v >> 3) | (v & 2)) as usize;
                        ((lookup[ab] >> ((v & 1) | ((v & 4) >> 1))) & 1) * S
                    }));
                }
            }
        }
        if rest.len() == t.len()
            && let Some(mut stages) = peel(&rest, controls ^ (1 << bit))
        {
            stages.push((bit, row));
            return Some(stages);
        }
    }
    None
}

impl Planar {
    pub fn lanes(net: &Netlist) -> Option<Self> {
        let n = net.outputs.len();
        if n < 2 || net.inputs > 2 * n + 6 {
            return None;
        }
        net.layout().ok()?;
        let mut count = vec![0; net.inputs];
        let mut deps = Vec::new();
        let mut seen = vec![usize::MAX; net.gates.len()];
        let mut mark = vec![usize::MAX; net.inputs];
        for (k, &out) in net.outputs.iter().enumerate() {
            let mut stack = vec![out];
            let mut inputs = Vec::new();
            while let Some(w) = stack.pop() {
                match w {
                    Wire::Gate(i) if seen[i] != k => {
                        seen[i] = k;
                        let g = net.gates[i];
                        stack.extend([g.left, g.right])
                    }
                    Wire::Input(i) if mark[i] != k => {
                        mark[i] = k;
                        count[i] += 1;
                        inputs.push(i);
                        if inputs.len() > 8 {
                            return None;
                        }
                    }
                    _ => {}
                }
            }
            deps.push(inputs);
        }
        if count.contains(&0) {
            return None;
        }
        let shared: Vec<_> = (0..net.inputs).filter(|&i| count[i] > 1).collect();
        if !(1..=6).contains(&shared.len()) {
            return None;
        }
        let mut args = vec![[0; 4]; net.inputs];
        for (j, &i) in shared.iter().enumerate() {
            args[i] = [variable(j); 4];
        }
        for lane in &mut deps {
            lane.retain(|&i| count[i] == 1);
            if lane.len() > 2 {
                return None;
            }
            lane.sort_unstable();
            for (j, &i) in lane.iter().enumerate() {
                args[i] = core::array::from_fn(|k| if k & (1 << j) != 0 { ON } else { 0 });
            }
        }
        let mut gates = Vec::<Tables>::new();
        let read = |w: Wire, v: &[Tables]| match w {
            Wire::Constant(b) => Some([if b { ON } else { 0 }; 4]),
            Wire::Input(i) => Some(args[i]),
            Wire::Gate(j) => v.get(j).copied(),
        };
        for g in &net.gates {
            let a = read(g.left, &gates)?;
            let b = read(g.right, &gates)?;
            gates.push(core::array::from_fn(|i| !(a[i] | b[i])));
        }
        let tables: Vec<_> = net
            .outputs
            .iter()
            .map(|&w| read(w, &gates))
            .collect::<Option<_>>()?;
        let mut inputs = vec![pin(Side::North, 0); net.inputs];
        let mut outputs = vec![pin(Side::South, 0); n];
        // A single derived control can be forwarded directly along a row.
        if shared.len() <= 3
            && deps.iter().all(|v| v.len() <= 1)
            && let Some(&h) = tables.iter().flatten().find(|&&v| v != 0 && v != ON)
            && tables.iter().flatten().all(|&v| encode(v, h).is_some())
        {
            let mut luts = vec![pack(|v| {
                E * ((h >> ((v & 1) | ((v & W) >> 2) | (v & S))) & 1) as u8
            })];
            for (j, &i) in shared.iter().enumerate() {
                inputs[i] = pin([Side::North, Side::West, Side::South][j], 0);
            }
            let mut root = true;
            for (j, t) in tables.iter().enumerate() {
                let a = encode(t[0], h)?;
                let b = encode(t[1], h)?;
                if deps[j].is_empty() && root {
                    luts[0] |= pack(|v| {
                        S * ((a >> ((h >> ((v & 1) | ((v & W) >> 2) | (v & S))) & 1)) & 1)
                    });
                    root = false;
                    continue;
                }
                let x = luts.len();
                if let Some(&i) = deps[j].first() {
                    inputs[i] = pin(Side::North, x);
                }
                outputs[j] = pin(Side::South, x);
                luts.push(pack(|v| {
                    route(v, W, E) | S * (((if v & N == 0 { a } else { b }) >> (v >> 3)) & 1)
                }));
            }
            let w = luts.len();
            let delays = outputs.iter().map(|p| p.offset as u64 + 1).collect();
            return Some(Self {
                width: w as u32,
                height: 1,
                ticks: w as u64,
                inputs,
                outputs,
                luts,
                logic: (0..w).collect(),
                regions: vec![],
                crossings: vec![],
                traffic: vec![],
                fanout_edges: [0; 3],
                edges: w - 1,
                delays,
            });
        }
        let stages = peel(&tables, (1 << shared.len()) - 1)?;
        let w = 3 * n;
        let height = 2 * stages.len();
        let mut luts = vec![0; w * height];
        let mut logic = Vec::new();
        for (j, (bit, row)) in stages.iter().enumerate() {
            inputs[shared[*bit]] = pin(Side::West, 2 * j + 1);
            let last = 2 * j + 2 == height;
            for (lane, &apply) in row.iter().enumerate() {
                let x = 3 * lane;
                let k = 2 * j * w + x;
                for (p, &i) in deps[lane].iter().enumerate() {
                    inputs[i] = pin(Side::North, x + 2 * p);
                }
                outputs[lane] = pin(Side::South, x);
                logic.push(k + 1);
                luts[k] = pack(|v| route(v, N, E | S) | route(v, S, N));
                luts[k + 1] = apply;
                luts[k + 2] = pack(|v| route(v, N, W | S));
                luts[k + w] = pack(|v| {
                    route(v, W, E) | route(v, S, N) | route(v, if last { E } else { N }, S)
                });
                luts[k + w + 1] =
                    pack(|v| route(v, W, N | E) | route(v, N, if last { W } else { S }));
                luts[k + w + 2] = pack(|v| route(v, W, E) | route(v, N, S));
            }
        }
        let ticks = (w + height) as u64;
        let edges = stages.len() * (w - 1 + 4 * n) + (height - 1) * w - stages.len() * n;
        Some(Self {
            width: w as u32,
            height: height as u32,
            ticks,
            inputs,
            outputs,
            luts,
            logic,
            regions: vec![],
            crossings: vec![],
            traffic: vec![],
            fanout_edges: [0; 3],
            edges: edges + n,
            delays: vec![ticks; n],
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{NorGate, Wire::*};
    fn nor(net: &mut Netlist, a: Wire, b: Wire) -> Wire {
        net.gates.push(NorGate { left: a, right: b });
        Gate(net.gates.len() - 1)
    }
    fn inv(net: &mut Netlist, a: Wire) -> Wire {
        nor(net, a, a)
    }
    fn select(net: &mut Netlist, en: Wire, no: Wire, yes: Wire) -> Wire {
        let a = nor(net, en, no);
        let ne = inv(net, en);
        let b = nor(net, ne, yes);
        // OR of !en & !no and en & !yes, then invert.
        nor(net, a, b)
    }
    fn tick(p: &Planar, inputs: &[bool], back: u64, s: &mut Vec<u8>, next: &mut Vec<u8>) {
        let w = p.width as usize;
        let mut ext = vec![0u8; s.len()];
        for (&b, port) in inputs.iter().zip(&p.inputs) {
            if b {
                ext[port.cell(w, p.height as usize).unwrap()] |= port.mask();
            }
        }
        for i in 0..s.len() {
            let mut v = ext[i];
            if i >= w {
                v |= (s[i - w] & S) >> 2;
            }
            if i + w < s.len() {
                v |= (s[i + w] & N) << 2;
            } else if i % w % 3 == 0 && (back >> ((i % w) / 3)) & 1 != 0 {
                v |= S;
            }
            if i % w > 0 {
                v |= (s[i - 1] & E) << 2;
            }
            if i % w + 1 < w {
                v |= (s[i + 1] & W) >> 2;
            }
            next[i] = ((p.luts[i] >> (v * 4)) & 15) as u8;
        }
        core::mem::swap(s, next);
    }
    #[test]
    fn synthesize_priority_from_nors() {
        let mut n = Netlist {
            inputs: 131,
            gates: vec![],
            outputs: vec![],
        };
        for i in 0..64 {
            let (a, b) = (Input(i), Input(i + 64));
            let neither = nor(&mut n, a, b);
            let or = inv(&mut n, neither);
            let na = inv(&mut n, a);
            let nb = inv(&mut n, b);
            let and = nor(&mut n, na, nb);
            let xor = nor(&mut n, neither, and);
            let x = select(&mut n, Input(128), Constant(false), or);
            let y = select(&mut n, Input(129), x, and);
            let z = select(&mut n, Input(130), y, xor);
            n.outputs.push(z);
        }
        let p = Planar::lanes(&n).unwrap();
        assert_eq!((p.width, p.height), (192, 6));
        let mut s = vec![15; p.luts.len()];
        let mut next = s.clone();
        let a = 0x3333333333333333u64;
        let b = 0x5555555555555555u64;
        for ctl in 0..8 {
            let mut input: Vec<_> = [a, b]
                .into_iter()
                .flat_map(|word| (0..64).map(move |i| word >> i & 1 != 0))
                .collect();
            input.extend((0..3).map(|i| ctl >> i & 1 != 0));
            for t in 0..p.ticks {
                tick(&p, &input, a.rotate_left(t as u32), &mut s, &mut next);
                if t >= 5 {
                    for i in 0..64 {
                        assert_eq!(s[3 * i] & 1, (a.rotate_left(t as u32 - 5) >> i) as u8 & 1);
                    }
                }
            }
            let want = if ctl & 4 != 0 {
                a ^ b
            } else if ctl & 2 != 0 {
                a & b
            } else if ctl & 1 != 0 {
                a | b
            } else {
                0
            };
            for i in 0..64 {
                assert_eq!((s[5 * 192 + 3 * i] & S) >> 2, (want >> i) as u8 & 1);
            }
        }
    }
}
