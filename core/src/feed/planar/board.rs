//! Physical composition of settled LUT blocks with two-phase storage.
use super::{
    Planar, Port, Side,
    route::{Net, obstacles},
};
use crate::{E, N, S, W, Wire, compact::pack, route};
use alloc::{collections::BTreeMap, vec, vec::Vec};

pub struct Tile {
    pub width: usize,
    pub luts: Vec<u64>,
    pub inputs: Vec<(Port, Wire)>,
    pub outputs: Vec<(Port, Wire)>,
    pub ticks: u64,
}
impl Tile {
    /// The upper latch samples NOR(N,E) on the west pulse. The lower
    /// latch publishes it only on commit, including for feedback paths.
    pub fn clocked_nor(a: Wire, b: Wire, out: Wire, clocks: [Wire; 2]) -> Self {
        let p = |side, offset| Port { side, offset };
        let first = pack(|v| {
            if if v & W != 0 {
                v & (N | E) == 0
            } else {
                v & S != 0
            } {
                S
            } else {
                0
            }
        });
        Self {
            width: 1,
            luts: vec![
                first,
                crate::split::latch_cell(1),
                crate::split::latch_cell(0),
                crate::split::latch_cell(1),
            ],
            inputs: vec![
                (p(Side::North, 0), a),
                (p(Side::West, 0), clocks[0]),
                (p(Side::West, 2), clocks[1]),
                (p(Side::East, 0), b),
            ],
            outputs: vec![(p(Side::South, 0), out)],
            ticks: 0,
        }
    }

    pub fn logic(p: Planar, inputs: &[Wire], outputs: &[Wire]) -> Self {
        assert_eq!(p.inputs.len(), inputs.len());
        assert_eq!(p.outputs.len(), outputs.len());
        Self {
            width: p.width as usize,
            luts: p.luts,
            inputs: p.inputs.into_iter().zip(inputs.iter().copied()).collect(),
            outputs: p.outputs.into_iter().zip(outputs.iter().copied()).collect(),
            ticks: p.ticks,
        }
    }
    /// North: enable then data. West: sample and commit. South: state.
    pub fn register(data: &[Wire], q: &[Wire], enable: Wire, clocks: [Wire; 2]) -> Self {
        assert_eq!(data.len(), q.len());
        let width = data.len() + 1;
        let mut luts = vec![0; width * 4];
        let port = |side, offset| Port { side, offset };
        let mut inputs = vec![
            (port(Side::North, 0), enable),
            (port(Side::West, 0), clocks[0]),
            (port(Side::West, 2), clocks[1]),
        ];
        let mut outputs = Vec::new();
        luts[0] = pack(|v| if v & N != 0 { route(v, W, E) } else { 0 });
        luts[2 * width] = pack(|v| route(v, W, E));
        for x in 1..width {
            inputs.push((port(Side::North, x), data[x - 1]));
            outputs.push((port(Side::South, x), q[x - 1]));
            for y in [0, 2] {
                luts[y * width + x] = crate::split::latch_cell(0);
                luts[(y + 1) * width + x] = crate::split::latch_cell(1);
            }
        }
        Self {
            width,
            luts,
            inputs,
            outputs,
            ticks: 0,
        }
    }

    /// Stages of an always-enabled shift register in one tile, so that
    /// each state feeds the next without a routed signal. Inputs are the
    /// data, sample and commit pins in that order.
    ///
    /// Up to six stages form one column pair: clocks on the left, latches
    /// on the right, four rows per stage. Sample enters at the top left
    /// and commit at the bottom left, running in opposite directions on
    /// the clock column. Longer chains fold into stacks of five stages
    /// that alternate downwards and upwards between a sample row and a
    /// turn row at the top and a turn row and a commit row at the bottom.
    pub fn chain(data: Wire, q: Wire, stages: usize, clocks: [Wire; 2]) -> Self {
        assert!(stages > 0);
        let port = |side, offset| Port { side, offset };
        // First cell of a latch in flow direction, then its echo.
        let hold =
            |from: u8, to: u8| pack(move |v| route(v, if v & W != 0 { from } else { to }, to));
        let echo = |from: u8| pack(move |v| route(v, from, N | S));
        // The clock column passes sample down and commit up.
        let clock = |tap: u8| pack(move |v| route(v, N, S) | route(v, S, N) | route(v, tap, E));
        let stage = |luts: &mut [u64], width: usize, x: usize, rows: [usize; 4], down: bool| {
            let (from, to) = if down { (N, S) } else { (S, N) };
            for (i, y) in rows.into_iter().enumerate() {
                luts[y * width + x] = if i % 2 == 0 {
                    hold(from, to)
                } else {
                    echo(from)
                };
                luts[y * width + x - 1] = clock([N, 0, S, 0][i]);
            }
        };
        if stages <= 6 {
            let mut luts = vec![0; 8 * stages];
            for y in 0..4 * stages {
                luts[2 * y] = clock(0);
            }
            for k in 0..stages {
                stage(
                    &mut luts,
                    2,
                    1,
                    [4 * k, 4 * k + 1, 4 * k + 2, 4 * k + 3],
                    true,
                );
            }
            return Self {
                width: 2,
                luts,
                inputs: vec![
                    (port(Side::North, 1), data),
                    (port(Side::North, 0), clocks[0]),
                    (port(Side::South, 0), clocks[1]),
                ],
                outputs: vec![(port(Side::South, 1), q)],
                ticks: 0,
            };
        }
        const DEPTH: usize = 5;
        let stacks = stages.div_ceil(DEPTH);
        let width = 2 * stacks;
        let height = 4 * DEPTH + 4;
        let (turn, last) = (height - 2, height - 1);
        let mut luts = vec![0; width * height];
        for j in 0..stacks {
            let (c, x) = (2 * j, 2 * j + 1);
            let down = j % 2 == 0;
            let more = j + 1 < stacks;
            for y in 2..turn {
                luts[y * width + c] = clock(0);
                luts[y * width + x] = pack(|v| if down { route(v, N, S) } else { route(v, S, N) });
            }
            for k in 0..DEPTH.min(stages - j * DEPTH) {
                let y = |i| {
                    if down {
                        2 + 4 * k + i
                    } else {
                        turn - 1 - 4 * k - i
                    }
                };
                stage(&mut luts, width, x, [y(0), y(1), y(2), y(3)], down);
            }
            // Clock rows feed every clock column; the data pin and the
            // result cross them at the first and last latch column.
            luts[c] = pack(|v| route(v, if j == 0 { N } else { W }, S | E));
            luts[last * width + c] = pack(|v| route(v, if j == 0 { S } else { W }, N | E));
            luts[x] = pack(|v| {
                (if more { route(v, W, E) } else { 0 })
                    | if j == 0 { route(v, N, S) } else { 0 }
                    | if !more && !down { route(v, S, N) } else { 0 }
            });
            luts[last * width + x] = pack(|v| {
                (if more { route(v, W, E) } else { 0 })
                    | if !more && down { route(v, N, S) } else { 0 }
            });
            // Turn rows: stack j hands over to j + 1 at the bottom when it
            // runs down and at the top when it runs up.
            let cross = |up: bool| {
                pack(move |v| route(v, W, E) | if up { route(v, S, N) } else { route(v, N, S) })
            };
            luts[width + c] = if j > 0 && down {
                cross(false)
            } else {
                pack(|v| route(v, N, S))
            };
            luts[turn * width + c] = if !down {
                cross(true)
            } else {
                pack(|v| route(v, S, N))
            };
            luts[width + x] = pack(|v| match (down, more) {
                (true, _) if j == 0 => route(v, N, S),
                (true, _) => route(v, W, S),
                (false, true) => route(v, S, E),
                (false, false) => route(v, S, N),
            });
            luts[turn * width + x] = pack(|v| match (down, more) {
                (true, true) => route(v, N, E),
                (true, false) => route(v, N, S),
                (false, _) => route(v, W, N),
            });
        }
        let end = if stacks % 2 == 1 {
            Side::South
        } else {
            Side::North
        };
        Self {
            width,
            luts,
            inputs: vec![
                (port(Side::North, 1), data),
                (port(Side::North, 0), clocks[0]),
                (port(Side::South, 0), clocks[1]),
            ],
            outputs: vec![(port(end, width - 1), q)],
            ticks: 0,
        }
    }
}
pub struct Board {
    pub north: Vec<usize>,
    pub south: Vec<usize>,
    pub width: usize,
    pub height: usize,
    pub luts: Vec<u64>,
    pub origins: Vec<(usize, usize)>,
    pub edges: usize,
    pub sample: u64,
    pub commit: u64,
    pub period: u64,
}
fn outside(p: Port, x: usize, y: usize, w: usize, h: usize, stride: usize) -> usize {
    let i = p.cell(w, h).unwrap();
    let j = (y + i / w) * stride + x + i % w;
    [j - stride, j + 1, j + stride, j - 1][p.side as usize]
}
fn relay(lut: &mut u64, from: u8, to: u8) {
    *lut |= pack(|v| route(v, from, to));
}

/// Logic tiles precede registers in topological order. Inputs enter on the
/// north edge; outputs leave on the south edge. The last two inputs drive
/// the sample/commit strobes when storage is present.
pub fn assemble(
    tiles: &[Tile],
    logic: usize,
    inputs: &[Wire],
    outputs: &[Wire],
    gap: usize,
    rounds: u32,
) -> Option<Board> {
    if gap < 2 || logic > tiles.len() {
        return None;
    }
    let mut order: Vec<_> = (0..tiles.len()).collect();
    let mut rank = BTreeMap::new();
    for (i, t) in tiles[..logic].iter().enumerate() {
        for &(_, w) in t.inputs.iter().chain(&t.outputs) {
            rank.entry(w).or_insert(i);
        }
    }
    order.sort_by_key(|&j| {
        if j < logic {
            j
        } else {
            let t = &tiles[j];
            t.outputs
                .iter()
                .chain(&t.inputs[1.min(t.inputs.len())..])
                .filter_map(|(_, w)| rank.get(w))
                .copied()
                .min()
                .unwrap_or(logic)
        }
    });
    let (width, h, origins) = place(tiles, &mut order, gap);
    let w = width.max(inputs.len()).max(outputs.len()).max(2 * gap);
    let size = w.checked_mul(h)?;
    if size > 16_000_000 {
        return None;
    }
    let mut luts = vec![0; size];
    let mut blocked = vec![false; size];
    let mut drivers = BTreeMap::new();
    let mut sinks = Vec::new();
    let pos = |i: usize, n: usize| (2 * i + 1) * w / (2 * n);
    for (i, &s) in inputs.iter().enumerate() {
        drivers.insert(s, (pos(i, inputs.len()), N));
    }
    for (i, &s) in outputs.iter().enumerate() {
        sinks.push((s, (h - 1) * w + pos(i, outputs.len()), S));
    }
    for (j, t) in tiles.iter().enumerate() {
        let (x, y) = origins[j];
        let height = t.luts.len() / t.width;
        for (r, line) in t.luts.chunks_exact(t.width).enumerate() {
            let k = (y + r) * w + x;
            luts[k..k + t.width].copy_from_slice(line);
            // An empty cell can relay into another empty cell. Live
            // neighbours remain obstacles, so their inputs stay unchanged.
            for (cell, &lut) in blocked[k..k + t.width].iter_mut().zip(line) {
                *cell = lut != 0;
            }
        }
        let at = |p| outside(p, x, y, t.width, height, w);
        // Reserve the edge inside every declared port, including LOW
        // outputs. Parent routes cannot acquire a child's boundary pin.
        for &(p, _) in t.inputs.iter().chain(&t.outputs) {
            let k = at(p);
            blocked[[k + w, k - 1, k - w, k + 1][p.side as usize]] = true;
        }
        for &(p, s) in &t.outputs {
            if drivers
                .insert(s, (at(p), 1 << ((p.side as u8) ^ 2)))
                .is_some()
            {
                return None;
            }
        }
        for &(p, s) in &t.inputs {
            sinks.push((s, at(p), 1 << ((p.side as u8) ^ 2)));
        }
    }
    let mut nets = Vec::new();
    let mut ids = BTreeMap::new();
    for (pin, &(s, k, to)) in sinks.iter().enumerate() {
        if let Wire::Constant(v) = s {
            if v {
                luts[k] |= pack(|_| to);
            }
            continue;
        }
        let &(root, mask) = drivers.get(&s)?;
        let i = *ids.entry(s).or_insert_with(|| {
            let mut n = Net::new(root);
            n.source_mask = mask;
            nets.push(n);
            nets.len() - 1
        });
        nets[i].sinks.push((k, pin));
    }
    if !obstacles(w, h, &mut nets, false, blocked, rounds) {
        return None;
    }
    let mut delays = vec![0; sinks.len()];
    let mut edges = 0;
    for n in nets {
        edges += n.paths.len();
        for (edge, mask) in n.paths {
            relay(&mut luts[edge / 4], mask, 1 << (edge % 4));
        }
        for (pin, mask, t) in n.arrivals {
            let (_, k, to) = sinks[pin];
            relay(&mut luts[k], mask, to);
            delays[pin] = t + 1;
        }
    }
    for (i, &(signal, k, to)) in sinks.iter().enumerate() {
        if let Some(&source) = drivers.get(&signal)
            && !matches!(signal, Wire::Constant(_))
            && !trunk::check_path(w, &luts, source, (k, to), delays[i])
        {
            return None;
        }
    }
    let (sample, commit, period) = timing(tiles, logic, outputs, &delays);
    let north = (0..inputs.len()).map(|i| pos(i, inputs.len())).collect();
    let south = (0..outputs.len()).map(|i| pos(i, outputs.len())).collect();
    Some(Board {
        width: w,
        height: h,
        luts,
        origins,
        edges,
        sample,
        commit,
        period,
        north,
        south,
    })
}
// Recursively bisect the actual connectivity graph. Rank refinement
// groups data lanes, then exchange opposite vertices to reduce the cut.
fn place(tiles: &[Tile], order: &mut [usize], gap: usize) -> (usize, usize, Vec<(usize, usize)>) {
    let mut driver = BTreeMap::new();
    for (i, t) in tiles.iter().enumerate() {
        for &(_, s) in &t.outputs {
            driver.insert(s, i);
        }
    }
    let mut edges = vec![Vec::new(); tiles.len()];
    for (i, t) in tiles.iter().enumerate() {
        for (_, s) in &t.inputs {
            if let Some(&j) = driver.get(s)
                && i != j
            {
                edges[i].push(j);
                edges[j].push(i);
            }
        }
    }
    struct Cut {
        adj: Vec<Vec<usize>>,
        side: Vec<u8>,
        rank: Vec<i64>,
        pos: Vec<(usize, usize)>,
    }
    impl Cut {
        fn gain(&self, i: usize) -> i64 {
            self.adj[i]
                .iter()
                .filter(|&&j| self.side[j] != 0)
                .map(|&j| if self.side[j] == self.side[i] { -1 } else { 1 })
                .sum()
        }
        fn split(
            &mut self,
            tiles: &[Tile],
            ids: &mut [usize],
            gap: usize,
            horizontal: bool,
        ) -> (usize, usize) {
            if let [i] = ids {
                let t = &tiles[*i];
                return (t.width + gap, t.luts.len() / t.width + gap);
            }
            if ids.is_empty() {
                return (0, 0);
            }
            for &i in ids.iter() {
                self.side[i] = 1;
            }
            for _ in 0..9 {
                for (r, &i) in ids.iter().enumerate() {
                    self.rank[i] = (r as i64) * 1024;
                }
                for &i in ids.iter() {
                    let (mut sum, mut count) = (0, 0);
                    for &j in &self.adj[i] {
                        if self.side[j] != 0 {
                            sum += self.rank[j];
                            count += 1;
                        }
                    }
                    if count > 0 {
                        self.rank[i] = (self.rank[i] + 3 * sum / count) / 4;
                    }
                }
                ids.sort_by_key(|&i| self.rank[i]);
            }
            let mid = ids.len() / 2;
            for &i in &ids[mid..] {
                self.side[i] = 2;
            }
            for _ in 0..6 {
                let (a, b) = ids.split_at(mid);
                let (mut left, mut right) = (a.to_vec(), b.to_vec());
                for list in [&mut left, &mut right] {
                    list.sort_by_cached_key(|&i| -self.gain(i));
                }
                let mut moved = false;
                for (i, j) in left.into_iter().zip(right) {
                    let cost = self.adj[i].iter().filter(|&&k| k == j).count() as i64 * 2;
                    if self.gain(i) + self.gain(j) > cost {
                        self.side[i] = 2;
                        self.side[j] = 1;
                        moved = true;
                    }
                }
                if !moved {
                    break;
                }
                ids.sort_by_key(|&i| self.side[i]);
            }
            for &i in ids.iter() {
                self.side[i] = 0;
            }
            let (a, b) = ids.split_at_mut(mid);
            let (w, h) = self.split(tiles, a, gap, !horizontal);
            let (u, v) = self.split(tiles, b, gap, !horizontal);
            for &i in b.iter() {
                if horizontal {
                    self.pos[i].0 += w
                } else {
                    self.pos[i].1 += h
                }
            }
            if horizontal {
                (w + u, h.max(v))
            } else {
                (w.max(u), h + v)
            }
        }
    }
    let mut cut = Cut {
        adj: edges,
        side: vec![0; tiles.len()],
        rank: vec![0; tiles.len()],
        pos: vec![(gap, gap); tiles.len()],
    };
    let (w, h) = cut.split(tiles, order, gap, true);
    (w + gap, h + gap, cut.pos)
}
fn timing(tiles: &[Tile], logic: usize, outputs: &[Wire], delays: &[u64]) -> (u64, u64, u64) {
    let mut ready = BTreeMap::new();
    let mut next = outputs.len();
    let (mut settle, mut sample_path, mut commit_path) = (0, 0, 0);
    for (j, t) in tiles.iter().enumerate() {
        let mut at = 0;
        // A clock crosses at most the width and the height of its tile.
        let skew = (t.width + t.luts.len() / t.width) as u64;
        for (i, (_, s)) in t.inputs.iter().enumerate() {
            let d = delays[next];
            next += 1;
            if j >= logic && i == 1 {
                sample_path = sample_path.max(d + skew);
                continue;
            }
            if j >= logic && i == 2 {
                // The committed state may then run the height again
                // to reach the next stage or the pin.
                commit_path = commit_path.max(d + skew + (t.luts.len() / t.width) as u64);
                continue;
            }
            at = at.max(ready.get(s).copied().unwrap_or(0) + d);
        }
        settle = settle.max(at + t.ticks);
        if j < logic {
            for (_, s) in &t.outputs {
                ready.insert(*s, at + t.ticks);
            }
        }
    }
    for (i, s) in outputs.iter().enumerate() {
        settle = settle.max(ready.get(s).copied().unwrap_or(0) + delays[i]);
    }
    let sample = settle + 1;
    let commit = sample + sample_path + 4;
    (sample, commit, commit + commit_path + 4)
}
pub mod fold;
mod serial;
pub mod system;
pub mod trunk;
