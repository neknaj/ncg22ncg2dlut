//! Acyclic layout. Signals travel south; each gate row gathers its
//! operands horizontally and emits the result directly onto a vertical track.
use crate::{E, N, Netlist, S, W, Wire, compact::pack, route};
use alloc::{collections::BTreeSet, vec, vec::Vec};

mod cuts;
mod search;

struct Junction {
    dest: usize,
    center: usize,
    above: Vec<(usize, usize)>,
    below: Option<(usize, usize)>,
    table: u16,
}
impl Junction {
    fn new(cols: &[usize], dest: usize, table: u16) -> Self {
        let mut above: Vec<_> = cols.iter().copied().enumerate().collect();
        above.sort_by_key(|p| p.1);
        // The lower input may not overwrite the track that carries the result.
        let below = if above.len() == 4 {
            Some(above.remove(if above[3].1 == dest { 0 } else { 3 }))
        } else {
            None
        };
        let center = match above.len() {
            3 => above[1].1,
            2 => dest.clamp(above[0].1, above[1].1),
            _ => dest,
        };
        Self {
            dest,
            center,
            above,
            below,
            table,
        }
    }
    fn lut(&self, x: usize, vertical: bool) -> u64 {
        let mut east = 0;
        let mut west = 0;
        let mut south = if vertical || self.below.is_some_and(|(_, s)| s == x) {
            N
        } else {
            0
        };
        let c = self.center;
        for &(_, s) in &self.above {
            if s <= x && x < c {
                east = if s == x { N } else { W };
            }
            if c < x && x <= s {
                west = if s == x { N } else { E };
            }
        }
        if x != c {
            if x == self.dest {
                south = if x < c { E } else { W };
            } else if self.dest < x && x < c {
                west = E;
            } else if c < x && x < self.dest {
                east = W;
            }
            if east | west | south == 0 {
                return 0;
            }
            return pack(|i| route(i, east, E) | route(i, west, W) | route(i, south, S));
        }
        let dir = if self.dest == c {
            S
        } else if self.dest < c {
            W
        } else {
            E
        };
        pack(|i| {
            let mut addr = 0;
            for &(axis, col) in &self.above {
                let from = if col < x {
                    W
                } else if col > x {
                    E
                } else {
                    N
                };
                if i & from != 0 {
                    addr |= 1 << axis;
                }
            }
            if let Some((axis, _)) = self.below
                && i & S != 0
            {
                addr |= 1 << axis;
            }
            route(i, south, S) | if self.table >> addr & 1 != 0 { dir } else { 0 }
        })
    }
}
pub use search::Objective;

enum Row {
    Input(usize),
    Join(Junction),
    Lift(usize, usize),
    Gate { dest: usize, terms: Terms },
    Output(Option<usize>, bool),
    Empty,
}

pub struct Feed {
    rows: Vec<Row>,
    // Non-overlapping half-open ranges of vertical links, indexed by column.
    spans: Vec<Vec<(usize, usize)>>,
    pub ticks: u64,
    pub output_start: u32,
}
// None is a constant; polarity is its value or the inversion of a source.
type Signal = (Option<usize>, bool);
type Terms = Vec<(usize, bool)>;
#[derive(Clone)]
struct Cone {
    origin: usize,
    terms: Terms,
    table: Option<u16>,
}

// Enumerate exact two-wire cuts. A common pair under both operands can
// replace a whole NOR subgraph, including XOR and XNOR.
fn binary_cuts(n: usize, gates: &mut [Terms]) -> Vec<Option<u8>> {
    let mut cuts: Vec<Vec<(usize, usize, u8)>> = vec![Vec::new(); n];
    let mut tables = Vec::new();
    for terms in gates {
        let [(a, ia), (b, ib)] = [terms[0], terms[1]];
        let mut choices = Vec::new();
        for (x, y) in
            core::iter::once((a, b)).chain(cuts[a].iter().chain(&cuts[b]).map(|&(x, y, _)| (x, y)))
        {
            let read = |s: usize| {
                if s == x {
                    Some(10u8)
                } else if s == y {
                    Some(12)
                } else {
                    cuts[s]
                        .iter()
                        .find(|&&(u, v, _)| u == x && v == y)
                        .map(|c| c.2)
                }
            };
            if let (Some(l), Some(r)) = (read(a), read(b)) {
                let t = !((l ^ if ia { 15 } else { 0 }) | (r ^ if ib { 15 } else { 0 })) & 15;
                if !choices.contains(&(x, y, t)) {
                    choices.push((x, y, t));
                    if choices.len() == 16 {
                        break;
                    }
                }
            }
        }
        let table = choices
            .iter()
            .skip(1)
            .find(|c| matches!(c.2, 6 | 9))
            .or_else(|| choices.get(1))
            .map(|&(x, y, t)| {
                *terms = vec![(x, false), (y, false)];
                t
            });
        tables.push(table);
        cuts.push(choices);
    }
    tables
}
fn cones(net: &Netlist) -> Option<(Vec<Cone>, Vec<Signal>)> {
    let n = net.inputs;
    let mut signals: Vec<Signal> = Vec::new();
    let mut gates = Vec::new();
    let read = |w, signals: &[Signal]| match w {
        Wire::Input(i) => Some((Some(i), false)),
        Wire::Constant(b) => Some((None, b)),
        Wire::Gate(i) => signals.get(i).copied(),
    };
    let mut indices = Vec::new();
    for (index, g) in net.gates.iter().enumerate() {
        let mut a = read(g.left, &signals)?;
        let mut b = read(g.right, &signals)?;
        if a > b {
            core::mem::swap(&mut a, &mut b);
        }
        let out = if a.0 == b.0 && a.1 != b.1 || a == (None, true) {
            (None, false)
        } else if a == b || a == (None, false) {
            (b.0, !b.1)
        } else {
            indices.push(index);
            gates.push(vec![(a.0?, a.1), (b.0?, b.1)]);
            (Some(n + gates.len() - 1), false)
        };
        signals.push(out);
    }
    let mut outputs = net
        .outputs
        .iter()
        .map(|&w| read(w, &signals))
        .collect::<Option<Vec<_>>>()?;
    let tables = binary_cuts(n, &mut gates);
    let mut uses = vec![0usize; n + gates.len()];
    for &(s, _) in &outputs {
        if let Some(j) = s {
            uses[j] += 1;
        }
    }
    for (j, terms) in gates.iter().enumerate().rev() {
        if uses[n + j] > 0 {
            for &(s, _) in terms {
                uses[s] += 1;
            }
        }
    }
    // An inverted single-use NOR contributes its operands to the next OR.
    // Fold only disjoint sources so each tap has a unique polarity.
    for j in 0..gates.len() {
        let (before, rest) = gates.split_at_mut(j);
        let terms = &mut rest[0];
        if uses[n + j] == 0 || tables[j].is_some() {
            continue;
        }
        for k in (0..terms.len()).rev() {
            let (s, inv) = terms[k];
            if !inv || s < n || uses[s] != 1 || tables[s - n].is_some() {
                continue;
            }
            let extra = &before[s - n];
            if terms.len() + extra.len() > 5
                || extra.iter().any(|a| terms.iter().any(|b| a.0 == b.0))
            {
                continue;
            }
            terms.swap_remove(k);
            terms.extend_from_slice(extra);
            uses[s] = 0;
        }
    }
    let mut map: Vec<_> = (0..n).collect();
    let mut live = Vec::new();
    for (j, mut terms) in gates.into_iter().enumerate() {
        map.push(n + live.len());
        if uses[n + j] == 0 {
            continue;
        }
        for (s, _) in &mut terms {
            *s = map[*s];
        }
        live.push(Cone {
            origin: indices[j],
            terms,
            table: tables[j].map(u16::from),
        });
    }
    for (s, _) in &mut outputs {
        *s = s.map(|i| map[i]);
    }
    Some((live, outputs))
}

impl Feed {
    pub fn width(&self) -> u32 {
        self.spans.len().max(1) as u32
    }
    pub fn height(&self) -> u32 {
        self.rows.len().max(1) as u32
    }

    pub fn new(net: &Netlist) -> Option<Self> {
        net.layout().ok()?;
        let n = net.inputs;
        let (gates, outputs) = cones(net)?;
        Self::place(n, &gates, &outputs, false)
    }
    fn place(n: usize, gates: &[Cone], outputs: &[Signal], near: bool) -> Option<Self> {
        let first = n + gates.len();
        let mut end: Vec<_> = (0..first).collect();
        for (j, gate) in gates.iter().enumerate() {
            for &(s, _) in &gate.terms {
                end[s] = n + j;
            }
        }
        for (j, &(s, _)) in outputs.iter().enumerate() {
            if let Some(i) = s {
                end[i] = first + j;
            }
        }
        let mut pos: Vec<_> = (0..first + outputs.len()).collect();
        let mut extra = 0;
        for (j, gate) in gates.iter().enumerate() {
            pos[n + j] += extra;
            if gate.table.is_some() && gate.terms.len() == 4 {
                extra += 1;
            }
        }
        for y in &mut pos[first..] {
            *y += extra;
        }
        let mut release = vec![Vec::new(); first];
        let mut free = BTreeSet::<usize>::new();
        let mut columns = vec![0usize; first];
        let mut ready = vec![0u64; first];
        let mut spans: Vec<Vec<(usize, usize)>> = Vec::new();
        let mut rows = Vec::new();
        for y in 0..first {
            free.extend(release[y].iter().copied());
            if end[y] == y {
                rows.push(Row::Empty);
                continue;
            }
            // A final consumer may reuse its operand's track in this very cell.
            let preferred = if near && y >= n && !gates[y - n].terms.is_empty() {
                let terms = &gates[y - n].terms;
                let mid = terms.iter().map(|&(s, _)| columns[s]).sum::<usize>() / terms.len();
                let left = free.range(..=mid).next_back();
                let right = free.range(mid..).next();
                left.into_iter()
                    .chain(right)
                    .copied()
                    .min_by_key(|&x| x.abs_diff(mid))
            } else {
                None
            };
            let dest = preferred
                .and_then(|x| free.take(&x))
                .or_else(|| free.pop_first())
                .unwrap_or_else(|| {
                    spans.push(Vec::new());
                    spans.len() - 1
                });
            columns[y] = dest;
            spans[dest].push((pos[y], pos[end[y]]));
            if end[y] < first {
                release[end[y]].push(dest);
            }
            if y < n {
                rows.push(Row::Input(dest));
                ready[y] = dest as u64 + 1;
            } else {
                let terms = &gates[y - n].terms;
                if let Some(table) = gates[y - n].table {
                    let cols: Vec<_> = terms.iter().map(|&(s, _)| columns[s]).collect();
                    let join = Junction::new(&cols, dest, table);
                    let mut t = 1;
                    for (axis, &(s, _)) in terms.iter().enumerate() {
                        let detour = if join.below.is_some_and(|(a, _)| a == axis) {
                            2
                        } else {
                            0
                        };
                        t = t.max(
                            ready[s]
                                + (pos[y] - pos[s]
                                    + columns[s].abs_diff(join.center)
                                    + join.center.abs_diff(dest)
                                    + detour) as u64,
                        );
                    }
                    ready[y] = t;
                    let lower = join.below.map(|(_, s)| Row::Lift(s, join.center));
                    rows.push(Row::Join(join));
                    if let Some(row) = lower {
                        rows.push(row);
                    }
                    continue;
                }
                ready[y] = terms
                    .iter()
                    .map(|&(s, _)| {
                        ready[s] + (pos[y] - pos[s]) as u64 + columns[s].abs_diff(dest) as u64
                    })
                    .max()?;
                rows.push(Row::Gate {
                    dest,
                    terms: terms.iter().map(|&(s, inv)| (columns[s], inv)).collect(),
                });
            }
        }
        let mut ticks = 1;
        for &(src, inv) in outputs {
            if let Some(s) = src {
                ticks = ticks.max(ready[s] + (rows.len() - pos[s]) as u64 + columns[s] as u64);
            }
            rows.push(Row::Output(src.map(|s| columns[s]), inv));
        }
        Some(Self {
            rows,
            spans,
            ticks,
            output_start: (first + extra) as u32,
        })
    }
    pub fn lut(&self, x: u32, y: u32) -> u64 {
        let (x, y) = (x as usize, y as usize);
        let Some(row) = self.rows.get(y) else {
            return 0;
        };
        if x >= self.width() as usize {
            return 0;
        }
        let vertical = self.spans.get(x).is_some_and(|ranges| {
            let j = ranges.partition_point(|&(_, end)| end <= y);
            ranges.get(j).is_some_and(|&(start, _)| start < y)
        });
        let mut west = 0;
        let mut east = 0;
        let mut south = if vertical { N } else { 0 };
        let mut constant = 0;
        let mut invert = false;
        let mut flip = 0;
        match *row {
            Row::Empty => {}
            Row::Input(dest) => {
                if x < dest {
                    east = W;
                } else if x == dest {
                    south = W;
                }
            }
            Row::Output(src, high) => {
                if high && src.is_none() && x == 0 {
                    constant = W;
                }
                if let Some(s) = src {
                    if x < s {
                        west = E;
                    } else if x == s {
                        west = N;
                        if high {
                            flip = N;
                        }
                    }
                }
            }
            Row::Join(ref j) => return j.lut(x, vertical),
            Row::Lift(src, c) => {
                if x == c {
                    return pack(|i| route(i, south, S) | route(i, if src < x { W } else { E }, N));
                }
                if src <= x && x < c {
                    east = if src == x { N } else { W };
                }
                if c < x && x <= src {
                    west = if src == x { N } else { E };
                }
            }
            Row::Gate { dest, ref terms } => {
                if x == dest {
                    invert = true;
                }
                for &(s, inv) in terms {
                    if s == x && inv {
                        flip = N;
                    }
                    if x == dest {
                        south |= if s < x {
                            W
                        } else if s > x {
                            E
                        } else {
                            N
                        };
                    } else if s <= x && x < dest {
                        east |= if s == x { N } else { W };
                    } else if dest < x && x <= s {
                        west |= if s == x { N } else { E };
                    }
                }
            }
        }
        if west | east | south | constant == 0 && !invert {
            return 0;
        }
        pack(|i| {
            constant
                | route(i ^ flip, west, W)
                | route(i ^ flip, east, E)
                | (route(if invert { i ^ flip } else { i }, south, S) ^ if invert { S } else { 0 })
        })
    }
}
pub mod planar;
