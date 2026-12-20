//! Interval-coloured horizontal channels and vertical bus trunks.
use super::*;
use core::cmp::Reverse;
#[derive(Clone, Copy)]
struct Pin {
    // tile, port, escape x within column, channel, sink index
    tile: usize,
    port: Port,
    x: usize,
    row: usize,
    sink: Option<usize>,
}
struct Signal {
    src: Pin,
    loads: Vec<Pin>,
    col: usize,
    rail: usize,
    lanes: BTreeMap<usize, usize>,
}
// A branch uses west outputs on (lo,root] and east outputs on
// [root,hi). A vertical tap uses neither. Endpoints may touch.
fn lanes(
    mut spans: Vec<(usize, usize, usize, usize)>,
    mut assign: impl FnMut(usize, usize),
) -> usize {
    spans.sort_unstable_by_key(|&(lo, hi, _, root)| (lo, root, Reverse(hi)));
    let mut ends: Vec<[usize; 2]> = Vec::new();
    for (lo, hi, id, root) in spans {
        debug_assert!((lo..=hi).contains(&root));
        let lane = ends
            .iter()
            .position(|&[west, east]| (lo == root || west <= lo) && (root == hi || east <= root))
            .unwrap_or_else(|| {
                ends.push([0, 0]);
                ends.len() - 1
            });
        if lo < root {
            ends[lane][0] = root;
        }
        if root < hi {
            ends[lane][1] = hi;
        }
        assign(id, lane);
    }
    ends.len()
}
#[test]
fn reuse_opposite_half_of_a_branch() {
    let mut ids = [0; 5];
    let n = lanes(
        vec![
            (0, 8, 0, 4),
            (0, 4, 1, 0),
            (4, 8, 2, 8),
            (2, 2, 3, 2),
            (1, 3, 4, 3),
        ],
        |i, k| ids[i] = k,
    );
    assert_eq!(n, 2);
    assert_eq!(ids, [0, 0, 0, 0, 1]);
}
#[derive(Clone, Copy)]
struct Path {
    p: usize,
    mask: u8,
    t: u64,
}
struct Canvas {
    w: usize,
    luts: Vec<u64>,
    used: Vec<u8>,
    edges: usize,
}
impl Canvas {
    fn send(&mut self, a: Path, dir: u8) {
        assert_eq!(
            self.used[a.p] & dir,
            0,
            "conflicting physical drivers at {}",
            a.p
        );
        self.used[a.p] |= dir;
        relay(&mut self.luts[a.p], a.mask, dir);
        self.edges += 1;
    }
    fn line(&mut self, mut a: Path, to: usize) -> Path {
        if a.p == to {
            return a;
        }
        let vertical = a.p % self.w == to % self.w;
        assert!(vertical || a.p / self.w == to / self.w);
        let (dir, mask, step) = match (vertical, to > a.p) {
            (false, true) => (E, W, 1),
            (false, false) => (W, E, usize::MAX),
            (true, true) => (S, N, self.w),
            (true, false) => (N, S, self.w.wrapping_neg()),
        };
        while a.p != to {
            self.send(a, dir);
            a.p = a.p.wrapping_add(step);
            a.mask = mask;
            a.t += 1;
        }
        a
    }
    fn branch(&mut self, a: Path, lo: usize, hi: usize) {
        if a.p > lo {
            self.line(a, lo);
        }
        if a.p < hi {
            self.line(a, hi);
        }
    }
    fn tap(&self, a: Path, to: usize) -> Path {
        if a.p == to {
            return a;
        }
        let vert = a.p % self.w == to % self.w;
        let mask = match (vert, to > a.p) {
            (false, true) => W,
            (false, false) => E,
            (true, true) => N,
            (true, false) => S,
        };
        Path {
            p: to,
            mask,
            t: a.t + (a.p.abs_diff(to) / if vert { self.w } else { 1 }) as u64,
        }
    }
}
// Build a second order bottom-up. A high fanout driver has only a
// fraction of the affinity of a point-to-point data link.
fn clusters(tiles: &[Tile]) -> Vec<usize> {
    let mut src = BTreeMap::new();
    let mut fan = BTreeMap::new();
    for (i, t) in tiles.iter().enumerate() {
        for &(_, w) in &t.outputs {
            src.insert(w, i);
        }
        for &(_, w) in &t.inputs {
            *fan.entry(w).or_insert(0usize) += 1;
        }
    }
    let mut adj = Vec::new();
    for (i, t) in tiles.iter().enumerate() {
        for &(_, w) in &t.inputs {
            if let Some(&j) = src.get(&w)
                && j != i
            {
                adj.push((i, j, 4096 / fan[&w]));
            }
        }
    }
    let mut groups: Vec<_> = (0..tiles.len()).map(|i| vec![i]).collect();
    let mut owner: Vec<_> = (0..tiles.len()).collect();
    let mut cap = 2;
    loop {
        let mut weights = BTreeMap::new();
        let mut degree = vec![0usize; tiles.len()];
        for &(i, j, w) in &adj {
            let a = owner[i];
            let b = owner[j];
            if a != b {
                *weights.entry((a.min(b), a.max(b))).or_insert(0usize) += w;
                degree[a] += w;
                degree[b] += w;
            }
        }
        let mut edges: Vec<_> = weights
            .into_iter()
            .map(|((i, j), w)| {
                (
                    Reverse(w * 8192 / (1 + degree[i].min(degree[j]))),
                    Reverse(w),
                    i,
                    j,
                )
            })
            .collect();
        edges.sort_unstable();
        for (_, _, a, b) in edges {
            if owner[a] != a || owner[b] != b || groups[a].len() + groups[b].len() > cap {
                continue;
            }
            let old = core::mem::take(&mut groups[b]);
            for &v in &old {
                owner[v] = a;
            }
            groups[a].extend(old);
        }
        if cap >= tiles.len() {
            break;
        }
        cap *= 2;
    }
    groups.into_iter().flatten().collect()
}

pub fn connect(
    tiles: &[Tile],
    logic: usize,
    input: &[Wire],
    output: &[Wire],
    cols: usize,
) -> Option<Board> {
    connect_pinned(tiles, logic, input, output, cols, &[], &[])
}

/// Attach each (read signal, output index) to the reverse direction of
/// that south pin. The assignment is local to the south routing channel.
pub fn connect_pinned(
    tiles: &[Tile],
    logic: usize,
    input: &[Wire],
    output: &[Wire],
    cols: usize,
    south: &[usize],
    reads: &[(Wire, usize)],
) -> Option<Board> {
    if !south.is_empty() && south.len() != output.len() {
        return None;
    }
    if south.is_empty() && !reads.is_empty() {
        return None;
    }
    connect_planned(
        tiles,
        logic,
        input,
        output,
        cols,
        0,
        &|_| Some(south.to_vec()),
        reads,
    )
}

type Planner<'a> = dyn Fn(&[Vec<usize>]) -> Option<Vec<usize>> + 'a;
pub(super) fn connect_planned(
    tiles: &[Tile],
    logic: usize,
    input: &[Wire],
    output: &[Wire],
    cols: usize,
    floor: usize,
    south: &Planner<'_>,
    reads: &[(Wire, usize)],
) -> Option<Board> {
    if cols == 0 || logic > tiles.len() {
        return None;
    }
    let cols = cols.min(tiles.len().max(1));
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
                .chain(t.inputs.iter().skip(3))
                .filter_map(|(_, w)| rank.get(w))
                .copied()
                .min()
                .unwrap_or(logic)
        }
    });
    place(tiles, &mut order, 2);
    if order.len() > 128 {
        // Slot packing and exchange apply to the free-standing board. The
        // RAM bus search calls this once per candidate and keeps one
        // tile per slot.
        let widths: &[usize] = if floor == 0 && reads.is_empty() {
            &[0, 32, 48, 64, 96]
        } else {
            &[0]
        };
        let mut best = (usize::MAX, cols, Vec::new(), 0);
        let alt = clusters(tiles);
        for order in [&order, &alt] {
            for c in if logic > 0 {
                if floor > 0 {
                    [cols, 16, 17, 18, 19, 20, 21, 22, 23, 24, 32, 40]
                } else {
                    [cols, 6, 8, 10, 12, 14, 16, 20, 24, 32, 40, 48]
                }
            } else {
                [cols, 16, 24, 32, 48, 64, 96, 128, 160, 192, 224, 256]
            } {
                for (mode, pack) in (0..if logic > 0 { 6 } else { 4 })
                    .flat_map(|m| widths.iter().map(move |&p| (m, p)))
                {
                    let mut ids = order.clone();
                    if mode >= 4 {
                        ids.sort_by_key(|&i| {
                            if mode == 4 {
                                usize::from(i >= logic)
                            } else {
                                tiles[i].width.ilog2() as usize
                            }
                        });
                    } else if mode != 0 {
                        let mut slots: Vec<_> = (0..ids.len()).collect();
                        slots.sort_unstable_by_key(|&k| {
                            let y = k / c;
                            let x = if y.is_multiple_of(2) {
                                k % c
                            } else {
                                c - 1 - k % c
                            };
                            let (x, y) = if mode == 2 { (y, x) } else { (x, y) };
                            let mut z = 0usize;
                            for i in 0..16 {
                                z |= ((x >> i) & 1) << (2 * i + 1) | ((y >> i) & 1) << (2 * i);
                            }
                            if mode == 3 {
                                (x / 8, y / 8, z)
                            } else {
                                (0, 0, z)
                            }
                        });
                        for (&k, &i) in slots.iter().zip(order) {
                            ids[k] = i;
                        }
                    }
                    if let Some((w, h, _)) = layout(
                        tiles,
                        logic,
                        input,
                        output,
                        c,
                        &fill(tiles, &ids, pack, false),
                        true,
                        (south, reads),
                    ) && w.max(floor) * h < best.0
                    {
                        best = (w.max(floor) * h, c, ids, pack);
                    }
                }
            }
        }
        let mut slots = fill(tiles, &best.2, best.3, false);
        if best.3 > 0 {
            // Registers placed beside the logic they serve waste the rest
            // of a tall row but shorten most signals.
            let mut trial = fill(tiles, &order, best.3, true);
            refine(tiles, input, output, best.1, &mut trial, best.3);
            if let Some((w, h, _)) = layout(
                tiles,
                logic,
                input,
                output,
                best.1,
                &trial,
                true,
                (south, reads),
            ) && w * h < best.0
            {
                slots = trial;
            }
        }
        return layout(
            tiles,
            logic,
            input,
            output,
            best.1,
            &slots,
            false,
            (south, reads),
        )?
        .2;
    }
    layout(
        tiles,
        logic,
        input,
        output,
        cols,
        &fill(tiles, &order, 0, false),
        false,
        (south, reads),
    )?
    .2
}
// Escape columns on one side. Inputs descend from the channel and
// outputs ascend to it, so each pair can share one column.
fn edge(t: &Tile, side: Side) -> usize {
    let count = |pins: &[(Port, Wire)]| pins.iter().filter(|(p, _)| p.side == side).count();
    count(&t.inputs).max(count(&t.outputs))
}
fn span(t: &Tile) -> usize {
    t.width + edge(t, Side::West) + edge(t, Side::East)
}
// A slot holds tiles side by side up to `limit` cells; each keeps its
// own escape columns. Unless `mixed`, a slot holds similar heights.
fn fill(tiles: &[Tile], order: &[usize], limit: usize, mixed: bool) -> Vec<Vec<usize>> {
    let mut slots: Vec<Vec<usize>> = Vec::new();
    let (mut used, mut tall) = (0, 0);
    for &i in order {
        let t = &tiles[i];
        let high = t.luts.len() / t.width;
        if used == 0 || used + span(t) > limit || !mixed && 2 * high.min(tall) < high.max(tall) {
            slots.push(Vec::new());
            used = 0;
            tall = high;
        }
        used += span(t);
        slots.last_mut().unwrap().push(i);
    }
    slots
}
// Threshold-accepting moves and exchanges of tiles between slots. The
// cost is the half perimeter of each signal in columns and routing
// channels. Signals with more than 64 pins, such as clocks, are ignored.
fn refine(
    tiles: &[Tile],
    input: &[Wire],
    output: &[Wire],
    cols: usize,
    slots: &mut Vec<Vec<usize>>,
    limit: usize,
) {
    let rows = slots.len().div_ceil(cols);
    slots.resize(rows * cols, Vec::new());
    let place = |k: usize| {
        let r = k / cols;
        (
            if r.is_multiple_of(2) {
                k % cols
            } else {
                cols - 1 - k % cols
            },
            2 * r + 1,
        )
    };
    // Pin: tile and channel offset, or a fixed (column, channel).
    let mut ids = BTreeMap::new();
    let mut nets: Vec<Vec<(usize, usize, usize)>> = Vec::new();
    let mut of = vec![Vec::new(); tiles.len()];
    let none = usize::MAX;
    for (list, row) in [(input, 0), (output, 2 * rows + 1)] {
        for (i, &s) in list.iter().enumerate() {
            let n = *ids.entry(s).or_insert_with(|| {
                nets.push(Vec::new());
                nets.len() - 1
            });
            nets[n].push((none, i * cols / list.len(), row));
        }
    }
    for (i, t) in tiles.iter().enumerate() {
        for &(p, s) in t.inputs.iter().chain(&t.outputs) {
            if matches!(s, Wire::Constant(_)) {
                continue;
            }
            let n = *ids.entry(s).or_insert_with(|| {
                nets.push(Vec::new());
                nets.len() - 1
            });
            nets[n].push((i, 0, usize::from(p.side == Side::South)));
            of[i].push(n);
        }
    }
    for v in &mut of {
        v.sort_unstable();
        v.dedup();
        v.retain(|&n| nets[n].len() <= 64);
    }
    let mut at = vec![0; tiles.len()];
    let mut used = vec![0; slots.len()];
    for (k, v) in slots.iter().enumerate() {
        for &i in v {
            at[i] = k;
            used[k] += span(&tiles[i]);
        }
    }
    let cost = |n: usize, at: &[usize]| {
        let (mut x0, mut x1, mut y0, mut y1) = (usize::MAX, 0, usize::MAX, 0);
        for &(i, c, r) in &nets[n] {
            let (x, y) = if i == none {
                (c, r)
            } else {
                let (x, y) = place(at[i]);
                (x, y + r)
            };
            x0 = x0.min(x);
            x1 = x1.max(x);
            y0 = y0.min(y);
            y1 = y1.max(y);
        }
        (3 * (x1 - x0) + 2 * (y1 - y0)) as i64
    };
    let mut seed = 0x9E3779B97F4A7C15u64;
    let mut random = |n: usize| {
        seed ^= seed << 13;
        seed ^= seed >> 7;
        seed ^= seed << 17;
        (seed >> 11) as usize % n
    };
    let total = 8000 * tiles.len();
    let mut touched = Vec::new();
    let serpentine =
        |r: usize, c: usize| r * cols + if r.is_multiple_of(2) { c } else { cols - 1 - c };
    for step in 0..total {
        let a = random(tiles.len());
        let ka = at[a];
        let kb = if random(4) == 0 {
            random(slots.len())
        } else {
            // A nearby slot in either axis.
            let (c, y) = place(ka);
            let r = (y / 2 + random(5)).saturating_sub(2).min(rows - 1);
            let c = (c + random(5)).saturating_sub(2).min(cols - 1);
            serpentine(r, c)
        };
        if ka == kb {
            continue;
        }
        let sa = span(&tiles[a]);
        // Either move `a` into free space or exchange it with `b`.
        let swap = used[kb] + sa > limit || (!slots[kb].is_empty() && random(2) == 0);
        if swap && slots[kb].is_empty() {
            continue;
        }
        let b = if swap {
            slots[kb][random(slots[kb].len())]
        } else {
            a
        };
        let sb = span(&tiles[b]);
        if swap
            && (used[ka] - sa + sb > limit.max(used[ka])
                || used[kb] - sb + sa > limit.max(used[kb]))
        {
            continue;
        }
        touched.clear();
        touched.extend_from_slice(&of[a]);
        if swap {
            touched.extend_from_slice(&of[b]);
            touched.sort_unstable();
            touched.dedup();
        }
        let old: i64 = touched.iter().map(|&n| cost(n, &at)).sum();
        at[a] = kb;
        if swap {
            at[b] = ka;
        }
        let new: i64 = touched.iter().map(|&n| cost(n, &at)).sum();
        let cool = ((total - step) as u64 * 1024 / total as u64).pow(3) >> 20;
        if new - old > (40 * cool / 1024) as i64 {
            at[b] = kb;
            at[a] = ka;
            continue;
        }
        let pa = slots[ka].iter().position(|&i| i == a).unwrap();
        let pb = slots[kb].iter().position(|&i| i == b).unwrap_or(0);
        if swap {
            slots[ka][pa] = b;
            slots[kb][pb] = a;
            used[ka] = used[ka] - sa + sb;
            used[kb] = used[kb] - sb + sa;
        } else {
            slots[ka].remove(pa);
            slots[kb].push(a);
            used[ka] -= sa;
            used[kb] += sa;
        }
    }
}
fn layout(
    tiles: &[Tile],
    logic: usize,
    input: &[Wire],
    output: &[Wire],
    cols: usize,
    slots: &[Vec<usize>],
    estimate: bool,
    (plan, reads): (&Planner<'_>, &[(Wire, usize)]),
) -> Option<(usize, usize, Option<Board>)> {
    let mut column = vec![0; tiles.len() + 1];
    let mut width = vec![0; cols];
    let rows = slots.len().div_ceil(cols).max(1);
    let mut height = vec![0; rows];
    let mut origins = vec![(0, 0); tiles.len()];
    let mut offset = vec![0; tiles.len()];
    let mut channel = vec![0; tiles.len()];
    // Serpentine order keeps neighbours together at row boundaries.
    let mut used = vec![0; slots.len()];
    for (k, &i) in slots
        .iter()
        .enumerate()
        .flat_map(|(k, v)| v.iter().map(move |i| (k, i)))
    {
        let t = &tiles[i];
        offset[i] = used[k];
        used[k] += span(t);
        let r = k / cols;
        let c = if r.is_multiple_of(2) {
            k % cols
        } else {
            cols - 1 - k % cols
        };
        column[i] = c;
        channel[i] = 2 * r + 1;
        origins[i].0 = offset[i] + edge(t, Side::West);
        width[c] = width[c].max(used[k]);
        height[r] = height[r].max(t.luts.len() / t.width);
    }
    let last = 2 * rows + 1;
    let ext = tiles.len();
    let mut drivers = BTreeMap::new();
    let mut loads = Vec::new();
    for (side, list) in [(Side::North, input), (Side::South, output)] {
        for (index, &s) in list.iter().enumerate() {
            let c = index * cols / list.len();
            let offset = index - (c * list.len()).div_ceil(cols);
            width[c] = width[c].max(offset + 1);
            let inbound = side == Side::North;
            let pin = Pin {
                tile: ext + c,
                port: Port {
                    side,
                    offset: index,
                },
                x: offset,
                row: if inbound { 0 } else { last },
                sink: (!inbound).then_some(index),
            };
            if inbound {
                drivers.insert(s, pin);
            } else {
                loads.push((s, pin));
            }
        }
    }
    for &(wire, index) in reads {
        if index >= output.len() {
            return None;
        }
        let pin = Pin {
            tile: ext + index * cols / output.len(),
            port: Port {
                side: Side::South,
                offset: index,
            },
            x: 0,
            row: last,
            sink: None,
        };
        if drivers.insert(wire, pin).is_some() {
            return None;
        }
    }
    for (i, t) in tiles.iter().enumerate() {
        for (list, is_out) in [(&t.inputs, false), (&t.outputs, true)] {
            let (mut left, mut right) = (offset[i], origins[i].0 + t.width);
            for &(port, s) in list {
                let x = match port.side {
                    Side::North | Side::South => origins[i].0 + port.offset,
                    Side::West => {
                        left += 1;
                        left - 1
                    }
                    Side::East => {
                        right += 1;
                        right - 1
                    }
                };
                let pin = Pin {
                    tile: i,
                    port,
                    x,
                    row: channel[i] + usize::from(port.side == Side::South),
                    sink: (!is_out).then_some(loads.len()),
                };
                if is_out {
                    if drivers.insert(s, pin).is_some() {
                        return None;
                    }
                } else {
                    loads.push((s, pin));
                }
            }
        }
    }
    let col = |p: Pin| {
        if p.tile < ext {
            column[p.tile]
        } else {
            p.tile - ext
        }
    };
    let mut signals = Vec::<Signal>::new();
    let mut ids = BTreeMap::new();
    let mut constants = Vec::new();
    let mut delays = vec![0; loads.len()];
    for (s, p) in loads {
        if let Wire::Constant(b) = s {
            if b {
                constants.push(p);
            }
            continue;
        }
        let src = *drivers.get(&s)?;
        let i = *ids.entry(s).or_insert_with(|| {
            signals.push(Signal {
                src,
                loads: Vec::new(),
                col: 0,
                rail: 0,
                lanes: BTreeMap::new(),
            });
            signals.len() - 1
        });
        signals[i].loads.push(p);
    }
    // Allocate each trunk near its terminals while sharing opposite
    // directions. A branch uses the two directions on disjoint spans.
    let mut spans = Vec::new();
    for (i, s) in signals.iter_mut().enumerate() {
        let mut lo = col(s.src);
        let mut hi = lo;
        s.lanes.insert(s.src.row, 0);
        for &p in &s.loads {
            lo = lo.min(col(p));
            hi = hi.max(col(p));
            s.lanes.insert(p.row, 0);
        }
        if s.lanes.len() > 1 {
            spans.push((
                *s.lanes.keys().next()?,
                *s.lanes.keys().next_back()?,
                i,
                lo,
                hi + 1,
            ));
        }
    }
    spans.sort_unstable();
    let mut tracks: Vec<Vec<[usize; 2]>> = vec![vec![]; cols + 1];
    for (start, end, i, lo, hi) in spans {
        let root = signals[i].src.row;
        let middle = (lo + hi) / 2;
        let mut chosen = None;
        for d in 0..=cols {
            for c in [middle.wrapping_sub(d), middle + d] {
                if c > cols || c + 2 < lo || c > hi + 2 {
                    continue;
                }
                if let Some(k) = tracks[c]
                    .iter()
                    .position(|v| (start == root || v[0] <= start) && (end == root || v[1] <= root))
                {
                    chosen = Some((c, k));
                    break;
                }
            }
            if chosen.is_some() || d > hi - lo + 2 {
                break;
            }
        }
        let (c, k) = chosen.unwrap_or_else(|| {
            let c = (lo..=hi)
                .min_by_key(|&c| (tracks[c].len(), c.abs_diff(middle)))
                .unwrap();
            tracks[c].push([0, 0]);
            (c, tracks[c].len() - 1)
        });
        let v = &mut tracks[c][k];
        if start < root {
            v[0] = root + 1;
        }
        if root < end {
            v[1] = end + 1;
        }
        signals[i].col = c;
        signals[i].rail = k;
    }
    let mut base = vec![0; cols];
    let mut w = 0;
    // Project the vertical tracks before assigning physical RAM taps.
    // Both ends of a duplex signal contribute to its preferred column.
    let mut targets = vec![Vec::new(); output.len()];
    if !reads.is_empty() {
        let mut starts = Vec::new();
        let mut cursor = 0;
        for (c, t) in tracks.iter().enumerate() {
            starts.push(cursor);
            cursor += t.len() + width.get(c).copied().unwrap_or(0);
        }
        for s in &signals {
            if s.lanes.len() > 1 {
                for p in core::iter::once(&s.src).chain(&s.loads) {
                    if p.tile >= ext && p.row == last {
                        targets[p.port.offset].push(starts[s.col] + s.rail);
                    }
                }
            }
        }
    }
    let pins = plan(&targets)?;
    let fixed = pins.as_slice();
    if !fixed.is_empty() && fixed.len() != output.len() {
        return None;
    }
    let span = fixed.iter().max().map_or(0, |v| v + 1);
    let mut reserved = vec![false; span];
    for &x in fixed {
        if reserved[x] {
            return None;
        }
        reserved[x] = true;
    }
    // Child rectangles end above the south channel. Only a vertical
    // rail reaching this channel can conflict with its terminal stubs.
    let mut railbase = Vec::new();
    for (c, t) in tracks.iter().enumerate() {
        let mut assigned = vec![0; t.len()];
        let mut pending = Vec::new();
        for (k, track) in t.iter().enumerate() {
            if track.contains(&(last + 1)) {
                while w < span && reserved[w] {
                    pending.push(w);
                    w += 1;
                }
                assigned[k] = w;
                w += 1;
            }
        }
        for (k, track) in t.iter().enumerate() {
            if !track.contains(&(last + 1)) {
                assigned[k] = pending.pop().unwrap_or_else(|| {
                    w += 1;
                    w - 1
                });
            }
        }
        railbase.push(assigned);
        if c < cols {
            base[c] = w;
            w += width[c];
        }
    }
    for s in &mut signals {
        if s.lanes.len() > 1 {
            s.rail = railbase[s.col][s.rail];
        }
    }
    w = w.max(1).max(span);
    let x = |p: Pin| {
        if !fixed.is_empty() && p.tile >= ext && p.row == last {
            fixed[p.port.offset]
        } else {
            base[col(p)] + p.x
        }
    };
    let mut horizontal = vec![Vec::new(); last + 1];
    for (i, s) in signals.iter().enumerate() {
        let mut spans = BTreeMap::new();
        for &p in core::iter::once(&s.src).chain(&s.loads) {
            let p0 = if s.lanes.len() > 1 { s.rail } else { x(p) };
            let pair = spans.entry(p.row).or_insert((p0, p0));
            pair.0 = pair.0.min(x(p));
            pair.1 = pair.1.max(x(p));
        }
        for (r, (lo, hi)) in spans {
            horizontal[r].push((lo, hi, i, if r == s.src.row { x(s.src) } else { s.rail }));
        }
    }
    let mut top = vec![0; rows];
    let mut h = 1;
    for (r, v) in horizontal.into_iter().enumerate() {
        h += lanes(v, |i, k| {
            signals[i].lanes.insert(r, h + k);
        })
        .max(1);
        if r % 2 == 1 && r < last {
            top[r / 2] = h;
            h += height[r / 2];
        }
    }
    h += 1;
    let size = w.checked_mul(h)?;
    if estimate {
        return Some((w, h, None));
    }
    if size > 64_000_000 {
        return None;
    }
    let mut board = Canvas {
        w,
        luts: vec![0; size],
        used: vec![0; size],
        edges: 0,
    };
    for (i, t) in tiles.iter().enumerate() {
        let xx = base[column[i]] + origins[i].0;
        let yy = top[channel[i] / 2];
        origins[i] = (xx, yy);
        for (y, line) in t.luts.chunks(t.width).enumerate() {
            let k = (yy + y) * w + xx;
            board.luts[k..k + t.width].copy_from_slice(line);
        }
    }
    let endpoint = |p: Pin| {
        if p.tile >= ext {
            return (
                if p.row == 0 { x(p) } else { (h - 1) * w + x(p) },
                p.port.mask(),
            );
        }
        let t = &tiles[p.tile];
        let (xx, yy) = origins[p.tile];
        (
            outside(p.port, xx, yy, t.width, t.luts.len() / t.width, w),
            1 << (p.port.side as u8 ^ 2),
        )
    };
    let mut north = vec![0; input.len()];
    let mut south = vec![0; output.len()];
    for (i, v) in south.iter_mut().enumerate() {
        let c = i * cols / output.len();
        *v = if fixed.is_empty() {
            base[c] + i - (c * output.len()).div_ceil(cols)
        } else {
            fixed[i]
        };
    }
    for p in drivers.values() {
        if p.tile >= ext && p.row == 0 {
            north[p.port.offset] = x(*p);
        }
    }
    for p in constants {
        let (k, d) = endpoint(p);
        if p.tile >= ext {
            south[p.port.offset] = x(p);
        }
        board.luts[k] |= pack(|_| d);
        delays[p.sink?] = 1;
    }
    for s in &signals {
        let p = s.src;
        let (start, mask) = endpoint(p);
        let a = board.line(
            Path {
                p: start,
                mask,
                t: 0,
            },
            start / w * w + x(p),
        );
        let root = board.line(a, s.lanes[&p.row] * w + x(p));
        let rail = if s.lanes.len() > 1 {
            let src = root.p / w * w + s.rail;
            let lo = s
                .loads
                .iter()
                .filter(|l| l.row == p.row)
                .map(|&l| x(l))
                .min()
                .unwrap_or(s.rail)
                .min(s.rail);
            let hi = s
                .loads
                .iter()
                .filter(|l| l.row == p.row)
                .map(|&l| x(l))
                .max()
                .unwrap_or(s.rail)
                .max(s.rail);
            board.branch(root, root.p / w * w + lo, root.p / w * w + hi);
            let a = board.tap(root, src);
            board.branch(
                a,
                s.lanes.values().next()? * w + s.rail,
                s.lanes.values().next_back()? * w + s.rail,
            );
            Some(a)
        } else {
            None
        };
        for (&row, &y) in &s.lanes {
            let line = if row == p.row {
                root
            } else {
                board.tap(rail?, y * w + s.rail)
            };
            if row != p.row || rail.is_none() {
                let mut lo = line.p;
                let mut hi = line.p;
                for &l in &s.loads {
                    if l.row == row {
                        let j = y * w + x(l);
                        lo = lo.min(j);
                        hi = hi.max(j);
                    }
                }
                board.branch(line, lo, hi);
            }
            for &l in &s.loads {
                if l.row != row {
                    continue;
                }
                let (k, d) = endpoint(l);
                let tap = board.tap(line, y * w + x(l));
                let at = board.line(tap, k / w * w + x(l));
                let end = board.line(at, k);
                board.send(end, d);
                if l.tile >= ext {
                    south[l.port.offset] = x(l);
                }
                delays[l.sink?] = end.t + 1;
            }
        }
    }
    for s in &signals {
        for &l in &s.loads {
            if !check_path(
                w,
                &board.luts,
                endpoint(s.src),
                endpoint(l),
                delays[l.sink?],
            ) {
                return None;
            }
        }
    }
    let (sample, commit, period) = timing(tiles, logic, output, &delays);
    Some((
        w,
        h,
        Some(Board {
            width: w,
            height: h,
            luts: board.luts,
            origins,
            edges: board.edges,
            sample,
            commit,
            period,
            north,
            south,
        }),
    ))
}
// Trace each exported bit backwards using only the emitted LUTs. A wire
// must be an exact projection for all sixteen possible input patterns.
pub(super) fn check_path(
    w: usize,
    luts: &[u64],
    src: (usize, u8),
    sink: (usize, u8),
    ticks: u64,
) -> bool {
    let patterns = [
        0x1010101010101010,
        0x1100110011001100,
        0x1111000011110000,
        0x1111111100000000,
    ];
    let (mut i, mut d) = sink;
    for k in 0..ticks {
        let table = (luts[i] >> d.trailing_zeros()) & 0x1111111111111111;
        let Some(bit) = patterns.iter().position(|&v| v == table) else {
            return false;
        };
        if k + 1 == ticks {
            return (i, 1 << bit) == src;
        }
        i = match bit {
            0 if i >= w => i - w,
            1 if i % w + 1 < w => i + 1,
            2 if i + w < luts.len() => i + w,
            3 if i % w != 0 => i - 1,
            _ => return false,
        };
        d = 1 << (bit ^ 2);
    }
    false
}
