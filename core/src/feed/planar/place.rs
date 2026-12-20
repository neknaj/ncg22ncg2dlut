use super::super::Cone;
use alloc::{vec, vec::Vec};

// The positions stay in gate order, even when the geometry is transposed.
#[derive(Default, Clone)]
pub(super) struct Shape {
    pub w: usize,
    pub h: usize,
    pub pos: Vec<(usize, usize)>,
    pub boxes: Vec<[usize; 5]>,
}
/// Seed a common vertical datapath from ordered output pins. Propagate the
/// nearest output lane backwards; reserve its row across call boundaries.
pub(super) fn datapath(
    n: usize,
    gates: &[Cone],
    ids: &[usize],
    outputs: &[super::super::Signal],
    slots: usize,
) -> Option<Shape> {
    let h = outputs.len();
    if !(2..=512).contains(&h) {
        return None;
    }
    let mut tags = vec![(usize::MAX, 0usize); n + gates.len()];
    for (lane, &(signal, _)) in outputs.iter().enumerate() {
        if let Some(i) = signal {
            tags[i] = (0, lane);
        }
    }
    let mut targets = vec![(usize::MAX, 0); slots];
    for (j, g) in gates.iter().enumerate().rev() {
        let (depth, lane) = tags[n + j];
        if depth == usize::MAX {
            continue;
        }
        let dest = &mut targets[ids[j]];
        if depth < dest.0 {
            *dest = (depth, lane);
        }
        for &(i, _) in &g.terms {
            if depth + 1 < tags[i].0 {
                tags[i] = (depth + 1, lane);
            }
        }
    }
    // Spill into nearby lanes only if the destination row is full.
    let limit = slots.div_ceil(h) * 2;
    let mut rows = vec![Vec::new(); h];
    let mut order: Vec<_> = (0..slots).collect();
    order.sort_unstable_by_key(|&i| (targets[i].0, i));
    for i in order {
        let target = targets[i].1;
        let y = (0..h)
            .filter(|&y| rows[y].len() < limit)
            .min_by_key(|&y| (y.abs_diff(target), rows[y].len()))?;
        rows[y].push(i);
    }
    let mut taps = vec![Vec::new(); n + gates.len()];
    for (j, g) in gates.iter().enumerate() {
        for &(i, _) in &g.terms {
            taps[i].push(ids[j]);
        }
    }
    // Allocate one horizontal track for the first tap in each lane.
    let mut lane = vec![0; slots];
    for (y, row) in rows.iter_mut().enumerate() {
        row.sort_unstable();
        for &i in row.iter() {
            lane[i] = y;
        }
    }
    let mut groups = Vec::new();
    let mut claimed = vec![false; slots];
    let mut signals: Vec<_> = (0..taps.len()).collect();
    signals.sort_unstable_by_key(|&i| core::cmp::Reverse(taps[i].len()));
    for i in signals {
        let mut used = vec![false; h];
        let mut group = Vec::new();
        for &k in &taps[i] {
            if !claimed[k] && !used[lane[k]] {
                used[lane[k]] = true;
                group.push(k);
            }
        }
        if group.len() >= h.div_ceil(4).max(4) {
            group.sort_unstable();
            for &k in &group {
                claimed[k] = true;
            }
            groups.push(group);
        }
    }
    groups.sort_unstable_by_key(|g| g[g.len() / 2]);
    let w = rows.iter().map(Vec::len).max()?.max(groups.len());
    let mut shape = Shape {
        w,
        h,
        pos: vec![(0, 0); slots],
        ..Shape::default()
    };
    let mut busy = vec![false; w * h];
    for (j, g) in groups.iter().enumerate() {
        let x = (2 * j + 1) * w / (2 * groups.len());
        for &i in g {
            shape.pos[i] = (x, lane[i]);
            busy[lane[i] * w + x] = true;
        }
    }
    for (y, row) in rows.iter().enumerate() {
        for (j, &i) in row.iter().enumerate() {
            if claimed[i] {
                continue;
            }
            let target = (2 * j + 1) * w / (2 * row.len());
            let x = (0..w)
                .filter(|&x| !busy[y * w + x])
                .min_by_key(|&x| x.abs_diff(target))?;
            busy[y * w + x] = true;
            shape.pos[i] = (x, y);
        }
        if !row.is_empty() {
            shape.boxes.push([0, y, w, 1, 1]);
        }
    }
    shape.boxes.push([0, 0, w, h, 0]);
    shape.transpose();
    Some(shape)
}

/// Keep data lanes intact while relocating narrow shared control cones.
pub(super) fn cluster_control(
    shape: &mut Shape,
    n: usize,
    gates: &[Cone],
    ids: &[usize],
    slots: &[Cone],
    origin: &[usize],
    ranges: &[(usize, usize)],
) {
    // One extra entry distinguishes a wider cone without keeping every pin.
    const MAX_SUPPORT: usize = 32;
    let mut fan = vec![0usize; n + gates.len()];
    let mut support = vec![Vec::new(); gates.len()];
    for (j, g) in gates.iter().enumerate() {
        let mut pins = Vec::new();
        for &(i, _) in &g.terms {
            fan[i] += 1;
            if i < n {
                pins.push(i);
            } else {
                pins.extend_from_slice(&support[i - n]);
            }
        }
        pins.sort_unstable();
        pins.dedup();
        pins.truncate(MAX_SUPPORT + 1);
        support[j] = pins;
    }
    let mut select = vec![false; slots.len()];
    for (j, g) in gates.iter().enumerate().rev() {
        if support[j].len() <= MAX_SUPPORT
            && (fan[n + j] >= shape.w.div_ceil(4).max(4) || select[ids[j]])
        {
            select[ids[j]] = true;
            for &(i, _) in &g.terms {
                if i >= n {
                    select[ids[i - n]] = true;
                }
            }
        }
    }
    let indices: Vec<_> = (0..slots.len()).filter(|&i| select[i]).collect();
    if indices.len() < 2 || indices.len() == slots.len() {
        return;
    }
    let subset: Vec<_> = indices.iter().map(|&i| slots[i].clone()).collect();
    let Some(block) = place(&subset, origin, ranges) else {
        return;
    };
    let mut free = vec![true; shape.w * shape.h];
    for (i, &(x, y)) in shape.pos.iter().enumerate() {
        if !select[i] {
            free[y * shape.w + x] = false;
        }
    }

    // Start near the input edge, a quarter of the way across the bus.
    // Prefer a small transverse displacement to preserve the lane order.
    for (&i, &(x, y)) in indices.iter().zip(&block.pos) {
        let best = (0..free.len())
            .filter(|&p| free[p])
            .min_by_key(|&p| {
                let (u, v) = (p % shape.w, p / shape.w);
                2 * u.abs_diff(x + shape.w / 4) + v.abs_diff(y)
            })
            .unwrap();
        free[best] = false;
        shape.pos[i] = (best % shape.w, best / shape.w);
    }
    shape.boxes.clear();
    for x in 0..shape.w {
        if shape.pos.iter().any(|p| p.0 == x) {
            shape.boxes.push([x, 0, 1, shape.h, 1]);
        }
    }
    shape.boxes.push([0, 0, shape.w, shape.h, 0]);
}

impl Shape {
    // Successive staggered cuts may leave overlapping bounding boxes.
    // Rebuild separable lane boundaries from their actual logic positions.
    pub(super) fn refit_lanes(
        &self,
        regions: &mut [[usize; 5]],
        positions: &[usize],
        w: usize,
        h: usize,
    ) {
        let mut spans = vec![(w, 0); self.w];
        for (&(lane, _), &p) in self.pos.iter().zip(positions) {
            let (a, b) = &mut spans[lane];
            *a = (*a).min(p % w);
            *b = (*b).max(p % w + 1);
        }
        let mut active = spans.into_iter().filter(|&(a, b)| a < b).peekable();
        let mut start = 0;
        let mut bounds = Vec::new();
        while let Some((_, end)) = active.next() {
            let split = match active.peek() {
                Some(&(next, _)) if next < end => return,
                Some(&(next, _)) => (next + end) / 2,
                None => w,
            };
            bounds.push([start, 0, split - start, h, 1]);
            start = split;
        }
        regions[..bounds.len()].copy_from_slice(&bounds);
    }

    fn transpose(&mut self) {
        core::mem::swap(&mut self.w, &mut self.h);
        for p in &mut self.pos {
            *p = (p.1, p.0);
        }
        for b in &mut self.boxes {
            b.swap(0, 1);
            b.swap(2, 3);
        }
    }
    fn combine(mut a: Self, mut b: Self) -> Self {
        // Try both cut axes and both child orientations. Charge for dead
        // space and long sides; keep children as complete rectangles.
        let (_, mode) = (0..8)
            .map(|mode| {
                let (x, y) = if mode & 1 == 0 {
                    (a.w, a.h)
                } else {
                    (a.h, a.w)
                };
                let (u, v) = if mode & 2 == 0 {
                    (b.w, b.h)
                } else {
                    (b.h, b.w)
                };
                let (w, h) = if mode & 4 == 0 {
                    (x + u, y.max(v))
                } else {
                    (x.max(u), y + v)
                };
                (4 * w * h + w.abs_diff(h).pow(2), mode)
            })
            .min()
            .unwrap();
        if mode & 1 != 0 {
            a.transpose();
        }
        if mode & 2 != 0 {
            b.transpose();
        }
        let (dx, dy) = if mode & 4 == 0 { (a.w, 0) } else { (0, a.h) };
        a.w = a.w.max(b.w + dx);
        a.h = a.h.max(b.h + dy);
        a.pos
            .extend(b.pos.into_iter().map(|(x, y)| (x + dx, y + dy)));
        a.boxes.extend(
            b.boxes
                .into_iter()
                .map(|[x, y, w, h, d]| [x + dx, y + dy, w, h, d]),
        );
        a
    }
    fn pack(items: &mut [Self]) -> Self {
        if items.len() == 1 {
            return core::mem::take(&mut items[0]);
        }
        let total: usize = items.iter().map(|p| p.pos.len()).sum();
        let mut sum = 0;
        let split = (1..items.len())
            .min_by_key(|&i| {
                sum += items[i - 1].pos.len();
                total.abs_diff(2 * sum)
            })
            .unwrap();
        let (a, b) = items.split_at_mut(split);
        Self::combine(Self::pack(a), Self::pack(b))
    }
    fn region(lo: usize, hi: usize, rs: &[(usize, usize)], depth: usize) -> Self {
        let mut items = Vec::new();
        let (mut i, mut r) = (lo, 0);
        while i < hi {
            if r < rs.len() && rs[r].0 == i {
                let end = rs[r].1;
                let start = r + 1;
                r = start;
                while r < rs.len() && rs[r].0 < end {
                    r += 1;
                }
                items.push(Self::region(i, end, &rs[start..r], depth + 1));
                i = end;
            } else {
                items.push(Self {
                    w: 1,
                    h: 1,
                    pos: vec![(0, 0)],
                    boxes: Vec::new(),
                });
                i += 1;
            }
        }
        let mut result = Self::pack(&mut items);
        result.boxes.push([0, 0, result.w, result.h, depth]);
        result
    }
}

pub(super) fn place(gates: &[Cone], origin: &[usize], ranges: &[(usize, usize)]) -> Option<Shape> {
    let mut rs = Vec::new();
    for &(a, b) in ranges {
        let cut = |x| gates.partition_point(|g| origin[g.origin] < x);
        let (lo, hi) = (cut(a), cut(b));
        if hi > lo + 1 && hi - lo < gates.len() {
            rs.push((lo, hi));
        }
    }
    rs.sort_unstable_by_key(|&(a, b)| (a, core::cmp::Reverse(b)));
    rs.dedup();
    let mut stack = Vec::new();
    for &(a, b) in &rs {
        while stack.last().is_some_and(|&e| e <= a) {
            stack.pop();
        }
        if stack.len() >= 128 || stack.last().is_some_and(|&end| end < b) {
            return None;
        }
        stack.push(b);
    }
    let mut shape = Shape::region(0, gates.len(), &rs, 0);
    if shape.w > shape.h {
        shape.transpose();
    }
    Some(shape)
}

// Project external pins onto the nearest side. Each net consumes at most one
// track per direction on a side, regardless of its number of local sinks.
fn demand(
    rect: [usize; 5],
    nets: &[super::Net],
    width: usize,
    io: (usize, &[super::Port]),
) -> [usize; 4] {
    let [x, y, w, h, _] = rect;
    let sides = |p: usize| {
        let (u, v) = (p % width, p / width);
        let distances = [
            y.saturating_sub(v),
            (u + 1).saturating_sub(x + w),
            (v + 1).saturating_sub(y + h),
            // Use physical endpoints, including port drivers inside the box.
            x.saturating_sub(u),
        ];
        let mut side = 0;
        for i in 1..4 {
            if distances[i] > distances[side] {
                side = i;
            }
        }
        if distances[side] == 0 {
            0
        } else {
            1usize << side
        }
    };
    let mut req = [[0usize; 4]; 2];
    for net in nets {
        // Only logical endpoints can request space. A transit path through
        // this region is entirely optional, even if a previous route used it.
        let src = match sides(net.root) {
            0 => net.source_mask as usize,
            s => s,
        };
        let mut mask = 0;
        let mut local = false;
        for &(p, pin) in &net.sinks {
            let side = match sides(p) {
                0 if pin >= io.0 => io.1[pin - io.0].mask() as usize,
                s => s,
            };
            mask |= side;
            local |= side == 0;
        }
        if src != 0 && !local {
            continue;
        }
        let external = if src == 0 { mask } else { src };
        for (i, tracks) in req[usize::from(src == 0)].iter_mut().enumerate() {
            *tracks += external >> i & 1;
        }
    }
    core::array::from_fn(|i| req[0][i].max(req[1][i]))
}

pub(super) fn compact(
    boxes: &[[usize; 5]],
    cells: &[(usize, usize)],
    regions: &mut [[usize; 5]],
    pos: &mut [usize],
    nets: &[super::Net],
    width: usize,
    io: (usize, &[super::Port]),
) {
    // Evaluate every cut in the original geometry before moving any endpoint.
    let demands: Vec<_> = regions
        .iter()
        .map(|&r| demand(r, nets, width, io))
        .collect();
    for i in (0..regions.len()).rev() {
        let [x, y, nx, ny, d] = boxes[i];
        if d == 0 {
            continue;
        }
        let [left, top, b, h, _] = regions[i];
        let [north, east, south, west] = demands[i];
        // Estimate one lane and one turn per external pin, capped by the parent's allocation.
        let pitch = |slots: usize, span: usize, pins: usize| {
            (2 * pins).div_ceil(slots).max(3).min(span / slots)
        };
        let dx = pitch(nx, b, north.max(south));
        let dy = pitch(ny, h, east.max(west));
        let ox = left + (b - dx * nx) / 2;
        let oy = top + (h - dy * ny) / 2;
        for (&(u, v), p) in cells.iter().zip(&mut *pos) {
            if (x..x + nx).contains(&u) && (y..y + ny).contains(&v) {
                *p = (oy + (v - y) * dy + dy / 2) * width + ox + (u - x) * dx + dx / 2;
            }
        }
        let mut start = i;
        while start > 0 && boxes[start - 1][4] > d {
            start -= 1;
        }
        for (rect, &[u, v, a, b, z]) in regions[start..=i].iter_mut().zip(&boxes[start..=i]) {
            *rect = [ox + (u - x) * dx, oy + (v - y) * dy, a * dx, b * dy, z];
        }
    }
}

// Repack siblings after their descendants have been compacted. A direct LUT
// occupies its own slot, so no child may sweep across a parent's own logic.
#[derive(Clone, Copy)]
struct Block {
    rect: [usize; 4],
    child: Option<usize>,
}
pub(super) fn repack(
    regions: &mut [[usize; 5]],
    pos: &mut [usize],
    stride: usize,
    links: &[(usize, usize)],
    dense: bool,
) {
    let mut stack = Vec::<usize>::new();
    for i in 0..regions.len() {
        let [x, y, w, h, d] = regions[i];
        let mut blocks = Vec::new();
        while stack.last().is_some_and(|&j| regions[j][4] > d) {
            let j = stack.pop().unwrap();
            let [u, v, b, k, _] = regions[j];
            blocks.push(Block {
                rect: [u, v, b, k],
                child: Some(j),
            });
        }
        stack.push(i);
        if blocks.is_empty() {
            continue;
        }
        let contains = |[u, v, b, k]: [usize; 4], p: usize| {
            (u..u + b).contains(&(p % stride)) && (v..v + k).contains(&(p / stride))
        };
        let mut members = Vec::new();
        for (j, &p) in pos.iter().enumerate() {
            if !contains([x, y, w, h], p) {
                continue;
            }
            let owner = blocks
                .iter()
                .position(|b| contains(b.rect, p))
                .unwrap_or_else(|| {
                    blocks.push(Block {
                        rect: [p % stride, p / stride, 1, 1],
                        child: None,
                    });
                    blocks.len() - 1
                });
            members.push((j, owner));
        }
        let mut placed = blocks.clone();
        for axis in 0..2 {
            let other = 1 - axis;
            let mut order: Vec<_> = (0..placed.len()).collect();
            order.sort_unstable_by_key(|&j| (placed[j].rect[axis], j));
            for (at, &j) in order.iter().enumerate() {
                let a = placed[j].rect;
                let mut limit = [x.max(1), y][axis];
                for &q in &order[..at] {
                    let r = placed[q].rect;
                    if a[other] < r[other] + r[other + 2] && r[other] < a[other] + a[other + 2] {
                        limit = limit.max(r[axis] + r[axis + 2]);
                    }
                }
                // Preserve some routing space at each cut, particularly at the root.
                let slack = a[axis].saturating_sub(limit);
                placed[j].rect[axis] -= if d == 0 { slack / 4 } else { slack / 2 };
            }
        }
        if !links.is_empty() {
            pull(
                &blocks,
                &mut placed,
                &members,
                pos,
                (links, dense),
                stride,
                [x, y, w, h],
            );
        }
        for (j, id) in members {
            let old = blocks[id].rect;
            let new = placed[id].rect;
            pos[j] = pos[j] - old[0] - stride * old[1] + new[0] + stride * new[1];
        }
        let mut end = [x, y];
        for (old, new) in blocks.iter().zip(&placed) {
            let a = old.rect;
            let b = new.rect;
            for axis in 0..2 {
                end[axis] = end[axis].max(b[axis] + b[axis + 2]);
            }
            if let Some(j) = old.child {
                let z = regions[j][4];
                let mut start = j;
                while start > 0 && regions[start - 1][4] > z {
                    start -= 1;
                }
                for r in &mut regions[start..=j] {
                    r[0] = r[0] - a[0] + b[0];
                    r[1] = r[1] - a[1] + b[1];
                }
            }
        }
        if d > 0 {
            regions[i][2] = end[0] - x;
            regions[i][3] = end[1] - y;
        }
    }
}

// Move a child toward the median of the actual terminals of sibling
// connections. Nets that merely pass through this parent contribute nothing.
fn pull(
    old: &[Block],
    placed: &mut [Block],
    members: &[(usize, usize)],
    pos: &[usize],
    (links, dense): (&[(usize, usize)], bool),
    stride: usize,
    parent: [usize; 4],
) {
    let mut owners = vec![usize::MAX; pos.len()];
    for &(i, j) in members {
        owners[i] = j;
    }
    let mut pairs = vec![Vec::new(); placed.len()];
    for &(a, b) in links {
        let (u, v) = (owners[a], owners[b]);
        if u != v && u != usize::MAX && v != usize::MAX {
            pairs[u].push((a, b, v));
            pairs[v].push((b, a, u));
        }
    }
    for axis in 0..2 {
        let other = 1 - axis;
        let coord = |i: usize| [pos[i] % stride, pos[i] / stride][axis];
        for j in 0..placed.len() {
            if pairs[j].is_empty() {
                continue;
            }
            let a = placed[j].rect;
            let mut low = parent[axis].max(usize::from(axis == 0));
            let mut high = parent[axis] + parent[axis + 2] - a[axis + 2];
            for (k, block) in placed.iter().enumerate() {
                let b = block.rect;
                if k == j
                    || a[other] + a[other + 2] <= b[other]
                    || b[other] + b[other + 2] <= a[other]
                {
                    continue;
                }
                if b[axis] < a[axis] {
                    low = low.max(b[axis] + b[axis + 2]);
                } else {
                    high = high.min(b[axis] - a[axis + 2]);
                }
            }
            let mut targets: Vec<_> = pairs[j]
                .iter()
                .map(|&(u, v, k)| {
                    let offset = coord(u) - old[j].rect[axis];
                    (placed[k].rect[axis] + coord(v) - old[k].rect[axis]).saturating_sub(offset)
                })
                .collect();
            targets.sort_unstable();
            let target = a[axis]
                .clamp(targets[(targets.len() - 1) / 2], targets[targets.len() / 2])
                .clamp(low, high);
            // Dampen simultaneous changes to leave room for routing.
            placed[j].rect[axis] = if dense {
                (a[axis] + target) / 2
            } else {
                (3 * a[axis] + target) / 4
            };
        }
    }
}

#[cfg(test)]
mod pull_tests {
    use super::*;
    #[test]
    fn sibling_gap_shrinks_without_moving_unrelated_block() {
        let before = [
            Block {
                rect: [1, 1, 3, 3],
                child: None,
            },
            Block {
                rect: [20, 1, 3, 3],
                child: None,
            },
            Block {
                rect: [10, 8, 3, 3],
                child: None,
            },
        ];
        let mut after = before;
        pull(
            &before,
            &mut after,
            &[(0, 0), (1, 1), (2, 2)],
            &[62, 81, 281],
            (&[(0, 1)], false),
            30,
            [0, 0, 30, 12],
        );
        assert!(after[1].rect[0] - after[0].rect[0] < 19);
        assert!(after[0].rect[0] + 3 <= after[1].rect[0]);
        assert_eq!(before[2].rect, after[2].rect);
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn lane_envelopes_split_only_between_separable_columns() {
        let shape = Shape {
            w: 3,
            h: 2,
            pos: vec![(0, 0), (0, 1), (2, 0)],
            boxes: vec![],
        };
        let mut r = [[0, 0, 7, 2, 1], [3, 0, 7, 2, 1], [0, 0, 10, 2, 0]];
        let before = r;
        shape.refit_lanes(&mut r, &[1, 16, 5], 10, 2);
        assert_eq!(r, before);
        shape.refit_lanes(&mut r, &[1, 12, 7], 10, 2);
        assert_eq!(r, [[0, 0, 5, 2, 1], [5, 0, 5, 2, 1], [0, 0, 10, 2, 0]]);
    }

    #[test]
    fn sibling_pitch_tracks_external_demand() {
        let boxes = [[0, 0, 2, 2, 1], [2, 0, 2, 2, 1], [0, 0, 4, 2, 0]];
        let cells = [(0, 0), (1, 1), (2, 0), (3, 1)];
        let mut regions = [[1, 0, 19, 20, 1], [20, 0, 20, 20, 1], [0, 0, 40, 20, 0]];
        let mut pos = [205, 615, 225, 635];
        let mut nets = Vec::new();
        for y in 0..6 {
            let mut net = super::super::Net::new(40 * y);
            net.sinks.push((pos[2], y));
            net.sinks.push((pos[3], y + 6));
            nets.push(net);
        }
        compact(
            &boxes,
            &cells,
            &mut regions,
            &mut pos,
            &nets,
            40,
            (usize::MAX, &[]),
        );
        assert_eq!(regions[0][3], 6);
        assert_eq!(regions[1][3], 12);
        assert_eq!(regions[1][2], 6);
        for (j, p) in pos.into_iter().enumerate() {
            let [x, y, w, h, _] = regions[j / 2];
            assert!((x..x + w).contains(&(p % 40)) && (y..y + h).contains(&(p / 40)));
        }
    }

    #[test]
    fn repack_moves_entire_subtrees_and_accounts_for_direct_logic() {
        let mut regions = [
            [1, 1, 3, 4, 2],
            [16, 1, 3, 4, 2],
            [0, 0, 24, 12, 1],
            [0, 0, 24, 12, 0],
        ];
        let mut cells = [26, 34, 41];
        repack(&mut regions, &mut cells, 24, &[], false);
        assert!(regions[1][0] < 16);
        assert!(regions[2][2] < 24);
        assert_eq!(regions[3], [0, 0, 24, 12, 0]);
        assert_eq!(cells[0] % 24, regions[0][0] + 1);
        assert_eq!(cells[2] % 24, regions[1][0] + 1);
        assert!(regions[0][0] + 3 <= cells[1] % 24);
        assert!(cells[1] % 24 < regions[1][0]);
    }

    #[test]
    fn transit_uses_spare_edges_without_changing_any_nested_allocation() {
        let boxes = [[1, 1, 1, 1, 2], [1, 1, 2, 2, 1], [0, 0, 4, 4, 0]];
        let mut regions = [[10, 10, 10, 10, 2], [10, 10, 20, 20, 1], [0, 0, 40, 40, 0]];
        let mut cells = [615, 1025];
        let layout = [(1, 1), (2, 2)];
        let mut empty = regions;
        let mut baseline = cells;
        compact(
            &boxes,
            &layout,
            &mut empty,
            &mut baseline,
            &[],
            40,
            (usize::MAX, &[]),
        );
        let mut nets = Vec::new();
        for y in 10..30 {
            let mut net = super::super::Net::new(y * 40);
            net.sinks.push((y * 40 + 39, y));
            for x in 0..39 {
                net.paths.push((4 * (y * 40 + x) + 1, 8));
            }
            nets.push(net);
        }
        let actual = super::super::ports::crossings(&regions, &nets, &[], &[], 40, 40);
        assert_eq!(actual[0][3][0], 10);
        assert_eq!(actual[1][1][1], 20);
        compact(
            &boxes,
            &layout,
            &mut regions,
            &mut cells,
            &nets,
            40,
            (usize::MAX, &[]),
        );
        assert_eq!(regions, empty);
        assert_eq!(cells, baseline);
    }
}
