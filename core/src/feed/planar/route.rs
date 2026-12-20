use alloc::{collections::BinaryHeap, vec, vec::Vec};
use core::cmp::Reverse;

const NONE: usize = usize::MAX;
#[derive(Clone)]
pub(super) struct Net {
    pub root: usize,
    pub source_mask: u8,
    pub sinks: Vec<(usize, usize)>,
    pub paths: Vec<(usize, u8)>,
    pub arrivals: Vec<(usize, u8, u64)>,
}
impl Net {
    pub fn new(root: usize) -> Self {
        Self {
            root,
            source_mask: 0,
            sinks: Vec::new(),
            paths: Vec::new(),
            arrivals: Vec::new(),
        }
    }
}

struct Grid {
    blocked: Vec<bool>,
    closed: Vec<bool>,
    dense: bool,
    w: usize,
    size: usize,

    count: Vec<u32>,
    history: Vec<u32>,
    dist: Vec<u32>,
    next: Vec<usize>,
    visited: Vec<usize>,
    tree: Vec<Option<(u8, u64)>>,
    branch: Vec<usize>,
    queue: BinaryHeap<Reverse<(u32, u32, usize)>>,
}

impl Grid {
    fn length(&self, a: usize, b: usize) -> u32 {
        ((a % self.w).abs_diff(b % self.w) + (a / self.w).abs_diff(b / self.w)) as u32
    }
    // Grow a tree backwards from each sink. Only edges in the same
    // direction contend. Crossings and opposite directions are independent.
    fn connect(&mut self, net: &mut Net, iteration: u32) -> bool {
        for &(edge, _) in &net.paths {
            self.count[edge] -= 1;
        }
        net.paths.clear();
        net.arrivals.clear();
        self.tree[net.root] = Some((net.source_mask, 0));
        self.branch.push(net.root);
        net.sinks
            .sort_unstable_by_key(|&(p, _)| self.length(p, net.root));
        for &(sink, pin) in &net.sinks {
            let stride = if self.blocked.is_empty() {
                1
            } else {
                1 + self.branch.len() / 2048
            };
            let target = *self
                .branch
                .iter()
                .step_by(stride)
                .min_by_key(|&&p| self.length(p, sink))
                .unwrap();
            self.queue.clear();
            self.queue.push(Reverse((0, 0, sink)));
            self.dist[sink] = 0;
            self.visited.push(sink);
            let mut join = NONE;
            while let Some(Reverse((_, cost, p))) = self.queue.pop() {
                if cost != self.dist[p] {
                    continue;
                }
                if self.tree[p].is_some() {
                    join = p;
                    break;
                }
                if !self.closed.is_empty() {
                    self.closed[p] = true;
                }
                let x = p % self.w;
                for (d, q) in [p + self.w, p.wrapping_sub(1), p.wrapping_sub(self.w), p + 1]
                    .into_iter()
                    .enumerate()
                {
                    if q >= self.size || (d == 1 && x == 0) || (d == 3 && x + 1 == self.w) {
                        continue;
                    }
                    if !self.blocked.is_empty() && (self.blocked[q] || self.closed[q]) {
                        continue;
                    }
                    let e = 4 * q + d;
                    // Charge once for opening a cell. Other directions remain
                    // independent, including reverse traffic on the same link.
                    if iteration == u32::MAX && self.count[e] != 0 {
                        continue;
                    }
                    let opening = if self.dense && self.count[4 * q..4 * q + 4] == [0; 4] {
                        4
                    } else {
                        0
                    };
                    let step = 10
                        + opening
                        + self.history[e]
                        + self.count[e] * (100 + iteration.min(64) * 36);
                    let new = cost + step;
                    if new >= self.dist[q] {
                        continue;
                    }
                    if self.dist[q] == u32::MAX {
                        self.visited.push(q);
                    }
                    self.dist[q] = new;
                    self.next[q] = d;
                    let estimate = new
                        + (if !self.blocked.is_empty() {
                            38
                        } else if self.dense {
                            22
                        } else {
                            24
                        }) * self.length(q, target);
                    self.queue.push(Reverse((estimate, new, q)));
                }
            }
            for p in self.visited.drain(..) {
                self.dist[p] = u32::MAX;
                if !self.closed.is_empty() {
                    self.closed[p] = false;
                }
            }
            if join == NONE {
                return false;
            }
            let (mut mask, mut length) = self.tree[join].unwrap();
            while join != sink {
                let d = self.next[join];
                let e = 4 * join + d;
                net.paths.push((e, mask));
                self.count[e] += 1;
                join = match d {
                    0 => join - self.w,
                    1 => join + 1,
                    2 => join + self.w,
                    _ => join - 1,
                };
                mask = 1 << (d ^ 2);
                length += 1;
                self.tree[join] = Some((mask, length));
                self.branch.push(join);
            }
            net.arrivals.push((pin, mask, length));
        }
        for p in self.branch.drain(..) {
            self.tree[p] = None;
        }
        true
    }
}

pub(super) fn route(w: usize, h: usize, nets: &mut [Net], dense: bool) -> bool {
    obstacles(w, h, nets, dense, Vec::new(), 512)
}

pub(super) fn obstacles(
    w: usize,
    h: usize,
    nets: &mut [Net],
    dense: bool,
    blocked: Vec<bool>,
    rounds: u32,
) -> bool {
    let mut g = grid(w, h, dense);
    if !blocked.is_empty() {
        g.closed = vec![false; w * h];
    }
    g.blocked = blocked;

    // Rip up conflicting trees and penalize repeatedly congested edges.
    for pass in 0..rounds {
        // After prolonged contention, discount stale congestion and change
        // priority so the other driver can take the disputed segment.
        if pass >= 128 && pass % 64 == 0 {
            for price in &mut g.history {
                *price /= 2;
            }
        }

        for k in 0..nets.len() {
            let i = if pass >= 128 && (pass / 32) % 2 == 0 {
                nets.len() - 1 - k
            } else {
                k
            };
            let net = &mut nets[i];
            if !net.sinks.is_empty()
                && (pass == 0 || net.paths.iter().any(|&(e, _)| g.count[e] > 1))
                && !g.connect(net, pass)
            {
                return false;
            }
        }
        let mut done = true;
        for (i, &n) in g.count.iter().enumerate() {
            if n > 1 {
                g.history[i] += 128 * (n - 1);
                done = false;
            }
        }
        if done {
            return true;
        }
    }
    false
}

fn grid(w: usize, h: usize, dense: bool) -> Grid {
    let size = w * h;
    Grid {
        blocked: Vec::new(),
        closed: Vec::new(),
        dense,
        w,
        size,

        count: vec![0; 4 * size],
        history: vec![0; 4 * size],
        dist: vec![u32::MAX; size],
        next: vec![0; size],
        visited: Vec::new(),
        tree: vec![None; size],
        branch: Vec::new(),
        queue: BinaryHeap::new(),
    }
}

/// Vacate parallel tracks along one interior line. The whole half-plane
/// can then move one cell, including every descendant and its terminals.
pub(super) fn clear_line(w: usize, h: usize, nets: &mut [Net], axis: usize, free: &[bool]) -> bool {
    let coord = |p: usize| if axis == 0 { p / w } else { p % w };
    let mut load = vec![0; free.len()];
    let mut g = grid(w, h, true);
    for net in nets.iter() {
        for &(e, _) in &net.paths {
            g.count[e] = 1;
            if e % 2 != axis {
                load[coord(e / 4)] += 1;
            }
        }
    }
    let mut order: Vec<_> = (1..free.len() - 1)
        .filter(|&j| free[j] && load[j] > 0)
        .collect();
    order.sort_unstable_by_key(|&j| load[j]);
    for j in order.into_iter().take(8) {
        let mut changes = Vec::new();
        let mut length = 0;
        for (i, net) in nets.iter().enumerate() {
            if net
                .paths
                .iter()
                .any(|&(e, _)| e % 2 != axis && coord(e / 4) == j)
            {
                length += net.paths.len();
                changes.push((i, net.clone()));
            }
        }
        changes.sort_unstable_by_key(|(_, n)| n.paths.len());
        let line = || {
            (0..if axis == 0 { w } else { h }).flat_map(|k| {
                let p = if axis == 0 { j * w + k } else { k * w + j };
                [4 * p + (1 - axis), 4 * p + (3 - axis)]
            })
        };
        for e in line() {
            g.count[e] += 1;
        }
        let mut ok = true;
        for (_, n) in &mut changes {
            if !g.connect(n, u32::MAX) {
                ok = false;
                break;
            }
        }
        if ok && changes.iter().map(|(_, n)| n.paths.len()).sum::<usize>() <= length + load[j] {
            for (i, n) in changes {
                nets[i] = n;
            }
            return true;
        }
        // Restore occupancy before testing a different line.
        g.count.fill(0);
        for n in nets.iter() {
            for &(e, _) in &n.paths {
                g.count[e] = 1;
            }
        }
        for p in g.visited.drain(..) {
            g.dist[p] = u32::MAX;
        }
        for p in g.branch.drain(..) {
            g.tree[p] = None;
        }
    }
    false
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn releases_parallel_track_without_moving_endpoints() {
        // A path descends from (0,1), crosses row 2 and descends to (3,3).
        let mut net = Net::new(4);
        net.sinks.push((15, 0));
        net.paths = vec![(18, 0), (33, 1), (37, 8), (41, 8), (46, 8)];
        net.arrivals.push((0, 1, 5));
        let mut nets = [net];
        assert!(clear_line(
            4,
            5,
            &mut nets,
            0,
            &[false, false, true, false, false]
        ));
        assert!(
            nets[0]
                .paths
                .iter()
                .all(|&(e, _)| e / 16 != 2 || e % 2 == 0)
        );
        assert_eq!(nets[0].arrivals[0].2, 5);
    }
}
