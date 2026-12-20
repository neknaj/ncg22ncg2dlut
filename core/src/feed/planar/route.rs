use alloc::{collections::BinaryHeap, vec, vec::Vec};
use core::cmp::Reverse;

const NONE: usize = usize::MAX;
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
            let target = *self
                .branch
                .iter()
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
                let x = p % self.w;
                for (d, q) in [p + self.w, p.wrapping_sub(1), p.wrapping_sub(self.w), p + 1]
                    .into_iter()
                    .enumerate()
                {
                    if q >= self.size || (d == 1 && x == 0) || (d == 3 && x + 1 == self.w) {
                        continue;
                    }
                    let e = 4 * q + d;
                    // Charge once for opening a cell. Other directions remain
                    // independent, including reverse traffic on the same link.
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
                    let estimate =
                        new + (if self.dense { 22 } else { 24 }) * self.length(q, target);
                    self.queue.push(Reverse((estimate, new, q)));
                }
            }
            for p in self.visited.drain(..) {
                self.dist[p] = u32::MAX;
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
    let size = w * h;
    let mut g = Grid {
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
    };

    // Rip up conflicting trees and penalize repeatedly congested edges.
    for pass in 0..512 {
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
