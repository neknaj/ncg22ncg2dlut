//! Bottom-up search over contiguous function instances. Schedules run
//! backwards, starting at output consumers and ending at producers.
use super::{Cone, Feed, Netlist, cones};
use alloc::{vec, vec::Vec};

const BEAM: usize = 4;
type Order = Vec<usize>;
struct Problem<'a> {
    n: usize,
    gates: &'a [Cone],
    last: Vec<usize>,
}
#[derive(Clone)]
struct State {
    live: Vec<bool>,
    width: usize,
    peak: usize,
    distance: u64,
    placed: Vec<bool>,
    order: Order,
}
impl Problem<'_> {
    fn append(&self, s: &mut State, order: &Order) {
        for &j in order {
            if s.live[self.n + j] {
                s.width -= 1;
                s.live[self.n + j] = false;
            }
            for &(i, _) in &self.gates[j].terms {
                if !s.live[i] {
                    s.live[i] = true;
                    s.width += 1;
                }
            }
            s.peak = s.peak.max(s.width);
            s.distance += s.width as u64;
        }
    }

    fn solve(&self, lo: usize, hi: usize, regions: &[(usize, usize)]) -> Vec<Order> {
        let mut children = Vec::new();
        let mut owner = vec![0; hi - lo];
        let (mut i, mut r) = (lo, 0);
        while i < hi {
            let mut end = i + 1;
            let variants = if r < regions.len() && regions[r].0 == i {
                end = regions[r].1;
                let start = r + 1;
                r = start;
                while r < regions.len() && regions[r].0 < end {
                    r += 1;
                }
                self.solve(i, end, &regions[start..r])
            } else {
                vec![vec![i]]
            };
            owner[i - lo..end - lo].fill(children.len());
            children.push(variants);
            i = end;
        }
        let count = children.len();
        // Bound breadth on generated flat arrays without losing child layouts.
        if count > 128 {
            return vec![
                children
                    .iter()
                    .rev()
                    .flat_map(|v| v[0].iter().copied())
                    .collect(),
            ];
        }
        let mut users = vec![Vec::new(); count];
        for j in lo..hi {
            let consumer = owner[j - lo];
            for &(s, _) in &self.gates[j].terms {
                if s >= self.n + lo {
                    let source = owner[s - self.n - lo];
                    if source != consumer && !users[source].contains(&consumer) {
                        users[source].push(consumer);
                    }
                }
            }
        }
        let mut live = vec![false; self.n + self.gates.len()];
        for j in lo..hi {
            live[self.n + j] = self.last[j] >= hi;
        }
        let width = live[self.n + lo..self.n + hi]
            .iter()
            .filter(|&&x| x)
            .count();
        let mut beam = vec![State {
            live,
            width,
            peak: width,
            distance: 0,
            placed: vec![false; count],
            order: Vec::new(),
        }];
        for _ in 0..count {
            let mut next = Vec::new();
            for s in &beam {
                for (id, variants) in children.iter().enumerate() {
                    if s.placed[id] || users[id].iter().any(|&u| !s.placed[u]) {
                        continue;
                    }
                    for order in variants {
                        let mut t = s.clone();
                        t.placed[id] = true;
                        self.append(&mut t, order);
                        t.order.extend(order);
                        next.push(t);
                    }
                }
            }
            // Compare partial schedules of different lengths by mean occupancy.
            next.sort_by_key(|s| (s.peak, s.width, s.distance * 1024 / s.order.len() as u64));
            // Keep distinct ready frontiers where possible; child variants
            // with the same placed set need not consume the entire beam.
            for i in 1..BEAM.min(next.len()) {
                if let Some(j) =
                    (i..next.len()).find(|&j| next[..i].iter().all(|s| s.placed != next[j].placed))
                {
                    next[i..=j].rotate_right(1);
                }
            }
            next.truncate(BEAM);
            beam = next;
        }
        beam.into_iter().map(|s| s.order).collect()
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Objective {
    Area,
    Ticks,
}
impl Feed {
    /// Half-open NOR ranges in the original netlist, one per source call.
    /// Returns the best hierarchical layout and number of placements evaluated.
    pub fn hierarchy(
        net: &Netlist,
        ranges: &[(usize, usize)],
        objective: Objective,
    ) -> Option<(Self, usize)> {
        if ranges.iter().any(|&(a, b)| a >= b || b > net.gates.len()) {
            return None;
        }
        let (ordered, _, origin) = crate::reduce::ordered(net)?;
        let mut best = None;
        let mut count = 0;
        for (gates, outputs) in [cones(&ordered)?, super::cuts::map(&ordered)] {
            if let Some((f, trials)) =
                Self::search_cover(ordered.inputs, gates, outputs, &origin, ranges, objective)
            {
                count += trials;
                if best
                    .as_ref()
                    .is_none_or(|b: &Self| f.score(objective) < b.score(objective))
                {
                    best = Some(f);
                }
            }
        }
        Some((best?, count))
    }
    fn search_cover(
        n: usize,
        gates: Vec<Cone>,
        outputs: Vec<super::Signal>,
        origin: &[usize],
        ranges: &[(usize, usize)],
        objective: Objective,
    ) -> Option<(Self, usize)> {
        let len = gates.len();
        if len == 0 {
            return None;
        }
        let mut regions = Vec::new();
        for &(a, b) in ranges {
            let cut = |x| gates.partition_point(|g| origin[g.origin] < x);
            let (lo, hi) = (cut(a), cut(b));
            if hi - lo > 1 && hi - lo < len {
                regions.push((lo, hi));
            }
        }
        regions.sort_unstable_by_key(|&(a, b)| (a, core::cmp::Reverse(b)));
        regions.dedup();
        let mut ends = Vec::new();
        for &(a, b) in &regions {
            while ends.last().is_some_and(|&e| e <= a) {
                ends.pop();
            }
            if ends.len() >= 128 || ends.last().is_some_and(|&e| b > e) {
                return None;
            }
            ends.push(b);
        }
        let mut last = vec![0; len];
        for (j, g) in gates.iter().enumerate() {
            for &(s, _) in &g.terms {
                if s >= n {
                    last[s - n] = j;
                }
            }
        }
        for &(s, _) in &outputs {
            if let Some(i) = s
                && i >= n
            {
                last[i - n] = len;
            }
        }
        let problem = Problem {
            n,
            gates: &gates,
            last,
        };
        let mut best = None;
        let mut trials = 0;
        let mut plans = problem.solve(0, len, &regions);
        plans.push((0..len).rev().collect());
        plans.sort_unstable();
        plans.dedup();
        let mut map: Vec<_> = (0..n + len).collect();
        for order in plans {
            let mut placed = Vec::with_capacity(len);
            for j in order.into_iter().rev() {
                map[n + j] = n + placed.len();
                let mut g = gates[j].clone();
                for (s, _) in &mut g.terms {
                    *s = map[*s];
                }
                placed.push(g);
            }
            let pins: Vec<_> = outputs
                .iter()
                .map(|&(s, v)| (s.map(|i| map[i]), v))
                .collect();
            for near in [false, true] {
                let f = Self::place(n, &placed, &pins, near)?;
                trials += 1;
                if best
                    .as_ref()
                    .is_none_or(|old: &Self| f.score(objective) < old.score(objective))
                {
                    best = Some(f);
                }
            }
        }
        Some((best?, trials))
    }

    pub fn score(&self, objective: Objective) -> (u64, u64) {
        let area = u64::from(self.width()) * u64::from(self.height());
        match objective {
            Objective::Area => (area, self.ticks),
            Objective::Ticks => (self.ticks, area),
        }
    }
}
