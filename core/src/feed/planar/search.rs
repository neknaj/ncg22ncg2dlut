use super::super::{Cone, Netlist, Signal};
use super::{
    Planar, cuts, group,
    place::{self, Shape},
};
use alloc::vec::Vec;

pub(super) struct Layout {
    pub gates: Vec<Cone>,
    pub outputs: Vec<Signal>,
    pub ids: Vec<usize>,
    pub inputs: usize,
    pub rules: super::Constraints,
}

/// Incremental search. Keep this value to resume from the best routed layout.
pub struct Search {
    layout: Layout,
    shape: Shape,
    distributed: Option<(Layout, Shape)>,
    best: Planar,
    round: usize,
    placement_round: usize,
    failures: usize,
    moves: usize,
    canvas: (usize, usize),
}
impl Search {
    pub fn new(
        net: &Netlist,
        ranges: &[(usize, usize)],
        width: usize,
        height: usize,
    ) -> Option<Self> {
        Self::with_constraints(net, ranges, width, height, super::Constraints::default())
    }
    pub fn with_constraints(
        net: &Netlist,
        ranges: &[(usize, usize)],
        width: usize,
        height: usize,
        rules: super::Constraints,
    ) -> Option<Self> {
        if !(4..=1024).contains(&width)
            || !(4..=1024).contains(&height)
            || 2 * (width + height) < net.inputs.max(net.outputs.len())
        {
            return None;
        }
        let (reduced, _, origin) = crate::reduce::ordered(net)?;
        let (gates, outputs) = cuts::map(&reduced);
        if gates.is_empty() {
            return None;
        }
        let (cells, ids) = group(&gates);
        let mut distributed = {
            let mut simplified = gates.clone();
            let mut out = outputs.clone();
            super::distribute::simplify(net.inputs, &mut simplified, &mut out);
            if super::distribute::fuse(net.inputs, &mut simplified, &out) > 0 {
                super::distribute::simplify(net.inputs, &mut simplified, &mut out);
            }
            let (mut slots, mut indices) = group(&simplified);
            super::distribute::distribute(net.inputs, &simplified, &out, &mut slots, &mut indices);
            let changed = indices != ids
                || simplified
                    .iter()
                    .zip(&gates)
                    .any(|(a, b)| a.terms != b.terms)
                || slots.iter().zip(&cells).any(|(a, b)| a.origin != b.origin);
            if changed {
                place::place(&slots, &origin, ranges).map(|plan| {
                    (
                        Layout {
                            gates: simplified,
                            outputs: out,
                            ids: indices,
                            inputs: net.inputs,
                            rules: rules.clone(),
                        },
                        plan,
                    )
                })
            } else {
                None
            }
        };
        if cells.len() > width * height / 4 {
            return None;
        }
        let mut shape = place::place(&cells, &origin, ranges)?;
        let mut layout = Layout {
            gates,
            outputs,
            ids,
            inputs: net.inputs,
            rules,
        };
        let best = Planar::render(&layout, &shape, super::Strategy::Initial, width, height)
            .or_else(|| Planar::render(&layout, &shape, super::Strategy::Dense, width, height))
            .or_else(|| {
                (layout, shape) = distributed.take()?;
                Planar::render(&layout, &shape, super::Strategy::Dense, width, height)
            })?;
        Some(Self {
            layout,
            shape,
            distributed,
            best,
            round: 0,
            placement_round: 0,
            failures: 0,
            moves: 0,
            canvas: (width, height),
        })
    }
    pub fn best(&self) -> &Planar {
        &self.best
    }
    pub fn finish(self) -> Planar {
        self.best
    }
    pub fn rounds(&self) -> usize {
        self.round
    }
    /// Number of region transforms proposed in the last round, before routing.
    pub fn moves(&self) -> usize {
        self.moves
    }
    /// Try one full hierarchy sweep. Only a legal, better circuit can replace the incumbent.
    pub fn step(&mut self) -> bool {
        let score = |p: &Planar| {
            (
                p.width as u128 * p.height as u128 * p.ticks as u128,
                p.edges,
            )
        };
        let (mut w, mut h) = self.canvas;
        self.round += 1;
        if self.round == 1
            && let Some((layout, shape)) = self.distributed.take()
        {
            self.moves = 0;
            if let Some(candidate) = Planar::render(&layout, &shape, super::Strategy::Dense, w, h)
                && score(&candidate) < score(&self.best)
            {
                self.layout = layout;
                self.shape = shape;
                self.best = candidate;
                return true;
            }
            return false;
        }
        let mut trial = self.shape.clone();
        let axis = self.placement_round.saturating_sub(2) % 3;
        self.placement_round += 1;
        let divisor = 8 << self.failures.min(7);
        if self.placement_round <= 2 {
            self.moves = 0;
        } else {
            if axis != 1 {
                w = w
                    .saturating_sub((w / divisor).max(1))
                    .max(2 * trial.w)
                    .max(4);
            }
            if axis != 0 {
                h = h
                    .saturating_sub((h / divisor).max(1))
                    .max(2 * trial.h)
                    .max(4);
            }
            self.moves = self
                .layout
                .sweep(&mut trial, w, h, self.placement_round - 2, &self.best);
        }
        let strategy = if self.placement_round == 1 {
            super::Strategy::Connected
        } else {
            super::Strategy::Dense
        };
        if let Some(candidate) = Planar::render(&self.layout, &trial, strategy, w, h)
            && score(&candidate) < score(&self.best)
        {
            self.canvas = (w, h);
            self.best = candidate;
            self.shape = trial;
            self.failures = 0;
            return true;
        }
        self.failures += 1;
        false
    }
}

#[derive(Clone, Copy)]
enum End {
    Cell(usize),
    Port(usize, usize),
}
impl Layout {
    fn links(&self, width: usize, height: usize, best: &Planar) -> Vec<(End, End, usize)> {
        let port = |p: super::Port| {
            let w = best.width as usize;
            let h = best.height as usize;
            let a = p.cell(w, h).unwrap();
            End::Port(Planar::row(a % w, w, width), Planar::row(a / w, h, height))
        };
        let source = |i: usize| {
            if i < self.inputs {
                port(best.inputs[i])
            } else {
                End::Cell(self.ids[i - self.inputs])
            }
        };
        let mut links = Vec::new();
        for (j, g) in self.gates.iter().enumerate() {
            for (k, &(i, _)) in g.terms.iter().enumerate() {
                links.push((source(i), End::Cell(self.ids[j]), 4 * j + k));
            }
        }
        for (j, &(s, _)) in self.outputs.iter().enumerate() {
            if let Some(i) = s {
                links.push((source(i), port(best.outputs[j]), 4 * self.gates.len() + j));
            }
        }
        links
    }
    // Boxes are in postorder. Descending propagates the outside endpoints into
    // each child. Ascending reevaluates parents using the new child positions.
    fn sweep(&self, s: &mut Shape, w: usize, h: usize, round: usize, best: &Planar) -> usize {
        let links = self.links(w, h, best);
        let mut moves = 0;
        let count = s.boxes.len();
        for index in (0..count).rev().chain(0..count) {
            let [x, y, b, k, d] = s.boxes[index];
            let inside =
                |(u, v): (usize, usize)| (x..x + b).contains(&u) && (y..y + k).contains(&v);
            let local = |e: End| matches!(e,End::Cell(i) if inside(s.pos[i]));
            let cross: Vec<_> = links
                .iter()
                .copied()
                .filter(|&(a, b, _)| local(a) != local(b))
                .collect();
            if cross.is_empty() {
                continue;
            }
            let reflect = |(u, v): (usize, usize), mode: usize| {
                (
                    if mode & 1 != 0 {
                        x + b - 1 - (u - x)
                    } else {
                        u
                    },
                    if mode & 2 != 0 {
                        y + k - 1 - (v - y)
                    } else {
                        v
                    },
                )
            };
            let point = |e: End, mode| match e {
                End::Port(x, y) => (x, y),
                End::Cell(i) => {
                    let p = s.pos[i];
                    let (u, v) = if inside(p) { reflect(p, mode) } else { p };
                    (Planar::row(u, s.w, w), Planar::row(v, s.h, h))
                }
            };
            let cost = |mode| {
                cross
                    .iter()
                    .map(|&(a, b, pin)| {
                        let (u, v) = point(a, mode);
                        let (r, t) = point(b, mode);
                        let dx = u.abs_diff(r);
                        let dy = v.abs_diff(t);
                        let dist = (dx + dy) as u64;
                        // Alternate wire length, long-span and routed-delay costs.
                        match round % 3 {
                            0 => dist,
                            1 => dist * best.delays[pin].max(1),
                            _ => dist * dist,
                        }
                    })
                    .sum::<u64>()
            };
            let mode = (0..4).min_by_key(|&m| cost(m)).unwrap();
            if mode == 0 {
                continue;
            }
            moves += 1;
            for p in &mut s.pos {
                if inside(*p) {
                    *p = reflect(*p, mode);
                }
            }
            for child in s.boxes[..index].iter_mut().rev().take_while(|q| q[4] > d) {
                let [u, v, a, c, _] = *child;
                let (r, t) = reflect((u, v), mode);
                child[0] = if mode & 1 != 0 { r + 1 - a } else { r };
                child[1] = if mode & 2 != 0 { t + 1 - c } else { t };
            }
        }
        moves
    }
}
