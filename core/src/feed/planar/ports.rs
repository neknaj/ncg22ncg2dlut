use super::Net;
use alloc::{vec, vec::Vec};

/// Boundary pin. Offsets increase left-to-right or top-to-bottom.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Side {
    North,
    East,
    South,
    West,
}
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Port {
    pub side: Side,
    pub offset: usize,
}
impl Port {
    pub fn cell(self, w: usize, h: usize) -> Option<usize> {
        let k = self.offset;
        if w == 0 || h == 0 {
            return None;
        }
        match self.side {
            Side::North if k < w => Some(k),
            Side::East if k < h => Some(k * w + w - 1),
            Side::South if k < w => Some((h - 1) * w + k),
            Side::West if k < h => Some(k * w),
            _ => None,
        }
    }
    pub fn mask(self) -> u8 {
        1 << self.side as u8
    }
}

#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub enum Constraint {
    #[default]
    Free,
    Edge(Side),
    Fixed(Port),
}
/// Each vector is indexed by logical pin; omitted entries are free.
#[derive(Default, Clone)]
pub struct Constraints {
    pub inputs: Vec<Constraint>,
    pub outputs: Vec<Constraint>,
}

fn assign(targets: &[Vec<usize>], rules: &[Constraint], w: usize, h: usize) -> Option<Vec<Port>> {
    if rules.len() > targets.len() || targets.len() > 2 * (w + h) {
        return None;
    }
    let mut available = Vec::new();
    for side in [Side::North, Side::East, Side::South, Side::West] {
        let len = match side {
            Side::North | Side::South => w,
            _ => h,
        };
        for offset in 0..len {
            available.push(Port { side, offset });
        }
    }
    let rule = |i: usize| rules.get(i).copied().unwrap_or_default();
    let mut order: Vec<_> = (0..targets.len()).collect();
    order.sort_unstable_by_key(|&i| {
        (
            match rule(i) {
                Constraint::Fixed(_) => 0,
                Constraint::Edge(_) => 1,
                Constraint::Free => 2,
            },
            core::cmp::Reverse(targets[i].len()),
            i,
        )
    });
    let mut result = vec![available[0]; targets.len()];
    for i in order {
        let (j, _) = available
            .iter()
            .enumerate()
            .filter(|&(_, p)| match rule(i) {
                Constraint::Free => true,
                Constraint::Edge(s) => p.side == s,
                Constraint::Fixed(q) => *p == q,
            })
            .min_by_key(|&(_, p)| {
                let a = p.cell(w, h).unwrap();
                let cost = targets[i]
                    .iter()
                    .map(|&b| ((a % w).abs_diff(b % w) + (a / w).abs_diff(b / w)) as u64)
                    .sum::<u64>();
                (cost, p.side as u8, p.offset)
            })?;
        result[i] = available.swap_remove(j);
    }
    Some(result)
}

pub(super) fn fit(
    nets: &mut [Net],
    n: usize,
    out: usize,
    base: usize,
    w: usize,
    h: usize,
    rules: &Constraints,
) -> Option<(Vec<Port>, Vec<Port>)> {
    let targets: Vec<Vec<usize>> = nets[..n]
        .iter()
        .map(|net| {
            net.sinks
                .iter()
                .filter(|s| s.1 < base)
                .map(|s| s.0)
                .collect()
        })
        .collect();
    let inputs = assign(&targets, &rules.inputs, w, h)?;
    for (net, &port) in nets.iter_mut().zip(&inputs) {
        net.root = port.cell(w, h)?;
        net.source_mask = port.mask();
    }
    let mut targets = vec![Vec::new(); out];
    for net in nets.iter() {
        for &(_, pin) in &net.sinks {
            if pin >= base {
                targets[pin - base].push(net.root);
            }
        }
    }
    let outputs = assign(&targets, &rules.outputs, w, h)?;
    for net in nets {
        for (p, pin) in &mut net.sinks {
            if *pin >= base {
                *p = outputs[*pin - base].cell(w, h)?;
            }
        }
    }
    Some((inputs, outputs))
}

pub(super) fn crossings(
    regions: &[[usize; 5]],
    nets: &[Net],
    inputs: &[Port],
    outputs: &[Port],
    w: usize,
    h: usize,
) -> Vec<[[usize; 2]; 4]> {
    let mut used = vec![[0u8; 2]; w * h];
    for net in nets {
        for &(edge, _) in &net.paths {
            let p = edge / 4;
            let d = edge % 4;
            let q = match d {
                0 => p - w,
                1 => p + 1,
                2 => p + w,
                _ => p - 1,
            };
            used[p][1] |= 1 << d;
            used[q][0] |= 1 << (d ^ 2);
        }
    }
    for (k, ports) in [inputs, outputs].iter().enumerate() {
        for p in *ports {
            used[p.cell(w, h).unwrap()][k] |= p.mask();
        }
    }
    regions
        .iter()
        .map(|&[x, y, b, k, _]| {
            let mut result = [[0usize; 2]; 4];
            let mut add = |p: usize, d: usize| {
                for (total, mask) in result[d].iter_mut().zip(used[p]) {
                    *total += usize::from(mask >> d & 1);
                }
            };
            for u in x..x + b {
                add(y * w + u, 0);
                add((y + k - 1) * w + u, 2);
            }
            for v in y..y + k {
                add(v * w + x + b - 1, 1);
                add(v * w + x, 3);
            }
            result
        })
        .collect()
}

// A deleted line must consist entirely of empty cells and perpendicular
// straight runs. Preserve all endpoints, bends and parallel segments.
fn prefix(mut keep: Vec<bool>) -> Vec<usize> {
    let mut counts = vec![0];
    let mut extra = 4usize.saturating_sub(keep.iter().filter(|&&v| v).count());
    for k in &mut keep {
        if !*k && extra > 0 {
            *k = true;
            extra -= 1;
        }
        counts.push(counts.last().unwrap() + usize::from(*k));
    }
    counts
}

pub(super) fn compact_runs(
    regions: &mut [[usize; 5]],
    cells: &mut [usize],
    nets: &mut [Net],
    inputs: &mut [Port],
    outputs: &mut [Port],
    rules: &Constraints,
    size: (usize, usize),
) -> (usize, usize) {
    let (w, h) = size;
    let mut xs = vec![false; w];
    let mut ys = vec![false; h];
    xs[0] = true;
    xs[w - 1] = true;
    ys[0] = true;
    ys[h - 1] = true;
    for rule in rules.inputs.iter().chain(&rules.outputs) {
        if let Constraint::Fixed(p) = rule {
            match p.side {
                Side::North | Side::South => xs[..=p.offset].fill(true),
                _ => ys[..=p.offset].fill(true),
            }
        }
    }
    for p in inputs.iter().chain(outputs.iter()) {
        let a = p.cell(w, h).unwrap();
        xs[a % w] = true;
        ys[a / w] = true;
    }
    for net in nets.iter() {
        xs[net.root % w] = true;
        ys[net.root / w] = true;
        for &(e, from) in &net.paths {
            let (a, d) = (e / 4, e % 4);
            // Preserve a bend in both axes, including the first segment of a branch.
            if d % 2 == 0 || from != 1 << (d ^ 2) {
                xs[a % w] = true;
            }
            if d % 2 == 1 || from != 1 << (d ^ 2) {
                ys[a / w] = true;
            }
        }
    }
    let x = prefix(xs);
    let y = prefix(ys);
    let (nw, nh) = (x[w], y[h]);
    if (nw, nh) == size {
        return size;
    }
    let remap = |p: usize| y[p / w] * nw + x[p % w];
    for p in inputs.iter_mut().chain(outputs) {
        p.offset = match p.side {
            Side::North | Side::South => x[p.offset],
            _ => y[p.offset],
        };
    }
    for [u, v, b, k, _] in regions {
        *b = x[*u + *b] - x[*u];
        *k = y[*v + *k] - y[*v];
        *u = x[*u];
        *v = y[*v];
    }
    for p in cells {
        *p = remap(*p);
    }
    let mut depth = vec![0u64; nw * nh];
    for net in nets {
        net.root = remap(net.root);
        depth[net.root] = 0;
        // Paths are stored in tree order, with a parent preceding every branch.
        net.paths.retain_mut(|(edge, _)| {
            let a = *edge / 4;
            let d = *edge % 4;
            if x[a % w] == x[a % w + 1] || y[a / w] == y[a / w + 1] {
                return false;
            }
            let p = remap(a);
            *edge = p * 4 + d;
            let q = match d {
                0 => p - nw,
                1 => p + 1,
                2 => p + nw,
                _ => p - 1,
            };
            depth[q] = depth[p] + 1;
            true
        });
        for ((p, pin), (id, _, delay)) in net.sinks.iter_mut().zip(&mut net.arrivals) {
            debug_assert_eq!(*pin, *id);
            *p = remap(*p);
            *delay = depth[*p];
        }
    }
    (nw, nh)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn a_straight_run_contracts_but_pinned_offsets_stay_put() {
        let input = Port {
            side: Side::North,
            offset: 5,
        };
        let output = Port {
            side: Side::South,
            offset: 5,
        };
        let mut net = Net::new(5);
        net.source_mask = 1;
        net.paths = (0..8).map(|i| ((i * 9 + 5) * 4 + 2, 1)).collect();
        net.sinks.push((77, 0));
        net.arrivals.push((0, 1, 8));
        let mut rects = [[0, 0, 9, 9, 0]];
        let mut nets = [net];
        let mut inputs = [input];
        let mut outputs = [output];
        let rules = Constraints {
            inputs: vec![Constraint::Fixed(input)],
            outputs: vec![],
        };
        let size = compact_runs(
            &mut rects,
            &mut [],
            &mut nets,
            &mut inputs,
            &mut outputs,
            &rules,
            (9, 9),
        );
        assert_eq!(size, (7, 4));
        assert_eq!(inputs[0], input);
        assert_eq!(outputs[0], output);
        assert_eq!(nets[0].arrivals, [(0, 1, 3)]);
        assert_eq!(nets[0].paths.len(), 3);
        assert_eq!(nets[0].sinks, [(26, 0)]);
    }
}
