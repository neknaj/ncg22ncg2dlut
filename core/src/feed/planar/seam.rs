//! Dynamic programming over gaps in a routed grid. A cut chooses one
//! removable cell in each scanline. Each transverse wire must have both
//! endpoints on the same side of that cut.
use super::{Constraint, Constraints, Net, Port};
use alloc::{vec, vec::Vec};

fn step(p: usize, d: usize, w: usize) -> usize {
    match d {
        0 => p - w,
        1 => p + 1,
        2 => p + w,
        _ => p - 1,
    }
}

fn cut(
    w: usize,
    h: usize,
    nets: &[Net],
    ports: (&[Port], &[Port]),
    rules: &Constraints,
    axis: usize,
) -> Option<Vec<bool>> {
    let (lines, len) = if axis == 0 { (w, h) } else { (h, w) };
    if len <= 4 {
        return None;
    }
    let at = |p: usize| if axis == 0 { p % w * h + p / w } else { p };
    let mut blocked = vec![false; w * h];
    let mut cross = vec![false; w * h];
    let mut weight = vec![0usize; w * h];
    for (&pins, rs) in [(&ports.0, &rules.inputs), (&ports.1, &rules.outputs)] {
        for (i, p) in pins.iter().enumerate() {
            let a = at(p.cell(w, h)?);
            blocked[a] = true;
            if matches!(rs.get(i), Some(Constraint::Fixed(_))) && p.side as usize % 2 != axis {
                blocked[a - a % len..=a].fill(true);
            }
        }
    }
    for net in nets {
        blocked[at(net.root)] = true;
        for &(p, _) in &net.sinks {
            blocked[at(p)] = true;
        }
        for &(edge, from) in &net.paths {
            let (p, d) = (edge / 4, edge % 4);
            let a = at(p);
            if d % 2 != axis {
                let b = at(step(p, d, w));
                blocked[a] = true;
                blocked[b] = true;
                cross[a.max(b)] = true;
            } else if from != 1 << (d ^ 2) {
                blocked[a] = true;
            } else {
                weight[a] += 1;
            }
        }
    }
    // A transverse wire splits the predecessor scanline into intervals.
    // The maximum within each interval is shared by all its successors.
    let mut prev = vec![1usize; len];
    let mut next = vec![0; len];
    let mut back = vec![0; lines * len];
    for line in 0..lines {
        let base = line * len;
        next.fill(0);
        let mut start = 1;
        for end in 1..len {
            if end + 1 < len && !cross[base + end] {
                continue;
            }
            if let Some(k) = (start..end).max_by_key(|&k| prev[k])
                && prev[k] > 0
            {
                for j in start..end {
                    if !blocked[base + j] {
                        next[j] = prev[k] + weight[base + j];
                        back[base + j] = k;
                    }
                }
            }
            start = end + 1;
        }
        if next.iter().all(|&x| x == 0) {
            return None;
        }
        core::mem::swap(&mut prev, &mut next);
    }
    let mut j = (0..len).max_by_key(|&k| prev[k])?;
    let mut drop = vec![false; w * h];
    for line in (0..lines).rev() {
        let p = if axis == 0 {
            j * w + line
        } else {
            line * w + j
        };
        drop[p] = true;
        j = back[at(p)];
    }
    Some(drop)
}

pub(super) fn compact(
    size: (usize, usize),
    regions: &mut [[usize; 5]],
    cells: &mut [usize],
    nets: &mut [Net],
    inputs: &mut [Port],
    outputs: &mut [Port],
    rules: &Constraints,
) -> (usize, usize) {
    let (mut w, mut h) = size;
    let mut axis = usize::from(w > h);
    let mut failed = false;
    loop {
        let Some(drop) = cut(w, h, nets, (inputs, outputs), rules, axis) else {
            let mut free = vec![true; if axis == 0 { h } else { w }];
            let coord = |p: usize| if axis == 0 { p / w } else { p % w };
            for net in nets.iter() {
                free[coord(net.root)] = false;
                for &(p, _) in &net.sinks {
                    free[coord(p)] = false;
                }
            }
            for (pins, rs) in [(&*inputs, &rules.inputs), (&*outputs, &rules.outputs)] {
                for (i, p) in pins.iter().enumerate() {
                    let j = coord(p.cell(w, h).unwrap());
                    free[j] = false;
                    if matches!(rs.get(i), Some(Constraint::Fixed(_)))
                        && p.side as usize % 2 != axis
                    {
                        free[..j].fill(false);
                    }
                }
            }
            if free.len() > 4 && super::route::clear_line(w, h, nets, axis, &free) {
                continue;
            }
            if failed {
                break;
            }
            failed = true;
            axis ^= 1;
            continue;
        };
        failed = false;
        let (nw, nh) = (w - axis, h - (1 - axis));
        let mut map = vec![0; w * h];
        let mut shift = vec![0; w + h];
        for p in 0..w * h {
            let (x, y) = (p % w, p / w);
            let line = if axis == 0 { x } else { y };
            map[p] = y * nw + x - shift[line];
            if drop[p] {
                shift[line] = if axis == 0 { nw } else { 1 };
            }
        }
        for p in inputs.iter_mut().chain(outputs.iter_mut()) {
            let q = map[p.cell(w, h).unwrap()];
            p.offset = if (p.side as usize).is_multiple_of(2) {
                q % nw
            } else {
                q / nw
            };
        }
        for p in cells.iter_mut() {
            *p = map[*p];
        }
        for [x, y, b, k, _] in regions.iter_mut() {
            let (mut left, mut top, mut right, mut bottom) = (nw, nh, 0, 0);
            for j in *y..*y + *k {
                for i in *x..*x + *b {
                    let p = j * w + i;
                    if drop[p] {
                        continue;
                    }
                    let (u, v) = (map[p] % nw, map[p] / nw);
                    left = left.min(u);
                    right = right.max(u + 1);
                    top = top.min(v);
                    bottom = bottom.max(v + 1);
                }
            }
            (*x, *y, *b, *k) = (left, top, right - left, bottom - top);
        }
        let mut depth = vec![0; nw * nh];
        for net in nets.iter_mut() {
            net.root = map[net.root];
            depth[net.root] = 0;
            net.paths.retain_mut(|(e, _)| {
                let (p, d) = (*e / 4, *e % 4);
                if drop[p] {
                    return false;
                }
                *e = 4 * map[p] + d;
                depth[step(map[p], d, nw)] = depth[map[p]] + 1;
                true
            });
            for ((p, _), a) in net.sinks.iter_mut().zip(&mut net.arrivals) {
                *p = map[*p];
                a.2 = depth[*p];
            }
        }
        (w, h) = (nw, nh);
        axis ^= 1;
    }
    (w, h)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn staggered_gap_moves_both_columns() {
        let nets = [Net::new(2), Net::new(7), Net::new(4), Net::new(5)];
        let d = cut(2, 5, &nets, (&[], &[]), &Constraints::default(), 0).unwrap();
        assert!(d[6] && d[3]);
        let mut nets = nets;
        nets[2].paths.push((4 * 4 + 1, 0));
        assert!(cut(2, 5, &nets, (&[], &[]), &Constraints::default(), 0).is_none());
    }
    #[test]
    fn fixed_offset_preserves_prefix() {
        let p = Port {
            side: super::super::Side::West,
            offset: 3,
        };
        let mut rules = Constraints::default();
        rules.inputs.push(Constraint::Fixed(p));
        assert!(cut(2, 5, &[], (&[p], &[]), &rules, 0).is_none());
    }
}
