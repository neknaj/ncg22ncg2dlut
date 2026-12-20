//! Rebuild long detours as shortest-path trees using only free directions.
use super::route::Net;
use alloc::{vec, vec::Vec};
use core::cmp::Reverse;

pub(super) fn shorten(w: usize, h: usize, nets: &mut [Net]) {
    let mut busy = vec![false; 4 * w * h];
    let mut order = Vec::new();
    for (i, net) in nets.iter().enumerate() {
        for &(e, _) in &net.paths {
            busy[e] = true;
        }
        let worst = net
            .sinks
            .iter()
            .zip(&net.arrivals)
            .map(|(&(p, _), &(_, _, t))| {
                let direct = (p % w).abs_diff(net.root % w) + (p / w).abs_diff(net.root / w);
                t as usize - direct
            })
            .max()
            .unwrap_or(0);
        if worst > 0 {
            order.push((Reverse(worst), i));
        }
    }
    order.sort_unstable();
    let mut parent = vec![usize::MAX; w * h];
    let mut depth = vec![0u64; w * h];
    let mut keep = vec![false; w * h];
    let mut queue = Vec::new();
    for (_, i) in order.into_iter().take(64) {
        let net = &mut nets[i];
        for &(e, _) in &net.paths {
            busy[e] = false;
        }
        let radius = net.arrivals.iter().map(|a| a.2).max().unwrap();
        let root = net.root;
        parent[root] = root;
        depth[root] = 0;
        queue.push(root);
        let mut front = 0;
        while front < queue.len() {
            let p = queue[front];
            front += 1;
            if depth[p] >= radius {
                break;
            }
            for (d, q) in [p.wrapping_sub(w), p + 1, p + w, p.wrapping_sub(1)]
                .into_iter()
                .enumerate()
            {
                if q >= w * h
                    || (d == 1 && q % w == 0)
                    || (d == 3 && p % w == 0)
                    || busy[4 * p + d]
                    || parent[q] != usize::MAX
                {
                    continue;
                }
                parent[q] = 4 * p + d;
                depth[q] = depth[p] + 1;
                queue.push(q);
            }
        }
        let mask = |p: usize| {
            if p == root {
                net.source_mask
            } else {
                1 << ((parent[p] % 4) ^ 2)
            }
        };
        let mut paths = Vec::new();
        for &(p, _) in &net.sinks {
            debug_assert_ne!(parent[p], usize::MAX);
            let mut q = p;
            while q != root && !keep[q] {
                keep[q] = true;
                let e = parent[q];
                paths.push((e, mask(e / 4)));
                q = e / 4;
            }
        }
        // Keep the original tree on ties unless a sink gets its signal sooner.
        let faster = net
            .sinks
            .iter()
            .zip(&net.arrivals)
            .any(|(&(p, _), a)| depth[p] < a.2);
        if paths.len() < net.paths.len() || (paths.len() == net.paths.len() && faster) {
            paths.sort_unstable_by_key(|&(e, _)| depth[e / 4]);
            net.paths = paths;
            for (&(p, _), a) in net.sinks.iter().zip(&mut net.arrivals) {
                a.1 = mask(p);
                a.2 = depth[p];
            }
        }
        for &(e, _) in &net.paths {
            busy[e] = true;
        }
        for p in queue.drain(..) {
            parent[p] = usize::MAX;
            keep[p] = false;
        }
    }
}
