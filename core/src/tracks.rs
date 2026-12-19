use crate::{N, Netlist, S, Wire};
use alloc::collections::{BTreeMap, BinaryHeap};
use alloc::vec::Vec;
use core::cmp::Reverse;

#[derive(Debug)]
pub(crate) struct Tracks {
    columns: BTreeMap<usize, usize>,
    pub width: u32,
    pub start: u64,
}

fn source(w: Wire, inputs: usize) -> Option<(usize, usize)> {
    match w {
        Wire::Input(i) => Some((i, i)),
        Wire::Gate(j) => Some((inputs + j, inputs + 2 * j)),
        Wire::Constant(_) => None,
    }
}
impl Tracks {
    pub fn column(&self, j: usize) -> usize {
        self.columns.get(&j).copied().unwrap_or(0)
    }
    pub fn tap(&self, w: Wire, inputs: usize, x: usize, y: usize) -> u8 {
        let Some((id, sender)) = source(w, inputs) else {
            return 0;
        };
        if self.column(id) != x {
            return 0;
        }
        // Other signals can enter from the opposite end of a shared column.
        // Each sender replaces both directions, so only the near side is read.
        if sender < y { N } else { S }
    }
}

/// Optimal interval partition for this row order, reusing the lowest free column.
pub(crate) fn assign(net: &Netlist) -> Tracks {
    let mut intervals = BTreeMap::new();
    let mut use_at = |w, y| {
        if let Some((j, s)) = source(w, net.inputs) {
            let (lo, hi) = intervals.entry(j).or_insert((s, s));
            *lo = (*lo).min(y);
            *hi = (*hi).max(y);
        }
    };
    for (j, g) in net.gates.iter().enumerate() {
        for w in [g.left, g.right] {
            use_at(w, net.inputs + 2 * j + 1)
        }
    }
    for (j, &w) in net.outputs.iter().enumerate() {
        use_at(w, net.inputs + 2 * net.gates.len() + j)
    }
    let mut sorted: Vec<_> = intervals
        .into_iter()
        .map(|(j, (lo, hi))| (lo, j, hi))
        .collect();
    sorted.sort_unstable();
    let mut busy = BinaryHeap::new();
    let mut free = BinaryHeap::new();
    let mut tracks = Tracks {
        columns: BTreeMap::new(),
        width: 2,
        start: 0,
    };
    for (lo, j, hi) in sorted {
        while let Some(&Reverse((end, x))) = busy.peek() {
            if end >= lo {
                break;
            }
            busy.pop();
            free.push(Reverse(x));
        }
        let x = free.pop().map(|Reverse(x)| x).unwrap_or_else(|| {
            tracks.width += 1;
            tracks.width as usize - 1
        });
        tracks.columns.insert(j, x);
        busy.push(Reverse((hi, x)));
        if j < net.inputs {
            tracks.start = tracks.start.max((2 * x as u64).saturating_sub(j as u64))
        }
    }
    tracks
}
