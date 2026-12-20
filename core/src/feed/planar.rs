//! Hierarchical rectangular placement with directed grid routing.
use super::{Netlist, cuts, pack};
use alloc::{vec, vec::Vec};
use route::Net;
pub mod board;
mod channel;
mod lanes;
mod distribute;
mod encode;
mod place;
mod ports;
mod route;
pub use ports::{Constraint, Constraints, Port, Side};
mod seam;
mod search;
mod shorten;
mod snapshot;

#[derive(Clone, Copy, PartialEq)]
enum Strategy {
    Initial,
    Connected,
    Datapath,
    Dense,
}
pub use search::Search;

/// Distinct external inputs and exported signals per region, in region order.
fn traffic(
    regions: &[[usize; 5]],
    logic: &[usize],
    width: usize,
    inputs: usize,
    nets: &[Net],
) -> Vec<[usize; 2]> {
    regions
        .iter()
        .map(|&[x, y, w, h, _]| {
            let inside = |i: usize| {
                i >= inputs
                    && logic.get(i - inputs).is_some_and(|p| {
                        (x..x + w).contains(&(p % width)) && (y..y + h).contains(&(p / width))
                    })
            };
            let mut counts = [0; 2];
            for (i, net) in nets.iter().enumerate() {
                let src = inside(i);
                if net
                    .sinks
                    .iter()
                    .any(|&(_, pin)| inside(inputs + pin / 4) != src)
                {
                    counts[src as usize] += 1;
                }
            }
            counts
        })
        .collect()
}
pub struct Planar {
    pub width: u32,
    pub height: u32,
    pub ticks: u64,
    /// Physical ports indexed by logical pin.
    pub inputs: Vec<Port>,
    pub outputs: Vec<Port>,
    pub luts: Vec<u64>,
    /// x, y, width, height, nesting level, in zero-based cell coordinates.
    pub regions: Vec<[usize; 5]>,
    pub logic: Vec<usize>,
    /// Physical crossings in N,E,S,W order, [incoming, outgoing] per side.
    pub crossings: Vec<[[usize; 2]; 4]>,
    pub traffic: Vec<[usize; 2]>,
    /// Directed edges grouped by sink count: one, 2..=7, at least eight.
    pub fanout_edges: [usize; 3],
    pub edges: usize,
    delays: Vec<u64>,
}
// Keep separate nets for each output. A cell can implement several functions
// of the same input pins, even if they have different propagation times.
fn group(gates: &[super::Cone]) -> (Vec<super::Cone>, Vec<usize>) {
    let mut cells: Vec<super::Cone> = Vec::new();
    let mut used = Vec::<u8>::new();
    let mut ids = Vec::new();
    for g in gates {
        let id = (cells.len().saturating_sub(16)..cells.len())
            .rev()
            .find(|&i| used[i] < 4 && cells[i].terms == g.terms)
            .unwrap_or_else(|| {
                cells.push(super::Cone {
                    terms: g.terms.clone(),
                    origin: g.origin,
                    table: g.table,
                });
                used.push(0);
                cells.len() - 1
            });
        used[id] += 1;
        ids.push(id);
    }
    (cells, ids)
}
impl Planar {
    pub(crate) fn single(net: &Netlist) -> Option<Self> {
        let tile = crate::compact::function(net)?;
        if tile.ripple {
            let bits = net.inputs / 2;
            let west = |offset| Port {
                side: Side::West,
                offset,
            };
            let mut inputs: Vec<_> = (0..bits)
                .map(|i| west(2 * i))
                .chain((0..bits).map(|i| west(2 * i + 1)))
                .collect();
            if net.inputs % 2 == 1 {
                inputs.push(Port {
                    side: Side::North,
                    offset: 0,
                });
            }
            let mut outputs: Vec<_> = (0..bits).map(|i| west(2 * i)).collect();
            if net.outputs.len() > bits {
                outputs.insert(
                    if tile.carry_first { 0 } else { bits },
                    Port {
                        side: Side::South,
                        offset: 0,
                    },
                );
            }
            let ticks = u64::from(tile.n);
            return Some(Self {
                width: 1,
                height: tile.height,
                ticks,
                inputs,
                outputs,
                luts: (0..tile.height).map(|y| tile.lut(0, y)).collect(),
                logic: (0..bits).map(|x| 2 * x).collect(),
                regions: Vec::new(),
                crossings: Vec::new(),
                traffic: Vec::new(),
                fanout_edges: [0; 3],
                edges: 3 * bits - 1,
                delays: vec![ticks; net.outputs.len()],
            });
        }
        let pins = |n| {
            [Side::North, Side::East, Side::South, Side::West]
                .into_iter()
                .take(n)
                .map(|side| Port { side, offset: 0 })
                .collect()
        };
        Some(Self {
            width: 1,
            height: 1,
            ticks: 1,
            inputs: pins(net.inputs),
            outputs: pins(net.outputs.len()),
            luts: vec![tile.logic],
            logic: vec![0],
            regions: Vec::new(),
            crossings: Vec::new(),
            traffic: Vec::new(),
            edges: 0,
            fanout_edges: [0; 3],
            delays: vec![1; net.outputs.len()],
        })
    }
    /// Uniformly spaced west ports; input and output indices are independent.
    pub fn row(pin: usize, count: usize, height: usize) -> usize {
        (2 * pin + 1) * height / (2 * count)
    }
    pub fn new(
        net: &Netlist,
        ranges: &[(usize, usize)],
        width: usize,
        height: usize,
    ) -> Option<Self> {
        Search::new(net, ranges, width, height).map(Search::finish)
    }
    fn render(
        search: &search::Layout,
        shape: &place::Shape,
        strategy: Strategy,
        width: usize,
        height: usize,
    ) -> Option<Self> {
        let search::Layout {
            gates,
            outputs,
            ids,
            inputs: n,
            rules,
        } = search;
        let n = *n;
        if !(4..=1024).contains(&width)
            || !(4..=1024).contains(&height)
            || 2 * (width + height) < n.max(outputs.len())
        {
            return None;
        }
        if width < 2 * shape.w || height < 2 * shape.h {
            return None;
        }

        let out = outputs.len();
        // Reserve two cells per slot. Bias extra routing space toward the west ports.
        let col = |i: usize| {
            2 * i + (width - 2 * shape.w) * i * (4 * shape.w - i) / (3 * shape.w * shape.w)
        };
        let row = |i: usize| {
            2 * i + (height - 2 * shape.h) * i * (7 * shape.h - i) / (6 * shape.h * shape.h)
        };
        let west = |i, count| Self::row(i, count, height) * width;
        let mut nets: Vec<_> = (0..n).map(|i| Net::new(west(i, n))).collect();
        let mut positions: Vec<_> = shape
            .pos
            .iter()
            .map(|&(x, y)| ((row(y) + row(y + 1)) / 2) * width + (col(x) + col(x + 1)) / 2)
            .collect();
        let logic: Vec<_> = ids.iter().map(|&i| positions[i]).collect();
        for (j, g) in gates.iter().enumerate() {
            nets.push(Net::new(logic[j]));
            for (i, &(s, _)) in g.terms.iter().enumerate() {
                nets[s].sinks.push((logic[j], 4 * j + i));
            }
        }
        let base = 4 * gates.len();
        for (j, &(s, _)) in outputs.iter().enumerate() {
            if let Some(i) = s {
                nets[i].sinks.push((west(j, out), base + j));
            }
        }
        let mut regions: Vec<_> = shape
            .boxes
            .iter()
            .copied()
            .map(|[x, y, w, h, d]| {
                let left = col(x);
                let top = row(y);
                [left, top, col(x + w) - left, row(y + h) - top, d]
            })
            .collect();
        let (_, provisional) = ports::fit(&mut nets, n, out, base, width, height, rules)?;
        let traffic = traffic(&regions, &logic, width, n, &nets);
        if strategy != Strategy::Datapath {
            place::compact(
                &shape.boxes,
                &shape.pos,
                &mut regions,
                &mut positions,
                &nets,
                width,
                (base, &provisional),
            );
            let mut links = Vec::new();
            if strategy != Strategy::Initial {
                for (j, g) in gates.iter().enumerate() {
                    for &(i, _) in &g.terms {
                        if i >= n {
                            links.push((ids[i - n], ids[j]));
                        }
                    }
                }
            }
            place::repack(
                &mut regions,
                &mut positions,
                width,
                &links,
                strategy == Strategy::Dense,
            );
        }
        for (index, net) in nets.iter_mut().enumerate() {
            if index >= n {
                net.root = positions[ids[index - n]];
            }
            for (p, pin) in &mut net.sinks {
                if *pin < base {
                    *p = positions[ids[*pin / 4]];
                }
            }
        }
        let (mut inputs, mut ports) = ports::fit(&mut nets, n, out, base, width, height, rules)?;
        if !route::route(
            width,
            height,
            &mut nets,
            matches!(strategy, Strategy::Dense | Strategy::Datapath),
        ) {
            return None;
        }
        let (width, height) = ports::compact_runs(
            &mut regions,
            &mut positions,
            &mut nets,
            &mut inputs,
            &mut ports,
            rules,
            (width, height),
        );
        if matches!(strategy, Strategy::Dense | Strategy::Datapath) {
            shorten::shorten(width, height, &mut nets);
        }
        let (width, height) = if matches!(strategy, Strategy::Dense | Strategy::Datapath) {
            seam::compact(
                (width, height),
                &mut regions,
                &mut positions,
                &mut nets,
                &mut inputs,
                &mut ports,
                rules,
            )
        } else {
            (width, height)
        };
        if strategy == Strategy::Datapath {
            shape.refit_lanes(&mut regions, &positions, width, height);
        }
        let crossings = ports::crossings(&regions, &nets, &inputs, &ports, width, height);
        let mut wires = vec![[0u8; 4]; width * height];
        let mut delays = vec![0; base + out];
        let mut pins = vec![(0u8, 0u64); base + out];
        let mut luts = vec![0u64; width * height];
        let mut edges = 0;
        let mut fanout_edges = [0; 3];
        for (index, net) in nets.iter().enumerate() {
            edges += net.paths.len();
            fanout_edges[match net.sinks.len() {
                0 | 1 => 0,
                2..=7 => 1,
                _ => 2,
            }] += net.paths.len();
            let mut ready = 0;
            if index >= n {
                let j = index - n;
                let g = &gates[j];
                let operands = &pins[4 * j..4 * j + g.terms.len()];
                ready = operands.iter().map(|p| p.1).max().unwrap_or(0);
                let mut mask = 0;
                for &(e, _) in &net.paths {
                    if e / 4 == net.root {
                        mask |= 1 << (e % 4);
                    }
                }
                // A gate at the edge can drive an exterior pin directly.
                for &(pin, _, distance) in &net.arrivals {
                    if pin >= base && distance == 0 {
                        mask |= ports[pin - base].mask();
                    }
                }
                let table = g.table?;
                luts[net.root] |= pack(|i| {
                    let mut addr = 0;
                    for (k, &(dir, _)) in operands.iter().enumerate() {
                        if i & dir != 0 {
                            addr |= 1 << k;
                        }
                    }
                    if (table >> addr) & 1 != 0 { mask } else { 0 }
                });
            }
            for &(e, from) in &net.paths {
                if index < n || e / 4 != net.root {
                    wires[e / 4][e % 4] = from;
                }
            }
            for &(p, dir, delay) in &net.arrivals {
                delays[p] = delay;
                pins[p] = (dir, ready + delay);
            }
        }
        let mut ticks = 1;
        for (j, &(s, b)) in outputs.iter().enumerate() {
            let port = ports[j];
            let p = port.cell(width, height)?;
            if s.is_some() {
                let (dir, t) = pins[base + j];
                ticks = ticks.max(t + 1);
                if dir != 0 {
                    wires[p][port.side as usize] = dir;
                }
            } else if b {
                luts[p] |= pack(|_| port.mask());
            }
        }
        for (j, dirs) in wires.iter().enumerate() {
            if *dirs == [0; 4] {
                continue;
            }
            luts[j] |= pack(|i| {
                dirs.iter()
                    .enumerate()
                    .fold(0, |v, (d, &src)| v | if i & src != 0 { 1 << d } else { 0 })
            });
        }
        Some(Self {
            width: width as u32,
            height: height as u32,
            luts,
            ticks,
            regions,
            traffic,
            crossings,
            logic: positions,
            edges,
            inputs,
            outputs: ports,
            fanout_edges,
            delays,
        })
    }
}
