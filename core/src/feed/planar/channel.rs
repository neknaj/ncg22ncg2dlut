//! Compose functions along private connections. Logical order stays
//! topological even when the physical anchor belongs to a different call.
use super::super::{Cone, Signal};
use alloc::{vec, vec::Vec};

fn compose(src: &Cone, dst: &Cone, signal: usize) -> Option<Cone> {
    let mut terms = Vec::new();
    for &term in dst.terms.iter().filter(|t| t.0 != signal).chain(&src.terms) {
        if !terms.contains(&term) {
            terms.push(term);
        }
    }
    if terms.len() > 4 {
        return None;
    }
    terms.sort_unstable();
    let mut table = 0u16;
    for row in 0..16usize {
        let eval = |g: &Cone, intermediate: usize| {
            let mut addr = 0;
            for (bit, t) in g.terms.iter().enumerate() {
                let value = if t.0 == signal {
                    intermediate
                } else {
                    (row >> terms.iter().position(|x| x == t).unwrap()) & 1
                };
                addr |= value << bit;
            }
            (usize::from(g.table.unwrap()) >> addr) & 1
        };
        table |= (eval(dst, eval(src, 0)) as u16) << row;
    }
    Some(Cone {
        origin: src.origin,
        terms,
        table: Some(table),
    })
}

fn contract(n: usize, gates: &mut Vec<Cone>, out: &mut [Signal]) -> usize {
    let mut uses = vec![0; n + gates.len()];
    for g in gates.iter() {
        for &(i, _) in &g.terms {
            uses[i] += 1;
        }
    }
    for &(s, _) in out.iter() {
        if let Some(i) = s {
            uses[i] += 1;
        }
    }
    let mut changes = 0;
    for j in 0..gates.len() {
        loop {
            let best = gates[j]
                .terms
                .iter()
                .filter(|&&(s, _)| s >= n && uses[s] == 1)
                .filter_map(|&(s, _)| compose(&gates[s - n], &gates[j], s))
                .min_by_key(|c| c.terms.len());
            let Some(new) = best else { break };
            gates[j] = new;
            changes += 1;
        }
    }
    if changes > 0 {
        super::distribute::simplify(n, gates, out);
    }
    changes
}

// Pair distinct computations fed by the same data. A high-fanout control
// alone is a poor placement hint, so start at a local signal instead.
fn share(
    n: usize,
    slots: &mut Vec<Cone>,
    ids: &mut [usize],
    origin: &[usize],
    ranges: &[(usize, usize)],
    limit: usize,
) {
    let mut end = vec![if limit >= slots.len() { slots.len() } else { 0 }; slots.len()];
    for &(start, stop) in ranges {
        let lo = slots.partition_point(|s| origin[s.origin] < start);
        let hi = slots.partition_point(|s| origin[s.origin] < stop);
        if hi > lo && hi - lo <= limit {
            for bound in &mut end[lo..hi] {
                *bound = (*bound).max(hi);
            }
        }
    }
    let mut sinks = vec![Vec::new(); n + ids.len()];
    let mut owners = vec![Vec::new(); slots.len()];
    for (gate, &slot) in ids.iter().enumerate() {
        owners[slot].push(n + gate);
    }
    for (slot, g) in slots.iter().enumerate() {
        for &(s, _) in &g.terms {
            sinks[s].push(slot);
        }
    }
    let mut paired = vec![false; slots.len()];
    let mut remap: Vec<_> = (0..slots.len()).collect();
    for i in 0..slots.len() {
        if paired[i] {
            continue;
        }
        let a = &slots[i].terms;
        let best = a
            .iter()
            .filter(|&&(s, _)| sinks[s].len() <= 4)
            .flat_map(|&(s, _)| sinks[s].iter().copied())
            .filter(|&j| {
                j > i && j < end[i] && !paired[j] && owners[i].len() + owners[j].len() <= 4
            })
            .filter_map(|j| {
                let b = &slots[j].terms;
                let common = a.iter().filter(|x| b.contains(x)).count();
                let pins = a.len() + b.len() - common;
                (common >= 2
                    && pins <= 4
                    && !a.iter().any(|x| owners[j].contains(&x.0))
                    && !b.iter().any(|x| owners[i].contains(&x.0)))
                .then_some((pins, 4 - common, j))
            })
            .min();
        if let Some((_, _, j)) = best {
            paired[j] = true;
            remap[j] = i;
        }
    }
    let mut next = 0;
    let mut old = 0;
    slots.retain(|_| {
        let keep = !paired[old];
        if keep {
            remap[old] = next;
            next += 1;
        } else {
            remap[old] = remap[remap[old]];
        }
        old += 1;
        keep
    });
    for id in ids {
        *id = remap[*id];
    }
}

impl super::Planar {
    /// Experimental dense layout. Limit sharing to calls containing at most
    /// `limit` physical slots. Private cones can cross any call boundary.
    pub fn channels(
        net: &super::Netlist,
        ranges: &[(usize, usize)],
        width: usize,
        height: usize,
        limit: usize,
    ) -> Option<Self> {
        Self::channel_layout(net, ranges, width, height, limit, false, None)
    }

    /// Try shared control encoding before merging the private cones.
    pub fn encoded_channels(
        net: &super::Netlist,
        ranges: &[(usize, usize)],
        width: usize,
        height: usize,
        limit: usize,
    ) -> Option<Self> {
        Self::channel_layout(net, ranges, width, height, limit, true, None)
    }

    /// Place output lanes vertically and shared control taps horizontally.
    pub fn bus_channels(
        net: &super::Netlist,
        ranges: &[(usize, usize)],
        width: usize,
        height: usize,
        limit: usize,
    ) -> Option<Self> {
        Self::channel_layout(
            net,
            ranges,
            width,
            height,
            limit,
            true,
            Some((super::Side::South, false)),
        )
    }

    /// Return the result to the input edge for a shared upstream bus.
    pub fn return_channels(
        net: &super::Netlist,
        ranges: &[(usize, usize)],
        width: usize,
        height: usize,
        limit: usize,
    ) -> Option<Self> {
        Self::channel_layout(
            net,
            ranges,
            width,
            height,
            limit,
            true,
            Some((super::Side::North, false)),
        )
    }

    /// Pack shared control logic hierarchically in spare datapath slots.
    pub fn hybrid_channels(
        net: &super::Netlist,
        ranges: &[(usize, usize)],
        width: usize,
        height: usize,
        limit: usize,
    ) -> Option<Self> {
        Self::channel_layout(
            net,
            ranges,
            width,
            height,
            limit,
            true,
            Some((super::Side::North, true)),
        )
    }

    fn channel_layout(
        net: &super::Netlist,
        ranges: &[(usize, usize)],
        width: usize,
        height: usize,
        limit: usize,
        encode: bool,
        output_side: Option<(super::Side, bool)>,
    ) -> Option<Self> {
        let (reduced, _, origin) = crate::reduce::ordered(net)?;
        let (mut gates, mut outputs) = super::cuts::map(&reduced);
        if gates.is_empty() {
            return None;
        }
        super::distribute::simplify(net.inputs, &mut gates, &mut outputs);
        if encode {
            super::encode::encode(net.inputs, &mut gates, &mut outputs);
        }
        if super::distribute::fuse(net.inputs, &mut gates, &outputs) > 0 {
            super::distribute::simplify(net.inputs, &mut gates, &mut outputs);
        }
        contract(net.inputs, &mut gates, &mut outputs);
        let (mut slots, mut ids) = super::group(&gates);
        super::distribute::distribute(net.inputs, &gates, &outputs, &mut slots, &mut ids);
        share(net.inputs, &mut slots, &mut ids, &origin, ranges, limit);
        let bus = output_side.is_some();
        let mut shape = if bus {
            super::place::datapath(net.inputs, &gates, &ids, &outputs, slots.len())?
        } else {
            super::place::place(&slots, &origin, ranges)?
        };
        let mut rules = super::Constraints::default();
        if let Some((side, hybrid)) = output_side {
            if hybrid {
                super::place::cluster_control(
                    &mut shape, net.inputs, &gates, &ids, &slots, &origin, ranges,
                );
            }
            let mut count = vec![0; net.inputs];
            for g in &gates {
                for &(s, _) in &g.terms {
                    if s < net.inputs {
                        count[s] += 1;
                    }
                }
            }
            rules.inputs = count
                .into_iter()
                .map(|k| {
                    super::Constraint::Edge(if k >= net.outputs.len().div_ceil(4).max(4) {
                        super::Side::West
                    } else {
                        super::Side::North
                    })
                })
                .collect();
            rules.outputs = vec![super::Constraint::Edge(side); outputs.len()];
        }
        let layout = super::search::Layout {
            gates,
            outputs,
            ids,
            inputs: net.inputs,
            rules,
        };
        Self::render(
            &layout,
            &shape,
            if bus {
                super::Strategy::Datapath
            } else {
                super::Strategy::Dense
            },
            width,
            height,
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn gate(origin: usize, inputs: &[usize], table: u16) -> Cone {
        Cone {
            origin,
            terms: inputs.iter().map(|&i| (i, false)).collect(),
            table: Some(table),
        }
    }

    #[test]
    fn shared_control_moves_as_a_group_without_displacing_data() {
        let gates = vec![
            gate(0, &[0, 1], 1),
            gate(1, &[6, 1], 1),
            gate(2, &[7, 2], 1),
            gate(3, &[7, 3], 1),
            gate(4, &[7, 4], 1),
            gate(5, &[7, 5], 1),
        ];
        let mut shape = super::super::place::Shape {
            w: 4,
            h: 4,
            pos: vec![(3, 3), (2, 3), (0, 2), (1, 2), (2, 2), (3, 2)],
            boxes: Vec::new(),
        };
        let before = shape.pos.clone();
        let ids = [0, 1, 2, 3, 4, 5];
        super::super::place::cluster_control(&mut shape, 6, &gates, &ids, &gates, &ids, &[(0, 2)]);
        assert_eq!(&shape.pos[2..], &before[2..]);
        assert_ne!(&shape.pos[..2], &before[..2]);
        assert_eq!((shape.w, shape.h), (4, 4));
        let mut pos = shape.pos;
        pos.sort_unstable();
        pos.dedup();
        assert_eq!(pos.len(), 6);
    }

    #[test]
    fn bus_exit_tracks_the_requested_connection() {
        use super::super::{Planar, Side};
        use crate::{Netlist, NorGate, Wire};
        let net = Netlist {
            inputs: 8,
            gates: (0..4)
                .map(|i| NorGate {
                    left: Wire::Input(i),
                    right: Wire::Input(i + 4),
                })
                .collect(),
            outputs: (0..4).map(Wire::Gate).collect(),
        };
        let through = Planar::bus_channels(&net, &[], 24, 12, 16).unwrap();
        let back = Planar::return_channels(&net, &[], 24, 12, 16).unwrap();
        for (p, side) in [(through, Side::South), (back, Side::North)] {
            assert!(p.inputs.iter().all(|q| q.side == Side::North));
            assert!(p.outputs.iter().all(|q| q.side == side));
            assert_eq!(p.outputs.len(), 4);
        }
    }

    #[test]
    fn stage_major_logic_becomes_orthogonal_buses() {
        let mut gates = Vec::new();
        let bits = 64;
        let n = 2 * bits + 3;
        for stage in 0..3 {
            for bit in 0..bits {
                let mut inputs = vec![bit, bits + bit, 2 * bits + stage];
                if stage > 0 {
                    inputs.push(n + (stage - 1) * bits + bit);
                }
                gates.push(gate(gates.len(), &inputs, 0x6996));
            }
        }
        let outputs: Vec<_> = (0..bits)
            .map(|bit| (Some(n + 2 * bits + bit), false))
            .collect();
        let ids: Vec<_> = (0..gates.len()).collect();
        let shape = super::super::place::datapath(n, &gates, &ids, &outputs, ids.len()).unwrap();
        assert_eq!((shape.w, shape.h), (bits, 3));
        for (j, &pos) in shape.pos.iter().enumerate() {
            assert_eq!(pos, (j % bits, j / bits));
        }
    }

    #[test]
    fn overlapping_inputs_are_renumbered_and_composed() {
        let src = gate(0, &[2, 0], 0x6666);
        let dst = gate(1, &[1, 3, 2], 0xe4e4);
        let c = compose(&src, &dst, 3).unwrap();
        for i in 0..8 {
            let x = i & 1;
            let y = (i >> 1) & 1;
            let z = (i >> 2) & 1;
            let expected = if y == 0 { x ^ z } else { z };
            assert_eq!((c.table.unwrap() >> i) & 1, expected);
        }
        assert!(compose(&src, &gate(2, &[1, 3, 4, 5], 0x6996), 3).is_none());
    }

    #[test]
    fn shared_inputs_preserve_distinct_outputs_and_respect_call_scope() {
        let mut slots = vec![
            gate(0, &[0, 1], 0x6666),
            gate(1, &[2, 3], 0x8888),
            gate(2, &[1, 0, 3], 0xe4e4),
        ];
        let mut ids = [0, 1, 2];
        share(4, &mut slots, &mut ids, &[0, 1, 2], &[(0, 2)], 2);
        assert_eq!(ids, [0, 1, 2]);
        share(4, &mut slots, &mut ids, &[0, 1, 2], &[(0, 2)], 3);
        assert_eq!(ids, [0, 1, 0]);
        assert_eq!(slots.len(), 2);
    }

    #[test]
    fn export_prevents_private_contraction() {
        let mut gates = vec![gate(0, &[0, 1], 0x8888), gate(1, &[0, 2], 0x6666)];
        let mut out = [(Some(2), false), (Some(3), false)];
        assert_eq!(contract(2, &mut gates, &mut out), 0);
        assert_eq!(contract(2, &mut gates, &mut out[1..]), 1);
        assert_eq!(out[1].0, Some(2));
    }
}
