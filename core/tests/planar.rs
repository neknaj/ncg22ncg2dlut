use ncg22ncg2dlut_core::{Netlist, NorGate, Wire::*, feed::planar::Planar};
#[test]
fn rectangular_ports() {
    let net = Netlist {
        inputs: 2,
        gates: vec![NorGate {
            left: Input(0),
            right: Input(1),
        }],
        outputs: vec![Gate(0), Input(0), Constant(true)],
    };
    check(net, 1, |a| vec![a == 0, a & 1 != 0, true]);
}
#[test]
fn four_distinct_functions_share_one_cell() {
    let nor = |left, right| NorGate { left, right };
    let net = Netlist {
        inputs: 2,
        gates: vec![
            nor(Input(0), Input(1)),
            nor(Input(0), Gate(0)),
            nor(Input(1), Gate(0)),
            nor(Gate(1), Gate(2)),
        ],
        outputs: vec![Gate(0), Gate(1), Gate(2), Gate(3)],
    };
    check(net, 4, |a| vec![a == 0, a == 2, a == 1, a == 0 || a == 3]);
}
fn check(net: Netlist, functions: usize, expected: impl Fn(u8) -> Vec<bool>) {
    let (w, h) = (12, 19);
    let g = Planar::new(&net, &[], w, h).unwrap();
    assert!(g.height as usize <= h && g.width as usize <= w);
    assert_eq!(g.luts.len(), g.width as usize * g.height as usize);
    assert_eq!(g.regions.last().unwrap()[3], g.height as usize);
    assert_eq!(g.logic.len(), 1);
    assert!(g.traffic.contains(&[2, functions]));
    simulate(&net, &g, expected);
}
fn simulate(net: &Netlist, g: &Planar, expected: impl Fn(u8) -> Vec<bool>) {
    let (w, h) = (g.width as usize, g.height as usize);
    assert_eq!(net.inputs, g.inputs.len());
    assert_eq!(net.outputs.len(), g.outputs.len());
    let mut state = vec![0u8; w * h];
    for pattern in 0..1 << net.inputs {
        for _ in 0..g.ticks {
            let mut next = vec![0; w * h];
            for p in 0..w * h {
                let mut i = 0;
                if p >= w {
                    i |= (state[p - w] & 4) >> 2;
                }
                if p % w + 1 < w {
                    i |= (state[p + 1] & 8) >> 2;
                }
                if p + w < w * h {
                    i |= (state[p + w] & 1) << 2;
                }
                if p % w > 0 {
                    i |= (state[p - 1] & 2) << 2;
                }
                for (bit, port) in g.inputs.iter().enumerate() {
                    if port.cell(w, h) == Some(p) && pattern >> bit & 1 != 0 {
                        i |= port.mask();
                    }
                }
                next[p] = ((g.luts[p] >> (4 * i)) & 15) as u8;
            }
            state = next;
        }
        for (pin, v) in expected(pattern).into_iter().enumerate() {
            assert_eq!(
                state[g.outputs[pin].cell(w, h).unwrap()] & g.outputs[pin].mask() != 0,
                v
            );
        }
    }
}

#[test]
fn hierarchy_search_retains_a_valid_incumbent() {
    use ncg22ncg2dlut_core::feed::planar::Search;
    let net = Netlist {
        inputs: 5,
        gates: (0..5)
            .map(|i| NorGate {
                left: Input(4 - i),
                right: Input((5 - i) % 5),
            })
            .collect(),
        outputs: (0..5).map(Gate).collect(),
    };
    let mut search = Search::new(&net, &[(0, 4), (0, 2), (2, 4)], 20, 24).unwrap();
    let score = |p: &Planar| (p.width as u64 * p.height as u64 * p.ticks, p.edges);
    let start = score(search.best());
    let mut moves = 0;
    for round in 1..=8 {
        let prev = score(search.best());
        let accepted = search.step();
        moves += search.moves();
        assert_eq!(search.rounds(), round);
        assert_eq!(accepted, score(search.best()) < prev);
        assert!(score(search.best()) <= prev);
    }
    assert!(moves > 0);
    let best = search.finish();
    assert!(score(&best) < start);
    assert_eq!(best.regions.len(), 4);
    simulate(&net, &best, |a| {
        (0..5)
            .map(|i| a & ((1 << (4 - i)) | (1 << ((5 - i) % 5))) == 0)
            .collect()
    });
}

#[test]
fn mixed_constraints_allow_full_duplex_corner_and_reject_collisions() {
    use ncg22ncg2dlut_core::feed::planar::{Constraint::*, Constraints, Port, Search, Side::*};
    let net = Netlist {
        inputs: 2,
        gates: vec![NorGate {
            left: Input(0),
            right: Input(1),
        }],
        outputs: vec![Input(0), Gate(0), Constant(true)],
    };
    let top = Port {
        side: North,
        offset: 0,
    };
    let left = Port {
        side: West,
        offset: 0,
    };
    let mut rules = Constraints {
        inputs: vec![Fixed(top), Fixed(left)],
        outputs: vec![Fixed(top), Edge(East), Fixed(left)],
    };
    let g = Search::with_constraints(&net, &[], 10, 9, rules.clone())
        .unwrap()
        .finish();
    assert_eq!(g.inputs, vec![top, left]);
    assert_eq!(g.outputs[1].side, East);
    simulate(&net, &g, |a| vec![a & 1 != 0, a == 0, true]);
    rules.inputs[1] = Fixed(top);
    assert!(Search::with_constraints(&net, &[], 10, 9, rules).is_none());
}
