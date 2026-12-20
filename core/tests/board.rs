use ncg22ncg2dlut_core::feed::planar::board::trunk;
use ncg22ncg2dlut_core::{
    Netlist, NorGate,
    Wire::*,
    feed::planar::board::{Tile, assemble},
    split::Split,
};

#[test]
fn two_phase_feedback_holds_and_commits_together() {
    let n = Netlist {
        inputs: 4,
        gates: vec![
            NorGate {
                left: Input(0),
                right: Input(2),
            },
            NorGate {
                left: Gate(0),
                right: Input(3),
            },
        ],
        outputs: vec![Gate(0), Gate(1)],
    };
    let s = Split::new(&n, 1).unwrap();
    let mut tiles: Vec<_> = s
        .blocks
        .iter()
        .map(|b| Tile::logic(b.place().unwrap(), &b.inputs, &b.outputs))
        .collect();
    let data = [Gate(0), Gate(1)];
    let q = [Input(2), Input(3)];
    let clocks = [Input(4), Input(5)];
    tiles.push(Tile::register(&data, &q, Input(1), clocks));
    let inputs = [Input(0), Input(1), clocks[0], clocks[1]];
    for board in [
        assemble(&tiles, 2, &inputs, &q, 4, 32).unwrap(),
        trunk::connect(&tiles, 2, &inputs, &q, 1).unwrap(),
        trunk::connect(&tiles, 2, &inputs, &q, 2).unwrap(),
        trunk::connect(&tiles, 2, &inputs, &q, 3).unwrap(),
    ] {
        let w = board.width;
        let h = board.height;
        let mut curr = vec![0u8; w * h];
        let mut next = curr.clone();
        let mut expected = [false; 2];
        let mut seed = 5u32;
        for _ in 0..60 {
            seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
            let x = seed >> 31 != 0;
            let en = seed & (1 << 21) != 0;
            for t in 0..board.period {
                if t == board.sample {
                    for (i, &bit) in expected.iter().enumerate() {
                        assert_eq!(curr[(h - 1) * w + board.south[i]] & 4 != 0, bit);
                    }
                }
                let pins = [
                    x,
                    en,
                    (board.sample..board.sample + 2).contains(&t),
                    (board.commit..board.commit + 2).contains(&t),
                ];
                advance(&board, &pins, &mut curr, &mut next);
            }
            if en {
                let a = !(x || expected[0]);
                expected = [a, !(a || expected[1])];
            }
        }
    }
}

fn advance(
    board: &ncg22ncg2dlut_core::feed::planar::board::Board,
    pins: &[bool],
    curr: &mut Vec<u8>,
    next: &mut Vec<u8>,
) {
    let w = board.width;
    let h = board.height;
    for i in 0..w * h {
        let mut a = 0;
        if i >= w {
            a |= curr[i - w] >> 2 & 1;
        } else {
            for (j, &b) in pins.iter().enumerate() {
                if i == board.north[j] {
                    a |= b as u8;
                }
            }
        }
        if i % w + 1 < w {
            a |= (curr[i + 1] & 8) >> 2;
        }
        if i + w < w * h {
            a |= (curr[i + w] & 1) << 2;
        }
        if i % w > 0 {
            a |= (curr[i - 1] & 2) << 2;
        }
        next[i] = (board.luts[i] >> (4 * a)) as u8 & 15;
    }
    std::mem::swap(curr, next);
}

#[test]
fn startup_pulse_survives_two_nor_stages() {
    let clocks = [Input(3), Input(4)];
    let tiles = [
        Tile::register(&[Constant(true)], &[Input(0)], Constant(true), clocks),
        Tile::register(&[Input(0)], &[Input(1)], Constant(true), clocks),
        Tile::clocked_nor(Input(0), Input(0), Gate(0), clocks),
        Tile::clocked_nor(Gate(0), Constant(false), Gate(1), clocks),
        Tile::clocked_nor(Gate(1), Gate(1), Gate(2), clocks),
        Tile::register(&[Gate(2)], &[Input(2)], Input(1), clocks),
    ];
    let b = trunk::connect(&tiles, 0, &clocks, &[Input(2)], 3).unwrap();
    let mut curr = vec![0; b.width * b.height];
    let mut next = curr.clone();
    for expected in [false, false, false, false, true, false, false] {
        for t in 0..b.period {
            if t == b.sample {
                assert_eq!(
                    curr[(b.height - 1) * b.width + b.south[0]] & 4 != 0,
                    expected
                );
            }
            let pins = [
                (b.sample..b.sample + 2).contains(&t),
                (b.commit..b.commit + 2).contains(&t),
            ];
            advance(&b, &pins, &mut curr, &mut next);
        }
    }
}

#[test]
fn folded_trees_preserve_initial_pulses_and_input_history() {
    use ncg22ncg2dlut_core::feed::planar::board::fold::cover;
    let g = |left, right| NorGate { left, right };
    for depth in 2..=8 {
        let mut net = Netlist {
            inputs: 4,
            gates: vec![
                g(Input(0), Input(1)),
                g(Input(2), Input(3)),
                g(Gate(0), Gate(1)),
            ],
            outputs: vec![Gate(depth)],
        };
        for i in 2..depth {
            net.gates.push(g(Gate(i), Gate(i)));
        }
        let cones = cover(&net);
        assert_eq!(cones.len(), 1);
        assert_eq!(cones[0].depth, depth);
        let tile = cones[0].tile(&net, [Input(4), Input(5)]);
        let b = trunk::connect(
            &[tile],
            0,
            &(0..6).map(Input).collect::<Vec<_>>(),
            &net.outputs,
            1,
        )
        .unwrap();
        let mut state = vec![0; b.width * b.height];
        let mut next = state.clone();
        let mut expected = vec![false; net.gates.len()];
        for k in 0..(16 + depth) {
            let mut pins = [false; 6];
            for (i, p) in pins[..4].iter_mut().enumerate() {
                *p = k >> i & 1 != 0;
            }
            for t in 0..b.period {
                if t == b.sample {
                    assert_eq!(
                        state[(b.height - 1) * b.width + b.south[0]] & 4 != 0,
                        expected[depth],
                        "depth {depth} cycle {k}"
                    );
                }
                pins[4] = (b.sample..b.sample + 2).contains(&t);
                pins[5] = (b.commit..b.commit + 2).contains(&t);
                advance(&b, &pins, &mut state, &mut next);
            }
            let read = |w| match w {
                Gate(i) => expected[i],
                Input(i) => pins[i],
                Constant(v) => v,
            };
            expected = net
                .gates
                .iter()
                .map(|g| !(read(g.left) || read(g.right)))
                .collect();
        }
    }
}

#[test]
fn parent_crosses_a_vacant_column_inside_a_child() {
    let mut child = Tile {
        width: 5,
        luts: vec![1; 25],
        inputs: vec![],
        outputs: vec![],
        ticks: 1,
    };
    for y in 0..5 {
        child.luts[5 * y + 2] = 0;
    }
    let b = assemble(&[child], 1, &[Input(0)], &[Input(0)], 2, 4).unwrap();
    let (x, y) = b.origins[0];
    assert_eq!(b.north[0], x + 2);
    for row in y..y + 5 {
        let pos = row * b.width + x + 2;
        assert_eq!(b.luts[pos], 0x4040404040404040);
        assert_eq!(b.luts[pos - 1], 1);
        assert_eq!(b.luts[pos + 1], 1);
    }
}

#[test]
fn south_pins_do_not_split_wide_children() {
    use ncg22ncg2dlut_core::feed::planar::{Port, Side};
    let tile = Tile {
        width: 24,
        luts: vec![0x4040404040404040; 24],
        inputs: (0..24)
            .map(|i| {
                (
                    Port {
                        side: Side::North,
                        offset: i,
                    },
                    Input(i),
                )
            })
            .collect(),
        outputs: (0..24)
            .map(|i| {
                (
                    Port {
                        side: Side::South,
                        offset: i,
                    },
                    Gate(i),
                )
            })
            .collect(),
        ticks: 1,
    };
    let pins: Vec<_> = (0..24).map(|i| 3 * i + 1).collect();
    let out: Vec<_> = (0..24).map(Gate).collect();
    let reads: Vec<_> = (0..24).map(|i| (Input(i), i)).collect();
    let b = trunk::connect_pinned(&[tile], 1, &[], &out, 1, &pins, &reads).unwrap();
    assert_eq!(b.south, pins);
    let (x, _) = b.origins[0];
    assert!(pins.iter().any(|p| (x..x + 24).contains(p)));
    assert!(b.width < *pins.last().unwrap() + 24);
}

#[test]
fn chain_tiles_delay_by_their_stage_count() {
    let clocks = [Input(2), Input(3)];
    for stages in 1..40 {
        let tiles = [Tile::chain(Input(0), Input(1), stages, clocks)];
        let inputs = [Input(0), clocks[0], clocks[1]];
        let b = trunk::connect(&tiles, 0, &inputs, &[Input(1)], 1).unwrap();
        let mut curr = vec![0; b.width * b.height];
        let mut next = curr.clone();
        let mut history = vec![false; stages];
        let mut seed = 7u32;
        for _ in 0..3 * stages + 8 {
            seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
            let x = seed >> 31 != 0;
            for t in 0..b.period {
                if t == b.sample {
                    let out = curr[(b.height - 1) * b.width + b.south[0]] & 4 != 0;
                    assert_eq!(out, history[0], "stages={stages}");
                }
                let pins = [
                    x,
                    (b.sample..b.sample + 2).contains(&t),
                    (b.commit..b.commit + 2).contains(&t),
                ];
                advance(&b, &pins, &mut curr, &mut next);
            }
            history.remove(0);
            history.push(x);
        }
    }
}

#[test]
fn serial_link_carries_settled_signals_over_one_wire() {
    for bits in [1, 2, 3, 5, 8, 13, 32] {
        let data: Vec<_> = (0..bits).map(Input).collect();
        let q: Vec<_> = (0..bits).map(|j| Input(100 + j)).collect();
        // Leave out one signal to check that its slot is still consumed.
        let wanted: Vec<_> = q
            .iter()
            .enumerate()
            .map(|(j, &w)| (bits < 3 || j != 1).then_some(w))
            .collect();
        let shown: Vec<_> = wanted.iter().flatten().copied().collect();
        let tiles = [
            Tile::sender(&data, Gate(0)),
            Tile::receiver(Gate(0), &wanted),
        ];
        let b = trunk::connect(&tiles, 2, &data, &shown, 2).unwrap();
        let mut curr = vec![0; b.width * b.height];
        let mut next = curr.clone();
        let mut seed = 11u32;
        for round in 0..12 {
            let pins: Vec<bool> = (0..bits)
                .map(|_| {
                    seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
                    match round {
                        0 => true,
                        1 => false,
                        _ => seed >> 31 != 0,
                    }
                })
                .collect();
            for _ in 0..b.sample {
                advance(&b, &pins, &mut curr, &mut next);
            }
            let expected: Vec<bool> = (0..bits)
                .filter(|&j| wanted[j].is_some())
                .map(|j| pins[j])
                .collect();
            for (k, &bit) in expected.iter().enumerate() {
                let out = curr[(b.height - 1) * b.width + b.south[k]] & 4 != 0;
                assert_eq!(out, bit, "bits={bits} round={round} signal={k}");
            }
        }
    }
}
