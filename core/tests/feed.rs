use ncg22ncg2dlut_core::{
    Netlist, NorGate,
    Wire::{self, *},
    feed::Feed,
    reduce,
};

#[test]
fn reject_feedback() {
    let net = Netlist {
        inputs: 0,
        gates: vec![NorGate {
            left: Gate(0),
            right: Constant(false),
        }],
        outputs: vec![Gate(0)],
    };
    assert!(Feed::new(&net).is_none());
}

#[test]
fn compare_every_output_at_declared_tick() {
    let mut seed = 7u32;
    let mut random = || {
        seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
        seed
    };
    for count in 0..40 {
        let mut pick = |n: usize| match random() as usize % (n + 6) {
            0 => Constant(false),
            1 => Constant(true),
            i @ 2..=5 => Input(i - 2),
            i => Gate(i - 6),
        };
        let net = Netlist {
            inputs: 4,
            gates: (0..count)
                .map(|j| NorGate {
                    left: pick(j),
                    right: pick(j),
                })
                .collect(),
            outputs: (0..6)
                .map(|_| pick(count))
                .chain((0..count).rev().take(3).map(Gate))
                .collect(),
        };
        let (reduced, _) = reduce::function(&net).unwrap();
        let mut layouts = vec![Feed::new(&reduced).unwrap()];
        if count >= 8 {
            use ncg22ncg2dlut_core::feed::Objective;
            for objective in [Objective::Area, Objective::Ticks] {
                if let Some((alt, _)) =
                    Feed::hierarchy(&net, &[(0, 6), (1, 4), (6, count)], objective)
                {
                    layouts.push(alt);
                }
            }
        }
        for f in layouts {
            let stride = f.width() as usize + 2;
            let mut cells = vec![0u8; stride * (f.height() as usize + 2)];
            let mut next = cells.clone();
            let mut grid = Vec::new();
            for y in 0..f.height() {
                for x in 0..f.width() {
                    grid.push(((y as usize + 1) * stride + x as usize + 1, f.lut(x, y)));
                }
            }
            for input in 0u8..16 {
                let read = |w: Wire, state: &[bool]| match w {
                    Input(j) => input >> j & 1 != 0,
                    Constant(v) => v,
                    Gate(j) => state[j],
                };
                let mut values = Vec::new();
                for g in &net.gates {
                    values.push(!(read(g.left, &values) || read(g.right, &values)));
                }
                for _ in 0..f.ticks {
                    for i in 0..4 {
                        cells[(i + 1) * stride] = 2 * ((input >> i) & 1);
                    }
                    for &(j, lut) in &grid {
                        let idx = (cells[j - stride] & 4) >> 2
                            | (cells[j + 1] & 8) >> 2
                            | (cells[j + stride] & 1) << 2
                            | (cells[j - 1] & 2) << 2;
                        next[j] = ((lut >> (4 * idx)) & 15) as u8;
                    }
                    std::mem::swap(&mut cells, &mut next);
                }
                for (i, &w) in net.outputs.iter().enumerate() {
                    assert_eq!(
                        cells[(f.output_start as usize + i + 1) * stride + 1] & 8 != 0,
                        read(w, &values),
                        "gates={count} input={input} output={i}"
                    );
                }
            }
        }
    }
}

#[test]
fn xor_and_xnor_share_one_logic_row() {
    let nor = |left, right| NorGate { left, right };
    let net = Netlist {
        inputs: 2,
        gates: vec![
            nor(Input(0), Input(1)),
            nor(Input(0), Gate(0)),
            nor(Input(1), Gate(0)),
            nor(Gate(1), Gate(2)),
            nor(Gate(3), Gate(3)),
        ],
        outputs: vec![Gate(3), Gate(4)],
    };
    let f = Feed::new(&net).unwrap();
    assert_eq!((f.width(), f.height(), f.output_start), (2, 5, 3));
    for i in 0..16 {
        let out = (f.lut(0, 2) >> (4 * i)) & 4;
        assert_eq!(out != 0, (i & 1 != 0) == (i & 2 != 0));
    }
}
