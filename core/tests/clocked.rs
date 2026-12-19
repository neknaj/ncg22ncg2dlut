use ncg22ncg2dlut_core::{Error, Netlist, NorGate, Wire::*};

#[test]
fn all_two_gate_feedback_pairs() {
    let wires = [Input(0), Gate(0), Gate(1), Constant(false), Constant(true)];
    for mut code in 0..625 {
        let mut next = || {
            let w = wires[code % 5];
            code /= 5;
            w
        };
        let gates = (0..2)
            .map(|_| NorGate {
                left: next(),
                right: next(),
            })
            .collect();
        let net = Netlist {
            inputs: 1,
            gates,
            outputs: wires.to_vec(),
        };
        let grid = net.layout().unwrap();
        let (w, h) = (grid.width() as usize, grid.height() as usize);
        let s = w + 2;
        let mut curr = vec![0u8; s * (h + 2)];
        let mut dest = curr.clone();
        let mut cells = Vec::new();
        for y in 0..h {
            for x in 0..w {
                cells.push(((y + 1) * s + x + 1, grid.lut(x as u32, y as u32)));
            }
        }
        let mut expected = [false; 2];
        for input in [true, false, false, true] {
            let read = |wire| match wire {
                Input(_) => input,
                Gate(j) => expected[j],
                Constant(v) => v,
            };
            let new = core::array::from_fn(|j| {
                let g = net.gates[j];
                !(read(g.left) || read(g.right))
            });
            {
                let timing = grid.timing();
                for t in 0..timing.lut_ticks {
                    curr[1] = 4 * u8::from(timing.clock(t));
                    curr[s] = 2 * u8::from(input);
                    for &(i, lut) in &cells {
                        let bits = (curr[i - s] & 4) >> 2
                            | (curr[i + 1] & 8) >> 2
                            | (curr[i + s] & 1) << 2
                            | (curr[i - 1] & 2) << 2;
                        dest[i] = ((lut >> (bits * 4)) & 15) as u8;
                    }
                    core::mem::swap(&mut curr, &mut dest);
                }
                let values = new;
                for (j, want) in [input, values[0], values[1], false, true]
                    .into_iter()
                    .enumerate()
                {
                    assert_eq!(curr[(6 + j) * s + 1] & 8 != 0, want, "{net:?} j={j}");
                }
            }
            expected = new;
        }
    }
}

#[test]
fn rejects_missing_gate() {
    let net = Netlist {
        inputs: 0,
        gates: vec![],
        outputs: vec![Gate(0)],
    };
    assert_eq!(net.layout().unwrap_err(), Error::InvalidWire(Gate(0)));
}
