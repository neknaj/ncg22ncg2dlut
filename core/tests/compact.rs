use ncg22ncg2dlut_core::{Netlist, NorGate, Wire::*, compact::*};

#[test]
fn supplied_adder() {
    assert_eq!(adder_slice(), [0xc4c4484848488080, 0x5151515140404040]);
}

#[test]
fn full_adder_in_one_cell() {
    // A NOR-only netlist implementing the three-input sum and carry.
    let mut gates = Vec::new();
    let mut nor = |left, right| {
        gates.push(NorGate { left, right });
        Gate(gates.len() - 1)
    };
    let mut a = Input(0);
    let mut carries = Vec::new();
    for b in [Input(1), Input(2)] {
        let zero = nor(a, b);
        let na = nor(a, a);
        let nb = nor(b, b);
        let carry = nor(na, nb);
        carries.push(carry);
        a = nor(zero, carry);
    }
    let low = nor(carries[0], carries[1]);
    let carry = nor(low, low);
    let tile = function(&Netlist {
        inputs: 3,
        gates,
        outputs: vec![a, carry],
    })
    .unwrap();
    for i in 0u8..8 {
        let total = i.count_ones() as u64;
        assert_eq!((tile.logic >> (4 * i)) & 15, total);
    }
}

#[test]
fn block_observations() {
    for m in 1..=2 {
        for mut code in 0..625 {
            let wires = [Input(0), Gate(0), Gate(1), Constant(false), Constant(true)];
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
                outputs: vec![Gate(0), Gate(1)],
            };
            let tile = clocked(&net, m).unwrap();
            for pattern in 0u16..256 {
                let mut state = [false; 2];
                let mut west = 0u8;
                let mut south = 0u8;
                let mut center = 0u8;
                for frame in (0..8).step_by(m as usize) {
                    let block = ((pattern >> frame) & ((1 << m) - 1)) as u8;
                    for phase in 0..m {
                        let read = |w| match w {
                            Input(_) => block & (1 << phase) != 0,
                            Gate(j) => state[j],
                            Constant(b) => b,
                        };
                        state = core::array::from_fn(|j| {
                            let g = net.gates[j];
                            !(read(g.left) || read(g.right))
                        });
                    }
                    for _ in 0..tile.n {
                        let eval = |lut: u64, i: u8| ((lut >> (4 * i)) & 15) as u8;
                        let input = block | ((west & 2) << 2) | ((south & 1) << 2);
                        west = if tile.width == 2 {
                            eval(tile.lut(0, 0), (center & 8) >> 2)
                        } else {
                            0
                        };
                        south = eval(tile.lut(tile.width - 1, 1), (center & 4) >> 2);
                        center = eval(tile.logic, input);
                    }
                    assert_eq!(center & 3, u8::from(state[0]) + 2 * u8::from(state[1]));
                }
            }
        }
    }
}
