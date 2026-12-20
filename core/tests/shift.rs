use ncg22ncg2dlut_core::{Netlist, NorGate, Wire::*, shift::Shift};

fn circuit(variable: bool) -> Netlist {
    let mut gates = Vec::new();
    let mut data: Vec<_> = (0..8).map(Input).collect();
    if variable {
        let mut nor = |left, right| {
            gates.push(NorGate { left, right });
            Gate(gates.len() - 1)
        };
        for j in 0..3 {
            let control = Input(8 + j);
            let complement = nor(control, control);
            data = (0usize..8)
                .map(|i| {
                    let moved = i.checked_sub(1 << j).map_or(Constant(false), |k| data[k]);
                    let a = nor(data[i], control);
                    let b = nor(moved, complement);
                    nor(a, b)
                })
                .collect();
        }
    } else {
        data.rotate_right(1);
        data[0] = Constant(false);
    }
    Netlist {
        inputs: if variable { 11 } else { 8 },
        gates,
        outputs: data,
    }
}

#[test]
fn all_bytes() {
    for variable in [false, true] {
        let mut net = circuit(variable);
        let shift = Shift::recognize(&net).unwrap();
        let (w, h) = (shift.width() as usize, shift.height() as usize);
        assert_eq!((w, h), if variable { (7, 9) } else { (1, 8) });
        let stride = w + 2;
        let mut curr = vec![0u8; stride * (h + 2)];
        let mut next = curr.clone();
        let mut grid = Vec::new();
        for y in 0..h {
            for x in 0..w {
                grid.push(((y + 1) * stride + x + 1, shift.lut(x as u32, y as u32)));
            }
        }
        for amount in if variable { 0..8 } else { 1..2 } {
            for byte in 0..=255u8 {
                for _ in 0..shift.ticks() {
                    for j in 0..8 {
                        curr[(j + 1) * stride] = 2 * ((byte >> j) & 1);
                    }
                    for j in 0..shift.controls() {
                        curr[(h + 1) * stride + (1 << j)] = (amount >> j) & 1;
                    }
                    for &(j, lut) in &grid {
                        let i = (curr[j - stride] & 4) >> 2
                            | (curr[j + 1] & 8) >> 2
                            | (curr[j + stride] & 1) << 2
                            | (curr[j - 1] & 2) << 2;
                        next[j] = ((lut >> (4 * i)) & 15) as u8;
                    }
                    std::mem::swap(&mut curr, &mut next);
                }
                let result = (0..8).fold(0u8, |v, j| {
                    v | (((curr[(j + 1) * stride + 1] & 8) >> 3) << j)
                });
                assert_eq!(result, byte << amount);
            }
        }
        net.outputs[7] = Constant(false);
        assert!(Shift::recognize(&net).is_none());
    }
}
