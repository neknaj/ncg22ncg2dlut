use ncg22ncg2dlut_core::{Netlist, NorGate, Wire::*, compact::*};
#[test]
fn byte_adder() {
    let mut net = adder(8);
    let tile = function(&net).unwrap();
    assert!(!tile.carry_first);
    check_byte(&tile);
    net.outputs.rotate_right(1);
    let tile = function(&net).unwrap();
    assert!(tile.carry_first);
    check_byte(&tile);
    net.outputs[7] = Constant(false);
    assert!(function(&net).is_none());
}

#[test]
fn rv64_carry_first() {
    let mut net = adder(64);
    net.outputs.rotate_right(1);
    let t = function(&net).unwrap();
    assert!(t.carry_first);
    assert_eq!((t.width, t.height, t.n), (1, 128, 129));
    net.outputs[64] = Input(0);
    assert!(function(&net).is_none());
}

fn adder(width: usize) -> Netlist {
    let mut gates = Vec::new();
    let mut nor = |left, right| {
        gates.push(NorGate { left, right });
        Gate(gates.len() - 1)
    };
    let mut carry = Input(width * 2);
    let mut outputs = Vec::new();
    for j in 0..width {
        let mut a = Input(j);
        let mut carries = Vec::new();
        for b in [Input(j + width), carry] {
            let zero = nor(a, b);
            let na = nor(a, a);
            let nb = nor(b, b);
            let one = nor(na, nb);
            carries.push(one);
            a = nor(zero, one);
        }
        outputs.push(a);
        let low = nor(carries[0], carries[1]);
        carry = nor(low, low);
    }
    outputs.push(carry);
    Netlist {
        inputs: width * 2 + 1,
        gates,
        outputs,
    }
}
fn check_byte(tile: &Tile) {
    assert_eq!((tile.width, tile.height, tile.n), (1, 16, 17));
    let mut cells = [0u8; 18];
    for (a, b, cin) in [(255, 0, 1), (170, 85, 0), (10, 13, 1), (0, 0, 0)] {
        for _ in 0..tile.n {
            let prev = cells;
            for y in 1..=16 {
                let bit = if y % 2 == 1 { a } else { b } >> ((y - 1) / 2) & 1;
                let top = if y == 1 {
                    cin as u8
                } else {
                    prev[y - 1] >> 2 & 1
                };
                let i = top | ((prev[y + 1] & 1) << 2) | ((bit as u8) << 3);
                cells[y] = ((tile.lut(0, y as u32 - 1) >> (i * 4)) & 15) as u8;
            }
        }
        let value = (0..8)
            .map(|i| ((cells[1 + i * 2] >> 3) as u32) << i)
            .sum::<u32>()
            + u32::from(cells[16] & 4) * 64;
        assert_eq!(value, a + b + cin);
    }
}
