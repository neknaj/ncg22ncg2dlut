use ncg22ncg2dlut_core::{Netlist, NorGate, Wire::*, compact::*};
#[test]
fn byte_adder() {
    let mut gates = Vec::new();
    let mut nor = |left, right| {
        gates.push(NorGate { left, right });
        Gate(gates.len() - 1)
    };
    let mut carry = Input(16);
    let mut outputs = Vec::new();
    for j in 0..8 {
        let mut a = Input(j);
        let mut carries = Vec::new();
        for b in [Input(j + 8), carry] {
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
    let mut net = Netlist {
        inputs: 17,
        gates,
        outputs,
    };
    let tile = function(&net).unwrap();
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
    net.outputs[7] = Constant(false);
    assert!(function(&net).is_none());
}
