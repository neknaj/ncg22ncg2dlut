use ncg22ncg2dlut_core::{
    Netlist, NorGate,
    Wire::*,
    split::{Split, latch_cell},
};
fn nor(left: ncg22ncg2dlut_core::Wire, right: ncg22ncg2dlut_core::Wire) -> NorGate {
    NorGate { left, right }
}
#[test]
fn latch_holds_through_long_idle_and_rewrites() {
    let mut q = [0u8; 12];
    for t in 0..400 {
        let old = q;
        for x in 0..6 {
            let en = if x == 0 {
                t < 2 || (200..202).contains(&t)
            } else {
                old[x - 1] & 2 != 0
            };
            let data = if t < 12 {
                x % 2 == 0
            } else if (200..212).contains(&t) {
                x % 2 == 1
            } else {
                t % 3 == 0
            };
            let a = u8::from(data) | (u8::from(en) << 3) | ((old[6 + x] & 1) << 2);
            q[x] = ((latch_cell(0) >> (4 * a)) & 15) as u8;
            q[6 + x] = ((latch_cell(1) >> (4 * ((old[x] >> 2) & 1))) & 15) as u8;
            if (12..200).contains(&t) || t >= 212 {
                assert_eq!(q[6 + x] & 4 != 0, (x % 2 == 0) ^ (t >= 212));
            }
        }
    }
}
#[test]
fn feedback_is_a_previous_value_even_within_a_block() {
    let n = Netlist {
        inputs: 1,
        gates: vec![nor(Gate(1), Input(0)), nor(Gate(0), Gate(0))],
        outputs: vec![Gate(0), Gate(1)],
    };
    assert!(Split::new(&n, 0).is_none());
    for limit in 1..=2 {
        let s = Split::new(&n, limit).unwrap();
        assert_eq!(s.feedback, [Gate(0)]);
        for bits in 0..4 {
            let mut state = [false; 2];
            let old = bits & 1 != 0;
            for b in &s.blocks {
                let p = b.place().unwrap();
                assert_eq!(p.luts.len(), 1);
                let mut addr = 0;
                for (j, &w) in b.inputs.iter().enumerate() {
                    let level = match w {
                        Input(0) => bits & 2 != 0,
                        Gate(0) => old,
                        Gate(i) => state[i],
                        _ => unreachable!(),
                    };
                    if level {
                        addr |= 1 << j;
                    }
                }
                for (j, &w) in b.outputs.iter().enumerate() {
                    let Gate(i) = w else { panic!() };
                    state[i] = p.luts[0] >> (addr * 4 + j) & 1 != 0;
                }
            }
            assert_eq!(state, [old && bits & 2 == 0, !old]);
        }
    }
}
#[test]
fn direct_outputs_need_no_logic() {
    let n = Netlist {
        inputs: 1,
        gates: vec![],
        outputs: vec![Input(0), Constant(true)],
    };
    assert!(Split::new(&n, 32).unwrap().blocks.is_empty());
}
