use ncg22ncg2dlut_core::{
    compact::pack,
    feed::planar::board::{
        Board,
        system::{Ram, circulating, close},
    },
};
#[test]
fn autonomous_ram() {
    let b = Board {
        north: (0..7).collect(),
        south: vec![4, 0, 1, 2, 3],
        width: 7,
        height: 1,
        luts: vec![pack(|v| (v & 1) << 2); 7],
        origins: vec![],
        edges: 0,
        sample: 1,
        commit: 2,
        period: 4,
    };
    for make in [close, circulating] {
        let s = make(
            &b,
            4,
            1,
            &[Ram {
                address: 2,
                bits: 1,
            }],
            2,
        )
        .unwrap();
        check(&s, 1, &b);
        let pair = Board {
            north: (0..12).collect(),
            south: vec![8, 9, 0, 1, 2, 3, 4, 5, 6, 7],
            width: 12,
            luts: vec![pack(|v| (v & 1) << 2); 12],
            height: 1,
            origins: vec![],
            edges: 0,
            sample: 1,
            commit: 2,
            period: 4,
        };
        let dual = make(
            &pair,
            8,
            2,
            &[Ram {
                address: 2,
                bits: 1,
            }; 2],
            2,
        )
        .unwrap();
        assert_eq!(dual.ram_y - dual.board_y, s.ram_y - s.board_y + 4);
        check(&dual, 2, &pair);
    }
}
fn check(
    s: &ncg22ncg2dlut_core::feed::planar::board::system::System,
    devices: usize,
    board: &Board,
) {
    let (w, h) = (s.width, s.height);
    let mut state = vec![0u8; w * h];
    let mut next = state.clone();
    let mut mem = [0; 4];
    let mut mem2 = [0u8; 4];
    let mut response = 0;
    let mut other = 0;
    for (cycle, (addr, data, we)) in [
        (0, 1, 1),
        (0, 0, 1),
        (0, 0, 0),
        (3, 1, 1),
        (2, 1, 1),
        (3, 0, 0),
        (1, 0, 0),
        (2, 0, 1),
        (2, 1, 0),
    ]
    .into_iter()
    .enumerate()
    {
        let pins = addr | (data << 2) | (we << 3);
        let pins = pins | ((pins ^ 4) << 4);
        let mut external = vec![0u8; w];
        for (j, &x) in board.north[..4 * devices].iter().enumerate() {
            external[8 + x] = ((pins >> j) & 1) as u8;
        }
        let mut strobes = [0, 0];
        for t in 0..s.period {
            if t == s.observe {
                assert_eq!(
                    (state[(h - 1) * w + 8 + board.south[0]] >> 2) & 1,
                    response as u8,
                    "cycle {cycle}"
                );
            }
            if devices == 2 && t == s.observe {
                assert_eq!((state[(h - 1) * w + 8 + board.south[1]] >> 2) & 1, other);
            }
            for j in 0..2 {
                strobes[j] +=
                    (state[(s.board_y - 1) * w + 8 + board.north[board.north.len() - 2 + j]] >> 2)
                        & 1;
            }
            for i in 0..w * h {
                let mut a = if i >= w {
                    state[i - w] >> 2 & 1
                } else {
                    external[i]
                };
                if i % w + 1 < w {
                    a |= (state[i + 1] & 8) >> 2;
                }
                if i + w < w * h {
                    a |= (state[i + w] & 1) << 2;
                }
                if i % w > 0 {
                    a |= (state[i - 1] & 2) << 2;
                }
                next[i] = (s.luts[i] >> (4 * a)) as u8 & 15;
            }
            std::mem::swap(&mut state, &mut next);
        }
        assert_eq!(strobes, [2, 2]);
        response = mem[addr];
        other = mem2[addr];
        if we != 0 {
            mem[addr] = data;
            mem2[addr] = data as u8 ^ 1;
        }
    }
}

#[test]
fn paired_bus_reads_and_writes_the_same_column() {
    use ncg22ncg2dlut_core::{
        Wire::Input,
        feed::planar::board::{system, trunk},
    };
    let ram = [Ram {
        address: 2,
        bits: 1,
    }];
    for depth in [2, 4] {
        let pins = system::paired_pins(1, &ram, depth).unwrap();
        let board = trunk::connect_pinned(
            &[],
            0,
            &[0, 1, 2, 3, 5, 6].map(Input),
            &[4, 0, 1, 2, 3].map(Input),
            1,
            &pins,
            &[(Input(4), 3)],
        )
        .unwrap();
        let s = system::paired(&board, 4, 1, &ram, depth).unwrap();
        assert_eq!(8 + board.south[3], s.banks[0].x + 7);
        check(&s, 1, &board);
    }
}

#[test]
fn reordered_duplex_banks_keep_logical_bit_order() {
    use ncg22ncg2dlut_core::{
        Wire::Input,
        feed::planar::board::{system, trunk},
    };
    let ram = [Ram {
        address: 2,
        bits: 1,
    }; 2];
    let input = [0, 1, 2, 3, 4, 5, 6, 7, 10, 11].map(Input);
    let output = [8, 9, 0, 1, 2, 3, 4, 5, 6, 7].map(Input);
    let reads = [(Input(8), 4), (Input(9), 8)];
    let board = trunk::connect_pinned(
        &[],
        0,
        &input,
        &output,
        1,
        &[0, 1, 2, 3, 24, 4, 5, 6, 15, 7],
        &reads,
    )
    .unwrap();
    let s = system::paired(&board, 8, 2, &ram, 2).unwrap();
    assert_eq!(
        s.banks.iter().map(|b| b.device).collect::<Vec<_>>(),
        [1, 0, 1, 0]
    );
    check(&s, 2, &board);
    let board = system::connect_ram(&[], 0, &input, &output, 1, &reads, 2, &ram, 2).unwrap();
    let s = system::paired(&board, 8, 2, &ram, 2).unwrap();
    check(&s, 2, &board);
}

#[test]
fn duplex_bit_permutation_applies_to_every_bank() {
    use ncg22ncg2dlut_core::{
        Wire::Input,
        feed::planar::board::{system, trunk},
    };
    let ram = [Ram {
        address: 2,
        bits: 2,
    }];
    let input = [0, 1, 2, 3, 4, 5, 6, 7, 10, 11].map(Input);
    // The fixture supplies data and its complement on inputs 2 and 6.
    let output = [8, 9, 0, 1, 2, 6, 3].map(Input);
    let board = trunk::connect_pinned(
        &[],
        0,
        &input,
        &output,
        1,
        &[0, 1, 2, 3, 15, 12, 4],
        &[(Input(8), 4), (Input(9), 5)],
    )
    .unwrap();
    let s = system::paired(&board, 8, 2, &ram, 2).unwrap();
    check(&s, 2, &board);
}
