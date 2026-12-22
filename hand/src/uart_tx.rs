//! Memory-mapped UART peripheral. All data and start bits enter from the north.
//! Each request holds the data for 66 ticks and asserts start for two ticks.
//! The outbound pulse and the returning one each travel 8 cells per bit.
//! Eight staggered round trips extend each pulse from 2 ticks to 16.
use crate::grid::{E, Grid, N, S, Sim, W};

/// The strip's cells, 73 x 1 at the origin.
pub fn grid() -> Grid {
    let mut g = Grid::new();
    g.route((64, 0), N, W);
    g.put((64, 0), E, N | W, 's', |i| i.n() || i.w());
    for x in 0..64 {
        if x > 0 {
            g.route((x, 0), E, W);
        }
        if x % 8 == 0 {
            g.put((x, 0), E, N | E | W, 'd', |i| i.w() || (i.e() && !i.n()));
        } else {
            g.route((x, 0), W, E);
        }
    }
    for x in 65..72 {
        g.route((x, 0), W, E);
    }
    for x in 66..=72 {
        g.put((x, 0), W, W | E, 'p', |i| i.e() || i.w());
    }
    g.put((65, 0), S, W | E, 't', |i| !(i.e() || i.w()));
    g
}

pub fn transmitter() -> Sim {
    let g = grid();
    let mut sim = Sim::new(&g, 0, 0, 73, 1);
    sim.step(); // idle high
    sim
}

pub fn frame(sim: &mut Sim, byte: u8) -> [bool; 160] {
    assert!(sim.out((65, 0), S));
    for i in 0..8 {
        sim.set_input((56 - 8 * i, 0), N, byte >> i & 1 != 0);
    }
    sim.set_input((64, 0), N, true);
    sim.step();
    sim.step();
    sim.set_input((64, 0), N, false);
    std::array::from_fn(|_| {
        let bit = sim.out((65, 0), S);
        sim.step();
        bit
    })
}

pub fn decode(frame: &[bool; 160]) -> u8 {
    let mut byte = 0;
    for (k, chunk) in frame.as_chunks::<16>().0.iter().enumerate() {
        assert!(chunk.iter().all(|&level| level == chunk[8]));
        match k {
            0 => assert!(!chunk[8]),
            9 => assert!(chunk[8]),
            _ => byte |= (chunk[8] as u8) << (k - 1),
        }
    }
    byte
}

#[test]
fn all_bytes() {
    let mut tx = transmitter();
    for b in 0..=255 {
        assert_eq!(decode(&frame(&mut tx, b)), b);
    }
}
