//! Several settled signals over one wire. A free-running sender repeats a
//! frame of a start bit and one bit per signal, two ticks each. The start
//! bit times the receiver, so the pair needs no clock and behaves like a
//! wire bundle that settles one frame late.
//!
//! These tiles are building blocks; the board does not place them yet.
use super::*;

impl Tile {
    /// Ticks between frames of a sender for `bits` signals.
    pub fn frame(bits: usize) -> u64 {
        4 * Self::ring(bits) as u64
    }
    // Half the length of the oscillator: its period covers the start bit,
    // the data bits and an idle gap.
    fn ring(bits: usize) -> usize {
        (bits + 4).div_ceil(2)
    }

    /// North: one signal per column from offset 2. West, row 1: the stream.
    ///
    /// Row 0 carries a two-tick token east and gates each signal with it.
    /// Row 1 collects the gated bits westwards, so a bit one column further
    /// arrives two ticks later. Rows 2 and 3 hold an inverting ring whose
    /// rising edge launches the token up column 0.
    pub fn sender(data: &[Wire], stream: Wire) -> Self {
        let bits = data.len();
        assert!(bits > 0);
        let ring = Self::ring(bits);
        let width = (bits + 2).max(ring + 1);
        let mut luts = vec![0; 4 * width];
        luts[0] = pack(|v| route(v, S, E));
        luts[1] = pack(|v| route(v, W, E | S));
        for (x, lut) in luts.iter_mut().enumerate().take(bits + 2).skip(2) {
            let more = if x < bits + 1 { E } else { 0 };
            *lut = pack(move |v| route(v, W, more) | if v & W != 0 { route(v, N, S) } else { 0 });
        }
        luts[width] = pack(|v| route(v, S, N) | route(v, E, W));
        for x in 1..width {
            luts[width + x] = pack(|v| if v & (E | N) != 0 { W } else { 0 });
        }
        // The ring runs west on row 2 and east on row 3, inverting once.
        // Column 0 compares it with itself two ticks earlier.
        luts[2 * width] = pack(|v| if v & E != 0 && v & S == 0 { N } else { 0 });
        luts[3 * width] = pack(|v| route(v, E, N));
        for x in 1..=ring {
            luts[2 * width + x] = pack(move |v| {
                let from = if x == ring { S } else { E };
                route(v, from, if x == 1 { S | W } else { W })
            });
            luts[3 * width + x] = pack(move |v| {
                let high = v & if x == 1 { N } else { W } != 0;
                match x {
                    1 => {
                        if high {
                            E | W
                        } else {
                            0
                        }
                    }
                    _ if x == ring => {
                        if high {
                            0
                        } else {
                            N
                        }
                    }
                    _ => {
                        if high {
                            E
                        } else {
                            0
                        }
                    }
                }
            });
        }
        let port = |side, offset| Port { side, offset };
        Self {
            width,
            luts,
            inputs: data
                .iter()
                .enumerate()
                .map(|(j, &w)| (port(Side::North, j + 2), w))
                .collect(),
            outputs: vec![(port(Side::West, 1), stream)],
            // A change waits for the next frame and then for its slot.
            ticks: Self::frame(bits) + 3 * width as u64 + 8,
        }
    }

    /// West, row 0: the stream. South: signal j at column bits - 1 - j,
    /// only where `q[j]` is wanted.
    ///
    /// The start bit runs east through row 0, turns at the last column and
    /// returns as a token. It meets each following bit in one cell, which
    /// stores the bit and stops it from travelling on.
    pub fn receiver(stream: Wire, q: &[Option<Wire>]) -> Self {
        let bits = q.len();
        assert!(bits > 0);
        let width = bits + 1;
        let mut luts = vec![0; 2 * width];
        luts[..bits].fill(pack(|v| {
            let token = v & E != 0;
            (if token { 0 } else { route(v, W, E) })
                | route(v, E, W)
                | route(v, if token { W } else { S }, S)
        }));
        luts[bits] = pack(|v| route(v, W, W));
        let port = |side, offset| Port { side, offset };
        let mut outputs = Vec::new();
        for (j, w) in q.iter().enumerate() {
            if let Some(w) = *w {
                let x = bits - 1 - j;
                luts[width + x] = pack(|v| route(v, N, N | S));
                outputs.push((port(Side::South, x), w));
            }
        }
        Self {
            width,
            luts,
            inputs: vec![(port(Side::West, 0), stream)],
            outputs,
            ticks: 4 * width as u64 + 8,
        }
    }
}
