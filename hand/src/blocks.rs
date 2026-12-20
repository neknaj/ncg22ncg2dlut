//! Placed building blocks. Each function documents its ports and timing.
//! Coordinates are absolute; `x` grows east, `y` grows south.

use crate::grid::{E, Grid, N, S, W};

/// Columns of the datapath spine relative to a band's head column `hx`.
pub const YC: i32 = -3;
pub const XC: i32 = -2;
pub const RC: i32 = -1;
/// Loop cells per register row (head included); the loop holds 128 ticks.
pub const LOOP_LEN: i32 = 65;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Writer {
    /// The head takes the result bus when the write line is high.
    Result,
    /// The head takes the stream arriving from the south when the write line,
    /// arriving from the west on the control row, is high. Used by the UART.
    None,
}

/// One register: a 128-tick loop on row `y` starting at the head (hx, y), and
/// the control row y + 1.
///
/// Spine (vertical, flowing south unless noted), per band:
/// * Y chain in column hx-3: out = in | (tap & selY), selY enters (hx-4, y) from W.
/// * X chain in column hx-2: out = in | (tap & selX), selX enters (hx-4, y+1) from W.
/// * result bus in column hx-1 (south), fed into the head.
/// * an upward lane in column hx-3 (the result going back north) passes untouched.
///
/// The write line enters (hx+LOOP_LEN-1, y+1) from E and runs west on the
/// control row to the head. Head: out = write ? result : loop.
///
/// Timing: if the loop value entering the head from E at tick t is v(t), the
/// X chain leaving (hx-2, y) southward at t+3 includes v(t), the Y chain
/// leaving (hx-3, y) at t+4 includes v(t). The head output at t+1 is the
/// result value present at (hx-1, y)'s north input at t-1.
pub fn band(g: &mut Grid, hx: i32, y: i32, x_tap: bool, y_tap: bool, writer: Writer) {
    // Loop row.
    match writer {
        Writer::Result => {
            g.put((hx, y), E, E | W | S, 'H', |i| {
                if i.s() { i.w() } else { i.e() }
            });
        }
        Writer::None => {
            g.route((hx, y), E, E);
        }
    }
    g.route((hx, y), E, W); // tap
    for k in 1..LOOP_LEN - 1 {
        g.route((hx + k, y), W, E);
        g.route((hx + k, y), E, W);
    }
    g.route((hx + LOOP_LEN - 1, y), W, W);
    // Result column: pass south, feed head, pass tap west.
    let rc = (hx + RC, y);
    g.route(rc, N, S);
    g.route(rc, N, E);
    g.route(rc, E, W);
    // X tap.
    let xc = (hx + XC, y);
    if x_tap {
        g.put(xc, S, N | E | S, 'X', |i| i.n() || (i.e() && i.s()));
    } else {
        g.route(xc, N, S);
    }
    g.route(xc, E, W);
    // Y tap; the north-going lane passes.
    let yc = (hx + YC, y);
    if y_tap {
        g.put(yc, S, N | E | W, 'Y', |i| i.n() || (i.e() && i.w()));
    } else {
        g.route(yc, N, S);
    }
    g.route(yc, S, N);
    // Control row.
    let cy = y + 1;
    g.route((hx + YC, cy), N, S);
    g.route((hx + YC, cy), S, N);
    g.route((hx + YC, cy), W, E); // selX passes
    g.route((hx + XC, cy), N, S);
    g.route((hx + XC, cy), W, N); // selX into the X tap
    g.route((hx + RC, cy), N, S);
    if writer == Writer::Result {
        g.route((hx, cy), E, N);
        for k in 1..LOOP_LEN {
            g.route((hx + k, cy), E, W);
        }
    }
}

/// Vertical chain cells joining two bands (none needed: bands are adjacent).
/// Lay `n` bands from (hx, y0) downward with two rows per band.
pub fn bank(g: &mut Grid, hx: i32, y0: i32, kinds: &[(bool, bool, Writer)]) {
    for (b, &(xt, yt, w)) in kinds.iter().enumerate() {
        band(g, hx, y0 + 2 * b as i32, xt, yt, w);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::grid::Sim;

    /// Write a word through the result bus into band 1, then read it from the
    /// X chain at the bottom.
    #[test]
    fn band_write_and_read() {
        let mut g = Grid::new();
        let hx = 10;
        bank(
            &mut g,
            hx,
            0,
            &[(true, true, Writer::Result), (true, true, Writer::Result)],
        );
        // Inputs: selX for band 1 at (hx-3, 3) from W; write line band 1 at
        // (hx+65, 3) from E; result bus at (hx-1, 0) from N.
        let mut sim = Sim::new(&g, 0, 0, 90, 4);
        let word: u64 = 0xdead_beef_0123_4567;
        // Write during [t0, t0+128): result bit k at (hx-1,0) north input at t0-1+2k.
        // Result travels 2 rows down to band 1: at (hx-1,2) north input 2 ticks later.
        let t0 = 300u64;
        let mut seen = Vec::new();
        for t in 0..1400u64 {
            // The head at band 1 outputs result(t-1) at its north input... drive
            // the bus at the top so the band-1 head writes bits at t0..t0+128.
            let k = t as i64 - (t0 as i64 - 4);
            let bit = (0..128).contains(&k) && (word >> (k / 2)) & 1 == 1;
            sim.set_input((hx - 1, 0), N, bit);
            // Write line reaches the head after 65 cells on the control row + 1.
            let kw = t as i64 - (t0 as i64 - 1 - 65);
            sim.set_input((hx + LOOP_LEN - 1, 3), E, (0..128).contains(&kw));
            sim.set_input((hx + YC, 3), W, true);
            sim.step();
            seen.push(sim.out((hx + XC, 3), S));
        }
        // Find the word in the X chain output after the write.
        let tail = &seen[900..1400];
        let found = (0..300).find(|&s| {
            (0..64).all(|k| {
                tail[s + 2 * k] == ((word >> k) & 1 == 1) && tail[s + 2 * k + 1] == tail[s + 2 * k]
            })
        });
        assert!(found.is_some(), "word not found");
        // Periodic with 128.
        let s = found.unwrap();
        for k in 0..128 {
            assert_eq!(tail[s + k], tail[s + k + 128]);
        }
    }
}
