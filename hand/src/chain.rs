//! Timing chains: loops of exactly one micro-operation period.
//!
//! A chain is a path of wire cells closed on itself; the cell at index j
//! carries the circulating pattern j ticks after cell 0. Rows run east on one
//! lane and back west on the other, so a cell carries two positions of the
//! chain; its north and south outputs are free for taps, which copy the lane
//! entering from the west (south tap) or from the east (north tap).
//!
//! Cell 0 ORs the returning chain (from the west) with an injection pin
//! arriving from the north, used once at start-up.

use crate::grid::{E, Grid, N, S, W};
use crate::pnr::P;

pub struct Chain {
    /// Cells in order: (cell, input direction, output direction).
    pub path: Vec<(P, u8, u8)>,
    /// Injection pin: cell 0 reads it from the north.
    pub inject: P,
    pub period: usize,
}

impl Chain {
    /// A tap for position j: the cell and the free direction that copies it.
    pub fn tap(&self, j: usize) -> Option<(P, u8)> {
        let (c, i, o) = self.path[j % self.period];
        // Row lanes only: east lane taps south, west lane taps north.
        match (i, o) {
            (W, E) => Some((c, S)),
            (E, W) => Some((c, N)),
            _ => None,
        }
    }
}

/// Lay a chain of `period` ticks in `rows` rows, two grid rows apart, with
/// the rows starting at x = xc and the return column at x = xc - 2.
pub fn lay(g: &mut Grid, xc: i32, yc: i32, rows: i32, period: usize) -> Chain {
    // Per row: 2L - 1 cells (east lane L - 1, turn, west lane L - 1) and a
    // three-cell connector; the last connector is the return path.
    let ret = 1 + (2 * (rows - 1) + 1) + 1; // (xc-1,y_last), column xc-2, (xc-1, y0) excluded below
    let conn = 3 * (rows - 1) as usize;
    // Cell 0 is (xc - 1, yc); it counts as one cell.
    let fixed = conn + ret as usize;
    let rest = period - fixed;
    assert!(rest % 2 == 0 || rows % 2 == 1, "period parity");
    // Sum over rows of (2L - 1) = rest.
    let total_l = (rest + rows as usize) / 2;
    assert_eq!(
        2 * total_l - rows as usize,
        rest,
        "cannot split the period into rows"
    );
    let base = total_l / rows as usize;
    let extra = total_l % rows as usize;
    let mut path: Vec<(P, u8, u8)> = Vec::new();
    // Cell 0: injection OR.
    path.push(((xc - 1, yc), W, E));
    for f in 0..rows {
        let y = yc + 2 * f;
        let l = (base + usize::from((f as usize) < extra)) as i32;
        for x in xc..xc + l - 1 {
            path.push(((x, y), W, E));
        }
        path.push(((xc + l - 1, y), W, W));
        for x in (xc..xc + l - 1).rev() {
            path.push(((x, y), E, W));
        }
        if f < rows - 1 {
            path.push(((xc - 1, y), E, S));
            path.push(((xc - 1, y + 1), N, S));
            path.push(((xc - 1, y + 2), N, E));
        } else {
            path.push(((xc - 1, y), E, W));
            path.push(((xc - 2, y), E, N));
            for yy in (yc + 1..y).rev() {
                path.push(((xc - 2, yy), S, N));
            }
            path.push(((xc - 2, yc), S, E));
        }
    }
    assert_eq!(path.len(), period, "chain length");
    for (k, &(c, i, o)) in path.iter().enumerate() {
        if k == 0 {
            g.put(c, o, W | N, 'o', |x| x.w() || x.n());
        } else {
            g.route(c, i, o);
        }
    }
    Chain {
        path,
        inject: (xc - 1, yc),
        period,
    }
}
