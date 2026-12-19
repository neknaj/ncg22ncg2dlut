//! Word-synchronous adapter for the two independent circulating banks.
use super::{Bank, Memory};
use crate::{E, N, S, W, compact::pack, route};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AlignedMemory(Memory);

impl Memory {
    pub fn aligned(self) -> AlignedMemory {
        AlignedMemory(self)
    }
}
impl AlignedMemory {
    pub fn side(self) -> u32 {
        4 * self.0.lanes + 1
    }
    pub fn latency(self) -> u64 {
        5 * u64::from(self.0.lanes) + 1
    }
    pub fn period(self) -> u32 {
        self.0.period()
    }
    /// First issue tick >= ready with the requested address phase.
    pub fn next_issue(self, ready: u64, address: u32) -> Option<u64> {
        let p = u64::from(self.period());
        if address >= self.period() {
            return None;
        }
        ready.checked_add((u64::from(address) + p - ready % p) % p)
    }
    pub fn enable_port(self, bank: Bank) -> (u32, u32, u8) {
        match bank {
            Bank::Rows => (2 * self.0.lanes, 0, N),
            Bank::Columns => (0, 2 * self.0.lanes, W),
        }
    }
    pub fn write_port(self, bank: Bank, lane: u32) -> Option<(u32, u32, u8)> {
        if lane >= self.0.lanes {
            return None;
        }
        let pos = 2 * self.0.lanes + 2 + 2 * lane;
        Some(match bank {
            Bank::Rows => (0, pos, W),
            Bank::Columns => (pos, 0, N),
        })
    }
    pub fn read_port(self, bank: Bank, lane: u32) -> Option<(u32, u32, u8)> {
        if lane >= self.0.lanes {
            return None;
        }
        let pos = self.0.lanes + 2 + 2 * lane;
        Some(match bank {
            Bank::Rows => (0, pos, W),
            Bank::Columns => (pos, 0, N),
        })
    }
    pub fn lut(self, x: u32, y: u32) -> u64 {
        let l = self.0.lanes;
        if x >= self.side() || y >= self.side() {
            return 0;
        }
        if x >= 2 * l && y >= 2 * l {
            return self.0.lut(x - 2 * l, y - 2 * l);
        }
        pack(|i| row(l, x, y, i) | transpose(row(l, y, x, transpose(i))))
    }
}

fn transpose(i: u8) -> u8 {
    route(i, N, W) | route(i, W, N) | route(i, S, E) | route(i, E, S)
}

// Opposite track orders avoid sharing eastbound segments between two
// write lanes, or westbound segments between two read lanes.
fn row(l: u32, x: u32, y: u32, i: u8) -> u8 {
    if x >= 2 * l {
        return 0;
    }
    let mut out = 0;
    if y == 2 * l {
        out |= route(i, W, E)
    }
    if x >= l {
        let j = x - l;
        let turn = 2 * l + 1 + j;
        let bottom = 2 * l + 2 + 2 * j;
        if y == bottom {
            out |= route(i, W, N)
        } else if y > turn && y < bottom {
            out |= route(i, S, N)
        }
        if y == turn {
            out |= route(i, S, E)
        } else if (y > 2 * l && y < turn) || (y > bottom && y.is_multiple_of(2)) {
            out |= route(i, W, E)
        }
        if y > 2 * l && y <= 3 * l {
            out |= route(i, E, W)
        }
    } else {
        if y > 2 * l && y.is_multiple_of(2) {
            out |= route(i, W, E)
        }
        let j = l - 1 - x;
        let turn = 2 * l + 1 + j;
        let top = l + 2 + 2 * j;
        if y == turn && top < turn {
            out |= route(i, E, N)
        } else if y > top && y < turn {
            out |= route(i, S, N)
        }
        if y == top && top < turn {
            out |= route(i, S, W)
        } else if (y >= turn && y <= 3 * l) || (y >= l + 2 && y < top && (y - l).is_multiple_of(2))
        {
            out |= route(i, E, W)
        }
    }
    out
}
