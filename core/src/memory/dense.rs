use super::{Memory, serial::transpose};
use crate::{E, N, S, W, compact::pack, route};

/// 256 B serial tile. The three pins are REQ (0), DIN (2), DOUT (3).
#[derive(Clone, Copy, Debug)]
pub struct DenseMemory(pub u8);

impl DenseMemory {
    pub const SIDE: u32 = 29;

    /// Reference tick for the first request. ID transmission starts 14 ticks earlier.
    pub fn start(word: u8, hop: u8, now: u64) -> Option<u64> {
        if word >= 32 {
            return None;
        }
        let earliest = now.checked_add(14)?;
        let phase = 3 * u64::from(word % 16);
        earliest.checked_add((phase + 48 - (earliest % 48 + 29 * (1 + u64::from(hop))) % 48) % 48)
    }

    pub fn lut(self, x: u32, y: u32) -> u64 {
        if x >= Self::SIDE || y >= Self::SIDE {
            return 0;
        }
        if x >= 4 && y >= 4 && (x, y) != (4, 4) {
            return Memory::new(24).unwrap().lut(x - 4, y - 4);
        }
        pack(|i| self.bus(x, y, i) | transpose(self.bus(y, x, transpose(i))))
    }

    fn bus(self, x: u32, y: u32, i: u8) -> u8 {
        if x > 4 {
            return 0;
        }
        if y < 5 {
            let north = if matches!(x, 0 | 2 | 3) {
                route(i, S, N)
            } else {
                0
            };
            // Every match returns the old data. Only a set write bit enables WE.
            let control = match (x, y) {
                (1, 4) => route(i, S, N | E),
                (1, 3) => route(i, S, E),
                (2, 3) => route(i, W, E),
                (2, 4) if i & S != 0 => route(i, W, E),
                (3, 4) => route(i, W, E) | route(i, N, S),
                (3, 3) | (4, 4) => route(i, W, S),
                _ => 0,
            };
            return north | control;
        }
        match x {
            0 => route(i, S, if y == 28 { N | E } else { N }),
            1 => {
                // The request travels north against the eight ID bits.
                let token = if y == 28 { W } else { S };
                let id = if y == 5 { E } else { N };
                let pass = y >= 13 || (i & id != 0) == (self.0 & (1 << (y - 5)) != 0);
                route(i, id, S) | if pass { route(i, token, N) } else { 0 }
            }
            2 => route(i, S, if y == 5 { N | W | E } else { N | E }),
            3 => route(i, N, S) | route(i, W, E) | route(i, if i & N != 0 { E } else { S }, N),
            _ => 0,
        }
    }
}
