use super::Memory;
use crate::{E, N, S, W, compact::pack, route};

/// 32 x 32 tile. See Memory.md for the synchronous serial bus.
#[derive(Clone, Copy, Debug)]
pub struct SerialMemory(pub u8);

pub(super) fn transpose(v: u8) -> u8 {
    route(v, N, W) | route(v, W, N) | route(v, E, S) | route(v, S, E)
}

impl SerialMemory {
    /// First write reference tick for a word, with at least 16 ticks for ID.
    /// hop counts preceding tiles from the bus input.
    pub fn start(word: u8, hop: u8, now: u64) -> Option<u64> {
        if word >= 32 {
            return None;
        }
        let earliest = now.checked_add(16)?;
        let phase = 3 * u64::from(word % 16);
        earliest.checked_add((phase + 48 - (earliest % 48 + 32 * (1 + u64::from(hop))) % 48) % 48)
    }

    pub fn lut(self, x: u32, y: u32) -> u64 {
        if x >= 32 || y >= 32 {
            return 0;
        }
        if x >= 7 && y >= 7 && (x, y) != (7, 7) {
            return Memory::new(24).unwrap().lut(x - 7, y - 7);
        }
        pack(|i| self.bus(x, y, i) | transpose(self.bus(y, x, transpose(i))))
    }

    // Row bank. The column bank transposes these paths, including the crossings.
    fn bus(self, x: u32, y: u32, i: u8) -> u8 {
        if x > 7 {
            return 0;
        }
        if y < 8 {
            let north = match x {
                1 | 7 => 0,
                2 if y <= 5 => 0,
                _ => route(i, S, N),
            };
            let command = match (x, y) {
                (1, 7) | (2, 5) => route(i, S, E),
                (2..=6, 7) | (3..=5, 5) => route(i, W, E),
                (7, 7) | (6, 5) => route(i, W, S),
                (6, 6) => route(i, N, S),
                _ => 0,
            };
            // WE crosses the downward read strobe at (6,7).
            return north | command | if (x, y) == (6, 7) { route(i, N, S) } else { 0 };
        }
        match x {
            0 => route(i, S, if y == 31 { N | E } else { N }),
            3 => {
                route(i, S, if y == 31 { N | W } else { N })
                    | if y == 8 { route(i, E, W) } else { 0 }
            }
            4 => route(i, S, if y == 8 { N | W } else { N }),
            5 => route(i, S, N | E),
            6 => route(i, N, S) | route(i, W, E) | route(i, if i & N != 0 { E } else { S }, N),
            1 | 2 => {
                let token = if y < 31 {
                    S
                } else if x == 1 {
                    W
                } else {
                    E
                };
                let id = if y == 8 { E } else { N };
                let pass = y >= 16 || (i & id != 0) == (self.0 & (1 << (y - 8)) != 0);
                route(i, id, if y == 8 && x == 2 { W | S } else { S })
                    | if pass { route(i, token, N) } else { 0 }
            }
            _ => 0,
        }
    }
}
