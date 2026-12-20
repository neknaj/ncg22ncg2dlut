//! Straight bidirectional and clockwise bus layouts. Ring sides use the
//! same pattern rotated around the center. Local x increases in the direction of travel.
use crate::{E, N, S, W, compact::pack, route};

#[derive(Clone, Copy, Debug)]
pub struct RingBus {
    bits: u32,
    side: u32,
}
impl RingBus {
    pub fn new(bits: u32, side: u32) -> Option<Self> {
        (bits != 0 && bits <= side / 4).then_some(Self { bits, side })
    }
    /// Local position of DIN/DOUT on each edge, measured clockwise.
    pub fn pin(self, bit: u32) -> Option<u32> {
        if bit >= self.bits {
            return None;
        }
        Some(3 * self.bits - 1 - 2 * bit)
    }
    /// Pulse WE on the next edge at offset bits, this many ticks before DIN.
    pub fn lead(self) -> u32 {
        self.side - 2 * self.bits
    }
    /// Delay from DIN to the next edge's DOUT with all intervening taps open.
    pub fn latency(self) -> u32 {
        self.side
    }
    fn local(self, x: u32, y: u32, i: u8) -> u8 {
        let b = self.bits;
        let mut out = 0;
        let lane = if (b + 1..=3 * b - 1).contains(&x) && (x - b - 1).is_multiple_of(2) {
            Some((3 * b - 1 - x) / 2)
        } else {
            None
        };
        if y < b && x >= y && x < self.side - 1 - y {
            out |= if lane == Some(y) {
                route(i, W, N) | route(i, if i & S != 0 { N } else { W }, E)
            } else {
                route(i, if x == y { S } else { W }, E)
            };
        }
        if y == b && x > b {
            if x > b + 1 {
                out |= route(i, E, W);
            }
            if lane.is_some() {
                out |= route(i, E, N);
            }
        }
        if let Some(k) = lane {
            if y < k {
                out |= route(i, N, S) | route(i, S, N);
            }
            if y > k && y < b {
                out |= route(i, S, N);
            }
        }
        out
    }
    pub fn lut(self, x: u32, y: u32) -> u64 {
        if x >= self.side || y >= self.side {
            return 0;
        }
        let last = self.side - 1;
        if x > self.bits && y > self.bits && last - x > self.bits && last - y > self.bits {
            return 0;
        }
        pack(|i| {
            let (mut u, mut v) = (x, y);
            let mut out = 0;
            for r in 0..4 {
                let input = ((i >> r) | (i << (4 - r))) & 15;
                let z = self.local(u, v, input);
                out |= ((z << r) | (z >> (4 - r))) & 15;
                (u, v) = (v, last - u);
            }
            out
        })
    }
}
/// West-facing bidirectional port. Data travels east and returns west
/// through the same cells. Each north pin selects an earlier return tap.
#[derive(Clone, Copy, Debug)]
pub struct FoldedBus {
    length: u32,
    bits: u32,
}
impl FoldedBus {
    pub fn new(length: u32, bits: u32) -> Option<Self> {
        (length > 0 && bits > 0 && length <= u32::MAX / 2).then_some(Self { length, bits })
    }
    pub fn latency(self, x: u32) -> Option<u32> {
        if x >= self.length {
            return None;
        }
        Some(2 * x + 1)
    }
    pub fn lut(self, x: u32, y: u32) -> u64 {
        if x >= self.length || y >= self.bits {
            return 0;
        }
        let end = x + 1 == self.length;
        pack(|i| {
            let forward = if end { 0 } else { route(i, W, E) };
            forward | route(i, N, S) | route(i, if end || i & N != 0 { W } else { E }, W)
        })
    }
}
