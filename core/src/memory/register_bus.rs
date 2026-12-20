//! Two interleaved words per storage loop, with independent read and
//! write selects. Data travels east and the selected word returns west.
use crate::{E, N, S, W, compact::pack, route};
#[derive(Clone, Copy, Debug)]
pub struct RegisterBus {
    pairs: u32,
}
#[derive(Clone, Copy, Debug)]
pub struct Access {
    /// North select pin x. Pulse for one tick at select_tick.
    pub x: u32,
    pub select_tick: u64,
    /// West pin y=2*i carries bit i at first_bit+2*i.
    pub first_bit: u64,
}
impl RegisterBus {
    pub const HEIGHT: u32 = 128;
    pub fn new(pairs: u32) -> Option<Self> {
        (pairs > 0 && pairs <= u32::MAX / 3).then_some(Self { pairs })
    }
    pub fn width(self) -> u32 {
        3 * self.pairs
    }
    /// A latch uses both phases of a pair. Hold write select and each
    /// data bit for two ticks. A read samples either phase in one tick.
    /// Allow the feedback path to settle before reading the new value.
    pub fn latch_access(self, register: u32, ready: u64, write: bool) -> Option<Access> {
        if register >= self.pairs {
            return None;
        }
        let column = 3 * register;
        let dx = u64::from(column);
        let (select_tick, first_bit) = if write {
            (ready.checked_add(dx)?, ready)
        } else {
            (ready, ready.checked_add(dx + 3)?)
        };
        select_tick.checked_add(u64::from(write))?;
        first_bit.checked_add(126 + u64::from(write))?;
        Some(Access {
            x: column + if write { 0 } else { 2 },
            select_tick,
            first_bit,
        })
    }

    pub fn access(self, word: u32, ready: u64, write: bool) -> Option<Access> {
        if word / 2 >= self.pairs {
            return None;
        }
        let base = 3 * (word / 2);
        let dt = u64::from(base);
        let t = ready.checked_add(if write { dt } else { 0 })?;
        let select_tick = t.checked_add((t ^ u64::from(word)) & 1)?;
        let first_bit = if write {
            select_tick - dt
        } else {
            select_tick.checked_add(dt + 3)?
        };
        first_bit.checked_add(126)?;
        Some(Access {
            x: base + if write { 0 } else { 2 },
            select_tick,
            first_bit,
        })
    }
    pub fn lut(self, x: u32, y: u32) -> u64 {
        if x >= self.width() || y >= Self::HEIGHT {
            return 0;
        }
        pack(|i| match (x % 3, y % 2) {
            (0, 0) => route(i, N, S) | route(i, W, E) | route(i, E, W),
            (1, 0) => route(i, W, E | S) | route(i, E, W),
            (2, 0) => route(i, W, E) | route(i, N, S) | route(i, if i & N != 0 { S } else { E }, W),
            (0, 1) => route(i, N, E | S),
            (1, 1) => route(i, if i & W != 0 { N } else { E }, E),
            _ => route(i, W, W | N) | route(i, N, S),
        })
    }
}

/// Mirrored register banks. Even rows add two bits and the carry, odd
/// rows relay the carry. The sum enters both write buses on the next tick.
#[derive(Clone, Copy, Debug)]
pub struct RegisterAdder(RegisterBus);
impl RegisterAdder {
    pub fn new(registers: u32) -> Option<Self> {
        let bank = RegisterBus::new(registers)?;
        bank.width().checked_mul(2)?.checked_add(1)?;
        Some(Self(bank))
    }
    pub fn center(self) -> u32 {
        self.0.width()
    }
    pub fn width(self) -> u32 {
        2 * self.center() + 1
    }
    /// For bit zero evaluated at tick t, send read enables early and
    /// write enables late. Other bits follow in the same relative phase.
    pub fn select(self, t: u64, reg: u32, left: bool, write: bool) -> Option<(u32, u64)> {
        let a = self.0.latch_access(reg, 0, write)?;
        let x = if left {
            self.center() - 1 - a.x
        } else {
            self.center() + 1 + a.x
        };
        let tick = if write {
            t.checked_add(1 + a.select_tick)?
        } else {
            t.checked_sub(a.first_bit)?
        };
        tick.checked_add(1)?;
        Some((x, tick))
    }
    pub fn lut(self, x: u32, y: u32) -> u64 {
        if x >= self.width() || y >= RegisterBus::HEIGHT {
            return 0;
        }
        let mid = self.center();
        if x == mid {
            return pack(|i| {
                if y % 2 == 1 {
                    return route(i, N, S);
                }
                let ones = (i & (N | E | W)).count_ones();
                (if ones % 2 == 1 { E | W } else { 0 }) | (if ones >= 2 { S } else { 0 })
            });
        }
        if x > mid {
            return self.0.lut(x - mid - 1, y);
        }
        let flip = |a: u8| (a & (N | S)) | ((a & W) >> 2) | ((a & E) << 2);
        let lut = self.0.lut(mid - 1 - x, y);
        pack(|i| flip((lut >> (4 * flip(i))) as u8 & 15))
    }
}
