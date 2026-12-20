//! Parallel short delay lines. One west-facing port per data bit.
//! A single write-enable wave travels south along column zero.
use crate::{E, N, S, W, compact::pack, route};
#[derive(Clone, Copy, Debug)]
pub struct LocalWords {
    depth: u32,
}
impl LocalWords {
    pub fn new(words: u32) -> Option<Self> {
        (words >= 2 && words.is_multiple_of(2)).then_some(Self { depth: words / 2 })
    }
    pub fn period(self) -> u32 {
        2 * self.depth
    }
    pub fn width(self) -> u32 {
        self.depth + 1
    }
    pub const HEIGHT: u32 = 64;
    /// Port-relative issue time. Supply bit i at issue+i and read the
    /// previous value from the same port at issue+i+1.
    pub fn issue(self, ready: u64, word: u32) -> Option<u64> {
        let p = u64::from(self.period());
        if word >= self.period() {
            return None;
        }
        ready.checked_add((p + u64::from(word) - ready % p) % p)
    }
    pub fn lut(self, x: u32, y: u32) -> u64 {
        if x > self.depth || y >= Self::HEIGHT {
            return 0;
        }
        pack(|i| match x {
            0 => route(i, N, S) | route(i, E, W) | route(i, if i & N != 0 { W } else { E }, E),
            k if k == self.depth => route(i, W, W),
            _ => route(i, W, E) | route(i, E, W),
        })
    }
}
