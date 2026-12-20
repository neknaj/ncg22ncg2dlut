//! Two independent word-wide circulating banks. All coordinates are zero-based.
use crate::{E, N, S, W, compact::pack, route};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Bank {
    Rows,
    Columns,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Memory {
    lanes: u32,
}

impl Memory {
    /// A bank holds 2*lanes words of lanes bits. The timing counter wraps
    /// every 2*lanes ticks. The maximum also bounds binary file size.
    pub fn new(lanes: u32) -> Option<Self> {
        (1..=1_000_000_000)
            .contains(&lanes)
            .then_some(Self { lanes })
    }
    pub fn side(self) -> u32 {
        self.lanes + 1
    }
    pub fn period(self) -> u32 {
        2 * self.lanes
    }
    pub fn capacity_bits(self) -> u64 {
        u64::from(self.period()).pow(2)
    }
    /// Assert the bank's write enable at phase address. Supply data to lane i
    /// at data_phase; sample the pre-write bit one tick after supplying data.
    pub fn data_phase(self, address: u32, lane: u32) -> Option<u32> {
        if address >= self.period() || lane >= self.lanes {
            return None;
        }
        Some((address + 1 + lane) % self.period())
    }
    /// Zero-based coordinate and direction mask of the duplex data port.
    pub fn port(self, bank: Bank, lane: u32) -> Option<(u32, u32, u8)> {
        if lane >= self.lanes {
            return None;
        }
        Some(match bank {
            Bank::Rows => (0, lane + 1, W),
            Bank::Columns => (lane + 1, 0, N),
        })
    }
    pub fn lut(self, x: u32, y: u32) -> u64 {
        if x > self.lanes || y > self.lanes {
            return 0;
        }
        pack(|i| match (x, y) {
            // WE for rows arrives from north; WE for columns arrives from west.
            (0, 0) => route(i, N, S) | route(i, W, E),
            (0, _) => route(i, N, S) | route(i, E, W) | route(i, if i & N != 0 { W } else { E }, E),
            (_, 0) => route(i, W, E) | route(i, S, N) | route(i, if i & W != 0 { N } else { S }, S),
            _ => {
                let h = if x == self.lanes {
                    route(i, W, W)
                } else {
                    route(i, W, E) | route(i, E, W)
                };
                let v = if y == self.lanes {
                    route(i, N, N)
                } else {
                    route(i, N, S) | route(i, S, N)
                };
                h | v
            }
        })
    }
}
mod aligned;
pub use aligned::AlignedMemory;
mod serial;
pub use serial::SerialMemory;
mod dense;
pub use dense::DenseMemory;
mod register_bus;
pub use register_bus::{Access, RegisterAdder, RegisterBus};
mod local;
pub use local::LocalWords;
mod array;
pub use array::{RamCycle, SerialArray, Transfer};
mod ring;
pub(crate) use ring::lane;
pub use ring::{BankedMemory, RingMemory};
pub use ring::{FixedArray, PairedMemory};
