#![no_std]
#![forbid(unsafe_code)]

extern crate alloc;
use alloc::vec::Vec;
pub mod binary;
pub mod compact;
pub mod feed;
pub mod memory;
pub mod reduce;
pub mod ring_bus;
pub mod shift;
pub mod split;
pub mod slices;
mod tracks;

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum Wire {
    Input(usize),
    Gate(usize),
    Constant(bool),
}
#[derive(Debug, Clone, Copy)]
pub struct NorGate {
    pub left: Wire,
    pub right: Wire,
}
#[derive(Debug)]
pub struct Netlist {
    pub inputs: usize,
    pub gates: Vec<NorGate>,
    pub outputs: Vec<Wire>,
}

#[derive(Debug, PartialEq, Eq)]
pub enum Error {
    Dimensions,
    InvalidWire(Wire),
}

/// Validated clocked NOR layout. Coordinates start at zero.
#[derive(Debug)]
pub struct Layout<'a> {
    net: &'a Netlist,
    width: u32,
    height: u32,
    tracks: tracks::Tracks,
}

/// One observation interval. The input is held throughout the interval.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timing {
    pub ncg2_ticks: u64,
    pub lut_ticks: u64,
    pub pulse_start: u64,
}

impl Timing {
    pub fn clock(self, phase: u64) -> bool {
        phase >= self.pulse_start && phase - self.pulse_start < 2
    }
}

const N: u8 = 1;
const E: u8 = 2;
const S: u8 = 4;
const W: u8 = 8;
const fn route(input: u8, from: u8, to: u8) -> u8 {
    if input & from != 0 { to } else { 0 }
}
#[derive(Clone, Copy)]
enum Row {
    Send(usize),
    Collect(Wire, Wire, bool),
}

impl Netlist {
    pub fn layout(&self) -> Result<Layout<'_>, Error> {
        let n = self.inputs as u128;
        let g = self.gates.len() as u128;
        let w = n + g + 2;
        let h = (n + 2 * g + self.outputs.len() as u128).max(1);
        if w > u32::MAX as u128 || h > u32::MAX as u128 || w * h * 8 + 64 > u64::MAX as u128 {
            return Err(Error::Dimensions);
        }
        for &wire in self
            .outputs
            .iter()
            .chain(self.gates.iter().flat_map(|g| [&g.left, &g.right]))
        {
            match wire {
                Wire::Input(i) if i >= self.inputs => return Err(Error::InvalidWire(wire)),
                Wire::Gate(i) if i >= self.gates.len() => return Err(Error::InvalidWire(wire)),
                _ => {}
            }
        }
        let tracks = tracks::assign(self);
        Ok(Layout {
            net: self,
            width: tracks.width,
            tracks,
            height: h as u32,
        })
    }
}

impl Layout<'_> {
    pub fn width(&self) -> u32 {
        self.width
    }
    pub fn height(&self) -> u32 {
        self.height
    }
    /// Shared vertical track carrying this source during its live interval.
    pub fn signal_column(&self, signal: Wire) -> Option<u32> {
        let i = match signal {
            Wire::Input(i) if i < self.net.inputs => i,
            Wire::Gate(i) if i < self.net.gates.len() => self.net.inputs + i,
            _ => return None,
        };
        let x = self.tracks.column(i);
        (x != 0).then_some(x as u32)
    }
    /// The clock wave follows the input wave down the rows.
    pub fn timing(&self) -> Timing {
        let pulse_start = self.tracks.start;
        Timing {
            ncg2_ticks: 1,
            lut_ticks: pulse_start + u64::from(self.height) + 2 * u64::from(self.width) + 2,
            pulse_start,
        }
    }
    /// At reset no cell has emitted anything. Decode direct wires at the host.
    pub fn initial_output(&self, port: usize, input: &[bool]) -> Option<bool> {
        if input.len() != self.net.inputs {
            return None;
        }
        Some(match *self.net.outputs.get(port)? {
            Wire::Input(i) => input[i],
            Wire::Constant(value) => value,
            Wire::Gate(_) => false,
        })
    }
    fn row(&self, y: usize) -> Row {
        let n = self.net.inputs;
        if y < n {
            return Row::Send(y);
        }
        let k = y - n;
        if let Some(g) = self.net.gates.get(k / 2) {
            if k.is_multiple_of(2) {
                Row::Send(n + k / 2)
            } else {
                Row::Collect(g.left, g.right, true)
            }
        } else {
            let w = self
                .net
                .outputs
                .get(k - 2 * self.net.gates.len())
                .copied()
                .unwrap_or(Wire::Constant(false));
            Row::Collect(w, Wire::Constant(false), false)
        }
    }
    /// Unused coordinates return the empty cell.
    pub fn lut(&self, x: u32, y: u32) -> u64 {
        if x >= self.width || y >= self.height {
            return 0;
        }
        let x = x as usize;
        let row = self.row(y as usize);
        let n = self.net.inputs;
        let column = match row {
            Row::Send(j) => self.tracks.column(j),
            _ => 0,
        };
        let tap = match row {
            Row::Collect(a, b, _) => {
                self.tracks.tap(a, n, x, y as usize) | self.tracks.tap(b, n, x, y as usize)
            }
            _ => 0,
        };
        let mut value = 0;
        for i in 0..16u8 {
            let out = match (x, row) {
                (0, _) => {
                    route(i, N, S)
                        | match row {
                            Row::Send(j) if j < n => route(i, W, E),
                            Row::Collect(_, _, false) => route(i, E, W),
                            Row::Collect(_, _, true) => route(i, N, E),
                            _ => 0,
                        }
                }
                (1, Row::Send(j)) if j < n => route(i, W, E),
                // The upper cell echoes the stored bit back after two ticks.
                (1, Row::Send(_)) => route(i, S, S | E),
                (1, Row::Collect(a, b, gate)) => {
                    let high = i & E != 0 || a == Wire::Constant(true) || b == Wire::Constant(true);
                    match (gate, i & W != 0) {
                        (false, _) => u8::from(high) * W,
                        (true, true) => u8::from(!high) * N,
                        (true, false) => route(i, N, N),
                    }
                }
                (_, Row::Send(_)) if x == column => route(i, W, N | S),
                (_, r) => {
                    let vertical = route(i, N, S) | route(i, S, N);
                    let horizontal = match r {
                        Row::Send(_) if x < column => route(i, W, E),
                        Row::Send(_) => 0,
                        Row::Collect(_, _, _) => route(i, E | tap, W),
                    };
                    vertical | horizontal
                }
            };
            value |= (out as u64) << (4 * i);
        }
        value
    }
}
