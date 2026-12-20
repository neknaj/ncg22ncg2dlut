//! Recognize a left shift by symbolic propagation for each amount.
use crate::{E, N, Netlist, S, W, Wire, compact::pack, route};
use alloc::vec::Vec;

#[derive(Clone, Copy, PartialEq, Eq)]
enum Value {
    Bit(usize, bool),
    Const(bool),
    Unknown,
}
impl Value {
    fn not(self) -> Self {
        match self {
            Self::Bit(i, p) => Self::Bit(i, !p),
            Self::Const(v) => Self::Const(!v),
            Self::Unknown => Self::Unknown,
        }
    }
    fn nor(self, b: Self) -> Self {
        match (self, b) {
            (Self::Const(true), _) | (_, Self::Const(true)) => Self::Const(false),
            (Self::Const(false), v) | (v, Self::Const(false)) => v.not(),
            (Self::Bit(i, p), Self::Bit(j, q)) if i == j => {
                if p == q {
                    self.not()
                } else {
                    Self::Const(false)
                }
            }
            _ => Self::Unknown,
        }
    }
}
pub struct Shift {
    bits: u32,
    variable: bool,
}
impl Shift {
    pub fn recognize(net: &Netlist) -> Option<Self> {
        let n = net.outputs.len();
        if !(2..=64).contains(&n) {
            return None;
        }
        let variable = net.inputs != n;
        if variable && (!n.is_power_of_two() || net.inputs != n + n.ilog2() as usize) {
            return None;
        }
        net.layout().ok()?;
        let mut values = Vec::new();
        for amount in if variable { 0..n } else { 1..2 } {
            values.clear();
            let read = |w, values: &[Value]| match w {
                Wire::Input(i) if i < n => Value::Bit(i, false),
                Wire::Input(i) => Value::Const((amount >> (i - n)) & 1 != 0),
                Wire::Gate(i) => *values.get(i).unwrap_or(&Value::Unknown),
                Wire::Constant(v) => Value::Const(v),
            };
            for (j, g) in net.gates.iter().enumerate() {
                if [g.left, g.right]
                    .iter()
                    .any(|w| matches!(*w,Wire::Gate(i) if i>=j))
                {
                    return None;
                }
                values.push(read(g.left, &values).nor(read(g.right, &values)));
            }
            for (i, &w) in net.outputs.iter().enumerate() {
                if read(w, &values)
                    != i.checked_sub(amount)
                        .map_or(Value::Const(false), |j| Value::Bit(j, false))
                {
                    return None;
                }
            }
        }
        Some(Self {
            bits: n as u32,
            variable,
        })
    }
    pub fn width(&self) -> u32 {
        if self.variable { self.bits - 1 } else { 1 }
    }
    pub fn height(&self) -> u32 {
        self.bits + u32::from(self.variable)
    }
    pub fn ticks(&self) -> u32 {
        // Bound control fanout by the outbound horizontal traversal, plus
        // one upward traversal, the return and at most bits-1 downward hops.
        if self.variable {
            self.bits + 2 * self.width() + self.bits - 1
        } else {
            2
        }
    }
    pub fn controls(&self) -> u32 {
        if self.variable { self.bits.ilog2() } else { 0 }
    }
    pub fn lut(&self, x: u32, y: u32) -> u64 {
        if x >= self.width() || y >= self.height() {
            return 0;
        }
        if !self.variable {
            return pack(|i| {
                if y == 0 {
                    route(i, W, S)
                } else {
                    route(i, N, W) | if y + 1 < self.bits { route(i, W, S) } else { 0 }
                }
            });
        }
        let d = 1 << (x + 1).ilog2();
        let lane = x + 1 - d;
        if y == self.bits {
            return pack(|i| {
                route(
                    i,
                    if lane == 0 { S } else { W },
                    if lane + 1 < d { N | E } else { N },
                )
            });
        }
        pack(|i| {
            let tap = y % d == lane;
            let src = if tap && i & S != 0 { N } else { W };
            let forward = if y < d && src == N {
                0
            } else {
                route(i, src, if x + 1 == self.width() { W } else { E })
            };
            let back = if x + 1 < self.width() {
                route(i, E, W)
            } else {
                0
            };
            forward
                | back
                | route(i, S, N)
                | if y + 1 < self.bits {
                    route(i, if tap { W } else { N }, S)
                } else {
                    0
                }
        })
    }
}
