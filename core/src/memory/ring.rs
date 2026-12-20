use crate::{E, N, S, W, compact::pack, route};
use alloc::{vec, vec::Vec};

/// One 2048-bit ring with a west-facing request/data pair and return line.
pub struct RingMemory {
    luts: Vec<u64>,
}

impl RingMemory {
    pub const SIDE: u32 = 24;
    pub const PERIOD: u64 = 2048;
    pub const STRIDE: u64 = 21;

    /// Reference tick of bit zero. A write samples the ring two ticks later.
    pub fn start(word: u8, hop: u8, write: bool, now: u64) -> Option<u64> {
        if word >= 32 {
            return None;
        }
        let phase = Self::STRIDE * 64 * u64::from(word);
        let delay = 24 * u64::from(hop) + 18 + 2 * u64::from(write);
        now.checked_add(
            (phase + Self::PERIOD - (now % Self::PERIOD + delay) % Self::PERIOD) % Self::PERIOD,
        )
    }

    pub fn lut(&self, x: u32, y: u32) -> u64 {
        if x >= 24 || y >= 24 {
            return 0;
        }
        self.luts[(24 * y + x) as usize]
    }

    pub fn new(id: u8) -> Self {
        Self::build(id, false, 24)
    }

    /// Serial burst protocol. Keep REQ high for 82 ticks.
    pub fn burst(id: u8) -> Self {
        Self::build(id, true, 24)
    }

    pub fn burst_start(word: u8, hop: u8, write: bool, now: u64) -> Option<u64> {
        if word >= 32 {
            return None;
        }
        let delay = 24 * u64::from(hop) + 20 + 2 * u64::from(write);
        now.checked_add(
            (64 * u64::from(word) + Self::PERIOD - (now % Self::PERIOD + delay) % Self::PERIOD)
                % Self::PERIOD,
        )
    }

    fn build(id: u8, burst: bool, height: usize) -> Self {
        let cells = 24 * height;
        let period = if height == 8 { 512 } else { 2048 };
        // Replace each removed horizontal edge pair with a vertical stub.
        let mut edges = [0u8; 576];
        for j in 48..cells {
            if j % 24 != 23 && j != 48 && !(burst && j == 49) {
                edges[j] |= E;
                edges[j + 1] |= W;
            }
            if j < cells - 24 {
                edges[j] |= S;
                edges[j + 24] |= N;
            }
        }
        let stubs = if burst { 3..=19 } else { 2..=16 };
        for x in stubs {
            if height == 8 {
                break;
            }
            if burst && x == 10 {
                continue;
            }
            edges[24 + x] |= S;
            edges[48 + x] |= N;
        }
        let mut luts = cycle(&mut edges[..cells], 48, period);
        luts[48] = pack(|i| route(i, S, N) | route(i, if i & E != 0 { N } else { S }, S));
        if burst {
            burst_control(&mut luts, id, 24);
            return Self { luts };
        }
        // REQ and DIN travel east. Replies travel west. A request at x=9
        // launches a westbound match pulse against the incoming ID.
        for x in 0..24 {
            luts[x] = pack(|i| {
                route(i, W, if x == 9 { E | S } else { E })
                    | route(i, if x == 0 { E | S } else { E }, W)
            });
            luts[24 + x] |= pack(|i| {
                let control = match x {
                    0 => route(i, W, S) | if i & E != 0 { route(i, S, N) } else { 0 },
                    1 => route(i, E, W) | if i & W != 0 { route(i, E, S) } else { 0 },
                    2..=9 if (i & W != 0) == (id & (1 << (9 - x)) != 0) => {
                        route(i, if x == 9 { N } else { E }, W)
                    }
                    _ => 0,
                };
                route(i, W, E) | control
            });
        }
        luts[49] |= pack(|i| route(i, N, W));
        Self { luts }
    }
}

fn burst_control(luts: &mut [u64], id: u8, width: usize) {
    for x in 0..width {
        luts[x] = pack(|i| {
            route(i, W, if matches!(x, 1 | 2 | 10) { E | S } else { E })
                | route(i, if x == 0 { E | S } else { E }, W)
        });
        luts[24 + x] |= pack(|i| {
            let control = match x {
                0 => route(i, W, S) | if i & E != 0 { route(i, S, N) } else { 0 },
                // Two interleaved phases of the same selection and write flag.
                1 if i & N != 0 => route(i, E | S, W | S),
                2 => {
                    route(i, E, W)
                        | if i & N != 0 && (i & S != 0 || i & E != 0 && i & W != 0) {
                            S
                        } else {
                            0
                        }
                }
                3..=9 if (i & W != 0) == (id & (1 << (10 - x)) != 0) => route(i, E, W),
                // Detect the first two high ticks using delayed REQ.
                10 => {
                    route(i, N, S)
                        | if i & S == 0 && (i & W != 0) == (id & 1 != 0) {
                            route(i, N, W)
                        } else {
                            0
                        }
                }
                _ => 0,
            };
            route(i, W, E) | control
        });
    }
    luts[58] |= pack(|i| route(i, N, N));
    luts[50] |= pack(|i| route(i, N, N | W));
    luts[49] |= pack(|i| route(i, N, N) | if i & E != 0 { route(i, N, W) } else { 0 });
}

fn direction(center: usize, neighbor: usize) -> u8 {
    match neighbor as isize - center as isize {
        -24 => N,
        1 => E,
        24 => S,
        -1 => W,
        _ => unreachable!(),
    }
}

/// Four independent west-facing burst ports, one per 24 x 8 bank.
pub struct BankedMemory(RingMemory);

impl BankedMemory {
    pub const WIDTH: u32 = 24;
    pub const HEIGHT: u32 = 32;
    pub const PERIOD: u64 = 512;
    // Four accesses advance five slots. Five is coprime to eight.
    pub const INTERVAL: u64 = 80;

    pub fn new(id: u8) -> Self {
        Self(RingMemory::build(id, true, 8))
    }

    pub fn lut(&self, x: u32, y: u32) -> u64 {
        if y >= Self::HEIGHT {
            return 0;
        }
        self.0.lut(x, y % 8)
    }

    /// Zero-based west REQ/DOUT row. DIN is the next row.
    pub fn port(word: u8) -> Option<u32> {
        (word < 32).then_some(u32::from(word % 4) * 8)
    }

    /// Earliest command start; now is the availability of this bank.
    pub fn start(word: u8, hop: u8, write: bool, now: u64) -> Option<u64> {
        Self::port(word)?;
        let delay = 24 * u64::from(hop) + 20 + 2 * u64::from(write);
        let phase = Self::INTERVAL * u64::from(word);
        now.checked_add(
            (phase + Self::PERIOD - (now % Self::PERIOD + delay) % Self::PERIOD) % Self::PERIOD,
        )
    }
}

/// One lane of a parallel RAM. The north-facing tap occupies column 1
/// of row 0. Each address has two adjacent phases for a two-tick strobe.
pub(crate) fn lane(words: usize) -> Vec<u64> {
    let rows = (words + 2).div_ceil(5);
    let mut edges = vec![0u8; 24 * (rows + 1)];
    let mut remaining = words;
    let mut edge = |a: usize, b: usize| {
        if remaining > 0 {
            edges[a] |= direction(a, b);
            edges[b] |= direction(b, a);
            remaining -= 1;
        }
    };
    edge(1, 25);
    for y in 1..=rows {
        let j = y * 24;
        for i in 0..2 {
            edge(j + i, j + i + 1);
        }
        if y < rows {
            for i in 0..3 {
                edge(j + i, j + i + 24);
            }
        }
    }
    assert_eq!(remaining, 0);
    cycle(&mut edges, 1, 2 * words)
}

fn cycle(edges: &mut [u8], start: usize, period: usize) -> Vec<u64> {
    // Hierholzer's algorithm. Convert consecutive edges directly to LUT
    // routes while popping the stack. The start vertex has degree one.
    let mut stack = Vec::with_capacity(period + 1);
    stack.push(start);
    let mut luts = vec![0; edges.len()];
    let mut prev = None;
    let mut last = None;
    let mut count = 0;
    while let Some(&j) = stack.last() {
        if edges[j] != 0 {
            let dir = 1 << edges[j].trailing_zeros();
            edges[j] ^= dir;
            stack.push(match dir {
                N => j - 24,
                E => j + 1,
                S => j + 24,
                _ => j - 1,
            });
            continue;
        }
        stack.pop();
        if let (Some(a), Some(b)) = (prev, last) {
            let from = direction(b, a);
            let to = direction(b, j);
            luts[b] |= pack(|i| route(i, from, to));
        }
        prev = last;
        last = Some(j);
        count += 1;
    }
    assert_eq!(count, period + 1);
    luts
}

// The cycle generator uses a 24-cell pitch. Drop eight horizontal pairs
// on the first storage row, including the tap and its control path.
fn small_bank(id: Option<u8>) -> Vec<u64> {
    bank_grid(id, false)
}
fn bank_grid(id: Option<u8>, shared: bool) -> Vec<u64> {
    let mut edges = [0u8; 24 * 14];
    let start = if id.is_some() { 48 } else { 0 };
    for y in 0..12 {
        for x in 0..12 {
            let j = start + y * 24 + x;
            // 11 full rows provide 241 edge pairs. Remove five pairs
            // at the tap and add eight upper and twelve lower turnarounds.
            if shared && y == 11 {
                continue;
            }
            if shared && y == 0 && (matches!(x, 3..=9 | 11)) {
                edges[j] |= N;
                edges[j - 24] |= S;
            }
            if x < 11 && (y != 0 || x >= if shared { 5 } else { 8 }) {
                edges[j] |= E;
                edges[j + 1] |= W;
            }
            if y < 11 {
                edges[j] |= S;
                edges[j + 24] |= N;
            }
        }
    }
    let mut lut = cycle(&mut edges, start, 512);
    lut[start] = pack(|i| route(i, S, N) | route(i, if i & E != 0 { N } else { S }, S));
    if let Some(id) = id {
        burst_control(&mut lut, id, 12);
    } else {
        lut[1] |= pack(|i| route(i, N, W));
    }
    lut.as_chunks::<24>()
        .0
        .iter()
        .flat_map(|row| row[..12].iter().copied())
        .collect()
}

/// 512 B with direct DIN/DOUT and WE, four ports per long edge.
pub struct FixedArray {
    upper: Vec<u64>,
    lower: Vec<u64>,
}
impl FixedArray {
    pub const WIDTH: u32 = 48;
    pub const HEIGHT: u32 = 24;
    pub const INTERVAL: u64 = 72;
    pub fn new() -> Self {
        let upper = small_bank(None);
        let flip = |v: u8| (v & (E | W)) | route(v, N, S) | route(v, S, N);
        let lower = upper
            .iter()
            .map(|lut| pack(|i| flip(((lut >> (4 * flip(i))) & 15) as u8)))
            .collect();
        Self { upper, lower }
    }
    pub fn lut(&self, x: u32, y: u32) -> u64 {
        if x >= 48 || y >= 24 {
            return 0;
        }
        let (tile, row) = if y < 12 {
            (&self.upper, y)
        } else {
            (&self.lower, 23 - y)
        };
        tile[(row * 12 + x % 12) as usize]
    }
    /// Edge and zero-based DIN/DOUT position. WE is one cell to the right.
    pub fn port(word: u8) -> Option<(u8, u32)> {
        (word < 64).then_some((if word % 8 < 4 { N } else { S }, 12 * u32::from(word % 4)))
    }
    /// First WE tick for writes, first tap tick for reads.
    pub fn start(word: u8, write: bool, now: u64) -> Option<u64> {
        Self::port(word)?;
        now.checked_add(
            (Self::INTERVAL * u64::from(word) + 512 - now % 512 - u64::from(write)) % 512,
        )
    }
}
impl Default for FixedArray {
    fn default() -> Self {
        Self::new()
    }
}

/// 256 B. Two west-facing serial buses each address two adjacent banks.
pub struct PairedMemory([Vec<u64>; 2]);
impl PairedMemory {
    pub const WIDTH: u32 = 24;
    pub const HEIGHT: u32 = 28;
    pub const INTERVAL: u64 = 80;
    pub fn new(id: u8) -> Option<Self> {
        if id >= 128 {
            return None;
        }
        Some(Self([
            small_bank(Some(id * 2)),
            small_bank(Some(id * 2 + 1)),
        ]))
    }
    pub(super) fn shared(id: u8) -> Self {
        Self([
            bank_grid(Some(2 * id), true),
            bank_grid(Some(2 * id + 1), true),
        ])
    }
    pub(super) fn shared_lut(&self, x: u32, y: u32) -> u64 {
        self.0[(x / 12) as usize][(y * 12 + x % 12) as usize]
    }
    pub fn lut(&self, x: u32, y: u32) -> u64 {
        if x >= 24 || y >= 28 {
            return 0;
        }
        self.0[(x / 12) as usize][(y % 14 * 12 + x % 12) as usize]
    }
    /// REQ row and serial ID. Word bit 0 selects the bus, bit 1 the column.
    pub fn port(id: u8, word: u8) -> Option<(u32, u8)> {
        if id >= 128 || word >= 32 {
            return None;
        }
        Some((14 * u32::from(word % 2), id * 2 + (word / 2) % 2))
    }
    /// The slot mapping absorbs the 12-tick local column delay.
    pub fn start(word: u8, hop: u8, write: bool, now: u64) -> Option<u64> {
        if word >= 32 || hop >= 128 {
            return None;
        }
        let delay = 24 * u64::from(hop) + 20 + 2 * u64::from(write);
        now.checked_add((Self::INTERVAL * u64::from(word) + 512 - (now % 512 + delay) % 512) % 512)
    }
    pub fn response(word: u8, hop: u8) -> Option<u64> {
        Self::start(word, hop, false, 0)?;
        Some(23 + 48 * u64::from(hop) + 24 * u64::from((word / 2) % 2))
    }
}

// One 12-column burst bank. Share the final row and column with
// the next bank: the south seam only reflects N, the east seam W.
// With h storage rows we have (23h-12)-5+8+12 = 23h+3
// undirected pairs before adding up to h right-hand turnarounds.
pub(super) fn deep_bank(id: u8, period: u16, pitch: usize) -> Vec<u64> {
    let h = pitch - 2;
    let right = usize::from(period) / 2 - (23 * h + 3);
    assert!(right <= h);
    let mut edges = vec![0u8; 24 * (pitch + 1)];
    for y in 0..h {
        for x in 0..12 {
            let j = 48 + 24 * y + x;
            if y == 0 && matches!(x, 3..=9 | 11) {
                edges[j] |= N;
                edges[j - 24] |= S;
            }
            if (x < 11 && (y != 0 || x >= 5)) || (x == 11 && y >= h - right) {
                edges[j] |= E;
                edges[j + 1] |= W;
            }
            edges[j] |= S;
            edges[j + 24] |= N;
        }
    }
    let mut lut = cycle(&mut edges, 48, usize::from(period));
    lut[48] = pack(|i| route(i, S, N) | route(i, if i & E != 0 { N } else { S }, S));
    burst_control(&mut lut, id, 12);
    lut
}
