//! Close a routed board with read-before-write RAM and an autonomous clock.
use super::Board;
use crate::{E, N, S, W, compact::pack, route, split::latch_cell};
use alloc::{vec, vec::Vec};

#[derive(Clone, Copy)]
pub struct Ram {
    pub address: usize,
    pub bits: usize,
}
pub struct Bank {
    pub device: usize,
    pub base: usize,
    pub words: usize,
    pub x: usize,
    pub width: usize,
}
pub struct System {
    pub width: usize,
    pub height: usize,
    pub luts: Vec<u64>,
    pub banks: Vec<Bank>,
    pub ram_y: usize,
    pub board_y: usize,
    pub clock_rows: usize,
    pub period: usize,
    pub observe: usize,
}
// Fold the longest address delay first, using the area below the
// data lanes. Each path consumes exactly 2^(bit+1) ticks on a round trip.
fn delay_paths(words: usize, bits: usize, mut visit: impl FnMut(usize, usize, usize)) {
    let mut first = 5 + (words + 2).div_ceil(5);
    for j in (0..words.ilog2() as usize).rev() {
        let len = 1usize << j;
        let turn = len.min(first);
        let rows = 1 + (len - turn) / (3 * bits + 1);
        visit(j, turn, rows);
        if turn == first {
            first += rows;
        }
    }
}
fn ring_height(words: usize, bits: usize) -> usize {
    let mut height = 5 + (words + 2).div_ceil(5);
    delay_paths(words, bits, |_, turn, rows| {
        height = height.max(turn + rows)
    });
    height
}
impl System {
    pub const LEFT: usize = 8;
    fn add(&mut self, x: usize, y: usize, lut: u64) {
        let p = &mut self.luts[y * self.width + x];
        debug_assert_eq!(*p & lut, 0);
        *p |= lut;
    }
    fn wire(&mut self, x: usize, y: usize, from: u8, to: u8) {
        self.add(x, y, pack(|v| route(v, from, to)));
    }
    fn down(&mut self, x: usize, start: usize, end: usize) {
        for y in start..end {
            self.wire(x, y, N, S);
        }
    }
    fn up(&mut self, x: usize, start: usize, end: usize) {
        for y in start..end {
            self.wire(x, y, S, N);
        }
    }
    // Two constant cells bootstrap a single two-tick pulse in an even loop.
    fn clock(&mut self, w: usize, taps: [usize; 3]) {
        let h = self.clock_rows;
        self.add(1, 0, pack(|_| E));
        self.wire(2, 0, W, S);
        for y in 1..=h {
            let back = y % 2 == 0;
            for x in 2..w {
                let from = match (back, x) {
                    (true, t) if t == w - 1 => N,
                    (true, _) => E,
                    (false, 2) if y > 1 => N,
                    _ => W,
                };
                let to = match (back, x) {
                    (true, 2) if y < h => S,
                    (true, _) => W,
                    (false, t) if t == w - 1 => S,
                    _ => E,
                };
                if (x, y) == (2, 1) {
                    self.add(x, y, pack(|v| if v & W != 0 || v & N == 0 { E } else { 0 }));
                } else {
                    self.wire(x, y, from, to);
                }
            }
        }
        self.wire(1, h, E, N);
        self.up(1, 2, h);
        self.wire(1, 1, S, E);
        for (j, pair) in taps.into_iter().enumerate() {
            let y = 1 + pair * 2;
            let x = j + 4;
            self.wire(x, y, W, S);
            self.down(x, y + 1, h + 1);
        }
    }

    // A shared variable delay selects the time slot. The upper address
    // bits select a bank. Read every bank, masking all unselected words
    // to zero so a previous read cannot leak through the OR bus.
    fn circulating_bank(&mut self, k: usize, r: Ram) {
        let Bank { x, base, words, .. } = self.banks[k];
        let y = self.ram_y;
        let low = words.ilog2() as usize;
        let high = r.address - low;
        let c = x + r.address + 3;
        self.wire(x, y, N, E);
        self.down(x + 1, y, y + 4);
        self.add(x + 1, y + 3, pack(|_| E));
        self.wire(x + 1, y + 4, N, E);
        self.wire(x + 1, y, W, E);
        for j in 0..high {
            let u = x + 2 + j;
            self.down(u, y, y + 4);
            self.wire(u, y, W, E);
            for row in [3, 4] {
                self.add(
                    u,
                    y + row,
                    pack(|v| {
                        if (v & N != 0) == (base >> (low + j) & 1 != 0) {
                            route(v, W, E)
                        } else {
                            0
                        }
                    }),
                );
            }
        }
        delay_paths(words, r.bits, |j, turn, _| {
            let u = x + 2 + high + j;
            let len = 1 << j;
            self.add(
                u,
                y,
                pack(|v| {
                    if v & N != 0 {
                        route(v, W, S) | route(v, S, E)
                    } else {
                        route(v, W, E)
                    }
                }),
            );
            self.down(u, y + 1, y + turn);
            self.up(u, y + 1, y + turn);
            let mut p = u;
            let mut row = y + turn;
            let mut from = N;
            let mut dir = E;
            for _ in turn..len {
                let to = if (dir == E && p == u + 3 * r.bits) || (dir == W && p == u) {
                    dir = if dir == W { E } else { W };
                    S
                } else {
                    dir
                };
                self.wire(p, row, from, to);
                self.wire(p, row, to, from);
                match to {
                    S => {
                        row += 1;
                        from = N
                    }
                    E => {
                        p += 1;
                        from = W
                    }
                    _ => {
                        p -= 1;
                        from = E
                    }
                }
            }
            self.wire(p, row, from, from);
            self.wire(u, y + 3, W, E);
            self.wire(u, y + 4, W, E);
        });
        self.wire(c - 1, y, W, E);
        self.wire(c, y, W, S);
        // Delay the read strobe by two ticks to meet the old value
        // returning from the write multiplexer.
        self.wire(c, y + 1, N, W | S);
        self.wire(c - 1, y + 1, E, E);
        self.wire(c, y + 1, W, E);
        self.down(c, y + 2, y + 4);
        self.wire(c - 1, y + 3, W, E);
        self.wire(c - 1, y + 4, W, E);
        self.wire(c, y + 3, W, E);
        self.add(
            c,
            y + 4,
            pack(|v| if v & N != 0 { route(v, W, E) } else { 0 }),
        );
        let lane = crate::memory::lane(words);
        for bit in 0..r.bits {
            let u = c + 2 + 3 * bit;
            for col in u - 1..=u + 1 {
                self.wire(col, y + 1, W, E);
                self.wire(col, y + 3, W, E);
                self.wire(col, y + 4, W, E);
            }
            self.down(u, y, y + 4);
            self.up(u, y, y + 2);
            self.wire(u + 1, y + 1, W, S);
            self.wire(u + 1, y + 2, N, W);
            self.wire(u - 1, y + 2, E, E);
            self.add(
                u,
                y + 2,
                pack(|v| route(v, if v & E != 0 { S } else { W }, W | N)),
            );
            self.add(
                u,
                y + 3,
                pack(|v| if v & W != 0 { route(v, S, N) } else { 0 }),
            );
            self.add(
                u,
                y + 4,
                pack(|v| route(v, S, N) | route(v, if v & W != 0 { N } else { S }, S)),
            );
            for (row, chunk) in lane.as_chunks::<24>().0.iter().enumerate().skip(1) {
                for (i, &lut) in chunk[..3].iter().enumerate() {
                    self.add(u - 1 + i, y + 4 + row, lut);
                }
            }
        }
    }

    // One row per address, three cells high. Vertical data and readback
    // share a column. Horizontal strobes select write and read independently.
    fn bank(&mut self, k: usize, r: Ram) {
        let Bank { x, base, words, .. } = self.banks[k];
        let pass = pack(|v| route(v, N, S));
        let data = pack(|v| route(v, N, S) | route(v, S, N));
        let control = pack(|v| route(v, W, E));
        let capture = pack(|v| route(v, if v & N != 0 { W } else { S }, S));
        let hold =
            pack(|v| route(v, N, N) | route(v, W, E) | if v & W != 0 { route(v, N, W) } else { 0 });
        let cmp = [false, true].map(|bit| {
            pack(|v| {
                route(v, N, S)
                    | if (v & N != 0) == bit {
                        route(v, W, E)
                    } else {
                        0
                    }
            })
        });
        for i in 0..words {
            let y = self.ram_y + 3 * i;
            self.add(x, y, pack(|v| route(v, N, E | S)));
            self.add(x, y + 1, pass);
            self.add(x, y + 2, pass | pack(|_| E));
            for a in 0..r.address {
                let c = cmp[((base + i) >> a) & 1];
                self.add(x + 1 + a, y, c);
                self.add(x + 1 + a, y + 1, pass);
                self.add(x + 1 + a, y + 2, c);
            }
            for bit in 0..r.bits {
                let u = x + 1 + r.address + 2 * bit;
                self.add(u, y, data | control);
                self.add(u + 1, y, pack(|v| route(v, W, E | S)));
                self.add(u, y + 1, data | pack(|v| route(v, N, E)));
                self.add(u + 1, y + 1, capture);
                self.add(u, y + 2, pass | control | pack(|v| route(v, E | S, N)));
                self.add(u + 1, y + 2, hold);
            }
        }
    }
}

/// Board pins: external, RAM responses, sample, commit on north;
/// external, then address (LSB first), data, enable per RAM on south.
/// Hold external inputs throughout each period. Observe at 'observe'.
pub fn close(b: &Board, ni: usize, no: usize, ram: &[Ram], depth: usize) -> Option<System> {
    build(b, ni, no, ram, depth, false, false)
}
/// Use power-of-two Euler rings with one independent lane per bit.
pub fn circulating(b: &Board, ni: usize, no: usize, ram: &[Ram], depth: usize) -> Option<System> {
    if !depth.is_power_of_two() || depth > 4096 {
        return None;
    }
    build(b, ni, no, ram, depth, true, false)
}
/// South pin order is external outputs, then address/data/enable per device.
/// Reserve address columns first. Data columns land on the first bank's taps.
pub fn paired_pins(no: usize, ram: &[Ram], depth: usize) -> Option<Vec<usize>> {
    if !depth.is_power_of_two() || depth > 4096 {
        return None;
    }
    pin_order(no, ram, depth, &(0..ram.len()).collect::<Vec<_>>(), false)
}

fn pin_order(
    no: usize,
    ram: &[Ram],
    depth: usize,
    order: &[usize],
    primary_first: bool,
) -> Option<Vec<usize>> {
    let mut base = no + ram.iter().map(|r| r.address + 1).sum::<usize>();
    let mut anchors = vec![0; ram.len()];
    for &i in order {
        let r = ram[i];
        if r.bits == 0 {
            return None;
        }
        let words = 1usize.checked_shl(r.address.try_into().ok()?)?;
        anchors[i] = base + 5 + r.address;
        base += (4 + r.address + 3 * r.bits)
            * if primary_first {
                1
            } else {
                words.div_ceil(depth)
            };
    }
    let mut pins: Vec<_> = (0..no).collect();
    let mut ctrl = no;
    for (i, r) in ram.iter().enumerate() {
        pins.extend(ctrl..ctrl + r.address);
        pins.extend((0..r.bits).map(|j| anchors[i] + 3 * j));
        pins.push(ctrl + r.address);
        ctrl += r.address + 1;
    }
    Some(pins)
}

/// Compare complete clocked systems. Only the first bank of each device
/// needs a direct column. Remaining banks can share the horizontal branches.
pub fn connect_ram(
    tiles: &[super::Tile],
    logic: usize,
    input: &[super::Wire],
    output: &[super::Wire],
    cols: usize,
    reads: &[(super::Wire, usize)],
    no: usize,
    ram: &[Ram],
    depth: usize,
) -> Option<Board> {
    let ni = input.len().checked_sub(2)?;
    let legacy = paired_pins(no, ram, depth)?;
    if legacy.len() != output.len() {
        return None;
    }
    let mut best = None;
    let floor = no
        + ram
            .iter()
            .map(|r| {
                r.address + 1 + (4 + r.address + 3 * r.bits) * (1usize << r.address).div_ceil(depth)
            })
            .sum::<usize>();
    #[derive(PartialEq, Eq, Clone, Copy)]
    enum Policy {
        Cluster,
        Compact,
        Local,
        Original,
        ReorderBits,
    }
    use Policy::*;
    for policy in [Cluster, Compact, Local, Original, ReorderBits] {
        let plan = |targets: &[Vec<usize>]| {
            if policy == Original {
                return Some(legacy.clone());
            }
            let mut offset = no;
            let mut centers = Vec::new();
            for (i, r) in ram.iter().enumerate() {
                offset += r.address;
                let mut xs: Vec<_> = targets[offset..offset + r.bits]
                    .iter()
                    .flatten()
                    .copied()
                    .collect();
                xs.sort_unstable();
                centers.push((xs.get(xs.len() / 2).copied().unwrap_or(usize::MAX), i));
                offset += r.bits + 1;
            }
            if matches!(policy, Cluster | Local) {
                centers.sort_unstable();
            }
            let order: Vec<_> = centers.iter().map(|&(_, i)| i).collect();
            let mut result =
                pin_order(no, ram, depth, &order, matches!(policy, Cluster | Compact))?;
            // All lanes in a bank have the same address and write enable.
            // Assign each logical bit to the same physical lane for read and write.
            if policy != Compact {
                let mut start = no;
                for r in ram {
                    start += r.address;
                    let mut bits: Vec<_> = (start..start + r.bits).collect();
                    bits.sort_by_key(|&j| {
                        let xs = &targets[j];
                        xs.iter().sum::<usize>() / xs.len().max(1)
                    });
                    let x = result[start];
                    for (lane, j) in bits.into_iter().enumerate() {
                        result[j] = x + 3 * lane;
                    }
                    start += r.bits + 1;
                }
            }
            Some(result)
        };
        if let Some(b) = super::trunk::connect_planned(
            tiles,
            logic,
            input,
            output,
            cols,
            if policy == Original { 0 } else { floor },
            &plan,
            reads,
        ) && let Some(s) = paired(&b, ni, no, ram, depth)
        {
            let key = (
                s.luts.len() as u128 * s.period as u128,
                s.luts.len(),
                b.luts.len(),
                b.edges,
            );
            if best.as_ref().is_none_or(|(k, _)| key < *k) {
                best = Some((key, b));
            }
        }
    }
    best.map(|(_, b)| b)
}

pub fn paired(b: &Board, ni: usize, no: usize, ram: &[Ram], depth: usize) -> Option<System> {
    if !depth.is_power_of_two() || depth > 4096 {
        return None;
    }
    build(b, ni, no, ram, depth, true, true)
}
fn build(
    b: &Board,
    ni: usize,
    no: usize,
    ram: &[Ram],
    depth: usize,
    rings: bool,
    paired: bool,
) -> Option<System> {
    if depth == 0 || ram.is_empty() {
        return None;
    }
    let bits: usize = ram.iter().map(|r| r.bits).sum();
    let drives: usize = ram.iter().map(|r| 1 + r.bits + r.address).sum();
    let top_bits = if paired { 0 } else { bits };
    if b.north.len() != ni + top_bits + 2 || b.south.len() != no + drives {
        return None;
    }
    let left = System::LEFT;
    let mut banks = Vec::new();
    // Move the lowest x first. Each bend frees its old column for
    // later signals. Keep the external output columns clear.
    let mut order: Vec<_> = (0..drives).collect();
    order.sort_by_key(|&i| b.south[no + i]);
    let mut pins = vec![0; drives];
    let mut end = left;
    for &i in &order {
        while b.south[..no].contains(&(end - left)) {
            end += 1;
        }
        pins[i] = end;
        end += 1;
    }
    end = end.max(left + b.south[..no].iter().max().map_or(0, |x| x + 1));
    if paired {
        end = left + no + drives - bits;
        for (i, p) in pins.iter_mut().enumerate() {
            *p = left + b.south[no + i];
        }
    }
    let mut rows = 0;
    for (device, &r) in ram.iter().enumerate() {
        let words = 1usize.checked_shl(r.address.try_into().ok()?)?;
        if r.bits == 0 {
            return None;
        }
        for base in (0..words).step_by(depth) {
            let width = if rings {
                4 + r.address + 3 * r.bits
            } else {
                1 + r.address + 2 * r.bits
            };
            let n = depth.min(words - base);
            rows = rows.max(n);
            banks.push(Bank {
                device,
                base,
                words: n,
                x: end,
                width,
            });
            end += width;
        }
    }
    if paired && b.south != paired_pins(no, ram, depth)? {
        let mut off = no;
        let mut anchors = Vec::new();
        let mut canonical = b.south.clone();
        for r in ram {
            canonical[off + r.address..off + r.address + r.bits].sort_unstable();
            anchors.push(canonical[off + r.address]);
            off += r.address + r.bits + 1;
        }
        let mut order: Vec<_> = (0..ram.len()).collect();
        order.sort_by_key(|&i| anchors[i]);
        let primary_first = canonical == pin_order(no, ram, depth, &order, true)?;
        if !primary_first && canonical != pin_order(no, ram, depth, &order, false)? {
            return None;
        }
        banks.sort_by_key(|b| (primary_first && b.base != 0, anchors[b.device], b.base));
        let mut x = left + no + drives - bits;
        for bank in &mut banks {
            bank.x = x;
            x += bank.width;
        }
    }
    // A reverse lane is safe only if it owns every north output and
    // no existing function depends on the newly arriving south input.
    let base_width = end.max(left + b.width);
    let mut free = vec![true; base_width];
    for &x in &b.north[ni..ni + top_bits] {
        free[left + x] = false; // two-phase latch feedback
    }
    for bank in banks.iter().filter(|_| !paired) {
        let r = ram[bank.device];
        for j in 0..r.bits {
            let dx = if rings {
                5 + r.address + 3 * j
            } else {
                1 + r.address + 2 * j
            };
            free[bank.x + dx] = false;
        }
    }
    for (i, &lut) in b.luts.iter().enumerate() {
        if lut & 0x1111_1111_1111_1111 != 0 || (lut ^ (lut >> 16)) & 0x0000_ffff_0000_ffff != 0 {
            free[left + i % b.width] = false;
        }
    }
    let lanes: Vec<_> = (left..base_width)
        .filter(|&x| free[x])
        .chain(base_width..)
        .take(bits)
        .collect();
    let lanes = if paired {
        let mut lanes = Vec::new();
        let mut offset = 0;
        for r in ram {
            for &x in &pins[offset + r.address..offset + r.address + r.bits] {
                lanes.push(x);
            }
            offset += r.address + 1 + r.bits;
        }
        lanes
    } else {
        lanes
    };
    let min_width = base_width.max(lanes.iter().max().map_or(0, |x| x + 1));
    // Match in physical pin order to minimize the sum of horizontal distances.
    // A bend uses just one row. Only overlapping spans in the same direction
    // need distinct rows. Opposite directions own disjoint output bits.
    let inputs = &b.north[ni..ni + top_bits];
    let mut sorted: Vec<_> = (0..bits).collect();
    if !paired {
        sorted.sort_unstable_by_key(|&i| inputs[i]);
    }
    let mut returns = vec![0; bits];
    let mut turns = vec![0; bits];
    let mut ends: Vec<[usize; 2]> = Vec::new();
    for (&j, tx) in sorted.iter().zip(lanes) {
        returns[j] = tx;
        if paired {
            continue;
        }
        let x = left + inputs[j];
        let dir = usize::from(tx < x);
        let row = ends
            .iter()
            .position(|e| e[dir] < tx.min(x))
            .unwrap_or_else(|| {
                ends.push([0; 2]);
                ends.len() - 1
            });
        ends[row][dir] = tx.max(x);
        turns[j] = row;
    }
    // Clock length is rows * (width-1). Make it a multiple of the
    // largest loop length so every request sees the same phase origin.
    let phase = if rings { 2 * rows } else { 1 };
    let w = min_width;
    let body = if rings {
        banks
            .iter()
            .map(|bank| ring_height(bank.words, ram[bank.device].bits))
            .max()?
    } else {
        3 * rows
    };
    let span = w + b.height + 2 * drives + 2 * bits + body + 16;
    // Choose the snake turn independently of the RAM footprint. Keep
    // the full path bound and align complete row pairs to the ring phase.
    let settle = b.period as usize + 6 * span;
    let (period, clock_rows, clock_width, sample, write, commit, pair) = (w.div_ceil(2).max(7)..=w)
        // The right turn also drives south. Leave the external input
        // columns exclusively to their north-to-south projections.
        .filter(|&cw| !b.north[..ni].iter().any(|&x| left + x == cw - 1))
        .map(|cw| {
            let pair = 2 * (cw - 2);
            let sample = settle.div_ceil(pair);
            let write = sample + (2 * span).div_ceil(pair);
            let commit = write + (3 * span + if rings { phase } else { 0 }).div_ceil(pair);
            let quantum = (phase / phase.min(1usize << (cw - 1).trailing_zeros())).max(2);
            let rows = (2 * (commit + (b.period as usize + 3 * span).div_ceil(pair)))
                .next_multiple_of(quantum);
            (rows * (cw - 1), rows, cw, sample, write, commit, pair)
        })
        .min()?;
    let master = clock_rows + 1 + ends.len();
    let board_y = master + 4;
    let bend = board_y + b.height;
    // Sorted bends may share a row when their closed spans are disjoint.
    // Preserve row order: an earlier bend can free a later destination.
    let mut bends = vec![0; drives];
    let mut bend_rows = 0;
    let mut last = None;
    for &i in &order {
        let x = left + b.south[no + i];
        if x != pins[i] {
            if last.is_none_or(|end| pins[i] <= end) {
                bend_rows += 1;
            }
            bends[i] = bend_rows - 1;
            last = Some(x);
        }
    }
    let channel = bend + bend_rows + if paired { 2 } else { 0 };
    // All banks of earlier devices end before this device's first read tap.
    // Reuse their eastbound drive rows. Vertical read and write paths
    // use opposite outputs even where they share a column.
    let mut read_rows = Vec::with_capacity(bits);
    let (mut available, mut used, mut rows_needed) = (0, 0, drives);
    for r in ram {
        for _ in 0..r.bits {
            if used < available {
                read_rows.push(used);
                used += 1;
            } else {
                read_rows.push(rows_needed);
                rows_needed += 1;
            }
        }
        available += 1 + r.address + r.bits;
    }
    if paired {
        rows_needed = drives - bits
            + banks
                .iter()
                .filter(|b| b.base == 0 && (1usize << ram[b.device].address) > depth)
                .map(|b| ram[b.device].bits)
                .sum::<usize>();
    }
    let ram_y = channel + rows_needed + usize::from(rings);
    let h = ram_y + body;
    let mut s = System {
        width: w,
        height: h,
        luts: vec![0; w.checked_mul(h)?],
        banks,
        ram_y,
        board_y,
        clock_rows,
        period,
        observe: sample * pair,
    };
    s.clock(clock_width, [sample, write, commit]);
    for y in 0..b.height {
        let at = (board_y + y) * w + left;
        s.luts[at..at + b.width].copy_from_slice(&b.luts[y * b.width..(y + 1) * b.width]);
    }
    for &x in &b.north[..ni] {
        s.down(left + x, 0, board_y);
    }
    for &x in &b.south[..no] {
        s.down(left + x, bend, h);
    }
    for &i in &order {
        let x = left + b.south[no + i];
        let dest = pins[i];
        let y = bend + bends[i];
        if x == dest {
            s.down(x, bend, channel);
            continue;
        }
        s.down(x, bend, y);
        s.wire(x, y, N, W);
        for u in dest + 1..x {
            s.wire(u, y, E, W);
        }
        s.wire(dest, y, E, S);
        s.down(dest, y + 1, channel);
    }
    for (j, &x) in inputs.iter().enumerate() {
        let x = left + x;
        let y = clock_rows + 1 + turns[j];
        let tx = returns[j];
        let (from, to) = if tx < x { (W, E) } else { (E, W) };
        s.wire(tx, y, S, to);
        for u in x.min(tx) + 1..x.max(tx) {
            s.wire(u, y, from, to);
        }
        s.wire(x, y, from, S);
        s.down(x, y + 1, master);
        for a in 0..4 {
            if rings && a < 2 {
                s.wire(x, master + a, N, S);
                if a == 0 {
                    s.wire(x, master, W, E);
                }
            } else {
                s.add(x, master + a, latch_cell(a % 2));
            }
        }
    }
    for (j, x) in [4, 6].into_iter().enumerate() {
        let y = master + 2 * j;
        let dest = left + b.north[ni + top_bits + j];
        s.down(x, clock_rows + 1, y);
        s.wire(x, y, N, E);
        for u in x + 1..=left + *b.north.iter().max()? {
            if !inputs.contains(&(u.wrapping_sub(left))) {
                s.wire(u, y, W, E);
            }
        }
        s.wire(dest, y, W, S);
        s.down(dest, y + 1, board_y);
    }
    if paired {
        // Capture reads at the south boundary. A two-tick commit pulse
        // moves east. The adjacent cell holds the value on a two-edge
        // loop, leaving the data column free in both directions.
        let y = bend + 1;
        s.wire(6, master + 2, N, S);
        s.down(6, master + 3, y);
        s.wire(6, y, N, E);
        for x in 7..returns.iter().max().copied()? {
            s.wire(x, y, W, E);
        }
        for &x in &returns {
            s.wire(x, y, S, W);
            s.add(
                x - 1,
                y,
                pack(|v| route(v, if v & W != 0 { E } else { N }, N)),
            );
            s.wire(x - 1, bend, S, S | E);
            s.wire(x, bend, W, N);
        }
    }
    if rings {
        s.down(5, clock_rows + 1, ram_y - 1);
        s.wire(5, ram_y - 1, N, E);
        for x in 6..s.banks.last()?.x {
            s.wire(x, ram_y - 1, W, E);
        }
        for k in 0..s.banks.len() {
            s.wire(s.banks[k].x, ram_y - 1, W, S);
        }
    } else {
        s.down(5, clock_rows + 1, channel + drives);
    }
    let mut off = 0;
    let mut bit0 = 0;
    let mut row = channel;
    for (device, &r) in ram.iter().enumerate() {
        let ids: Vec<_> = s
            .banks
            .iter()
            .enumerate()
            .filter_map(|(k, b)| (b.device == device).then_some(k))
            .collect();
        for j in 0..=r.address + r.bits {
            let pin = pins[off + j];
            let y = row;
            let we = j == r.address + r.bits;
            if paired && !we && j >= r.address {
                let dx = pin.checked_sub(s.banks[ids[0]].x)?;
                let tx = returns[bit0 + j - r.address];
                if tx != pin {
                    return None;
                }
                let start = channel;
                if ids.len() == 1 {
                    s.down(pin, channel, ram_y);
                    s.up(pin, start, ram_y);
                    continue;
                }
                // The local tap stays on the CPU column. Remote taps
                // branch east and merge west on a single shared row.
                s.down(pin, channel, y);
                s.up(pin, start, y);
                let last = s.banks[*ids.last()?].x + dx;
                for x in pin..=last {
                    let tap = ids.iter().any(|&id| s.banks[id].x + dx == x);
                    let source = if x == pin { N } else { W };
                    if x < last {
                        s.wire(x, y, source, E);
                    }
                    if tap {
                        s.wire(x, y, source, S);
                        s.down(x, y + 1, ram_y);
                        s.up(x, y + 1, ram_y);
                    }
                    let back = (if tap { S } else { 0 }) | (if x < last { E } else { 0 });
                    s.wire(x, y, back, if x == pin { N } else { W });
                }
                row += 1;
                continue;
            }
            row += 1;
            s.down(pin, channel, y);
            if we && !rings {
                s.wire(5, y, N, E);
                for x in 6..pin {
                    s.wire(x, y, W, E);
                }
                s.add(
                    pin,
                    y,
                    pack(|v| if v & W != 0 { route(v, N, E) } else { 0 }),
                );
            } else {
                s.wire(pin, y, N, E);
            }
            let dx = if rings {
                if we {
                    1
                } else if j < r.address {
                    let low = s.banks[ids[0]].words.ilog2() as usize;
                    2 + if j < low {
                        r.address - low + j
                    } else {
                        j - low
                    }
                } else {
                    5 + r.address + 3 * (j - r.address)
                }
            } else if we {
                0
            } else if j < r.address {
                1 + j
            } else {
                1 + r.address + 2 * (j - r.address)
            };
            for u in pin + 1..s.banks[*ids.last()?].x + dx {
                s.wire(u, y, W, E);
            }
            for &k in &ids {
                let x = s.banks[k].x + dx;
                s.wire(x, y, W, S);
                s.down(x, y + 1, ram_y);
            }
        }
        for j in 0..if paired { 0 } else { r.bits } {
            let index = bit0 + j;
            let y = channel + read_rows[index];
            let tx = returns[index];
            let dx = if rings {
                5 + r.address + 3 * j
            } else {
                1 + r.address + 2 * j
            };
            // Merge only the taps on this side of the return column.
            // A westbound branch may cross an eastbound drive on the same row.
            let mut sources = 0;
            for &k in &ids {
                s.up(s.banks[k].x + dx, y + 1, ram_y);
            }
            for (from, to) in [(W, E), (E, W)] {
                let mut taps = ids
                    .iter()
                    .map(|&k| s.banks[k].x + dx)
                    .filter(|&x| (x < tx) == (from == W))
                    .collect::<Vec<_>>();
                if taps.is_empty() {
                    continue;
                }
                if from == E {
                    taps.reverse();
                }
                let mut prev = None;
                for x in taps {
                    if let Some(p) = prev {
                        for u in x.min(p) + 1..x.max(p) {
                            s.wire(u, y, from, to);
                        }
                    }
                    s.wire(x, y, if prev.is_some() { S | from } else { S }, to);
                    prev = Some(x);
                }
                let p = prev?;
                for u in tx.min(p) + 1..tx.max(p) {
                    s.wire(u, y, from, to);
                }
                sources |= from;
            }
            s.wire(tx, y, sources, N);
            s.up(tx, clock_rows + 2 + turns[index], y);
        }
        for k in ids {
            if rings {
                s.circulating_bank(k, r);
            } else {
                s.bank(k, r);
            }
        }
        bit0 += r.bits;
        off += r.address + r.bits + 1;
    }
    Some(s)
}
