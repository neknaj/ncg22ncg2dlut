use ncg22ncg2dlut_core::memory::{FixedArray, PairedMemory};

struct Grid {
    stride: usize,
    curr: Vec<u8>,
    next: Vec<u8>,
    cells: Vec<(usize, u64)>,
}
impl Grid {
    fn new(h: usize, lut: impl Fn(u32, u32) -> u64) -> Self {
        Self::wide(48, h, lut)
    }
    fn wide(w: usize, h: usize, lut: impl Fn(u32, u32) -> u64) -> Self {
        let stride = w + 2;
        let mut cells = Vec::new();
        for y in 0..h {
            for x in 0..w {
                cells.push(((y + 1) * stride + x + 1, lut(x as u32, y as u32)));
            }
        }
        let curr = vec![0; stride * (h + 2)];
        Self {
            stride,
            next: curr.clone(),
            curr,
            cells,
        }
    }
    fn step(&mut self) {
        let s = &self.curr;
        for &(j, lut) in &self.cells {
            let i = (s[j - self.stride] & 4) >> 2
                | (s[j + 1] & 8) >> 2
                | (s[j + self.stride] & 1) << 2
                | (s[j - 1] & 2) << 2;
            self.next[j] = ((lut >> (4 * i)) & 15) as u8;
        }
        std::mem::swap(&mut self.curr, &mut self.next);
    }
}
fn data(w: usize, round: usize) -> u64 {
    ((w + 1) as u64).wrapping_mul(0x95e4c325712f0341) ^ if round >= 3 { u64::MAX } else { 0 }
}

#[test]
fn fixed_all_words() {
    let m = FixedArray::new();
    let mut g = Grid::new(24, |x, y| m.lut(x, y));
    let mut t = 0;
    for round in 0..5 {
        let write = round % 2 == 1;
        let start = FixedArray::start(0, write, t).unwrap();
        for w in 0..64 {
            let b = start + 72 * w as u64;
            assert_eq!(FixedArray::start(w as u8, write, b), Some(b));
            let (edge, x) = FixedArray::port(w as u8).unwrap();
            let (j, k, mask) = if edge == 1 {
                (1, 51, 4)
            } else {
                (1251, 1201, 1)
            };
            let p = j + x as usize;
            let mut read = 0;
            while t <= b + 65 {
                if let Some(d) = t.checked_sub(b) {
                    g.curr[p + 1] = if write && d < 64 { mask } else { 0 };
                    g.curr[p] =
                        if write && (1..=64).contains(&d) && data(w, round) >> (d - 1) & 1 != 0 {
                            mask
                        } else {
                            0
                        };
                    if (1..=64).contains(&d) && g.curr[k + x as usize] & edge != 0 {
                        read |= 1 << (d - 1);
                    }
                }
                g.step();
                t += 1;
            }
            if !write {
                assert_eq!(
                    read,
                    if round == 0 { 0 } else { data(w, round) },
                    "word {w}"
                );
            }
        }
    }
}

#[test]
fn paired_chain() {
    assert!(PairedMemory::new(128).is_none());
    let ids = [0, 127];
    let m = ids.map(|id| PairedMemory::new(id).unwrap());
    let mut g = Grid::new(28, |x, y| m[(x / 24) as usize].lut(x % 24, y));
    let mut t = 0;
    for round in 0..5 {
        let write = round % 2 == 1;
        for (hop, id) in ids.into_iter().enumerate() {
            let start = PairedMemory::start(0, hop as u8, write, t).unwrap();
            let mut read = [0u64; 32];
            for w in 0..32 {
                let b = start + w * 80;
                assert_eq!(PairedMemory::start(w as u8, hop as u8, write, b), Some(b));
            }
            while t <= start + 31 * 80 + 158 {
                for (w, result) in read.iter_mut().enumerate() {
                    let Some(d) = t.checked_sub(start + w as u64 * 80) else {
                        continue;
                    };
                    if d > 158 {
                        continue;
                    }
                    let (row, addr) = PairedMemory::port(id, w as u8).unwrap();
                    let p = (row as usize + 1) * 50;
                    g.curr[p] = 2 * u8::from(d < 82);
                    g.curr[p + 50] = 2 * match d {
                        1..=16 => addr >> ((d - 1) / 2) & 1,
                        17 | 18 => u8::from(write),
                        21..=84 if write => (data(w + 32 * hop, round) >> (d - 21)) as u8 & 1,
                        _ => 0,
                    };
                    let delay = PairedMemory::response(w as u8, hop as u8).unwrap();
                    if (delay..delay + 64).contains(&d) && g.curr[p + 1] & 8 != 0 {
                        *result |= 1 << (d - delay);
                    }
                }
                g.step();
                t += 1;
            }
            if !write {
                for (w, v) in read.iter().enumerate() {
                    assert_eq!(
                        *v,
                        if round == 0 {
                            0
                        } else {
                            data(w + 32 * hop, round)
                        },
                        "hop {hop} word {w}"
                    );
                }
            }
        }
    }
}

#[test]
fn independent_ports_without_a_clock_wire() {
    use ncg22ncg2dlut_core::memory::SerialArray;
    for m in [
        SerialArray::new(8, 2).unwrap(),
        SerialArray::for_ram(9, 64).unwrap(),
    ] {
        assert_eq!(m.words(), 512);
        assert!(m.transfer(512, 0, None).is_none());
        assert!(m.transfer(0, 512, None).is_none());
        let mut g = Grid::wide(192, m.height() as usize, |x, y| m.lut(x, y));
        let mut phase = 0;
        for round in 0..5 {
            let requests = [0, 255, 256, 511].map(|addr| {
                m.transfer(
                    addr,
                    phase,
                    (round % 2 == 1).then(|| data(addr as usize, round)),
                )
                .unwrap()
            });
            let mut result = [0u64; 4];
            let duration = requests.iter().map(|r| r.duration()).max().unwrap();
            for t in 0..duration {
                for (j, r) in requests.iter().enumerate() {
                    let (req, din) = r.drive(t);
                    let p = (r.row as usize + 1) * g.stride;
                    g.curr[p] = 2 * u8::from(req);
                    g.curr[p + g.stride] = 2 * u8::from(din);
                    if let Some(k) = r.bit(t) {
                        result[j] |= u64::from(g.curr[p + 1] >> 3 & 1) << k;
                    }
                }
                g.step();
            }
            phase = ((u64::from(phase) + duration) % 512) as u16;
            for (addr, v) in [0, 255, 256, 511].into_iter().zip(result) {
                assert_eq!(
                    v,
                    if round == 0 || round % 2 == 1 {
                        0
                    } else {
                        data(addr, round - 1)
                    },
                    "round {round} addr {addr}"
                );
            }
        }
    }
}

#[test]
fn local_words_keep_all_phases_and_return_previous_data() {
    use ncg22ncg2dlut_core::memory::LocalWords;
    let m = LocalWords::new(32).unwrap();
    assert_eq!(m.width(), 17);
    assert_eq!(m.issue(31, 0), Some(32));
    assert_eq!(m.issue(32, 32), None);
    let mut g = Grid::wide(m.width() as usize, 64, |x, y| m.lut(x, y));
    // Consecutive addresses in one sweep. The 64 lanes carry different
    // words at a given tick, as in the serial WE distribution.
    let mut seen = [[0u64; 32]; 3];
    for t in 0..160usize {
        g.curr[1] = if t < 64 { 4 } else { 0 };
        for bit in 0..64 {
            let p = (1 + bit) * g.stride;
            if let Some(a) = t.checked_sub(bit + 1).filter(|&j| j < 96) {
                seen[a / 32][a % 32] |= u64::from(g.curr[p + 1] >> 3 & 1) << bit;
            }
            g.curr[p] = t.checked_sub(bit).filter(|&j| j < 64).map_or(0, |j| {
                2 * ((data(j % 32, 1 + 2 * (j / 32)) >> bit) as u8 & 1)
            });
        }
        g.step();
    }
    for (j, &v) in seen[0].iter().enumerate() {
        assert_eq!(v, 0);
        assert_eq!(seen[1][j], data(j, 1));
        assert_eq!(seen[2][j], data(j, 3));
    }
}

#[test]
fn inline_registers() {
    use ncg22ncg2dlut_core::memory::RegisterBus;
    let m = RegisterBus::new(16).unwrap();
    assert!(m.access(32, 0, false).is_none());
    let mut g = Grid::new(128, |x, y| m.lut(x, y));
    let mut now = 0;
    for round in 0..5 {
        for j in 0..32 {
            let word = (j * 13) % 32;
            let write = round % 2 == 1;
            let a = m.access(word, now, write).unwrap();
            let mut read = 0u64;
            for t in now..=a.first_bit + 126 {
                g.curr[a.x as usize + 1] = 4 * u8::from(t == a.select_tick);
                for bit in 0..64 {
                    let p = (1 + 2 * bit) * g.stride;
                    let active = t == a.first_bit + 2 * bit as u64;
                    g.curr[p] = if active && write {
                        2 * ((data(word as usize, round) >> bit) as u8 & 1)
                    } else {
                        0
                    };
                    if active && !write {
                        read |= u64::from(g.curr[p + 1] >> 3 & 1) << bit;
                    }
                }
                g.step();
            }
            now = a.first_bit + 127;
            if !write {
                assert_eq!(
                    read,
                    if round == 0 {
                        0
                    } else {
                        data(word as usize, round - 1)
                    },
                    "{round} {word}"
                );
            }
        }
    }

    // Read all 32 words in adjacent output slots, swapping the two
    // phases in odd pairs to compensate for the extra three cells.
    let start = (now + 50) | 1;
    let mut captured = [0u64; 32];
    for t in now..=start + 31 + 126 {
        for pair in 0..16 {
            let tick = start + 2 * pair - (3 * pair + 3);
            g.curr[3 * pair as usize + 3] = 4 * u8::from(t == tick || t == tick + 1);
        }
        for bit in 0..64 {
            if let Some(k) = t.checked_sub(start + 2 * bit).filter(|&k| k < 32) {
                let word = k ^ ((k / 2) & 1);
                captured[word as usize] |=
                    u64::from(g.curr[(1 + 2 * bit as usize) * g.stride + 1] >> 3 & 1) << bit;
            }
        }
        g.step();
    }
    for (word, &actual) in captured.iter().enumerate() {
        assert_eq!(actual, data(word, 3));
    }
}

#[test]
fn latch_stream_is_independent_of_read_phase() {
    use ncg22ncg2dlut_core::memory::RegisterBus;
    let m = RegisterBus::new(32).unwrap();
    let mut g = Grid::wide(m.width() as usize, 128, |x, y| m.lut(x, y));
    assert!(m.latch_access(32, 0, false).is_none());
    assert!(m.latch_access(31, u64::MAX, true).is_none());
    // While the write wave is still crossing the array, read the
    // preceding bits twice on successive ticks. Neither uses a global clock.
    for round in [1, 3] {
        for r in [0, 1, 15, 31] {
            let write = m.latch_access(r, 0, true).unwrap();
            let read = m.latch_access(r, write.select_tick + 4, false).unwrap();
            let mut observed = [0u64; 2];
            let word = data(r as usize, round);
            for tick in 0..=read.first_bit + 127 {
                g.curr[1 + write.x as usize] =
                    4 * u8::from((write.select_tick..write.select_tick + 2).contains(&tick));
                g.curr[1 + read.x as usize] =
                    4 * u8::from((read.select_tick..read.select_tick + 2).contains(&tick));
                for i in 0..64 {
                    let p = (2 * i + 1) * g.stride;
                    let Some(local) = tick.checked_sub(2 * i as u64) else {
                        continue;
                    };
                    g.curr[p] = if local < 2 {
                        2 * ((word >> i) as u8 & 1)
                    } else {
                        0
                    };
                    if let Some(phase) = local.checked_sub(read.first_bit).filter(|&x| x < 2) {
                        observed[phase as usize] |= u64::from(g.curr[p + 1] >> 3 & 1) << i;
                    }
                }
                g.step();
            }
            assert_eq!(observed, [word; 2]);
        }
    }
}

#[test]
fn read_add_write_in_one_wave() {
    use ncg22ncg2dlut_core::memory::RegisterAdder;
    let adder = RegisterAdder::new(32).unwrap();
    let m = adder.center() as usize;
    let mut g = Grid::wide(adder.width() as usize, 128, |x, y| adder.lut(x, y));
    let mut eval = |a: u64, b: u64, carry: bool, reads: &[(u32, bool)], writes: &[(u32, bool)]| {
        let t = m as u64;
        let mut enables = Vec::new();
        for (list, write) in [(reads, false), (writes, true)] {
            for &(r, left) in list {
                enables.push(adder.select(t, r, left, write).unwrap());
            }
        }
        let mut sum = [0u64; 2];
        let mut co = [false; 2];
        for tick in 0..=2 * t + 128 {
            for &(x, at) in &enables {
                g.curr[x as usize + 1] = 4 * u8::from((at..at + 2).contains(&tick));
            }
            g.curr[m + 1] = 4 * u8::from(carry && (t..t + 2).contains(&tick));
            for i in 0..64 {
                let p = (2 * i + 1) * g.stride;
                let write = (2 * i as u64..2 * i as u64 + 2).contains(&tick);
                g.curr[p] = if write { 2 * ((a >> i) as u8 & 1) } else { 0 };
                g.curr[p + g.stride - 1] = if write { 8 * ((b >> i) as u8 & 1) } else { 0 };
                if let Some(k) = tick
                    .checked_sub(2 * t + 1 + 2 * i as u64)
                    .filter(|&v| v < 2)
                {
                    let bit = g.curr[p + 1] >> 3 & 1;
                    assert_eq!(bit, g.curr[p + g.stride - 2] >> 1 & 1);
                    sum[k as usize] |= u64::from(bit) << i;
                }
            }
            if (t + 128..t + 130).contains(&tick) {
                co[(tick - t - 128) as usize] = g.curr[128 * g.stride + m + 1] & 4 != 0;
            }
            g.step();
        }
        assert_eq!(sum[0], sum[1]);
        assert_eq!(co[0], co[1]);
        (sum[0], co[0])
    };
    for (a, b, cin) in [
        (u64::MAX, 1, false),
        (0x7fff_ffff_ffff_ffff, 0, true),
        (0xabcdeffedcba, 0x1234567890, true),
    ] {
        let l = (31, true);
        let r = (2, false);
        let dest = (11, true);
        assert_eq!(eval(a, 0, false, &[], &[l]), (a, false));
        assert_eq!(eval(0, b, false, &[], &[r]), (b, false));
        let expected = u128::from(a) + u128::from(b) + u128::from(cin);
        assert_eq!(
            eval(0, 0, cin, &[l, r], &[dest]),
            (expected as u64, expected >> 64 != 0)
        );
        assert_eq!(eval(0, 0, false, &[dest], &[]), (expected as u64, false));
    }
}

#[test]
fn serial_ram_reads_before_write() {
    use ncg22ncg2dlut_core::memory::SerialArray;
    assert!(SerialArray::for_ram(5, 65).is_none());
    assert!(SerialArray::for_ram(32, 64).is_none());
    let a = SerialArray::for_ram(15, 64).unwrap();
    assert_eq!((a.words(), a.width(), a.height()), (32768, 192, 3329));
    assert_eq!(a.cycle_bound(), 1468);
    for address in 0..256 {
        for phase in 0..512 {
            let op = a.cycle(address, phase, Some(1)).unwrap();
            assert!(op.duration() <= a.cycle_bound());
        }
    }
    // Simulate the last independent row of the full device, including
    // the farthest module, both bus IDs and both parity lanes.
    let mut g = Grid::wide(192, 27, |x, y| a.lut(x, a.height() - 27 + y));
    let mut phase = 0u16;
    let mut old = [0u64; 4];
    for round in 0..3 {
        for (i, address) in [32512, 32765, 32766, 32767].into_iter().enumerate() {
            let new = (round < 2).then(|| data(i, round) | 0xc000_0000_0000_0001);
            let op = a.cycle(address, phase, new).unwrap();
            let row = (op.row() + 27 - a.height()) as usize;
            let p = (row + 1) * g.stride;
            let mut got = 0;
            for t in 0..op.duration() {
                let (req, din) = op.drive(t);
                g.curr[p] = 2 * u8::from(req);
                g.curr[p + g.stride] = 2 * u8::from(din);
                if let Some(k) = op.bit(t) {
                    got |= u64::from(g.curr[p + 1] >> 3 & 1) << k;
                }
                g.step();
            }
            assert_eq!(got, old[i], "round {round}, address {address}");
            if let Some(x) = new {
                old[i] = x;
            }
            phase = ((u64::from(phase) + op.duration()) % 512) as u16;
        }
    }
}

#[test]
fn timed_banks_share_edges_and_delay_writes() {
    use ncg22ncg2dlut_core::memory::SerialArray;
    assert_eq!(SerialArray::timed(15, 64, 1468, 0).unwrap().period(), 512);
    let a = SerialArray::timed(15, 64, 11836, 5497).unwrap();
    assert_eq!((a.period(), a.finish_bound(5497)), (4096, 9847));
    for period in [1024u16, 2048, 4096] {
        let bits = period.ilog2() as usize - 6 + 4;
        let a = SerialArray::with_period(bits, 64, period).unwrap();
        let mut g = Grid::wide(a.width() as usize, a.height() as usize, |x, y| a.lut(x, y));
        let mut phase = 0;
        let mut old = [0u64; 2];
        for round in 0..3 {
            let ops = [a.words() / 2 - 1, a.words() / 2].map(|addr| {
                a.staged_cycle(
                    addr,
                    phase,
                    (round != 2).then(|| data(addr as usize, round) | 3 << 62),
                    5497,
                )
                .unwrap()
            });
            let duration = ops.iter().map(|r| r.duration()).max().unwrap();
            assert!(duration <= a.finish_bound(5497));
            let mut got = [0u64; 2];
            for t in 0..duration {
                for (i, op) in ops.iter().enumerate() {
                    let j = (op.row() as usize + 1) * g.stride;
                    let (req, din) = op.drive(t);
                    g.curr[j] = 2 * u8::from(req);
                    g.curr[j + g.stride] = 2 * u8::from(din);
                    if let Some(k) = op.bit(t) {
                        got[i] |= u64::from(g.curr[j + 1] >> 3 & 1) << k;
                    }
                }
                g.step();
            }
            assert_eq!(got, old, "period {period}, round {round}");
            old =
                [a.words() / 2 - 1, a.words() / 2].map(|addr| data(addr as usize, round) | 3 << 62);
            phase = ((u64::from(phase) + duration) % u64::from(period)) as u16;
        }
    }
}
