use ncg22ncg2dlut_core::memory::RingMemory;

#[test]
fn phase_mapping_is_bijective() {
    let mut used = [false; 2048];
    for w in 0..32 {
        let t = RingMemory::start(w, 0, false, 0).unwrap();
        for b in 0..64 {
            let p = ((t + 18 + b * RingMemory::STRIDE) % 2048) as usize;
            assert!(!used[p]);
            used[p] = true;
        }
    }
    assert_eq!(RingMemory::start(32, 0, false, 0), None);
}

#[test]
fn chain() {
    check_chain(false);
}
#[test]
fn burst_chain() {
    check_chain(true);
}
fn check_chain(burst: bool) {
    let schedule = if burst {
        RingMemory::burst_start
    } else {
        RingMemory::start
    };
    let stride = if burst { 1 } else { 21 };
    let ids = [0xa5, 0x25];
    let modules = ids.map(if burst {
        RingMemory::burst
    } else {
        RingMemory::new
    });
    let mut grid = Vec::new();
    for y in 0..24 {
        for x in 0..48 {
            grid.push((
                (y + 1) * 50 + x + 1,
                modules[x / 24].lut((x % 24) as u32, y as u32),
            ));
        }
    }
    let mut s = [0u8; 1300];
    let mut n = s;
    let mut t = 0;
    let mut expected = [[0u64; 32]; 2];
    let words = if cfg!(debug_assertions) { 2 } else { 32 };
    for round in 0..5 {
        for w in 0..words {
            let word = (w * 31) % 32;
            for hop in 0..2 {
                let write = round % 2 == 1;
                let value = (1 + word as u64 + 32 * hop as u64).wrapping_mul(0x95e4c325712f0341)
                    ^ if round == 3 { u64::MAX } else { 0 };
                let start = schedule(word, hop as u8, write, t).unwrap();
                let mut read = 0;
                let delay = (if burst { 23 } else { 21 }) + 48 * hop as u64;
                while t <= start + 63 * stride + delay {
                    s[50] = 0;
                    s[100] = 0;
                    if let Some(d) = t.checked_sub(start) {
                        if burst {
                            s[50] = 2 * u8::from(d < 82);
                            s[100] = 2 * match d {
                                1..=16 => ids[hop] >> ((d - 1) / 2) & 1,
                                17 | 18 => u8::from(write),
                                21..=84 if write => (value >> (d - 21)) as u8 & 1,
                                _ => 0,
                            };
                        } else {
                            let bit = d / 21;
                            if bit < 64 {
                                s[50] = 2 * u8::from(d % 21 == 0);
                                let din = match d % 21 {
                                    k @ (1 | 3 | 5 | 7 | 9 | 11 | 13 | 15) => {
                                        ids[hop] >> (k / 2) & 1
                                    }
                                    17 => u8::from(write),
                                    19 if write => (value >> bit) as u8 & 1,
                                    _ => 0,
                                };
                                s[100] = 2 * din;
                            }
                        }
                        if d >= delay && (d - delay).is_multiple_of(stride) && s[51] & 8 != 0 {
                            read |= 1 << ((d - delay) / stride);
                        }
                    }
                    for &(j, lut) in &grid {
                        let i = (s[j - 50] & 4) >> 2
                            | (s[j + 1] & 8) >> 2
                            | (s[j + 50] & 1) << 2
                            | (s[j - 1] & 2) << 2;
                        n[j] = ((lut >> (4 * i)) & 15) as u8;
                    }
                    std::mem::swap(&mut s, &mut n);
                    t += 1;
                }
                if write {
                    expected[hop][word as usize] = value;
                } else {
                    assert_eq!(
                        read, expected[hop][word as usize],
                        "round={round}, hop={hop}, word={word}"
                    );
                }
            }
        }
    }
}
