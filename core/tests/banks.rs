use ncg22ncg2dlut_core::memory::BankedMemory as Banks;

#[test]
fn schedule() {
    assert!(Banks::start(32, 0, false, 0).is_none());
    for hop in [0, 1, 255] {
        for write in [false, true] {
            let start = Banks::start(0, hop, write, 0).unwrap();
            let mut used = [[false; 512]; 4];
            for w in 0..32 {
                let t = start + 80 * u64::from(w);
                assert_eq!(Banks::start(w, hop, write, t), Some(t));
                for bit in 0..64 {
                    let slot = &mut used[w as usize % 4][(t as usize + bit) % 512];
                    assert!(!*slot);
                    *slot = true;
                }
            }
        }
    }
}

#[test]
fn overlapping_bursts() {
    let ids = [0x31, 0x30];
    let modules = ids.map(Banks::new);
    let mut grid = Vec::new();
    for y in 0..32 {
        for x in 0..48 {
            grid.push((
                (y + 1) * 50 + x + 1,
                modules[x / 24].lut((x % 24) as u32, y as u32),
            ));
        }
    }
    let mut s = [0u8; 1700];
    let mut n = s;
    let mut t = 0;
    let mut expected = [[0u64; 32]; 2];
    for round in 0..5 {
        for hop in 0..2 {
            let write = round % 2 == 1;
            let start = Banks::start(0, hop as u8, write, t).unwrap();
            let delay = 23 + 48 * hop as u64;
            let mut read = [0u64; 32];
            let values: [u64; 32] = core::array::from_fn(|w| {
                (w as u64 + 1 + 32 * hop as u64).wrapping_mul(0x95e4c325712f0341)
                    ^ if round == 3 { u64::MAX } else { 0 }
            });
            while t <= start + 31 * 80 + delay + 63 {
                for bank in 0..4 {
                    let p = (8 * bank + 1) * 50;
                    s[p] = 0;
                    s[p + 50] = 0;
                }
                for w in 0..32 {
                    let Some(d) = t.checked_sub(start + w as u64 * 80) else {
                        continue;
                    };
                    if d > delay + 63 {
                        continue;
                    }
                    let p = (Banks::port(w as u8).unwrap() as usize + 1) * 50;
                    s[p] = 2 * u8::from(d < 82);
                    s[p + 50] = 2 * match d {
                        1..=16 => ids[hop] >> ((d - 1) / 2) & 1,
                        17 | 18 => u8::from(write),
                        21..=84 if write => (values[w] >> (d - 21)) as u8 & 1,
                        _ => 0,
                    };
                    if d >= delay && s[p + 1] & 8 != 0 {
                        read[w] |= 1 << (d - delay);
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
                expected[hop] = values;
            } else {
                assert_eq!(read, expected[hop]);
            }
        }
    }
}
