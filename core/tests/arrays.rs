use ncg22ncg2dlut_core::memory::{FixedArray, PairedMemory};

struct Grid {
    curr: Vec<u8>,
    next: Vec<u8>,
    cells: Vec<(usize, u64)>,
}
impl Grid {
    fn new(h: usize, lut: impl Fn(u32, u32) -> u64) -> Self {
        let mut cells = Vec::new();
        for y in 0..h {
            for x in 0..48 {
                cells.push(((y + 1) * 50 + x + 1, lut(x as u32, y as u32)));
            }
        }
        let curr = vec![0; 50 * (h + 2)];
        Self {
            next: curr.clone(),
            curr,
            cells,
        }
    }
    fn step(&mut self) {
        let s = &self.curr;
        for &(j, lut) in &self.cells {
            let i = (s[j - 50] & 4) >> 2
                | (s[j + 1] & 8) >> 2
                | (s[j + 50] & 1) << 2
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
