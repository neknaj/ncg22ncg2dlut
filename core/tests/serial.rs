use ncg22ncg2dlut_core::memory::{DenseMemory, SerialMemory};

#[test]
fn serial_chain() {
    chain(false);
}
#[test]
fn dense_chain() {
    chain(true);
}
fn chain(dense: bool) {
    let side = if dense {
        DenseMemory::SIDE as usize
    } else {
        32
    };
    let start_tick = if dense {
        DenseMemory::start
    } else {
        SerialMemory::start
    };
    for col in [false, true] {
        let index = |x: usize, y: usize| if col { y + 2 * side * x } else { x + side * y };
        let (w, h) = if col {
            (2 * side, side)
        } else {
            (side, 2 * side)
        };
        let mut cells = vec![0u8; 2 * side * side];
        let mut next = cells.clone();
        let mut lut = vec![0u64; 2 * side * side];
        let ids = [0xa5, 0x5a];
        for y in 0..2 * side {
            for x in 0..side {
                let id = ids[1 - y / side];
                let (u, v) = (x as u32, (y % side) as u32);
                let (a, b) = if col { (v, u) } else { (u, v) };
                lut[index(x, y)] = if dense {
                    DenseMemory(id).lut(a, b)
                } else {
                    SerialMemory(id).lut(a, b)
                };
            }
        }
        let mut now = 0;
        for round in 0..3 {
            for word in 0..16u8 {
                for hop in 0..2u8 {
                    let start = start_tick(word + 16 * u8::from(col), hop, now).unwrap();
                    let value = 0x8123456789abcdefu64
                        .wrapping_mul(u64::from(word) * 2 + u64::from(hop) + 1);
                    let mut read = 0u64;
                    while now < start + 220 {
                        let mut pins = 0u8;
                        for k in 0..3 {
                            let d = now as i64 - (start + 49 * k) as i64;
                            if dense {
                                if (-14..=0).contains(&d) && d % 2 == 0 {
                                    pins |= ((ids[hop as usize] >> (-d / 2)) & 1) << 2;
                                }
                                if d == 0 {
                                    pins |= 1;
                                }
                                if round == 0 {
                                    if d == 2 {
                                        pins |= 4;
                                    }
                                    if (4..=50).contains(&d) && d % 2 == 0 {
                                        let bit = k as i64 * 24 + (d - 4) / 2;
                                        if bit < 64 {
                                            pins |= (((value >> bit) & 1) as u8) << 2;
                                        }
                                    }
                                }
                            } else {
                                if (-16..0).contains(&d) {
                                    pins |= ((ids[hop as usize] >> ((-d - 1) / 2)) & 1) << 4;
                                }
                                if d == 0 && round == 0 {
                                    pins |= 1;
                                }
                                if d == -1 {
                                    pins |= 8;
                                }
                                if round == 0 && (7..54).contains(&d) && d % 2 == 1 {
                                    let bit = k as i64 * 24 + (d - 7) / 2;
                                    if bit < 64 {
                                        pins |= (((value >> bit) & 1) as u8) << 5;
                                    }
                                }
                            }
                            let r = d - if dense { 65 } else { 74 };
                            if (0..48).contains(&r) && r % 2 == 0 {
                                let bit = k as i64 * 24 + r / 2;
                                if bit < 64
                                    && cells[index(if dense { 3 } else { 6 }, 0)]
                                        & if col { 8 } else { 1 }
                                        != 0
                                {
                                    read |= 1 << bit;
                                }
                            }
                        }
                        for y in 0..h {
                            for x in 0..w {
                                let j = y * w + x;
                                let mut i = 0;
                                if y > 0 {
                                    i |= (cells[j - w] & 4) >> 2;
                                }
                                if x + 1 < w {
                                    i |= (cells[j + 1] & 8) >> 2;
                                } else if col && y < 8 {
                                    i |= ((pins >> y) & 1) << 1;
                                }
                                if y + 1 < h {
                                    i |= (cells[j + w] & 1) << 2;
                                } else if !col && x < 8 {
                                    i |= ((pins >> x) & 1) << 2;
                                }
                                if x > 0 {
                                    i |= (cells[j - 1] & 2) << 2;
                                }
                                next[j] = ((lut[j] >> (4 * i)) & 15) as u8;
                            }
                        }
                        std::mem::swap(&mut cells, &mut next);
                        now += 1;
                    }
                    assert_eq!(
                        read,
                        if round == 0 { 0 } else { value },
                        "col={col} hop={hop} word={word} round={round}"
                    );
                }
            }
        }
    }
}
