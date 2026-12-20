//! Parallel bit lanes. Each stage conditionally overwrites the running result
//! with an arbitrary binary function of the two retained operands.
use ncg22ncg2dlut_core::binary;
use std::io::Write;

fn pack(f: impl Fn(u64, u64, u64, u64) -> u64) -> u64 {
    (0..16).fold(0, |t, i| {
        t | (f(i & 1, i >> 1 & 1, i >> 2 & 1, i >> 3 & 1) << (4 * i))
    })
}

fn stages(bits: usize, functions: &[u8]) -> Vec<u64> {
    let mut grid = Vec::new();
    for (j, &function) in functions.iter().enumerate() {
        // A and B fork into the center. The enable arrives from below.
        let apply = pack(|prior, b, enable, a| {
            let f = (u64::from(function) >> (a + 2 * b)) & 1;
            if enable == 1 {
                4 * f
            } else if j == 0 {
                0
            } else {
                4 * prior
            }
        });
        let logic = [pack(|a, _, _, _| 6 * a), apply, pack(|b, _, _, _| 12 * b)];
        let mut bus = [pack(|data, _, _, enable| 4 * data + 2 * enable); 3];
        bus[1] = pack(|data, _, _, enable| 4 * data + 3 * enable);
        for row in [logic, bus] {
            for _ in 0..bits {
                grid.extend(row);
            }
        }
    }
    grid
}

const FUNCTIONS: [u8; 3] = [0b1110, 0b1000, 0b0110];

fn arithmetic(bits: usize) -> Vec<u64> {
    let mut grid = stages(bits, &FUNCTIONS);
    let vertical = pack(|_, _, d, _| d);
    let cross = pack(|_, _, d, l| d + 2 * l);
    for row in 0..5 {
        for bit in 0..bits {
            let cells = match row {
                // A and B enter the adder. Preserve the old result on the left.
                0 => [
                    pack(|a, prior, _, _| 2 * a + 4 * prior),
                    pack(|prior, b, cin, a| {
                        8 * prior + 4 * (a ^ b ^ cin) + 2 * ((a + b + cin) >> 1)
                    }),
                    pack(|b, _, sub, carry| 8 * (b ^ sub) + 4 * carry),
                ],
                // Propagate carry from the previous triplet, using SUB for C0.
                1 => [
                    pack(|prior, _, sub, cin| 4 * prior + 2 * if bit == 0 { sub } else { cin }),
                    pack(|sum, _, _, cin| 4 * sum + cin),
                    pack(|carry, _, sub, _| 2 * carry + sub),
                ],
                2 => [
                    pack(|prior, _, sub, _| 2 * prior + sub),
                    pack(|sum, _, enable, prior| 4 * if enable != 0 { sum } else { prior }),
                    vertical,
                ],
                // Independent horizontal ADD and SUB signals. SUB also enables the sum.
                3 => [
                    cross,
                    pack(|result, _, sub, add| 4 * result + 2 * add + (add | sub)),
                    cross,
                ],
                _ => [
                    pack(|_, _, _, sub| 3 * sub),
                    pack(|result, _, _, sub| 4 * result + 3 * sub),
                    pack(|_, _, _, sub| 3 * sub),
                ],
            };
            grid.extend(cells);
        }
    }
    grid
}
// The left column carries the southbound result at the bottom edge and
// independent northbound data throughout. Feed C0 from the right using
// the reverse direction of the carry chain.
fn duplex(bits: usize) -> Vec<u64> {
    let mut grid = arithmetic(bits);
    let w = 3 * bits;
    grid[7 * w] = pack(|prior, _, _, _| 4 * prior);
    grid[7 * w + 1] = pack(|sum, sub, _, _| 4 * sum + sub);
    grid[7 * w + 2] = pack(|carry, _, sub, _| 2 * carry + sub + 8 * sub);
    for x in (0..w).step_by(3) {
        grid[8 * w + x] = pack(|prior, _, _, _| 2 * prior);
        grid[9 * w + x] = pack(|_, _, _, add| 2 * add);
        grid[10 * w + x] = pack(|_, result, _, sub| 4 * result + 2 * sub);
        grid[10 * w + x + 1] = pack(|result, _, _, sub| 8 * result + 3 * sub);
        for i in (x..grid.len()).step_by(w) {
            debug_assert_eq!(grid[i] & 0x1111111111111111, 0);
            grid[i] |= pack(|_, _, back, _| back);
        }
    }
    grid
}
fn main() {
    let grid = if std::env::args_os().nth(2).as_deref() == Some(std::ffi::OsStr::new("--duplex")) {
        duplex(64)
    } else {
        arithmetic(64)
    };
    let mut file =
        std::fs::File::create_new(std::env::args_os().nth(1).expect("output file")).unwrap();
    binary::write_with(
        192,
        11,
        |x, y| grid[(192 * y + x) as usize],
        |bytes| file.write_all(bytes),
    )
    .unwrap();
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn priority_and_immediate_operand() {
        let grid = stages(64, &FUNCTIONS);
        // Exercise combinations of A, register, immediate,
        // and immediate mode, repeated across the width.
        for mask in 0..8 {
            let mut now = vec![15usize; grid.len()];
            let mut next = now.clone();
            let flags = [mask & 1 != 0, mask & 2 != 0, mask & 4 != 0];
            for _ in 0..197 {
                for (i, &lut) in grid.iter().enumerate() {
                    let x = i % 192;
                    let y = i / 192;
                    let lane = x / 3;
                    let operand = if lane & 8 != 0 {
                        lane >> 2 & 1
                    } else {
                        lane >> 1 & 1
                    };
                    let u = if y == 0 {
                        [lane & 1, 0, operand][x % 3]
                    } else {
                        now[i - 192] >> 2 & 1
                    };
                    let r = if x == 191 { 0 } else { now[i + 1] >> 3 & 1 };
                    let d = if y == 5 { 0 } else { now[i + 192] & 1 };
                    let l = if x == 0 {
                        usize::from(y % 2 == 1 && flags[y / 2])
                    } else {
                        now[i - 1] >> 1 & 1
                    };
                    next[i] = (lut >> (4 * (u + 2 * r + 4 * d + 8 * l))) as usize & 15;
                }
                std::mem::swap(&mut now, &mut next);
            }
            for lane in 0..64 {
                let a = lane & 1;
                let b = if lane & 8 != 0 {
                    lane >> 2 & 1
                } else {
                    lane >> 1 & 1
                };
                let expected = if flags[2] {
                    a ^ b
                } else if flags[1] {
                    a & b
                } else if flags[0] {
                    a | b
                } else {
                    0
                };
                if !flags[2] || lane & 8 != 0 {
                    let original = if flags[2] {
                        a ^ (lane >> 2 & 1)
                    } else if flags[1] {
                        a & b
                    } else if flags[0] {
                        a | b
                    } else {
                        0
                    };
                    assert_eq!(expected, original);
                }
                assert_eq!(now[5 * 192 + 3 * lane + 1] >> 2 & 1, expected);
            }
        }
    }

    #[test]
    fn add_sub_and_bypass() {
        check_arithmetic(arithmetic(64), false);
    }
    #[test]
    fn add_sub_and_return_bus() {
        check_arithmetic(duplex(64), true);
    }
    fn check_arithmetic(grid: Vec<u64>, paired: bool) {
        assert_eq!(grid.len(), 192 * 11);
        let mut now = vec![15usize; grid.len()];
        let mut next = now.clone();
        for (a, b) in [
            (3u64, 5u64),
            (u64::MAX, 1),
            (0, 0),
            (0, 1),
            (1 << 63, 1 << 63),
            (0x733fc783a894121e, 0x33290fa0dc341921),
        ] {
            for mask in 0..32 {
                let back = |t: u32| 0x5b3a_7401_c261_9e8du64.rotate_left(t) ^ u64::from(t);
                for t in 0..if paired { 328 } else { 327 } {
                    for (i, &lut) in grid.iter().enumerate() {
                        let x = i % 192;
                        let u = if i < 192 {
                            usize::from((([a, 0, b][x % 3] >> (x / 3)) & 1) != 0)
                        } else {
                            now[i - 192] >> 2 & 1
                        };
                        let r = if x == 191 { 0 } else { now[i + 1] >> 3 & 1 };
                        let d = if i >= 1920 {
                            usize::from(paired && x % 3 == 0 && ((back(t) >> (x / 3)) & 1) != 0)
                        } else {
                            now[i + 192] & 1
                        };
                        let l = if x == 0 {
                            usize::from(mask & [0, 1, 0, 2, 0, 4, 0, 0, 0, 8, 16][i / 192] != 0)
                        } else {
                            now[i - 1] >> 1 & 1
                        };
                        next[i] = (lut >> (4 * (u + 2 * r + 4 * d + 8 * l))) as usize & 15;
                    }
                    std::mem::swap(&mut now, &mut next);
                    if paired && t >= 10 {
                        let returned =
                            (0..64).fold(0u64, |v, k| v | (((now[3 * k] & 1) as u64) << k));
                        assert_eq!(returned, back(t - 10));
                    }
                }
                let result = (0..64).fold(0u64, |v, k| {
                    v | (((now[1920 + usize::from(!paired) + 3 * k] >> 2 & 1) as u64) << k)
                });
                let (result_arith, carry) = if mask & 16 != 0 {
                    (a.wrapping_sub(b), a >= b)
                } else {
                    a.overflowing_add(b)
                };
                let expected = if mask & 24 != 0 {
                    result_arith
                } else if mask & 4 != 0 {
                    a ^ b
                } else if mask & 2 != 0 {
                    a & b
                } else if mask & 1 != 0 {
                    a | b
                } else {
                    0
                };
                assert_eq!(result, expected);
                assert_eq!(now[8 * 192 - 1] & 2 != 0, carry);
            }
        }
    }
}
