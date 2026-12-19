use ncg22ncg2dlut_core::memory::{Bank, Memory};

#[test]
fn overlapping_writes_and_reads() {
    for lanes in [1, 2, 3, 8, 64] {
        let mem = Memory::new(lanes).unwrap();
        let p = mem.period();
        let side = mem.side() as usize;
        let stride = side + 2;
        let mut curr = vec![0u8; stride * stride];
        let mut next = curr.clone();
        let mut grid = Vec::new();
        for y in 0..side {
            for x in 0..side {
                grid.push(((y + 1) * stride + x + 1, mem.lut(x as u32, y as u32)));
            }
        }
        let mut expected = vec![false; mem.capacity_bits() as usize];
        let write = |k: u32, b: u32| k < p || (k < 3 * p && (k + b).is_multiple_of(3));
        let data = |k: u32, b: u32, i: u32| {
            let seed = (k + 1) * 743 + b * 329 + i * 137;
            seed.wrapping_mul(0x9e3779b9).count_ones() % 2 == 1
        };
        for t in 0..5 * p + lanes {
            curr[1] = 4 * u8::from(write(t, 0));
            curr[stride] = 2 * u8::from(write(t, 1));
            for i in 0..lanes {
                let Some(k) = t.checked_sub(i + 1) else {
                    continue;
                };
                assert_eq!(mem.data_phase(k % p, i), Some(t % p));
                curr[(i + 2) as usize * stride] = 2 * u8::from(data(k, 0, i));
                curr[(i + 2) as usize] = 4 * u8::from(data(k, 1, i));
            }
            for &(j, lut) in &grid {
                let input = ((curr[j - stride] & 4) >> 2)
                    | ((curr[j + 1] & 8) >> 2)
                    | ((curr[j + stride] & 1) << 2)
                    | ((curr[j - 1] & 2) << 2);
                next[j] = ((lut >> (4 * input)) & 15) as u8;
            }
            std::mem::swap(&mut curr, &mut next);
            for (b, bank) in [(0, Bank::Rows), (1, Bank::Columns)] {
                for i in 0..lanes {
                    let Some(k) = t.checked_sub(i + 1) else {
                        continue;
                    };
                    let (x, y, mask) = mem.port(bank, i).unwrap();
                    let actual = curr[(y + 1) as usize * stride + (x + 1) as usize] & mask != 0;
                    let j = ((b * p + k % p) * lanes + i) as usize;
                    assert_eq!(
                        actual, expected[j],
                        "t={t} width={lanes} bank={bank:?} bit={i}"
                    );
                    if write(k, b) {
                        expected[j] = data(k, b, i)
                    }
                }
            }
        }
    }
}

#[test]
fn invalid_ports() {
    assert!(Memory::new(0).is_none());
    let m = Memory::new(64).unwrap();
    assert_eq!(m.capacity_bits(), 16384);
    assert_eq!(m.port(Bank::Rows, 64), None);
    assert_eq!(m.data_phase(128, 0), None);
    assert_eq!(m.data_phase(0, 64), None);
}
