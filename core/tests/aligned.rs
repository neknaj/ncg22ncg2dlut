use ncg22ncg2dlut_core::memory::{Bank, Memory};

#[test]
fn word_stream() {
    for l in [1u32, 2, 3, 4, 7, 8, 16, 64] {
        let m = Memory::new(l).unwrap().aligned();
        let p = m.period();
        let s = m.side() as usize + 2;
        let mut a = vec![0u8; s * s];
        let mut b = a.clone();
        let mut grid = Vec::new();
        for y in 0..m.side() {
            for x in 0..m.side() {
                let lut = m.lut(x, y);
                if lut != 0 {
                    grid.push(((y as usize + 1) * s + x as usize + 1, lut));
                }
            }
        }
        let mut ram = vec![[0u64; 2]; p as usize];
        let mut expected = Vec::new();
        let latency = u32::try_from(m.latency()).unwrap();
        for t in 0..4 * p + latency {
            let addr = (t % p) as usize;
            expected.push(ram[addr]);
            for (j, bank) in [Bank::Rows, Bank::Columns].into_iter().enumerate() {
                let we = t < p || (t < 3 * p && (t + j as u32).is_multiple_of(3));
                let word = (u64::from(t) + 1 + 577 * j as u64).wrapping_mul(0x9e3779b97f4a7c15);
                let (x, y, _) = m.enable_port(bank);
                a[(y as usize + 1) * s + x as usize + 1 - if j == 0 { s } else { 1 }] =
                    if we { if j == 0 { 4 } else { 2 } } else { 0 };
                if we {
                    ram[addr][j] = word;
                }
                for i in 0..l {
                    let (x, y, _) = m.write_port(bank, i).unwrap();
                    a[(y as usize + 1) * s + x as usize + 1 - if j == 0 { 1 } else { s }] =
                        ((word >> i) & 1) as u8 * if j == 0 { 2 } else { 4 };
                    if t >= latency {
                        let (x, y, mask) = m.read_port(bank, i).unwrap();
                        assert_eq!(
                            a[(y as usize + 1) * s + x as usize + 1] & mask != 0,
                            (expected[(t - latency) as usize][j] >> i) & 1 != 0,
                            "l={l} t={t} {bank:?} bit={i}"
                        );
                    }
                }
            }
            for &(i, lut) in &grid {
                let v = (a[i - s] & 4) >> 2
                    | (a[i + 1] & 8) >> 2
                    | (a[i + s] & 1) << 2
                    | (a[i - 1] & 2) << 2;
                b[i] = ((lut >> (4 * v)) & 15) as u8;
            }
            core::mem::swap(&mut a, &mut b);
        }
        assert_eq!(m.next_issue(p as u64 - 1, 0), Some(p as u64));
        assert_eq!(m.next_issue(0, p), None);
        assert_eq!(m.next_issue(u64::MAX, 0), None);
        assert!(m.write_port(Bank::Rows, l).is_none());
        assert!(m.read_port(Bank::Columns, l).is_none());
    }
}
