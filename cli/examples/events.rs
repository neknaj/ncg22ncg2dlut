//! Experimental synchronous event simulation of generated grids.
use std::{collections::HashMap, env, fs, time::Instant};
struct Grid {
    stride: usize,
    ids: Vec<u16>,
    lut: Vec<u64>,
    state: Vec<u8>,
    dirty: Vec<usize>,
    changes: Vec<(usize, u8)>,
}
impl Grid {
    fn load(w: usize, h: usize, words: impl Iterator<Item = u64>) -> Self {
        let stride = w + 2;
        let n = stride * (h + 2);
        let mut g = Grid {
            stride,
            ids: vec![0; n],
            lut: vec![0],
            state: vec![0; n],
            dirty: vec![],
            changes: vec![],
        };
        let mut palette = HashMap::from([(0u64, 0u16)]);
        for (j, l) in words.enumerate() {
            if l == 0 {
                continue;
            }
            let i = stride + 1 + j + j / w * 2;
            g.ids[i] = *palette.entry(l).or_insert_with(|| {
                let id = u16::try_from(g.lut.len()).expect("palette exceeds 65536");
                g.lut.push(l);
                id
            });
            if l & 15 != 0 {
                g.schedule(i);
            }
        }
        g
    }
    fn schedule(&mut self, i: usize) {
        if self.ids[i] != 0 && self.state[i] & 16 == 0 {
            self.state[i] |= 16;
            self.dirty.push(i);
        }
    }
    fn north(&mut self, x: usize, value: bool) {
        let i = x + 1;
        assert!(i < self.stride - 1);
        if self.state[i] != 4 * value as u8 {
            self.state[i] = 4 * value as u8;
            self.schedule(i + self.stride);
        }
    }
    fn step(&mut self) {
        let w = self.stride;
        for i in self.dirty.drain(..) {
            let s = &mut self.state;
            let a = (s[i - w] & 4) >> 2
                | (s[i + 1] & 8) >> 2
                | (s[i + w] & 1) << 2
                | (s[i - 1] & 2) << 2;
            let v = (self.lut[self.ids[i] as usize] >> (4 * a)) as u8 & 15;
            s[i] &= 15;
            if s[i] != v {
                self.changes.push((i, v));
            }
        }
        while let Some((i, v)) = self.changes.pop() {
            let delta = (self.state[i] ^ v) & 15;
            self.state[i] = (self.state[i] & 16) | v;
            if delta & 1 != 0 {
                self.schedule(i - w);
            }
            if delta & 2 != 0 {
                self.schedule(i + 1);
            }
            if delta & 4 != 0 {
                self.schedule(i + w);
            }
            if delta & 8 != 0 {
                self.schedule(i - 1);
            }
        }
    }
}
fn main() {
    let args: Vec<_> = env::args().collect();
    let file = fs::read(&args[1]).unwrap();
    assert_eq!(&file[..8], b"NCG2DLUT");
    let word = |i| usize::try_from(u64::from_le_bytes(file[i..i + 8].try_into().unwrap())).unwrap();
    let (w, h) = (word(16), word(24));
    assert_eq!(file.len(), 64 + 8 * w * h);
    let now = Instant::now();
    let mut g = Grid::load(
        w,
        h,
        file[64..]
            .as_chunks::<8>()
            .0
            .iter()
            .copied()
            .map(u64::from_le_bytes),
    );
    drop(file);
    println!("{w}x{h} palette={} load={:?}", g.lut.len(), now.elapsed());
    g.north(args[2].parse().unwrap(), true);
    let period: usize = args[3].parse().unwrap();
    for cycle in 0..args[4].parse::<usize>().unwrap() {
        let mut work = 0u64;
        let now = Instant::now();
        for t in 0..period {
            work += g.dirty.len() as u64;
            g.step();
            if cycle == 0 && t == 35 && args.len() > 5 {
                let expected = fs::read(&args[5]).unwrap();
                assert_eq!(expected.len(), g.state.len());
                for (i, b) in expected.iter().enumerate() {
                    assert_eq!(g.state[i] & 15, *b, "cell {i}");
                }
                println!("wasm tick 36 OK");
            }
        }
        let elapsed = now.elapsed();
        println!(
            "cycle={cycle} elapsed={elapsed:?} ns/tick={:.1} updates/tick={:.2}",
            elapsed.as_secs_f64() * 1e9 / period as f64,
            work as f64 / period as f64
        );
    }
}

#[test]
fn sparse_matches_synchronous_updates() {
    let mut seed = 923u64;
    let mut rand = || {
        seed ^= seed << 13;
        seed ^= seed >> 7;
        seed ^= seed << 17;
        seed
    };
    for (width, height) in [(1, 1), (1, 9), (17, 1), (65, 7)] {
        let luts: Vec<_> = (0..width * height).map(|_| rand()).collect();
        let mut g = Grid::load(width, height, luts.iter().copied());
        let w = g.stride;
        let mut a = vec![0u8; g.state.len()];
        for _ in 0..100 {
            for x in 0..width {
                let high = rand() & 1 != 0;
                g.north(x, high);
                a[x + 1] = u8::from(high) * 4;
            }
            let mut b = a.clone();
            for (j, &lut) in luts.iter().enumerate() {
                let i = (j / width + 1) * w + j % width + 1;
                let mut index = 0;
                for (k, neighbor) in [i - w, i + 1, i + w, i - 1].into_iter().enumerate() {
                    index |= ((a[neighbor] >> ((k + 2) % 4)) & 1) << k;
                }
                b[i] = (lut >> (4 * index)) as u8 & 15;
            }
            g.step();
            assert!(g.state.iter().zip(&b).all(|(&x, &y)| x & 15 == y));
            a = b;
        }
    }
}

#[test]
fn parallel_rings_keep_adjacent_words_and_mask_other_banks() {
    use ncg22ncg2dlut_core::{
        compact::pack,
        feed::planar::board::{
            Board,
            system::{Ram, System, circulating},
        },
    };
    for (address, bits, depth, targets) in [
        (5, 4, 16, (0..32).collect::<Vec<usize>>()),
        (12, 2, 4096, vec![0, 1, 2047, 2048, 4095]),
    ] {
        let drive = address + bits + 1;
        let width = drive + bits + 2;
        let b = Board {
            north: (0..width).collect(),
            south: (drive..drive + bits).chain(0..drive).collect(),
            width,
            height: 1,
            luts: vec![pack(|v| (v & 1) << 2); width],
            origins: vec![],
            edges: 0,
            sample: 1,
            commit: 2,
            period: 4,
        };
        let s = circulating(&b, drive, bits, &[Ram { address, bits }], depth).unwrap();
        let mut g = Grid::load(s.width, s.height, s.luts.into_iter());
        let mut mem = vec![0usize; 1 << address];
        let mut response = 0;
        let mask = (1 << bits) - 1;
        for pass in 0..4 {
            for &word in &targets {
                let write = pass % 2 == 0;
                let data = (word * 7 + 1 + (pass / 2) * mask) & mask;
                let input = word | (data << address) | ((write as usize) << (address + bits));
                for j in 0..drive {
                    g.north(System::LEFT + j, input >> j & 1 != 0);
                }
                for t in 0..s.period {
                    if t == s.observe {
                        let mut actual = 0;
                        for j in 0..bits {
                            let pos = g.stride * s.height + 1 + System::LEFT + drive + j;
                            actual |= usize::from(g.state[pos] >> 2 & 1) << j;
                        }
                        assert_eq!(actual, response, "depth {depth} pass {pass} at {word}");
                    }
                    g.step();
                }
                response = mem[word];
                if write {
                    mem[word] = data;
                }
            }
        }
    }
}
