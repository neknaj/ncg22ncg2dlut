use ncg22ncg2dlut_core::ring_bus::{FoldedBus, RingBus};

struct Sim {
    w: usize,
    s: usize,
    a: Vec<u8>,
    b: Vec<u8>,
    lut: Vec<(usize, u64)>,
}
impl Sim {
    fn new(w: usize, h: usize, l: impl Fn(u32, u32) -> u64) -> Self {
        let s = w + 2;
        let a = vec![0; s * (h + 2)];
        let mut lut = vec![];
        for y in 0..h {
            for x in 0..w {
                let v = l(x as u32, y as u32);
                if v != 0 {
                    lut.push(((y + 1) * s + x + 1, v));
                }
            }
        }
        Self {
            w,
            s,
            b: a.clone(),
            a,
            lut,
        }
    }
    fn edge(&self, side: usize, x: usize) -> (usize, usize) {
        let s = self.s;
        let w = self.w;
        let i = match side % 4 {
            0 => s + 1 + x,
            1 => s * (1 + x) + w,
            2 => s * (self.a.len() / s - 2) + w - x,
            _ => s * (self.a.len() / s - 2 - x) + 1,
        };
        (i, [i - s, i + 1, i + s, i - 1][side % 4])
    }
    fn put(&mut self, d: usize, x: usize, on: bool) {
        let (_, p) = self.edge(d, x);
        self.a[p] = u8::from(on) << ((d + 2) % 4);
    }
    fn get(&self, d: usize, x: usize) -> bool {
        self.a[self.edge(d, x).0] & (1 << (d % 4)) != 0
    }
    fn step(&mut self) {
        let a = &self.a;
        let s = self.s;
        for &(p, v) in &self.lut {
            let i = ((a[p - s] & 4) >> 2)
                | ((a[p + 1] & 8) >> 2)
                | ((a[p + s] & 1) << 2)
                | ((a[p - 1] & 2) << 2);
            self.b[p] = (v >> (4 * i)) as u8 & 15;
        }
        std::mem::swap(&mut self.a, &mut self.b);
    }
}
#[test]
fn simultaneous_words_on_all_four_edges() {
    let bits = 64;
    let w = 256;
    let bus = RingBus::new(bits, w).unwrap();
    let mut sim = Sim::new(w as usize, w as usize, |x, y| bus.lut(x, y));
    let base = bus.lead();
    for t in 0..=base + w + 5 {
        for d in 0..4 {
            sim.put(d + 1, bits as usize, t < 4);
            for i in 0..bits {
                let p = bus.pin(i).unwrap() as usize;
                let bit = |t: u32| {
                    (t < 4)
                        && ((0x914a_b345_1dfe_8141u64.rotate_left((d * 7) as u32 + t) >> i) & 1
                            != 0)
                };
                sim.put(d, p, bit(t.wrapping_sub(base)));
                assert_eq!(
                    sim.get(d + 1, p),
                    bit(t.wrapping_sub(base + bus.latency())),
                    "t {t} d {d} i {i}"
                );
            }
        }
        sim.step();
    }
}
#[test]
fn same_track_return() {
    for tap in [None, Some(0), Some(15), Some(62)] {
        let bus = FoldedBus::new(64, 64).unwrap();
        let mut g = Sim::new(64, 64, |x, y| bus.lut(x, y));
        let latency = bus.latency(tap.unwrap_or(63)).unwrap();
        for t in 0..200 {
            if let Some(x) = tap {
                g.put(0, x as usize, true)
            }
            for bit in 0..64 {
                let test = |t: u32| (64..68).contains(&t) && ((bit + t).is_multiple_of(3));
                g.put(3, (63 - bit) as usize, test(t));
                assert_eq!(g.get(3, (63 - bit) as usize), test(t.wrapping_sub(latency)));
            }
            g.step();
        }
    }
}
