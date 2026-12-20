use ncg2dlut_hand::dptest::{self, State, Uop, reference};

fn load(r: usize, v: u64) -> Uop {
    Uop {
        left: true,
        sel: true,
        prop: true,
        dest: r as u8 + 1,
        src: v,
        ..Uop::default()
    }
}

#[test]
fn datapath_loads_registers() {
    let h = dptest::build(7);
    let vals = [
        0x0123_4567_89ab_cdef,
        0xfedc_ba98_7654_3210,
        42,
        1 << 63,
        0x5555_aaaa_5555_aaaa,
        7,
        !0,
    ];
    let uops: Vec<Uop> = vals.iter().enumerate().map(|(r, &v)| load(r, v)).collect();
    let got = h.run(&uops);
    let mut want = State::default();
    for u in &uops {
        reference(&mut want, u);
    }
    for r in 0..7 {
        println!("r{r}: got {:016x} want {:016x}", got.regs[r], want.regs[r]);
    }
    assert_eq!(got.regs, want.regs);
}

struct Rng(u64);
impl Rng {
    fn next(&mut self) -> u64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        self.0
    }
    fn bit(&mut self) -> bool {
        self.next() & 1 == 1
    }
    fn word(&mut self) -> u64 {
        match self.next() % 6 {
            0 => 0,
            1 => !0,
            2 => self.next() % 70,
            3 => 1 << (self.next() % 64),
            _ => self.next(),
        }
    }
}

fn random_uop(r: &mut Rng) -> Uop {
    let one = |r: &mut Rng| {
        if r.next() % 4 == 0 {
            0
        } else {
            1u8 << (r.next() % 7)
        }
    };
    let alu = [
        (1, 1, 0, 0),
        (1, 1, 1, 1),
        (1, 0, 0, 0),
        (0, 0, 0, 0),
        (0, 0, 1, 0),
        (0, 0, 0, 1),
    ];
    let (sel, prop, cin, yinv) = if r.next() % 4 == 0 {
        (r.bit(), r.bit(), r.bit(), r.bit())
    } else {
        let a = alu[(r.next() % 6) as usize];
        (a.0 == 1, a.1 == 1, a.2 == 1, a.3 == 1)
    };
    let left = r.bit();
    Uop {
        xs: one(r),
        ys: one(r),
        left,
        sra: !left && r.bit(),
        use_sh: r.next() % 3 == 0,
        k: (r.next() % 64) as u32,
        sel,
        prop,
        cin,
        yinv,
        flags: r.bit(),
        dest: (r.next() % 9) as u8,
        src: if r.next() % 3 == 0 { r.word() } else { 0 },
    }
}

#[test]
fn datapath_random_uops() {
    let h = dptest::build(7);
    let mut r = Rng(0x9e37_79b9_7f4a_7c15);
    for trial in 0..12 {
        let mut uops: Vec<Uop> = (0..7).map(|i| load(i, r.word())).collect();
        for _ in 0..6 {
            uops.push(random_uop(&mut r));
        }
        let got = h.run(&uops);
        let mut want = State::default();
        for u in &uops {
            reference(&mut want, u);
        }
        if got != want {
            // Find the first micro-operation that goes wrong.
            for n in 8..=uops.len() {
                let g = h.run(&uops[..n]);
                let mut w = State::default();
                for u in &uops[..n] {
                    reference(&mut w, u);
                }
                if g != w {
                    let mut before = State::default();
                    for u in &uops[..n - 1] {
                        reference(&mut before, u);
                    }
                    println!("before {before:x?}\nuop {:x?}", uops[n - 1]);
                    println!("got  {g:x?}\nwant {w:x?}");
                    break;
                }
            }
            panic!("trial {trial} differs");
        }
    }
}
