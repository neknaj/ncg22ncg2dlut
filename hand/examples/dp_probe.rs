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

fn main() {
    let h = dptest::build(7);
    let a = 0x19u64;
    let b = 0x8000_0000_0000_0000u64;
    let cases: Vec<(&str, Uop)> = vec![
        (
            "sll28 add",
            Uop {
                xs: 1,
                ys: 2,
                left: true,
                k: 28,
                sel: true,
                prop: true,
                dest: 3,
                ..Uop::default()
            },
        ),
        (
            "sll28 sub",
            Uop {
                xs: 1,
                ys: 2,
                left: true,
                k: 28,
                sel: true,
                prop: true,
                cin: true,
                yinv: true,
                dest: 3,
                ..Uop::default()
            },
        ),
        (
            "sll0 sub",
            Uop {
                xs: 1,
                ys: 2,
                left: true,
                k: 0,
                sel: true,
                prop: true,
                cin: true,
                yinv: true,
                dest: 3,
                ..Uop::default()
            },
        ),
        (
            "x only sub",
            Uop {
                xs: 1,
                ys: 0,
                left: true,
                k: 0,
                sel: true,
                prop: true,
                cin: true,
                yinv: true,
                dest: 3,
                ..Uop::default()
            },
        ),
        (
            "y only sub",
            Uop {
                xs: 0,
                ys: 2,
                left: true,
                k: 0,
                sel: true,
                prop: true,
                cin: true,
                yinv: true,
                dest: 3,
                ..Uop::default()
            },
        ),
        (
            "xor",
            Uop {
                xs: 1,
                ys: 2,
                left: true,
                sel: true,
                dest: 3,
                ..Uop::default()
            },
        ),
        (
            "and",
            Uop {
                xs: 1,
                ys: 2,
                left: true,
                dest: 3,
                ..Uop::default()
            },
        ),
        (
            "or",
            Uop {
                xs: 1,
                ys: 2,
                left: true,
                cin: true,
                dest: 3,
                ..Uop::default()
            },
        ),
        (
            "srl 4 (k=60)",
            Uop {
                xs: 1,
                ys: 0,
                left: false,
                k: 60,
                sel: true,
                prop: true,
                dest: 3,
                ..Uop::default()
            },
        ),
    ];
    for (name, u) in cases {
        let uops = vec![load(0, a), load(1, b), u];
        let got = h.run(&uops);
        let mut want = State::default();
        for x in &uops {
            reference(&mut want, x);
        }
        println!(
            "{name:14} got {:016x} want {:016x} flags got {:?} want {:?} {}",
            got.regs[2],
            want.regs[2],
            (got.z, got.c, got.n),
            (want.z, want.c, want.n),
            if got == want { "ok" } else { "BAD" }
        );
    }
}
