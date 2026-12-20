use ncg2dlut_hand::asm::*;
use ncg2dlut_hand::ctltest;
use ncg2dlut_hand::micro::{assemble, microcode};
use ncg2dlut_hand::word::*;
fn main() {
    let prog = assemble(&microcode());
    let img = encode(&prog);
    let program = vec![addi(5, 0, 42), lui(6, 0x10), sd(5, 6, 0x20), 0];
    let steps = ctltest::trace(&img, &program, 2, 20);
    for (i, s) in steps.iter().enumerate() {
        let w = img.words[s.upc as usize];
        println!(
            "{i}: upc {} next {} nextfield {} dop {} df3 {} bz {} brv {} bc {} blt {} {:?} label {:?}",
            s.upc,
            s.next,
            field(w, NEXT, 9),
            field(w, DOP, 1),
            field(w, DF3, 1),
            field(w, BZ, 1),
            field(w, BRV, 1),
            field(w, BC, 1),
            field(w, BLT, 1),
            (s.z, s.c, s.n, s.rv, s.idx, s.f3),
            prog.rom[s.upc as usize]
                .as_ref()
                .and_then(|p| p.label.clone())
        );
    }
}
