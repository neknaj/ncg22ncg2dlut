use ncg2dlut_hand::asm::*;
use ncg2dlut_hand::ctltest;
use ncg2dlut_hand::micro::{assemble, microcode};
use ncg2dlut_hand::word::encode;

#[test]
fn sequencer_follows_the_machine() {
    let img = encode(&assemble(&microcode()));
    let h = ctltest::build(&img);
    let program = vec![addi(5, 0, 42), lui(6, 0x10), sd(5, 6, 0x20), 0];
    let steps = ctltest::trace(&img, &program, 2, 1200);
    println!("{} steps", steps.len());
    match h.run(&img, &steps) {
        Ok(n) => println!("{n} periods matched"),
        Err(e) => panic!("{e}"),
    }
}
