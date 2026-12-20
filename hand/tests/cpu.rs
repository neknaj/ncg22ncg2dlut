use ncg2dlut_hand::asm::*;
use ncg2dlut_hand::micro::{assemble, microcode};
use ncg2dlut_hand::word::encode;

/// The routed cells boot a program over the UART and run it in lockstep with
/// the encoded machine.
#[test]
#[ignore = "routes the whole CPU; run with --ignored --release"]
fn cpu_boots_and_runs_in_cells() {
    let img = encode(&assemble(&microcode()));
    let cpu = ncg2dlut_hand::cpu::build(&img, &uart_boot());
    let program = vec![addi(5, 0, 42), lui(6, 0x10), sd(5, 6, 0x20), 0];
    let o = ncg2dlut_hand::cputest::run(&cpu, &img, &program, 2, 1200)
        .unwrap_or_else(|e| panic!("{e}"));
    assert!(o.halted, "program did not halt");
    assert_eq!(o.ram.mem.read(0x10020), 42);
}
