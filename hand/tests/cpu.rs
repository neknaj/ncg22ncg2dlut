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
    let o = ncg2dlut_hand::cputest::run(&cpu, &img, &program, 2, 6000)
        .unwrap_or_else(|e| panic!("{e}"));
    assert!(o.halted, "program did not halt");
    // RAM addresses reach the memory as offsets from 0x10000.
    assert_eq!(o.ram.mem.read(0x20), 42);
}

#[test]
#[ignore = "routes the whole CPU; run with --ignored --release"]
fn tx_frames_from_cpu_pins() {
    let img = encode(&assemble(&microcode()));
    let cpu = ncg2dlut_hand::cpu::build(&img, &uart_boot());
    let app = [
        lui(6, 0x200),
        addi(5, 0, 0x141),
        sd(5, 6, 24),
        sd(0, 6, 24),
        0,
    ];
    let out = ncg2dlut_hand::cputest::run(&cpu, &img, &app, 2, 10000).unwrap();
    assert!(out.halted);
    let decoded: Vec<_> = out
        .frames
        .iter()
        .map(|(_, frame)| ncg2dlut_hand::uart_tx::decode(frame))
        .collect();
    assert_eq!(decoded, b"A\0");
    assert_eq!(out.ram.mem.read(0x200018), 0);
}
