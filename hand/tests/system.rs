use ncg2dlut_hand::asm::*;
use ncg2dlut_hand::mem;
use ncg2dlut_hand::memtest;
use ncg2dlut_hand::micro::{assemble, microcode};
use ncg2dlut_hand::word::encode;

/// The CPU, the cell RAM and register file, the UART receiver and the UART
/// transmitter all run in cells. The host only drives the receive line and
/// reads the transmit line.
#[test]
#[ignore = "routes the whole system; run with --ignored --release"]
fn whole_system_runs_from_cells() {
    let img = encode(&assemble(&microcode()));
    let cpu = ncg2dlut_hand::cpu::build(&img, &uart_boot());
    let m = mem::build(&cpu);

    let store = [addi(5, 0, 42), lui(6, 0x10), sd(5, 6, 0x20), ld(7, 6, 0x20), 0];
    let o = memtest::run(&cpu, &m, &img, &store, 20_000, &[]).unwrap_or_else(|e| panic!("{e}"));
    assert!(o.halted, "store program did not halt");
    assert_eq!(o.port.mem.read(ncg2dlut_hand::testbench::ram_address(0x20)), 42);

    let tx = [lui(6, 0x200), addi(5, 0, 0x141), sd(5, 6, 24), sd(0, 6, 24), 0];
    let o = memtest::run(&cpu, &m, &img, &tx, 20_000, &[]).unwrap_or_else(|e| panic!("{e}"));
    assert!(o.halted, "tx program did not halt");
    assert_eq!(o.tx, b"A\0");

    let echo = [
        lui(6, 0x200),
        ld(5, 6, 0),
        andi(5, 5, 1),
        beq(5, 0, -8),
        ld(5, 6, 8),
        sd(5, 6, 16),
        sd(5, 6, 24),
        0,
    ];
    let o = memtest::run(&cpu, &m, &img, &echo, 20_000, b"A").unwrap_or_else(|e| panic!("{e}"));
    assert!(o.halted, "echo program did not halt");
    assert_eq!(o.tx, b"A");
}
