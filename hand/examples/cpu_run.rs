//! Route the whole CPU and run a UART-booted program on the cells against the
//! encoded machine.
use ncg2dlut_hand::asm::*;
use ncg2dlut_hand::micro::{assemble, microcode};
use ncg2dlut_hand::word::encode;

fn main() {
    let img = encode(&assemble(&microcode()));
    let rom = uart_boot();
    let t = std::time::Instant::now();
    let cpu = ncg2dlut_hand::cpu::build(&img, &rom);
    let (x0, y0, x1, y1) = cpu.p.g.bounds();
    println!(
        "routed in {:?}: bounds {}x{} = {}",
        t.elapsed(),
        x1 - x0 + 1,
        y1 - y0 + 1,
        (x1 - x0 + 1) * (y1 - y0 + 1)
    );
    let program = vec![addi(5, 0, 42), lui(6, 0x10), sd(5, 6, 0x20), 0];
    let t = std::time::Instant::now();
    match ncg2dlut_hand::cputest::run(&cpu, &img, &program, 2, 6000) {
        Ok(o) => println!(
            "{} periods matched in {:?}, {} commits, halted {}",
            o.periods,
            t.elapsed(),
            o.commits.len(),
            o.halted
        ),
        Err(e) => panic!("{e}"),
    }
}
