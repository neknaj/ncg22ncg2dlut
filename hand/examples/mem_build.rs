//! Build the CPU and its cell memory; print the layout and timing.
//!
//!     MEM_PLACE_ONLY=target/measure/mem_place.txt cargo run --release -p ncg2dlut-hand --example mem_build
use ncg2dlut_hand::asm::uart_boot;
use ncg2dlut_hand::micro::{assemble, microcode};
use ncg2dlut_hand::word::encode;

fn main() {
    let img = encode(&assemble(&microcode()));
    let cpu = ncg2dlut_hand::cpu::build(&img, &uart_boot());
    println!(
        "cpu origin {} host_y0 {} ram_a {:?} ram_d {:?} reg_t0 {} side {:?}",
        cpu.origin, cpu.host_y0, cpu.ram_a, cpu.ram_d, cpu.reg_t0, cpu.side
    );
    let m = ncg2dlut_hand::mem::build(&cpu);
    println!(
        "mem origin {} launch {} base_req {} pol {} t_q0 {} t_par {} t_r {} capture a {} b {}",
        m.origin, m.t_launch, m.base_req, m.pol, m.t_q0, m.t_par, m.t_r, m.capture_a, m.capture_b
    );
    println!(
        "cells: cpu {} controller {} trunk+decoder {} arrays {}",
        cpu.p.g.cells.len(),
        m.cells_ctl,
        m.cells_trunk,
        m.cells_array
    );
    println!("big bounds {:?}", m.big.bounds());
}
