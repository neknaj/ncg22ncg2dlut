use ncg2dlut_hand::asm::uart_boot;
use ncg2dlut_hand::micro::{assemble, microcode};
use ncg2dlut_hand::word::*;
fn main() {
    let img = encode(&assemble(&microcode()));
    let cpu = ncg2dlut_hand::cpu::build(&img, &uart_boot());
    let mut names: Vec<String> = (0..DOWN_BITS).map(ncg2dlut_hand::cpu::down_name).collect();
    for n in std::env::args().skip(1) {
        names.push(n);
    }
    for n in names {
        let w: Vec<u32> = cpu.p.sink_links(&n).iter().map(|s| s.2).collect();
        println!("{n}: {w:?}");
    }
}
