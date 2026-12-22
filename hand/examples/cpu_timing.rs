use ncg2dlut_hand::asm::uart_boot;
use ncg2dlut_hand::micro::{assemble, microcode};
use ncg2dlut_hand::word::encode;
fn main() {
    let img = encode(&assemble(&microcode()));
    let c = ncg2dlut_hand::cpu::build(&img, &uart_boot());
    println!("origin {} g0 {} a0 {} host_y0 {} ram_a {:?} ram_d {:?} reg_t0 {} rx_off {}", c.origin, c.g0, c.a0, c.host_y0, c.ram_a, c.ram_d, c.reg_t0, c.rx_off);
    println!("area {:?} bounds {:?} side {:?}", c.p.area, c.p.g.bounds(), c.side);
    for (n, at, d) in &c.host { println!("host {n} {at:?} {d}"); }
}
