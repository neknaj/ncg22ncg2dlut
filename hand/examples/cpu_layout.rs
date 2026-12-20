use ncg2dlut_hand::micro::{assemble, microcode};
use ncg2dlut_hand::word::encode;
fn main() {
    let img = encode(&assemble(&microcode()));
    let rom = ncg2dlut_hand::asm::uart_boot();
    let t = std::time::Instant::now();
    let cpu = ncg2dlut_hand::cpu::build(&img, &rom);
    let (x0, y0, x1, y1) = cpu.p.g.bounds();
    println!(
        "routed in {:?}: {} cells, bounds {}x{} = {}",
        t.elapsed(),
        cpu.p.g.cells.len(),
        x1 - x0 + 1,
        y1 - y0 + 1,
        (x1 - x0 + 1) * (y1 - y0 + 1)
    );
    std::fs::write(
        "target/cpu_view.txt",
        cpu.p.debug_view(),
    )
    .unwrap();
    for t in &cpu.taps {
        println!("{t:?}");
    }
}
