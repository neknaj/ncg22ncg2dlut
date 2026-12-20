fn main() {
    for (k, w) in ncg2dlut_hand::asm::uart_boot().iter().enumerate() {
        println!("{k:2} {w:016x}");
    }
}
