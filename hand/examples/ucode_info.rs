use ncg2dlut_hand::micro::{assemble, microcode};
use ncg2dlut_hand::word::encode;
fn main() {
    let prog = assemble(&microcode());
    let img = encode(&prog);
    println!("entry {} = {:#b}", img.entry, img.entry);
    let used: Vec<usize> = (0..prog.rom.len())
        .filter(|&i| prog.rom[i].is_some())
        .collect();
    println!("used {} max {}", used.len(), used.last().unwrap());
    let maxphys = used.iter().map(|&l| l ^ img.entry as usize).max().unwrap();
    println!("max physical with xor {maxphys}");
}
