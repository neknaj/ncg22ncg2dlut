use ncg2dlut_hand::micro::{assemble, microcode};
use ncg2dlut_hand::word::*;
fn main() {
    let img = encode(&assemble(&microcode()));
    let a: Vec<String> = std::env::args().skip(1).collect();
    let w0 = a[0].parse::<usize>().unwrap();
    let names: Vec<&str> = a[1..].iter().map(|s| s.as_str()).collect();
    let mut mask = 0u64;
    for b in 0..DOWN_BITS {
        if names.contains(&ncg2dlut_hand::cpu::down_name(b).as_str()) {
            mask |= 1 << b;
        }
    }
    let dm = (1u64 << DOWN_BITS) - 1;
    let want = (img.words[w0] & dm) ^ mask;
    for (i, &w) in img.words.iter().enumerate() {
        if w & dm == want {
            println!("candidate slot {i} = {i:#b}");
        }
    }
    for s in 0..8usize {
        let d = (img.words[s] ^ img.words[w0]) & dm;
        let n: Vec<String> = (0..DOWN_BITS)
            .filter(|b| d >> b & 1 == 1)
            .map(ncg2dlut_hand::cpu::down_name)
            .collect();
        println!("slot {s} vs {w0}: {n:?}");
    }
    for s in [0usize, w0] {
        let w = img.words[s];
        println!(
            "slot {s}: next {:#b} dop {} df3 {} bz {} brv {} bc {} blt {}",
            field(w, NEXT, 9),
            field(w, DOP, 1),
            field(w, DF3, 1),
            field(w, BZ, 1),
            field(w, BRV, 1),
            field(w, BC, 1),
            field(w, BLT, 1)
        );
    }
}
#[allow(dead_code)]
fn unused() {}
