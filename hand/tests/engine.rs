use ncg2dlut_hand::asm::*;
use ncg2dlut_hand::micro::{assemble, microcode};
use ncg2dlut_hand::testbench::{Rng, differential, random_program};
use ncg2dlut_hand::word::encode;

#[test]
fn microprogram_fits() {
    let p = assemble(&microcode());
    let used = p.rom.iter().filter(|e| e.is_some()).count();
    let top = p.rom.iter().rposition(|e| e.is_some()).unwrap();
    println!("micro-ops used {used}, highest address {top}");
    assert!(top < ncg2dlut_hand::word::SLOTS);
    let img = encode(&p);
    println!("constants {:x?}", img.consts);
}

#[test]
fn uart_boot_small_app() {
    let p = encode(&assemble(&microcode()));
    // addi a0, zero, 42; lui a1, 0x10; sd a0, 32(a1); illegal
    let app = [addi(10, 0, 42), lui(11, 0x10), sd(10, 11, 32), 0];
    let run = differential(&p, &app, 2, 2_000_000);
    assert!(run.halted);
    assert_eq!(run.commits.last(), Some(&0x10008));
    println!("{} retirements, {} micro-ops", run.commits.len(), run.steps);
}

#[test]
fn random_programs_match_iss() {
    let p = encode(&assemble(&microcode()));
    let mut rng = Rng(0x9e37_79b9_7f4a_7c15);
    let mut retired = 0;
    for case in 0..300 {
        let prog = random_program(&mut rng, 40);
        let latency = 1 + (case % 4);
        let run = differential(&p, &prog, latency, 50_000_000);
        assert!(run.halted, "case {case} did not halt");
        retired += run.commits.len();
    }
    println!("retired {retired}");
}

#[test]
fn only_full_word_store_reaches_tx() {
    let img = encode(&assemble(&microcode()));
    for op in [
        sd(5, 6, 24),
        store(0, 5, 6, 24),
        store(1, 5, 6, 24),
        store(2, 5, 6, 24),
        sd(5, 6, 25),
        sd(5, 6, 32),
        ld(5, 6, 24),
    ] {
        let app = [addi(5, 0, 0x141), lui(6, 0x200), op, 0];
        let run = differential(&img, &app, 2, 10000);
        assert!(run.halted);
        assert_eq!(
            run.commits.last().copied(),
            Some(if op == sd(5, 6, 24) { 0x10008 } else { 0x10004 })
        );
    }
}
