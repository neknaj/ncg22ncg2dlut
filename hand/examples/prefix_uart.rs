//! Route the whole CPU and run a UART-booted program on the cells against the
//! encoded machine.
use ncg2dlut_hand::asm::*;
use ncg2dlut_hand::micro::{assemble, microcode};
use ncg2dlut_hand::word::encode;

fn main() {
    let mut args = std::env::args().skip(1);
    let mut bytes = std::fs::read(args.next().expect("firmware path")).unwrap();
    let source_path = args.next().expect("source path");
    let src = std::fs::read(&source_path).unwrap();
    let expected = args
        .next()
        .expect("expected integer")
        .parse::<i64>()
        .unwrap();
    let input = args.next().unwrap_or_default();
    assert!(src.len() <= 4096);
    assert!(bytes.ends_with(b"NCPSRCX1"));
    bytes.extend_from_slice(&(src.len() as u64).to_le_bytes());
    bytes.extend(src);
    bytes.resize(bytes.len().next_multiple_of(8), 0);
    let p = assemble(&microcode());
    let img = encode(&p);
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
    let program: Vec<u32> = bytes
        .as_chunks::<4>()
        .0
        .iter()
        .map(|&b| u32::from_le_bytes(b))
        .collect();
    let m = ncg2dlut_hand::testbench::differential_with_input(
        &img,
        &program,
        2,
        5_000_000,
        input.as_bytes(),
    );
    assert!(m.halted, "instruction model timed out");
    let timer = std::time::Instant::now();
    let o = ncg2dlut_hand::cputest::run_with_input(
        &cpu,
        &img,
        &program,
        2,
        m.steps + 100000,
        input.as_bytes(),
    )
    .unwrap();
    assert!(o.halted);
    println!("ticks={} elapsed={:?}", o.ticks, timer.elapsed());
    let tx: Vec<_> = o
        .frames
        .iter()
        .map(|(_, f)| ncg2dlut_hand::uart_tx::decode(f))
        .collect();
    println!(
        "status={} tx={:?}",
        o.ram.mem.read(0x21000),
        String::from_utf8_lossy(&tx)
    );
    assert_eq!(o.ram.mem.read(0x21000), 1);
    assert_eq!(tx, format!("{expected}\n").as_bytes());
    if let Some(path) = args.next() {
        let wave: Vec<u8> = o
            .frames
            .iter()
            .flat_map(|(_, frame)| frame.iter().map(|b| u8::from(*b)))
            .collect();
        std::fs::write(path, wave).unwrap();
    }
}
