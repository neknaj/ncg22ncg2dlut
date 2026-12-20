use ncg22ncg2dlut_core::{
    binary,
    ring_bus::{FoldedBus, RingBus},
};
use std::{
    fs::File,
    io::{BufWriter, Write},
};
fn main() -> Result<(), String> {
    let args: Vec<_> = std::env::args_os().skip(1).collect();
    if args.len() != 4 {
        return Err("usage: bus folded|ring LENGTH BITS OUTPUT.ncg2dlut".into());
    }
    let parse = |i: usize| {
        args[i]
            .to_str()
            .and_then(|s| s.parse::<u32>().ok())
            .ok_or("invalid size")
    };
    let length = parse(1)?;
    let bits = parse(2)?;
    let folded = FoldedBus::new(length, bits);
    let ring = RingBus::new(bits, length);
    let h = match args[0].to_str() {
        Some("folded") if folded.is_some() => bits,
        Some("ring") if ring.is_some() => length,
        _ => return Err("invalid mode or dimensions".into()),
    };
    let mut out = BufWriter::new(File::create_new(&args[3]).map_err(|e| e.to_string())?);
    binary::write_with(
        length,
        h,
        |x, y| {
            if args[0] == "ring" {
                ring.unwrap().lut(x, y)
            } else {
                folded.unwrap().lut(x, y)
            }
        },
        |chunk| out.write_all(chunk),
    )
    .map_err(|e| format!("{e:?}"))?;
    out.flush().map_err(|e| e.to_string())
}
