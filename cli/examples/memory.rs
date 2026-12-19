use ncg22ncg2dlut_core::{binary, memory::Memory};
use std::{
    env,
    fs::File,
    io::{BufWriter, Write},
};

fn main() -> Result<(), String> {
    let args: Vec<_> = env::args_os().skip(1).collect();
    let [size, path] = args.as_slice() else {
        return Err("usage: memory LANES OUTPUT.ncg2dlut".into());
    };
    let mem = size
        .to_str()
        .and_then(|s| s.parse().ok())
        .and_then(Memory::new)
        .ok_or("invalid lane count")?;
    let side = mem.side();
    if u64::from(side).pow(2) * 8 + 64 > 1 << 30 {
        return Err("output exceeds 1 GiB".into());
    }
    let mut out = BufWriter::new(File::create_new(path).map_err(|e| e.to_string())?);
    binary::write_with(
        side,
        side,
        |x, y| mem.lut(x, y),
        |chunk| out.write_all(chunk),
    )
    .map_err(|e| format!("{e:?}"))?;
    out.flush().map_err(|e| e.to_string())?;
    println!(
        "{side}x{side} cells, {} bits, period {} ticks",
        mem.capacity_bits(),
        mem.period()
    );
    Ok(())
}
