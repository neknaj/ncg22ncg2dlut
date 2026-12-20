use ncg22ncg2dlut_core::{binary, memory::RegisterBus};
use std::{
    fs::File,
    io::{BufWriter, Write},
};
fn main() -> Result<(), String> {
    let args: Vec<_> = std::env::args_os().skip(1).collect();
    if args.len() != 2 {
        return Err("usage: register_bus PAIRS OUTPUT.ncg2dlut".into());
    }
    let m = args[0]
        .to_str()
        .and_then(|s| s.parse().ok())
        .and_then(RegisterBus::new)
        .ok_or("expected a positive pair count")?;
    let mut out = BufWriter::new(File::create_new(&args[1]).map_err(|e| e.to_string())?);
    binary::write_with(
        m.width(),
        RegisterBus::HEIGHT,
        |x, y| m.lut(x, y),
        |part| out.write_all(part),
    )
    .map_err(|e| format!("{e:?}"))?;
    out.flush().map_err(|e| e.to_string())
}
