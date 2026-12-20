//! Materialize the serial RAM devices of a clocked NCG2 project.
#[allow(dead_code)]
#[path = "../src/source.rs"]
mod source;
use ncg22ncg2dlut_core::{binary, memory::SerialArray};
use std::{
    fs,
    io::{BufWriter, Write},
    path::Path,
};
fn main() -> Result<(), String> {
    let args: Vec<_> = std::env::args_os().skip(1).collect();
    if args.len() != 2 {
        return Err("usage: ram_tiles PROJECT.toml DIRECTORY".into());
    }
    let (_, machine) = source::read_project(Path::new(&args[0]))?;
    let dir = Path::new(&args[1]);
    fs::create_dir_all(dir).map_err(|e| e.to_string())?;
    for (i, s) in machine.storage.iter().enumerate() {
        let source::Kind::Ram { address_bits } = s.kind else {
            continue;
        };
        let a = SerialArray::for_ram(address_bits, s.read.len())
            .ok_or_else(|| format!("unsupported RAM #{i}"))?;
        let file = fs::File::create_new(dir.join(format!("ram-{i}.ncg2dlut")))
            .map_err(|e| e.to_string())?;
        let mut out = BufWriter::new(file);
        binary::write_with(
            a.width(),
            a.height(),
            |x, y| a.lut(x, y),
            |s| out.write_all(s),
        )
        .map_err(|e| format!("{e:?}"))?;
        out.flush().map_err(|e| e.to_string())?;
        println!(
            "#{i} {} words {} x {}",
            1u64 << address_bits,
            a.width(),
            a.height()
        );
    }
    Ok(())
}
