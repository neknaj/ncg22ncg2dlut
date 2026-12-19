use ncg22ncg2dlut_core::{
    binary,
    memory::{BankedMemory, DenseMemory, FixedArray, Memory, PairedMemory, RingMemory},
};
use std::{
    env,
    fs::File,
    io::{BufWriter, Write},
};

fn main() -> Result<(), String> {
    let args: Vec<_> = env::args_os().skip(1).collect();
    let save = |path: &std::ffi::OsString, w, h, lut: &dyn Fn(u32, u32) -> u64| {
        let mut out = BufWriter::new(File::create_new(path).map_err(|e| e.to_string())?);
        binary::write_with(w, h, lut, |chunk| out.write_all(chunk))
            .map_err(|e| format!("{e:?}"))?;
        out.flush().map_err(|e| e.to_string())
    };
    if let [flag, path] = args.as_slice()
        && flag == "--fixed"
    {
        let m = FixedArray::new();
        return save(path, FixedArray::WIDTH, FixedArray::HEIGHT, &|x, y| {
            m.lut(x, y)
        });
    }
    if let [flag, id, path] = args.as_slice()
        && flag != "--aligned"
    {
        let id = id
            .to_str()
            .and_then(|s| s.parse().ok())
            .ok_or("expected decimal ID 0..255")?;
        return match flag.to_str() {
            Some("--paired") => {
                let m = PairedMemory::new(id).ok_or("paired ID must be 0..127")?;
                save(path, PairedMemory::WIDTH, PairedMemory::HEIGHT, &|x, y| {
                    m.lut(x, y)
                })
            }
            Some("--banks") => {
                let m = BankedMemory::new(id);
                save(path, BankedMemory::WIDTH, BankedMemory::HEIGHT, &|x, y| {
                    m.lut(x, y)
                })
            }
            Some("--burst" | "--ring") => {
                let m = if flag == "--burst" {
                    RingMemory::burst(id)
                } else {
                    RingMemory::new(id)
                };
                save(path, RingMemory::SIDE, RingMemory::SIDE, &|x, y| {
                    m.lut(x, y)
                })
            }
            Some("--dense") => save(path, DenseMemory::SIDE, DenseMemory::SIDE, &|x, y| {
                DenseMemory(id).lut(x, y)
            }),
            _ => Err("unknown memory layout".into()),
        };
    }
    let (size, path, aligned) = match args.as_slice() {
        [size, path] => (size, path, false),
        [flag, size, path] if flag == "--aligned" => (size, path, true),
        _ => {
            return Err(
                "usage: memory ([--aligned] LANES | --dense ID | --ring ID | --burst ID | --banks ID | --paired ID | --fixed) OUTPUT.ncg2dlut".into(),
            );
        }
    };
    let mem = size
        .to_str()
        .and_then(|s| s.parse().ok())
        .and_then(Memory::new)
        .ok_or("invalid lane count")?;
    let bus = mem.aligned();
    let side = if aligned { bus.side() } else { mem.side() };
    if u128::from(side).pow(2) * 8 + 64 > 1 << 30 {
        return Err("output exceeds 1 GiB".into());
    }
    let mut out = BufWriter::new(File::create_new(path).map_err(|e| e.to_string())?);
    binary::write_with(
        side,
        side,
        |x, y| {
            if aligned {
                bus.lut(x, y)
            } else {
                mem.lut(x, y)
            }
        },
        |chunk| out.write_all(chunk),
    )
    .map_err(|e| format!("{e:?}"))?;
    out.flush().map_err(|e| e.to_string())?;
    println!(
        "{side}x{side} cells, {} bits, period {} ticks",
        mem.capacity_bits(),
        mem.period()
    );
    if aligned {
        println!("read latency {} ticks", bus.latency())
    }
    Ok(())
}
