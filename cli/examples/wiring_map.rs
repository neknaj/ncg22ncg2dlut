//! Export an interactive map of the unoptimized synchronous layout.
#[allow(dead_code)]
#[path = "../src/source.rs"]
mod source;
use ncg22ncg2dlut_core::Wire;
use std::{fs, path::Path};

fn main() -> Result<(), String> {
    let args: Vec<_> = std::env::args_os().skip(1).collect();
    if args.len() != 2 {
        return Err("usage: wiring_map PROJECT.toml MAP.html".into());
    }
    let (_, machine) = source::read_project(Path::new(&args[0]))?;
    let net = &machine.net;
    let layout = net.layout().map_err(|e| format!("{e:?}"))?;
    let n = net.inputs;
    let id = |wire: Wire| match wire {
        Wire::Input(i) => i as i64,
        Wire::Gate(i) => (n + i) as i64,
        Wire::Constant(false) => -1,
        Wire::Constant(true) => -2,
    };
    let gates: Vec<_> = net
        .gates
        .iter()
        .map(|g| [id(g.left), id(g.right)])
        .collect();
    let outputs: Vec<_> = net.outputs.iter().copied().map(id).collect();
    let columns: Vec<_> = (0..n + gates.len())
        .map(|i| {
            layout
                .signal_column(if i < n {
                    Wire::Input(i)
                } else {
                    Wire::Gate(i - n)
                })
                .unwrap_or(0)
        })
        .collect();
    let storage: Vec<_> = machine
        .storage
        .iter()
        .map(|s| {
            [
                s.read.start,
                s.read.end,
                s.drive.start,
                s.drive.end,
                match s.kind {
                    source::Kind::Ram { address_bits } => address_bits,
                    source::Kind::Latch => 0,
                },
            ]
        })
        .collect();
    let values = format!(
        "[{},{},{},{},{},{},{columns:?},{gates:?},{outputs:?},{storage:?}]",
        layout.width(),
        layout.height(),
        n,
        machine.external_inputs,
        machine.external_outputs,
        layout.timing().lut_ticks
    );
    let file = fs::File::create_new(&args[1]).map_err(|e| e.to_string())?;
    use std::io::Write;
    let mut writer = std::io::BufWriter::new(file);
    writer
        .write_all(
            include_str!("wiring_map.html")
                .replace("__NET__", &values)
                .as_bytes(),
        )
        .map_err(|e| e.to_string())?;
    writer.flush().map_err(|e| e.to_string())?;
    println!(
        "{} x {}  NOR {}  storage {}",
        layout.width(),
        layout.height(),
        gates.len(),
        storage.len()
    );
    Ok(())
}
