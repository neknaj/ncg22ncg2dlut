//! Print the words of a 4-input, 64-output combinational ROM function.
#[allow(dead_code)]
#[path = "../src/source.rs"]
mod source;
use ncg22ncg2dlut_core::Wire;
use std::path::Path;

fn main() -> Result<(), String> {
    let path = std::env::args_os()
        .nth(1)
        .ok_or("usage: rom_words PROJECT.toml")?;
    let (_, m) = source::read_project(Path::new(&path))?;
    let n = &m.net;
    for index in 0..16u64 {
        let mut values = vec![false; n.gates.len()];
        let read = |w: Wire, values: &[bool]| match w {
            Wire::Input(i) => (index >> i) & 1 != 0,
            Wire::Gate(g) => values[g],
            Wire::Constant(b) => b,
        };
        // Iterate to a fixed point so gate order does not matter.
        for _ in 0..n.gates.len() + 1 {
            let mut changed = false;
            for (g, gate) in n.gates.iter().enumerate() {
                let v = !(read(gate.left, &values) || read(gate.right, &values));
                if v != values[g] {
                    values[g] = v;
                    changed = true;
                }
            }
            if !changed {
                break;
            }
        }
        let word = n
            .outputs
            .iter()
            .enumerate()
            .fold(0u64, |a, (k, &w)| a | (u64::from(read(w, &values)) << k));
        println!("{index:2} {word:016x}");
    }
    Ok(())
}
