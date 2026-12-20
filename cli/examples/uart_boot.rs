//! Exercise the reduced synchronous graph before physical placement.
#[allow(dead_code)]
#[path = "../src/source.rs"]
mod source;
use ncg22ncg2dlut_core::{Wire, reduce::for_layout};
use std::path::Path;
const PROBE: u64 = 0x10020;

fn word(bits: &[bool]) -> u64 {
    bits.iter().rev().fold(0, |a, &b| a * 2 + b as u64)
}
fn main() -> Result<(), String> {
    let path = std::env::args_os()
        .nth(1)
        .ok_or("usage: uart_boot uart-boot.toml")?;
    let (entry, m) = source::read_project(Path::new(&path))?;
    if entry != "::rv64::uart-system" || (m.external_inputs, m.external_outputs) != (65, 197) {
        return Err("expected uart-system (65 inputs, 197 outputs)".into());
    }
    let n = for_layout(&m.net).map_err(|e| format!("{e:?}"))?;
    let end = n.inputs + n.gates.len();
    let index = |w| match w {
        Wire::Input(i) => i,
        Wire::Gate(i) => n.inputs + i,
        Wire::Constant(b) => end + b as usize,
    };
    let gates: Vec<_> = n
        .gates
        .iter()
        .map(|g| (index(g.left), index(g.right)))
        .collect();
    let pins: Vec<_> = n.outputs.iter().copied().map(index).collect();
    let mut state = vec![false; end + 2];
    state[end + 1] = true;
    for bit in 0..64 {
        state[bit + 1] = (PROBE >> bit) & 1 != 0;
    }
    let mut next = state.clone();
    let mut ram = Vec::new();
    for s in &m.storage {
        let len = match s.kind {
            source::Kind::Latch => 0,
            source::Kind::Ram { address_bits } => s
                .read
                .len()
                .checked_shl(address_bits as u32)
                .filter(|&x| x <= 1 << 24)
                .ok_or("RAM size")?,
        };
        ram.push(vec![false; len]);
    }
    let mut writes = Vec::new();
    let mut last = 0;
    let mut stable = 0;
    let mut ticks = 0;
    let mut tick = |rx: bool| {
        ticks += 1;
        state[0] = rx;
        next[0] = rx;
        for (out, &(a, b)) in next[n.inputs..end].iter_mut().zip(&gates) {
            *out = !(state[a] || state[b]);
        }
        // All devices sample the same pre-tick snapshot. RAM reads precede writes.
        for (s, mem) in m.storage.iter().zip(&mut ram) {
            let drive = &pins[s.drive.clone()];
            let enabled = state[drive[drive.len() - 1]];
            let out = &mut next[s.read.clone()];
            if mem.is_empty() {
                if enabled {
                    for (dst, &i) in out.iter_mut().zip(drive) {
                        *dst = state[i];
                    }
                } else {
                    out.copy_from_slice(&state[s.read.clone()]);
                }
            } else {
                let (addr, data) = drive.split_at(drive.len() - 1 - out.len());
                let start =
                    addr.iter().rev().fold(0, |a, &i| 2 * a + state[i] as usize) * out.len();
                let row = &mut mem[start..start + out.len()];
                out.copy_from_slice(row);
                if enabled {
                    for (dst, &i) in row.iter_mut().zip(data) {
                        *dst = state[i];
                    }
                }
            }
        }
        std::mem::swap(&mut state, &mut next);
        let y: [bool; 197] = std::array::from_fn(|i| state[pins[i]]);
        let pc = word(&y[..64]);
        let address = word(&y[64..128]);
        stable = if address == last { stable + 1 } else { 1 };
        last = address;
        assert!(
            !y[193] && !y[195],
            "UART error or CPU stopped at tick {ticks}, pc={pc:#x}"
        );
        if y[196] {
            assert!(stable >= 32);
            writes.push(address);
            println!("{ticks} write {address:#x}");
        }
        (
            y[192],
            pc == 0x1000c && address == PROBE && stable >= 52 && word(&y[128..192]) == 42,
        )
    };
    for _ in 0..16 {
        tick(true);
    }
    // LUI t0,0x10; ADDI t1,x0,42; SD t1,32(t0); JAL x0,0.
    for frame in [2u64, 0x02a0_0313_0001_02b7, 0x0000_006f_0262_b023] {
        let mut ready = false;
        for byte in frame.to_le_bytes() {
            for bit in 0..10 {
                let level = match bit {
                    0 => false,
                    9 => true,
                    _ => byte >> (bit - 1) & 1 != 0,
                };
                for _ in 0..16 {
                    ready |= tick(level).0;
                }
            }
        }
        assert!(
            (0..20000).any(|_| {
                let now = tick(true).0;
                ready |= now;
                ready && !now
            }),
            "ACK timeout"
        );
    }
    assert!((0..20000).any(|_| tick(true).1), "application timeout");
    assert_eq!(
        writes,
        [0x200010, 0x10000, 0x200010, 0x10008, 0x200010, PROBE]
    );
    println!("tick {ticks}: RAM[{PROBE:#x}] = 42");
    Ok(())
}
