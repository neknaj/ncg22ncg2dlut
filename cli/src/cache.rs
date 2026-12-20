//! Parallel block placement with an optional on-disk cache.
//!
//! Set `NCG_BLOCK_CACHE=DIR` to reuse layouts across runs. Entries live under
//! a fingerprint of the core sources that block placement depends on (all of
//! `core/src` except the board router), so editing the router keeps the cache
//! while any other core change starts a fresh one. Cached layouts still go
//! through the caller's LUT check.
use ncg22ncg2dlut_core::{Netlist, Wire, feed::planar::Planar, split::Block};
use std::{
    fs,
    path::PathBuf,
    sync::atomic::{AtomicUsize, Ordering},
};

const FINGERPRINT: &str = env!("NCG_PLACE_FINGERPRINT");

fn fnv(bytes: impl IntoIterator<Item = u8>, seed: u64) -> u64 {
    bytes.into_iter().fold(seed, |h, b| {
        (h ^ u64::from(b)).wrapping_mul(0x0000_0100_0000_01b3)
    })
}

fn key(n: &Netlist) -> String {
    let mut words = vec![
        n.inputs as u64,
        n.gates.len() as u64,
        n.outputs.len() as u64,
    ];
    let mut wire = |w: Wire| {
        words.push(match w {
            Wire::Input(i) => (i as u64) << 2,
            Wire::Gate(i) => (i as u64) << 2 | 1,
            Wire::Constant(b) => u64::from(b) << 2 | 2,
        })
    };
    for g in &n.gates {
        wire(g.left);
        wire(g.right);
    }
    for &w in &n.outputs {
        wire(w);
    }
    let bytes = || words.iter().flat_map(|w| w.to_le_bytes());
    // Two independent 64-bit hashes; the LUT check catches anything else.
    format!(
        "{:016x}{:016x}",
        fnv(bytes(), 0xcbf2_9ce4_8422_2325),
        fnv(bytes(), 0x6c62_272e_07bb_0142)
    )
}

fn dir() -> Option<PathBuf> {
    let root = std::env::var_os("NCG_BLOCK_CACHE").filter(|v| !v.is_empty())?;
    let d = PathBuf::from(root).join(FINGERPRINT);
    fs::create_dir_all(&d).ok()?;
    Some(d)
}

// Missing (`None`) placements are cached too, as an empty file.
fn load(path: &PathBuf) -> Option<Option<Planar>> {
    let bytes = fs::read(path).ok()?;
    if bytes.is_empty() {
        return Some(None);
    }
    Planar::from_bytes(&bytes).map(Some)
}

fn store(path: &PathBuf, p: &Option<Planar>) {
    let bytes = p.as_ref().map_or_else(Vec::new, Planar::to_bytes);
    // Write then rename so concurrent runs never read a partial entry.
    let tmp = path.with_extension(format!("tmp{}", std::process::id()));
    if fs::write(&tmp, bytes).is_ok() {
        let _ = fs::rename(&tmp, path);
    }
}

/// Place every block, in order, using all cores and the cache if enabled.
pub fn place_all(blocks: &[Block]) -> Vec<Option<Planar>> {
    let cache = dir();
    let hits = AtomicUsize::new(0);
    let place = |b: &Block| {
        let Some(d) = &cache else {
            return b.place();
        };
        let path = d.join(key(&b.logic));
        if let Some(p) = load(&path) {
            hits.fetch_add(1, Ordering::Relaxed);
            return p;
        }
        let p = b.place();
        store(&path, &p);
        p
    };
    let workers = std::thread::available_parallelism()
        .map_or(1, usize::from)
        .min(blocks.len().max(1));
    let out = if workers == 1 || cfg!(target_family = "wasm") {
        blocks.iter().map(place).collect()
    } else {
        // Work queue: large blocks no longer stall a whole batch.
        let next = AtomicUsize::new(0);
        let mut slots: Vec<Option<Option<Planar>>> = (0..blocks.len()).map(|_| None).collect();
        let done: Vec<Vec<(usize, Option<Planar>)>> = std::thread::scope(|scope| {
            let jobs: Vec<_> = (0..workers)
                .map(|_| {
                    scope.spawn(|| {
                        let mut mine = Vec::new();
                        loop {
                            let i = next.fetch_add(1, Ordering::Relaxed);
                            let Some(b) = blocks.get(i) else { break };
                            mine.push((i, place(b)));
                        }
                        mine
                    })
                })
                .collect();
            jobs.into_iter()
                .map(|j| j.join().expect("placement worker"))
                .collect()
        });
        for (i, p) in done.into_iter().flatten() {
            slots[i] = Some(p);
        }
        slots
            .into_iter()
            .map(|p| p.expect("every block placed"))
            .collect()
    };
    if cache.is_some() {
        eprintln!(
            "block cache {}/{} hits fingerprint={FINGERPRINT}",
            hits.load(Ordering::Relaxed),
            blocks.len()
        );
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use ncg22ncg2dlut_core::NorGate;

    #[test]
    fn snapshot_round_trips_a_placed_block() {
        // A 3-bit parity-ish netlist large enough to avoid the single-cell path.
        let mut gates = Vec::new();
        let mut last = Wire::Input(0);
        for i in 1..8 {
            gates.push(NorGate {
                left: last,
                right: Wire::Input(i % 6),
            });
            last = Wire::Gate(gates.len() - 1);
        }
        let n = Netlist {
            inputs: 6,
            gates,
            outputs: vec![last, Wire::Gate(2)],
        };
        let p = Block {
            inputs: (0..6).map(Wire::Input).collect(),
            outputs: n.outputs.clone(),
            gates: (0..n.gates.len()).collect(),
            logic: n,
        }
        .place()
        .expect("placed");
        let bytes = p.to_bytes();
        let q = Planar::from_bytes(&bytes).expect("decoded");
        assert_eq!(q.to_bytes(), bytes);
        assert!(Planar::from_bytes(&bytes[..bytes.len() - 1]).is_none());
    }

    #[test]
    fn key_distinguishes_wire_kinds() {
        let n = |w| Netlist {
            inputs: 1,
            gates: vec![NorGate { left: w, right: w }],
            outputs: vec![Wire::Gate(0)],
        };
        assert_ne!(key(&n(Wire::Input(0))), key(&n(Wire::Constant(false))));
    }
}
