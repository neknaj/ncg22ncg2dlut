//! Experiment: block area when ports are bound to edges.
#[allow(dead_code)]
#[path = "../src/source.rs"]
mod source;
use ncg22ncg2dlut_core::feed::planar::{Constraint, Constraints, Search, Side};
use ncg22ncg2dlut_core::{reduce, split::Split};
use std::path::Path;
fn main() -> Result<(), String> {
    let args: Vec<_> = std::env::args().skip(1).collect();
    let (_, m) = source::read_profile(Path::new(&args[0]), Some("release"))?;
    let step: usize = args.get(1).and_then(|v| v.parse().ok()).unwrap_or(8);
    let net = reduce::reduce(&m.net).map_err(|e| format!("{e:?}"))?;
    let split = Split::new(&net, 128).ok_or("split")?;
    let blocks: Vec<_> = split.blocks.iter().step_by(step).collect();
    let rows: Vec<_> = std::thread::scope(|s| {
        let hs: Vec<_> = blocks
            .iter()
            .map(|b| {
                s.spawn(move || {
                    let n = &b.logic;
                    let base = b.place().map(|p| (p.width, p.height, p.ticks));
                    let side = (n.gates.len() * 4).isqrt().max(4);
                    let mut out = vec![];
                    for mode in 0..3 {
                        let rules = Constraints {
                            inputs: match mode {
                                0 => vec![],
                                1 => vec![Constraint::Edge(Side::North); n.inputs],
                                _ => (0..n.inputs)
                                    .map(|i| {
                                        Constraint::Edge(
                                            [Side::North, Side::West, Side::East][i % 3],
                                        )
                                    })
                                    .collect(),
                            },
                            outputs: vec![Constraint::Edge(Side::South); n.outputs.len()],
                        };
                        let need = if mode == 1 {
                            n.inputs.max(n.outputs.len())
                        } else {
                            n.outputs.len()
                        };
                        let mut best: Option<(u32, u32, u64)> = None;
                        for f in [4, 5, 6, 8, 10, 12, 16, 24] {
                            for wide in [0, 1] {
                                let w = (side * f / 6).max(need + 2) * (1 + wide);
                                let h = (side * f / 6).max(4);
                                if let Some(p) =
                                    Search::with_constraints(n, &[], w, h, rules.clone())
                                        .map(Search::finish)
                                    && best.is_none_or(|b| p.width * p.height < b.0 * b.1)
                                {
                                    best = Some((p.width, p.height, p.ticks));
                                }
                            }
                            if best.is_some() {
                                break;
                            }
                        }
                        out.push(best);
                    }
                    (n.inputs, n.outputs.len(), n.gates.len(), base, out)
                })
            })
            .collect();
        hs.into_iter().map(|h| h.join().unwrap()).collect()
    });
    let mut sum = [0u64; 4];
    let mut miss = [0; 4];
    for (i, o, g, base, out) in &rows {
        println!(
            "in={i} out={o} gates={g} base={base:?} south={:?} north+south={:?} three+south={:?}",
            out[0], out[1], out[2]
        );
        for (k, v) in core::iter::once(base).chain(out).enumerate() {
            match v {
                Some(v) => sum[k] += u64::from(v.0 * v.1),
                None => miss[k] += 1,
            }
        }
    }
    println!(
        "blocks={} cells base/south/north+south/three+south = {sum:?} missing {miss:?}",
        rows.len()
    );
    Ok(())
}
