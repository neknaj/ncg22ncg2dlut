//! Compare a settled-boundary candidate with synchronous NOR semantics.
#[allow(dead_code)]
#[path = "../src/source.rs"]
mod source;
use ncg22ncg2dlut_core::{Netlist, Wire, reduce};
use source::{Kind, Machine};
use std::{env, path::Path};
struct Sim {
    pins: Vec<bool>,
    gates: Vec<bool>,
    next: Vec<bool>,
    mem: Vec<Vec<bool>>,
    order: Vec<usize>,
}
fn read(w: Wire, p: &[bool], g: &[bool]) -> bool {
    match w {
        Wire::Input(i) => p[i],
        Wire::Gate(i) => g[i],
        Wire::Constant(b) => b,
    }
}
impl Sim {
    fn new(m: &Machine, net: &Netlist, keep: &[bool]) -> Self {
        let mut seen = keep.to_vec();
        let mut order = Vec::new();
        for out in net.outputs.iter().copied().chain(
            net.gates
                .iter()
                .enumerate()
                .filter(|(i, _)| keep[*i])
                .flat_map(|(_, g)| [g.left, g.right]),
        ) {
            let mut todo = vec![(out, false)];
            while let Some((w, exit)) = todo.pop() {
                let Wire::Gate(i) = w else { continue };
                if exit {
                    order.push(i);
                } else if !seen[i] {
                    seen[i] = true;
                    let g = net.gates[i];
                    todo.extend([(w, true), (g.right, false), (g.left, false)]);
                }
            }
        }
        Self {
            pins: vec![false; net.inputs],
            gates: vec![false; keep.len()],
            next: vec![false; keep.len()],
            mem: m
                .storage
                .iter()
                .map(|s| match s.kind {
                    Kind::Ram { address_bits } => vec![false; s.read.len() << address_bits],
                    _ => Vec::new(),
                })
                .collect(),
            order,
        }
    }
    fn step(&mut self, m: &Machine, n: &Netlist, rx: bool) -> Vec<bool> {
        self.pins[0] = rx;
        for &i in &self.order {
            let g = n.gates[i];
            self.gates[i] =
                !(read(g.left, &self.pins, &self.gates) || read(g.right, &self.pins, &self.gates));
        }
        let load = |w| read(w, &self.pins, &self.gates);
        for (v, g) in self.next.iter_mut().zip(&n.gates) {
            *v = !(load(g.left) || load(g.right));
        }
        let d: Vec<_> = n.outputs.iter().map(|&w| load(w)).collect();
        for (s, mem) in m.storage.iter().zip(&mut self.mem) {
            let (en, data) = d[s.drive.clone()].split_last().unwrap();
            match s.kind {
                Kind::Latch => {
                    if *en {
                        self.pins[s.read.clone()].copy_from_slice(data)
                    }
                }
                Kind::Ram { address_bits } => {
                    let (a, v) = data.split_at(address_bits);
                    let addr = a.iter().rev().fold(0usize, |x, &b| x * 2 + b as usize);
                    let cell = &mut mem[addr * v.len()..(addr + 1) * v.len()];
                    self.pins[s.read.clone()].copy_from_slice(cell);
                    if *en {
                        cell.copy_from_slice(v);
                    }
                }
            }
        }
        std::mem::swap(&mut self.gates, &mut self.next);
        d
    }
}
fn main() {
    let a: Vec<_> = env::args().collect();
    let (_, m) = source::read_profile(Path::new(&a[1]), Some("release")).unwrap();
    let n = reduce::reduce(&m.net).unwrap();
    let mut keep = vec![false; n.gates.len()];
    let meta = std::fs::read_to_string(Path::new(&a[2]).join("ports.txt")).unwrap();
    assert!(meta.contains("feedback []"));
    for row in meta.lines().filter_map(|s| s.strip_prefix("timed Input(")) {
        let id: usize = row.split(')').next().unwrap().parse().unwrap();
        keep[id - n.inputs] = true;
    }
    let mut original = Sim::new(&m, &n, &vec![true; keep.len()]);
    let mut test = Sim::new(&m, &n, &keep);
    let mut ext = 0;
    let mut mismatch = 0;
    let mut changed = vec![false; m.storage.len()];
    // Optional UART boot image, including the little-endian word count.
    // Drive both machines with the same trace, paced by the reference ACK.
    let image = a
        .get(4)
        .map(|path| std::fs::read(path).unwrap())
        .unwrap_or_default();
    assert!(image.len().is_multiple_of(8));
    let since = a
        .get(5)
        .map(|v| v.parse::<usize>().unwrap())
        .unwrap_or(usize::MAX);
    let mut observed = vec![[false; 3]; m.storage.len()];
    let mut frame = 0;
    let mut start = 16;
    let mut ready = false;
    for t in 0usize..a[3].parse().unwrap() {
        let offset = t.wrapping_sub(start) / 16;
        let rx = offset >= 80
            || frame >= image.len()
            || match offset % 10 {
                0 => false,
                9 => true,
                b => image[frame + offset / 10] >> (b - 1) & 1 != 0,
            };
        let x = original.step(&m, &n, rx);
        let y = test.step(&m, &n, rx);
        ready |= x[0];
        if frame < image.len() && ready && !x[0] {
            frame += 8;
            ready = false;
            start = t + 1;
            println!("ACK {frame} {t}");
        }
        if frame < image.len() && t > start + 21280 {
            println!("timeout at byte {frame}");
            break;
        }
        if t >= since {
            for (i, s) in m.storage.iter().enumerate() {
                let en = s.drive.end - 1;
                let range = s.drive.start..en;
                let q = s.read.clone();
                let diffs = [
                    x[en] != y[en],
                    (x[en] || y[en]) && x[range.clone()] != y[range.clone()],
                    original.pins[q.clone()] != test.pins[q.clone()],
                ];
                for (k, diff) in diffs.into_iter().enumerate() {
                    if !diff || observed[i][k] {
                        continue;
                    }
                    observed[i][k] = true;
                    let first = |a: &[bool], b: &[bool]| a.iter().zip(b).position(|(x, y)| x != y);
                    let bit = if k == 2 {
                        first(&original.pins[q.clone()], &test.pins[q.clone()])
                    } else {
                        first(&x[range.clone()], &y[range.clone()])
                    };
                    let wire = n.outputs[if k == 0 {
                        en
                    } else {
                        s.drive.start + bit.unwrap()
                    }];
                    println!(
                        "diff t={t} id={i} {} {} enable={}/{} bit={bit:?} src={wire:?}",
                        if matches!(s.kind, Kind::Latch) {
                            "latch"
                        } else {
                            "ram"
                        },
                        ["enable", "active input", "next Q"][k],
                        x[en] as u8,
                        y[en] as u8
                    );
                }
            }
        }
        let x = &x[..m.external_outputs];
        let y = &y[..m.external_outputs];
        if x != y {
            if ext < 6 {
                println!("external {t} {x:?} {y:?}")
            }
            ext += 1;
        }
        if image.is_empty() && (x.iter().any(|&v| v) || y.iter().any(|&v| v)) && t < 2200 && ext < 7
        {
            println!("output {t} {x:?} {y:?}");
        }
        for (i, s) in m.storage.iter().enumerate() {
            if !changed[i] && original.pins[s.read.clone()] != test.pins[s.read.clone()] {
                changed[i] = true;
                if mismatch < 12 {
                    println!("state {} storage {i} {:?}", t + 1, s.read);
                }
                mismatch += 1;
            }
        }
    }
    println!("different output ticks={ext} divergent devices={mismatch}");
}
