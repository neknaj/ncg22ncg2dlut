//! Standalone sequencer harness: the micro-ROM and sequencer with pins for
//! the decode inputs and timing pulses, checked against the encoded machine.

use crate::ctl::{self, COLS, Ctl, ROWS, col};
use crate::grid::{E, S, Sim, opposite, step_of};
use crate::pnr::{End, Pnr};
use crate::word::{DOWN_BITS, Image};

pub const PERIOD: i64 = 896;
pub const LEVELS: [&str; 12] = [
    "Z", "C", "Nf", "rv", "idx0", "idx1", "idx2", "idx3", "idx4", "f30", "f31", "f32",
];
pub const PULSES: [&str; 5] = ["fs0", "swL", "swR", "vcap", "tcap"];

pub struct Harness {
    pub p: Pnr,
    pub ctl: Ctl,
    pub ins: Vec<(String, (i32, i32), u8)>,
}

pub fn build(img: &Image) -> Harness {
    let xr = 10;
    let yr = 34;
    let area = (xr - 8, yr - 32, xr + COLS + 8, yr + ROWS + 6);
    let mut p = Pnr::new(area);
    let ctl = ctl::build(&mut p, img, xr, yr);
    let mut ins = Vec::new();
    for (k, name) in LEVELS.iter().chain(PULSES.iter()).enumerate() {
        let at = (area.0 + 2 + 4 * k as i32, area.1 - 1);
        p.drive(name, at, S);
        ins.push((name.to_string(), at, S));
    }
    p.verbose = true;
    p.route_all();
    p.compile();
    Harness { p, ctl, ins }
}

/// Decode inputs after one machine step, and the address it chose.
#[derive(Clone, Copy, Debug)]
pub struct Step {
    pub upc: u16,
    pub next: u16,
    pub z: bool,
    pub c: bool,
    pub n: bool,
    pub rv: bool,
    pub idx: u32,
    pub f3: u32,
}

impl Harness {
    fn w(&self, net: &str, end: End) -> i64 {
        self.p.wires_to(net, end) as i64
    }

    /// Run the steps; returns the number of periods whose down bits matched.
    pub fn run(&self, img: &Image, steps: &[Step]) -> Result<usize, String> {
        let (x0, y0, x1, y1) = self.p.area;
        let mut sim = Sim::new(
            &self.p.g,
            x0,
            y0,
            (x1 - x0 + 1) as usize,
            (y1 - y0 + 1) as usize,
        );
        let (xr, yr) = (self.ctl.xr, self.ctl.yr);
        let w_fl = self.w("fire", End::Pin((xr - 1, yr), crate::grid::N));
        let w_fr = self.w("fire", End::Pin((xr + COLS, yr), crate::grid::N));
        eprintln!(
            "fire wires L {w_fl} R {w_fr}, fs0 {} swL {} swR {}",
            self.w("fs0", End::Node(self.ctl.s0)),
            self.w("swL", End::Pin((xr - 1, yr + ROWS - 1), S)),
            self.w("swR", End::Pin((xr + COLS, yr + ROWS - 1), S))
        );
        let s0: i64 = 128;
        let start = |m: i64| s0 + PERIOD * m;
        // Fire start into the delay line, then the sweeps meet it.
        let t0 = |m: i64| start(m) + 380;
        let pulse = |name: &str, m: i64| -> i64 {
            match name {
                "fs0" => t0(m),
                "swL" => t0(m) + 23 + w_fl + ROWS as i64 - 1,
                "swR" => t0(m) + 23 + w_fr + ROWS as i64 - 1,
                "vcap" => t0(m) + 20,
                "tcap" => start(m) + 850,
                _ => unreachable!(),
            }
        };
        let consumer_w = |name: &str| -> i64 {
            match name {
                "fs0" => self.w("fs0", End::Node(self.ctl.s0)),
                "swL" => self.w("swL", End::Pin((xr - 1, yr + ROWS - 1), S)),
                "swR" => self.w("swR", End::Pin((xr + COLS, yr + ROWS - 1), S)),
                "vcap" => self.w("vcap", End::Node(self.ctl.vlatch[0])),
                "tcap" => self.w("tcap", End::Node(self.ctl.tlatch[0])),
                _ => self.p.min_wires(name) as i64,
            }
        };
        let pins: Vec<(String, (i32, i32), u8, i64)> = self
            .ins
            .iter()
            .map(|(n, at, d)| {
                let (dx, dy) = step_of(*d);
                (
                    n.clone(),
                    (at.0 + dx, at.1 + dy),
                    opposite(*d),
                    consumer_w(n),
                )
            })
            .collect();
        let periods = steps.len() as i64 + 1;
        let mut good = 0;
        for t in 0..start(periods) {
            for (name, cell, from, w) in &pins {
                let tc = t + w;
                // Period m + 1 executes step m and decodes with its results.
                let m = (tc - s0).div_euclid(PERIOD);
                let v = if PULSES.contains(&name.as_str()) {
                    (m - 1..=m)
                        .any(|m| m >= 0 && (pulse(name, m)..pulse(name, m) + 2).contains(&tc))
                } else {
                    // Levels change at 300 into the period.
                    let mm = (tc - s0 - 300).div_euclid(PERIOD);
                    if mm >= 1 && (mm as usize) <= steps.len() {
                        let s = &steps[mm as usize - 1];
                        match name.as_str() {
                            "Z" => s.z,
                            "C" => s.c,
                            "Nf" => s.n,
                            "rv" => s.rv,
                            "f30" | "f31" | "f32" => s.f3 >> (name.as_bytes()[2] - b'0') & 1 == 1,
                            n => s.idx >> (n.as_bytes()[3] - b'0') & 1 == 1,
                        }
                    } else {
                        false
                    }
                };
                sim.set_input(*cell, *from, v);
            }
            let m = (t - s0).div_euclid(PERIOD);
            let off = t - start(m);
            if std::env::var("CTL_LOG").is_ok() && m == 12 && (380 + 230..380 + 320).contains(&off)
            {
                let x = xr + COLS;
                let f: Vec<i32> = (0..ROWS).filter(|&r| sim.out((x, yr + r), S)).collect();
                let sw: Vec<i32> = (0..ROWS)
                    .filter(|&r| sim.out((x, yr + r), crate::grid::N))
                    .collect();
                let sd = sim.out((x + 1, yr + 11), crate::grid::W);
                eprintln!("+{off}: fire out rows {f:?} sweep out rows {sw:?} side11 {sd}");
            }
            if std::env::var("CTL_LOG").is_ok() && m >= 0 && (off == 100 || off == 700) {
                let rows = |x: i32, d: u8| -> Vec<i32> {
                    (0..ROWS).filter(|&r| sim.out((x, yr + r), d)).collect()
                };
                let sel: Vec<bool> = (0..4)
                    .map(|k| {
                        sim.out((xr, yr + ROWS + 1 + k), crate::grid::N)
                            || sim.out((xr, yr + ROWS + 1 + k), E)
                    })
                    .collect();
                eprintln!(
                    "period {m} +{off}: DL rows {:?} DR rows {:?} sel {sel:?}",
                    rows(xr - 1, E),
                    rows(xr + COLS, crate::grid::W)
                );
            }
            if m >= 0 && m < periods && (30..380).contains(&off) && off % 7 == 0 {
                let mut got = 0u64;
                for b in 0..DOWN_BITS as i32 {
                    if sim.out((xr + col(b, 3), yr + ROWS + 4), S) {
                        got |= 1 << b;
                    }
                }
                let want = if m == 0 {
                    0
                } else {
                    img.words[steps[m as usize - 1].upc as usize] & ((1 << DOWN_BITS) - 1)
                };
                if got != want && std::env::var("CTL_LOG").is_ok() {
                    eprintln!("period {m} +{off}: got {got:#x} want {want:#x}");
                } else if got != want {
                    return Err(format!(
                        "period {m} (+{off}) upc {:?}: got {got:#x} want {want:#x} diff {:#x}",
                        (m > 0).then(|| steps[m as usize - 1].upc),
                        got ^ want
                    ));
                }
                if off == 371 {
                    good += 1;
                }
            }
            sim.step();
        }
        let _ = E;
        Ok(good)
    }
}

/// Machine trace for booting `program` through the UART.
pub fn trace(img: &Image, program: &[u32], latency: u32, max_steps: usize) -> Vec<Step> {
    use crate::iss::QueueUart;
    use crate::testbench::{RamPort, boot_words};
    use crate::word::Machine;
    let words = crate::asm::words(program);
    let rom = crate::asm::uart_boot();
    let mut m = Machine::new(img, rom);
    let mut uart = QueueUart {
        words: boot_words(&words),
        ..Default::default()
    };
    let mut port = RamPort::new(latency);
    let mut out = Vec::new();
    while out.len() < max_steps && !m.stopped {
        let upc = m.upc;
        m.step(&mut port, &mut uart);
        out.push(Step {
            upc,
            next: m.upc,
            z: m.z,
            c: m.c,
            n: m.n,
            rv: m.rv,
            idx: m.op_index(),
            f3: m.f3,
        });
    }
    out
}
