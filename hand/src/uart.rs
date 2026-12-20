//! The UART receiver in cells, and its reference model.
//!
//! The line is 8N1 at one bit per micro-operation period (PERIOD ticks),
//! least significant bit first, idle high. The receiver samples the line
//! once per period. Since a bit lasts exactly one period, every bit is
//! sampled exactly once whatever its phase. The host changes the line only
//! on ticks of one parity (every signal here is two ticks wide).
//!
//! Per period, at the sample:
//! * idle: a low sample is a start bit;
//! * the next eight samples are data bits; each one is shifted into a
//!   128-tick collect loop from the top (rotate right by one, insert at bit
//!   63), so after eight bytes the first byte sits in bits 0..7;
//! * the tenth sample is the stop bit: low sets the error flag; high counts
//!   the byte, and the eighth byte completes the word.
//!
//! Later in the same period, at the update:
//! * ready' = complete | ready & !ack;
//! * error' = error | framing | complete & ready & !ack (overrun keeps the
//!   old word);
//! * when complete & (!ready | ack), the collect loop is copied into the
//!   word loop during a 128-tick window.
//!
//! The CPU reads status (bit 0 ready, bit 1 error) and data as Y sources.
//! An ack (SIDE = 5) clears ready at the update of its own period.
//!
//! The frame counter is a 5-stage Johnson counter and the byte counter a
//! 4-stage one, both made of latches clocked counter-flow.

use crate::pnr::{End, NodeId, P, Pnr};

/// Node ids the CPU builder times with chain taps or loop wires.
pub struct Cells {
    pub rb: NodeId,
    pub g: NodeId,
    pub rot_l: NodeId,
    pub bg: NodeId,
    pub comp_l: NodeId,
    pub fr_l: NodeId,
    pub r: NodeId,
    pub e: NodeId,
    pub pub_l: NodeId,
    pub rwp: NodeId,
    pub hw: NodeId,
    pub rw: NodeId,
    pub a: NodeId,
    pub h: NodeId,
    pub st: NodeId,
    pub uy: NodeId,
    pub ho: NodeId,
}

/// A latch: q' = clk ? d : q, holding q through a one-wire U-turn.
fn latch(p: &mut Pnr, at: P, tag: char, clk: &str, d: &str, q: &str) -> NodeId {
    let id = p.node(at, tag, &[clk, d, q], &[q], |v| {
        vec![if v[0] { v[1] } else { v[2] }]
    });
    p.timed(q, End::Node(id), 1);
    id
}

/// A Johnson counter of n latches at (x..x+n, y), shifting toward +x when the
/// clock net `clk` (driven by a node at (x+n, y)) pulses. Latch k drives
/// `{name}{k}`; latch 0 loads the complement of the last.
fn johnson(p: &mut Pnr, x: i32, y: i32, n: i32, name: &str, clk: &str) -> Vec<NodeId> {
    let mut ids = Vec::new();
    for k in 0..n {
        let q = format!("{name}{k}");
        let d = if k == 0 {
            format!("{name}{}", n - 1)
        } else {
            format!("{name}{}", k - 1)
        };
        let cin = if k == n - 1 {
            clk.to_string()
        } else {
            format!("{name}k{}", k + 1)
        };
        let mut outs = vec![q.clone()];
        if k > 0 {
            outs.push(format!("{name}k{k}"));
        }
        let o: Vec<&str> = outs.iter().map(|s| s.as_str()).collect();
        let first = k == 0;
        let id = p.node((x + k, y), 'J', &[&d, &cin, &q], &o, move |v| {
            let d = if first { !v[0] } else { v[0] };
            let mut r = vec![if v[1] { d } else { v[2] }];
            if !first {
                r.push(v[1]);
            }
            r
        });
        p.timed(&q, End::Node(id), 1);
        p.timed(&cin, End::Node(id), 0);
        ids.push(id);
    }
    for k in 1..n {
        p.timed(&format!("{name}{}", k - 1), End::Node(ids[k as usize]), 0);
    }
    // The clock reaches latch 0 last (n - 1 ticks after the last latch); it
    // must still see the last latch's old value: n + 2 wires (parity of the
    // n - 1 cells between them).
    p.timed(
        &format!("{name}{}", n - 1),
        End::Node(ids[0]),
        (n + 2) as u32,
    );
    ids
}

/// Lay the receiver with its corner at (x, y), and the OR with the host's
/// RAM data at `ho_at`, next to the Y-source OR. Pins and taps are the
/// builder's: the line `urx`, the sample tokens `usmp` (rb) and `usmp2`
/// (counters and event latches), the update token `utok`, the insert token
/// `utI`, the windows `uwC` (rotate) and `uwP` (publish), the status bit
/// tokens `utS` and `utE`. It reads the fields `sd0..2`, `uS`, `uD` and the
/// host's RAM data `hostY`, and drives `hy` into the Y-source OR.
pub fn place(p: &mut Pnr, x: i32, y: i32, ho_at: P) -> Cells {
    // Line sample, stored inverted (high = line low) so that the reset state
    // reads as an idle line.
    let rb = p.node((x, y + 6), 'b', &["usmp", "urx", "urb"], &["urb"], |v| {
        vec![if v[0] { !v[1] } else { v[2] }]
    });
    p.timed("urb", End::Node(rb), 1);
    // Frame counter q0..q4 (row y), its gated clock: smp2 & !(idle & rx high).
    johnson(p, x + 2, y, 5, "uq", "ugc");
    p.node((x + 9, y + 1), 'n', &["uq0", "uq4", "urb"], &["ugo"], |v| {
        vec![v[0] || v[1] || v[2]]
    });
    let g = p.node((x + 7, y), 'G', &["usmp2", "ugo"], &["ugc"], |v| {
        vec![v[0] && v[1]]
    });
    // Data sample pending (states 1..8): (q0 | q4) & !(q4 & !q3).
    p.node(
        (x + 10, y + 2),
        'i',
        &["uq0", "uq3", "uq4"],
        &["uri"],
        |v| vec![(v[0] || v[2]) && !(v[2] && !v[1])],
    );
    let rot_l = latch(p, (x + 12, y + 2), 'L', "usmp2", "uri", "urot");
    // Stop with a high line: a good byte.
    p.node((x + 9, y + 4), 's', &["uq3", "uq4", "urb"], &["usr"], |v| {
        vec![v[1] && !v[0] && !v[2]]
    });
    // Stop with a low line: framing error.
    p.node(
        (x + 11, y + 6),
        'f',
        &["uq3", "uq4", "urb"],
        &["ufs"],
        |v| vec![v[1] && !v[0] && v[2]],
    );
    let fr_l = latch(p, (x + 13, y + 6), 'L', "usmp2", "ufs", "ufr");
    // Byte counter c0..c3 (row y + 3) and its clock.
    johnson(p, x + 2, y + 3, 4, "uc", "ubc");
    let bg = p.node((x + 6, y + 3), 'B', &["usmp2", "usr"], &["ubc"], |v| {
        vec![v[0] && v[1]]
    });
    // The eighth good byte completes the word (byte counter at 0001).
    p.node((x + 9, y + 8), 'c', &["usr", "uc2", "uc3"], &["ucs"], |v| {
        vec![v[0] && v[2] && !v[1]]
    });
    let comp_l = latch(p, (x + 11, y + 8), 'L', "usmp2", "ucs", "ucomp");
    // Update.
    p.node((x + 16, y), 'a', &["sd0", "sd1", "sd2"], &["ua5"], |v| {
        vec![v[0] && !v[1] && v[2]]
    });
    p.node(
        (x + 15, y + 4),
        'p',
        &["ucomp", "urdy", "ua5"],
        &["upc"],
        |v| vec![v[0] && (!v[1] || v[2])],
    );
    p.node(
        (x + 15, y + 8),
        'x',
        &["ucomp", "urdy", "ua5", "ufr"],
        &["ux"],
        |v| vec![v[3] || (v[0] && v[1] && !v[2])],
    );
    let r = p.node(
        (x + 17, y + 6),
        'R',
        &["utok", "ucomp", "ua5", "urdy"],
        &["urdy"],
        |v| vec![if v[0] { v[1] || (v[3] && !v[2]) } else { v[3] }],
    );
    p.timed("urdy", End::Node(r), 1);
    let e = p.node(
        (x + 17, y + 9),
        'E',
        &["utok", "ux", "uerr"],
        &["uerr"],
        |v| vec![v[2] || (v[0] && v[1])],
    );
    p.timed("uerr", End::Node(e), 1);
    let pub_l = latch(p, (x + 17, y + 2), 'L', "utok", "upc", "upub");
    // Word loop: copies the collect loop in the publish window.
    let rwp = p.node((x + 19, y + 3), 'w', &["uwP", "upub"], &["urwp"], |v| {
        vec![v[0] && v[1]]
    });
    let hw = p.node(
        (x + 21, y + 5),
        'W',
        &["urwp", "ucl", "uwl"],
        &["uwl"],
        |v| vec![if v[0] { v[1] } else { v[2] }],
    );
    // Collect loop: in the rotate window the head takes the stream from two
    // ticks later in the loop, and the sampled bit in the window's last bit.
    let rw = p.node((x + 2, y + 10), 'r', &["uwC", "urot"], &["urw"], |v| {
        vec![v[0] && v[1]]
    });
    let a = p.node((x + 5, y + 12), 'A', &["utI", "urb", "ucl"], &["ua"], |v| {
        vec![if v[0] { !v[1] } else { v[2] }]
    });
    let h = p.node((x + 5, y + 10), 'H', &["urw", "ua", "ucl"], &["ucl"], |v| {
        vec![if v[0] { v[1] } else { v[2] }]
    });
    // Y source: status bits or the word, then the host's RAM data.
    let st = p.node(
        (x + 19, y + 8),
        'S',
        &["utS", "urdy", "utE", "uerr"],
        &["ust"],
        |v| vec![(v[0] && v[1]) || (v[2] && v[3])],
    );
    let uy = p.node(
        (x + 21, y + 9),
        'Y',
        &["uS", "ust", "uD", "uwl"],
        &["uy"],
        |v| vec![(v[0] && v[1]) || (v[2] && v[3])],
    );
    let ho = p.node(ho_at, 'O', &["hostY", "uy"], &["hy"], |v| {
        vec![v[0] || v[1]]
    });
    Cells {
        rb,
        g,
        rot_l,
        bg,
        comp_l,
        fr_l,
        r,
        e,
        pub_l,
        rwp,
        hw,
        rw,
        a,
        h,
        st,
        uy,
        ho,
    }
}

/// The receiver's behaviour, one step per period; also the machine's UART.
#[derive(Clone, Debug, Default)]
pub struct RxModel {
    /// Frame position: 0 idle, 1..=8 data bits, 9 stop.
    pub frame: u32,
    pub bytes: u32,
    pub collect: u64,
    pub word: u64,
    pub ready: bool,
    pub error: bool,
    pub ack: bool,
}

impl RxModel {
    /// One period: the sample `line`, then the update with this period's ack.
    pub fn period(&mut self, line: bool) {
        let mut complete = false;
        let mut framing = false;
        match self.frame {
            0 => {
                if !line {
                    self.frame = 1;
                }
            }
            1..=8 => {
                self.collect = (self.collect >> 1) | (u64::from(line) << 63);
                self.frame += 1;
            }
            _ => {
                if line {
                    complete = self.bytes == 7;
                    self.bytes = (self.bytes + 1) % 8;
                } else {
                    framing = true;
                }
                self.frame = 0;
            }
        }
        let ack = std::mem::take(&mut self.ack);
        if complete && (!self.ready || ack) {
            self.word = self.collect;
        }
        self.error |= framing || (complete && self.ready && !ack);
        self.ready = complete || (self.ready && !ack);
    }
}

impl crate::iss::Uart for RxModel {
    fn status(&mut self) -> u64 {
        u64::from(self.ready) | (u64::from(self.error) << 1)
    }
    fn data(&mut self) -> u64 {
        self.word
    }
    fn ack(&mut self) {
        self.ack = true;
    }
}

/// A host sending words over the line: 8N1 frames, least significant byte
/// first. `gaps` gives the idle ticks before each frame (even).
pub struct Host {
    /// Level changes: (tick, level), in order.
    pub edges: std::collections::VecDeque<(i64, bool)>,
    pub level: bool,
}

impl Host {
    pub fn new() -> Self {
        Self {
            edges: Default::default(),
            level: true,
        }
    }

    /// Queue one word starting at tick `t` (its parity is the line's); returns
    /// the tick after its last stop bit.
    pub fn send(&mut self, mut t: i64, word: u64, bit: i64, gaps: &mut impl FnMut() -> i64) -> i64 {
        for b in 0..8 {
            t += gaps();
            let byte = (word >> (8 * b)) as u8;
            let mut bits = vec![false];
            bits.extend((0..8).map(|i| byte >> i & 1 == 1));
            bits.push(true);
            for v in bits {
                self.edges.push_back((t, v));
                t += bit;
            }
        }
        t
    }

    /// The line at tick t (call with increasing t).
    pub fn at(&mut self, t: i64) -> bool {
        while let Some(&(e, v)) = self.edges.front() {
            if e > t {
                break;
            }
            self.level = v;
            self.edges.pop_front();
        }
        self.level
    }

    /// The line at tick t without consuming edges.
    pub fn peek(&self, t: i64) -> bool {
        let mut v = self.level;
        for &(e, l) in &self.edges {
            if e > t {
                break;
            }
            v = l;
        }
        v
    }
}

impl Default for Host {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::iss::Uart;

    /// The model receives words sent with idle gaps, keeps them in order,
    /// and flags an overrun when a word completes before the ack.
    #[test]
    fn model_receives_words() {
        let period = 1280;
        let mut host = Host::new();
        let mut gap = 0;
        let words = [0x0123_4567_89ab_cdefu64, 3, u64::MAX];
        let mut next = host.send(300, words[0], period, &mut || {
            gap = (gap + 702) % 1500;
            gap
        });
        let mut m = RxModel::default();
        let mut got = Vec::new();
        let mut k = 1;
        for p in 0..400 {
            m.period(host.at(p * period + 77));
            if m.ready {
                got.push(m.data());
                m.ack();
                if k < words.len() {
                    next = host.send(next.max((p + 1) * period) + 40, words[k], period, &mut || 0);
                    k += 1;
                }
            }
        }
        assert_eq!(got, words);
        assert_eq!(m.status(), 0);
        // Two words without an ack: the second is an overrun.
        let mut host = Host::new();
        let t = host.send(0, 5, period, &mut || 0);
        host.send(t, 6, period, &mut || 0);
        let mut m = RxModel::default();
        for p in 0..200 {
            m.period(host.at(p * period + 640));
        }
        assert_eq!((m.status(), m.data()), (3, 5));
    }
}
