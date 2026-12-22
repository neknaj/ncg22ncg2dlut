//! Main memory in cells: the CPU's RAM port served by SerialArray rings of
//! PairedMemory modules, with the controller built from cells.
//!
//! Address map. The CPU presents byte offsets (see `testbench::ram_address`);
//! word u = offset >> 3 lives in the RAM array (64 modules x 36 rows) at
//! b0 = u0 (bus of the row pair), c = u1, k = u2..u3 (slot), h = u4..u9
//! (module along the bus), row = u10..u15. The register file is a second,
//! two-module array above it, addressed as row code 63 with the register
//! index in the low bits. A 64-bit word takes two ring words: bit j is
//! written at burst positions 2j and 2j + 1, so it reads back as an ordinary
//! two-tick stream.
//!
//! A request (SIDE 1..4 of the period) latches the address (a deserializer
//! on the result stream), the flags and the B word (a deserializer on the
//! B stream). At the launch tick a token runs through delay stages, one per
//! address bit, whose sum puts the request on its bus at the ring phase the
//! word needs (the period parity selects the 256-tick stage too). The token
//! then opens REQ for 146 ticks and starts the serializer that writes DIN
//! (ID, write flag, the B word). REQ and DIN run down a trunk west of the
//! arrays; a decoder enables the one bus. The enabled REQ also returns up
//! the trunk as a marker beside DOUT; marker stages add the response delay
//! of the word's module, and the marker's edge captures DOUT into latches.
//! The response is presented on hostY with rv at the next period boundary
//! after it is captured (variable latency). A write to UART_TX starts the
//! transmitter instead.

use crate::chain::{self, Chain};
use crate::cpu::{Cpu, PERIOD, Tapper};
use crate::grid::{Cell, DIRS, E, Grid, In, N, S, W};
use crate::pnr::{End, NodeId, P, Pnr};
use ncg22ncg2dlut_core::memory::SerialArray;
use std::cell::Cell as Flag;
use std::collections::HashSet;
use std::rc::Rc;

pub const COLS: u8 = 64;
pub const ROWS: u32 = 36;
/// Burst: REQ is held for the ID, the flag and 128 data positions.
pub const REQ_LEN: i64 = 146;

/// Where a CPU word lives.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Loc {
    pub b0: u32,
    pub c: u32,
    pub k: u32,
    pub h: u32,
    /// Row code: 0..ROWS for RAM, 63 for the register file.
    pub row: u32,
}

impl Loc {
    pub fn of(reg: bool, address: u64) -> Loc {
        if reg {
            let r = (address & 31) as u32;
            Loc {
                b0: r & 1,
                c: r >> 1 & 1,
                k: r >> 2 & 3,
                h: r >> 4 & 1,
                row: 63,
            }
        } else {
            let u = (address >> 3) as u32;
            Loc {
                b0: u & 1,
                c: u >> 1 & 1,
                k: u >> 2 & 3,
                h: u >> 4 & 63,
                row: u >> 10 & 63,
            }
        }
    }
    /// Bus index along the trunk: two register buses, then the RAM rows.
    pub fn bus(&self) -> i32 {
        if self.row == 63 {
            self.b0 as i32
        } else {
            2 + 2 * self.row as i32 + self.b0 as i32
        }
    }
    /// Ticks from REQ start at the bus to DOUT bit 0 there.
    pub fn response(&self) -> i64 {
        23 + 48 * self.h as i64 + 24 * self.c as i64
    }
    /// Ring phase rule: REQ may start at absolute tick T when this is zero.
    pub fn phase_error(&self, t: i64, write: bool) -> i64 {
        (t + 24 * self.h as i64 + 20 + 2 * write as i64
            - (80 * self.b0 as i64 + 32 * self.c as i64 + 128 * self.k as i64))
            .rem_euclid(512)
    }
}

/// A word converter: a deserializer of `nd` latches (rows F, T, L at y0..y0+2)
/// and a serializer of `ns` cells (rows O, G at y0+3, y0+4).
///
/// Deserializer: the stream enters T_0 from the west, flowing east one cell a
/// tick; a two-tick token enters F_{nd-1} from the east and flows west. If
/// bit 0 enters T_0 at t and the token enters F_{nd-1} at t + nd - 2, latch i
/// holds bit nd - 1 - i in both phases of its two-tick loop.
///
/// Serializer: a token entering G_{ns-1} from the east at t makes O_{ns-1}
/// output the value of cell ns - 1 - e at t + 2 + 2e (two ticks each).
/// Cells below nd take the latch above; listed `entries` read a net from the
/// north; others are zero.
#[derive(Clone, Copy, Debug)]
pub struct Conv {
    pub x0: i32,
    pub y0: i32,
    pub nd: i32,
    pub ns: i32,
}

impl Conv {
    pub fn lay(g: &mut Grid, x0: i32, y0: i32, nd: i32, ns: i32, entries: &[i32]) -> Conv {
        for i in 0..nd {
            let x = x0 + i;
            if i > 0 {
                g.route((x, y0), E, W);
            }
            g.route((x, y0), E, S);
            if i + 1 < nd {
                g.route((x, y0 + 1), W, E);
            }
            g.put((x, y0 + 1), S, N | W | S, 'L', |v: In| {
                if v.n() { v.w() } else { v.s() }
            });
            g.route((x, y0 + 2), N, N);
            g.route((x, y0 + 2), N, S);
        }
        for i in 0..ns {
            let x = x0 + i;
            if i < nd || entries.contains(&i) {
                g.put((x, y0 + 3), E, W | N | S, 'O', |v: In| v.w() || (v.n() && v.s()));
            } else {
                g.route((x, y0 + 3), W, E);
            }
            if i > 0 {
                g.route((x, y0 + 4), E, W);
            }
            g.route((x, y0 + 4), E, N);
        }
        Conv { x0, y0, nd, ns }
    }
    pub fn data_in(&self) -> End {
        End::Pin((self.x0, self.y0 + 1), W)
    }
    pub fn f_in(&self) -> End {
        End::Pin((self.x0 + self.nd - 1, self.y0), E)
    }
    pub fn g_in(&self) -> End {
        End::Pin((self.x0 + self.ns - 1, self.y0 + 4), E)
    }
    /// The serial output: the east output of O_{ns-1}.
    pub fn out(&self) -> (P, u8) {
        ((self.x0 + self.ns - 1, self.y0 + 3), E)
    }
    /// Latch i's level (south output of its loop cell).
    pub fn latch(&self, i: i32) -> (P, u8) {
        ((self.x0 + i, self.y0 + 2), S)
    }
    pub fn entry(&self, i: i32) -> End {
        End::Pin((self.x0 + i, self.y0 + 3), N)
    }
    fn rect(&self) -> (i32, i32, i32, i32) {
        let rows = if self.ns > 0 { 5 } else { 3 };
        (self.x0, self.y0, self.nd.max(self.ns), rows)
    }
}

/// A reserved box for a serpentine delay of `w` columns and `r` rows (even).
/// The signal enters the corner cell (x0, y_in) from the west and leaves the
/// other west corner toward the west; `up` puts the entry at the bottom.
#[derive(Clone, Copy, Debug)]
pub struct Delay {
    pub x0: i32,
    pub y0: i32,
    pub w: i32,
    pub r: i32,
    pub up: bool,
}

impl Delay {
    pub fn entry(&self) -> P {
        (self.x0, if self.up { self.y0 + self.r - 1 } else { self.y0 })
    }
    pub fn exit(&self) -> P {
        (self.x0, if self.up { self.y0 } else { self.y0 + self.r - 1 })
    }
    pub fn fits(&self, len: i32) -> bool {
        len % 2 == 0 && len >= self.r && len <= self.w * self.r
    }
    /// Lay exactly `len` wire cells.
    pub fn lay(&self, g: &mut Grid, len: i32) {
        assert!(self.fits(len), "delay {self:?} cannot hold {len}");
        let pairs = self.r / 2;
        let half = len / 2;
        let mut cells = Vec::new();
        for p in 0..pairs {
            let l = half / pairs + i32::from(p < half % pairs);
            let (ya, yb) = if self.up {
                (self.y0 + self.r - 1 - 2 * p, self.y0 + self.r - 2 - 2 * p)
            } else {
                (self.y0 + 2 * p, self.y0 + 2 * p + 1)
            };
            for x in self.x0..self.x0 + l {
                cells.push((x, ya));
            }
            for x in (self.x0..self.x0 + l).rev() {
                cells.push((x, yb));
            }
        }
        assert_eq!(cells.len() as i32, len);
        g.wire(&cells, W, W);
    }
    /// The smallest box `w` wide holding `len` (plus some spare).
    pub fn sized(x0: i32, y0: i32, w: i32, len: i32, up: bool) -> Delay {
        let mut r = 2;
        while w * r < len + r + 16 {
            r += 2;
        }
        Delay { x0, y0, w, r, up }
    }
}

/// One stage of a delay chain: `d` ticks when the select is `when`.
struct Stage {
    name: String,
    d: i64,
    delay: Option<Delay>,
}

pub struct Mem {
    pub p: Pnr,
    pub chain: Chain,
    /// Tick at which the memory chain's token first leaves its cell 0.
    pub origin: i64,
    /// Array origin (west edge) and rows.
    pub x0: i32,
    pub ytop: i32,
    pub yr: i32,
    pub y0: i32,
    /// Trunk, decoder and arrays.
    pub big: Grid,
    /// Transmit line: the strip's output cell and direction.
    pub tx_out: (P, u8),
    /// Launch tick (G_L reads its token) relative to the CPU period.
    pub t_launch: i64,
    /// REQ start at the bus, relative to the period, for each word.
    pub stage_d: Vec<(String, i64)>,
    pub cells_ctl: usize,
    pub cells_trunk: usize,
    pub cells_array: usize,
    /// For the timing model: REQ start at bus 0 for an all-unselected chain,
    /// relative to the launch tick.
    pub base_req: i64,
    pub pol: bool,
    /// (j, w) of the par tap and its node read offset, for the timing model.
    pub par_first: i64,
    pub t_par: i64,
    pub t_q0: i64,
    pub t_r: i64,
    pub capture_b: i64,
    pub capture_a: i64,
    pub w_rv: i64,
}

/// Ticks relative to the CPU period are kept in 0..PERIOD.
fn md(t: i64) -> i64 {
    t.rem_euclid(PERIOD)
}

pub const YTOP: i32 = 301;
pub const X0: i32 = 140;

/// Bus y of trunk bus index b.
pub fn bus_y(yr: i32, b: i32) -> i32 {
    yr + 14 * b
}

pub fn build(cpu: &Cpu) -> Mem {
    let (cx0, cy0, cx1, cy1) = cpu.p.area;
    let ytop = YTOP;
    let x0 = X0;
    let yr = ytop + 2;
    let y0 = yr + 28;
    let area = (0, 0, 345, ytop - 1);
    let mut p = Pnr::new(area);
    for x in cx0..=cx1 {
        for y in cy0..=cy1 {
            p.keepout.insert((x, y));
        }
    }
    // The host drives the UART line into the CPU's east edge.
    for (n, c, d) in &cpu.host {
        if n == "urx" {
            let (dx, dy) = crate::grid::step_of(*d);
            p.keepout.insert((c.0 + dx, c.1 + dy));
        }
    }
    let reserve = |p: &mut Pnr, x: i32, y: i32, w: i32, h: i32| {
        for xx in x..x + w {
            for yy in y..y + h {
                p.keepout.insert((xx, yy));
            }
        }
    };

    // ---- Chain and starter (same parity class as the CPU's: sx + sy odd).
    let ch = chain::lay(&mut p.g, 244, 136, 7, PERIOD as usize);
    let (sx, sy) = (236, 133);
    p.g.put((sx, sy), E, 0, 'K', |_: In| true);
    p.g.put((sx + 1, sy), E, W | E, 'A', |i: In| i.w() && !i.e());
    p.g.put((sx + 1, sy), N, W | E, 'A', |i: In| i.w() && !i.e());
    p.g.put((sx + 2, sy), W, W | S, 'B', |i: In| i.w() || i.s());
    p.g.put((sx + 2, sy), S, W | S, 'B', |i: In| i.w() || i.s());
    p.g.put((sx + 2, sy + 1), N, N, 'u', |i: In| i.n());
    p.drive("mpulse", (sx + 1, sy), N);
    p.sink("mpulse", ch.inject, N);

    // ---- Converters and the transmitter strip.
    let ad = Conv::lay(&mut p.g, 2, 136, 22, 0, &[]);
    let txd = Conv::lay(&mut p.g, 30, 136, 8, 0, &[]);
    // DIN serializer entries: e -> cell 73 - e.
    let id_cells: Vec<(i32, &str)> = vec![
        (73, "c"),
        (72, "h0"),
        (71, "h1"),
        (70, "h2"),
        (69, "h3"),
        (68, "h4"),
        (67, "h5"),
        (65, "wrL"),
    ];
    let dc = Conv::lay(
        &mut p.g,
        44,
        142,
        64,
        74,
        &id_cells.iter().map(|c| c.0).collect::<Vec<_>>(),
    );
    let hc = Conv::lay(&mut p.g, 44, 170, 64, 64, &[]);
    for c in [ad, txd, dc, hc] {
        let (x, y, w, h) = c.rect();
        reserve(&mut p, x, y, w, h);
    }
    for x in dc.x0 + dc.nd..dc.x0 + dc.ns {
        for y in dc.y0..dc.y0 + 3 {
            p.keepout.remove(&(x, y));
        }
    }
    let (xs, ys) = (250, 160);
    lay_tx(&mut p.g, xs, ys);
    reserve(&mut p, xs, ys, 73, 1);
    p.keepout.insert((xs + 65, ys + 1));
    let tx_out = ((xs + 65, ys), S);

    // ---- CPU pins.
    p.drive("res", cpu.ram_a.0, cpu.ram_a.1);
    p.drive("ramD", cpu.ram_d.0, cpu.ram_d.1);
    for b in 0..3 {
        let (c, d) = cpu.side[b];
        p.drive(&format!("sd{b}"), c, d);
    }
    let rv_pin = cpu.host.iter().find(|h| h.0 == "rv").unwrap();
    let hy_pin = cpu.host.iter().find(|h| h.0 == "hostY").unwrap();

    // ---- Request decode and latches.
    let _side = p.node((44, 134), 's', &["sd0", "sd1", "sd2"], &["isReq", "wrS", "isRegS"], |v| {
        let s = v[0] as u8 | (v[1] as u8) << 1 | (v[2] as u8) << 2;
        vec![(1..=4).contains(&s), s == 2 || s == 4, s == 3 || s == 4]
    });
    let ga = p.node((26, 134), 'a', &["tokA", "isReq"], &["FA", "flt"], |v| {
        vec![v[0] && v[1], v[0] && v[1]]
    });
    let latch = |p: &mut Pnr, at: P, d: &str, tok: &str, q: &str| -> NodeId {
        let n = p.node(at, 'q', &[d, tok, q], &[q], |v| {
            vec![if v[1] { v[0] } else { v[2] }]
        });
        p.timed(q, End::Node(n), 1);
        n
    };
    latch(&mut p, (48, 134), "wrS", "flt", "wrL");
    latch(&mut p, (52, 134), "isRegS", "flt", "isRegL");
    for k in 0..22 {
        let (c, d) = ad.latch(21 - k);
        p.drive(&format!("a{k}"), c, d);
    }
    // Field multiplexers: memory word or register index.
    let mux = |p: &mut Pnr, at: P, name: &str, mem: &str, reg: Option<&str>, kind: u8, both: bool| {
        let mut ins = vec![mem, "isRegL"];
        if let Some(r) = reg {
            ins.push(r);
        }
        let nn = format!("n{name}");
        let outs: Vec<&str> = if both { vec![name, &nn] } else { vec![name] };
        p.node(at, 'x', &ins, &outs, move |v| {
            let val = match kind {
                0 => {
                    if v[1] { v[2] } else { v[0] }
                }
                1 => !v[1] && v[0],
                _ => v[1] || v[0],
            };
            if both { vec![val, !val] } else { vec![val] }
        });
    };
    let mx = |i: i32| (4 + 2 * i, 180);
    mux(&mut p, mx(0), "b0", "a3", Some("a0"), 0, true);
    mux(&mut p, mx(1), "c", "a4", Some("a1"), 0, false);
    mux(&mut p, mx(2), "k0", "a5", Some("a2"), 0, false);
    mux(&mut p, mx(3), "k1", "a6", Some("a3"), 0, false);
    mux(&mut p, mx(4), "h0", "a7", Some("a4"), 0, false);
    for i in 1..6 {
        mux(&mut p, mx(4 + i), &format!("h{i}"), &format!("a{}", 7 + i), None, 1, false);
    }
    for i in 0..6 {
        mux(&mut p, mx(10 + i), &format!("r{i}"), &format!("a{}", 13 + i), None, 2, true);
    }
    p.node((40, 180), 't', &["a21", "wrL", "isRegL"], &["isTX"], |v| {
        vec![v[0] && v[1] && !v[2]]
    });
    let gb = p.node((110, 139), 'b', &["tokB", "isReq"], &["FB", "FT"], |v| {
        vec![v[0] && v[1], v[0] && v[1]]
    });
    // TX data: TXD latch i holds bit 7 - i.
    for k in 0..8 {
        let (c, d) = txd.latch(7 - k);
        let n = format!("tb{k}");
        p.drive(&n, c, d);
        p.sink(&n, (xs + 56 - 8 * k, ys), N);
    }
    for &(i, n) in &id_cells {
        let e = dc.entry(i);
        if let End::Pin(c, d) = e {
            p.sink(n, c, d);
        }
    }

    // ---- Launch, completion and rv.
    let gl = p.node((140, 160), 'l', &["tokL", "isReq", "isTX"], &["launch", "txs", "dres"], |v| {
        let go = v[0] && v[1];
        vec![go && !v[2], go && v[2], go]
    });
    p.sink("txs", (xs + 64, ys), N);
    let done = p.node((120, 158), 'd', &["Fdone", "txs", "dres", "done"], &["done"], |v| {
        vec![v[0] || v[1] || (v[3] && !v[2])]
    });
    p.timed("done", End::Node(done), 1);
    let pend = p.node((124, 158), 'p', &["dres", "rtok", "rv", "pend"], &["pend"], |v| {
        vec![v[0] || (v[3] && !(v[1] && v[2]))]
    });
    p.timed("pend", End::Node(pend), 1);
    let rn = p.node((128, 158), 'R', &["pend", "done", "tokR", "rv"], &["rv"], |v| {
        vec![if v[2] { v[0] && v[1] } else { v[3] }]
    });
    p.timed("rv", End::Node(rn), 1);
    p.sink("rv", rv_pin.1, rv_pin.2);
    let parn = p.node((136, 166), 'P', &["tokP", "par"], &["par"], |v| {
        vec![if v[0] { !v[1] } else { v[1] }]
    });
    p.timed("par", End::Node(parn), 1);
    let gh = p.node((112, 176), 'H', &["tokH", "rv", "wrL"], &["gH"], |v| {
        vec![v[0] && v[1] && !v[2]]
    });

    // ---- Forward delay chain: stage 0 is k1 ^ par ^ isReg (256).
    // (name, select net, delay, select when)
    let fwd: Vec<(&str, i64, bool)> = vec![
        ("b0", 66, true),
        ("c", 32, true),
        ("k0", 128, true),
        ("h0", 24, false),
        ("h1", 48, false),
        ("h2", 96, false),
        ("h3", 192, false),
        ("h4", 128, true),
        ("h5", 256, true),
        ("r0", 28, false),
        ("r1", 56, false),
        ("r2", 112, false),
        ("r3", 224, false),
        ("r4", 64, true),
        ("r5", 128, true),
        ("wrL", 2, false),
    ];
    let pol = Rc::new(Flag::new(false));
    let xq = 152;
    let mut yq = 168;
    let mut qs: Vec<NodeId> = Vec::new();
    let mut stages: Vec<Stage> = Vec::new();
    {
        let pol = pol.clone();
        let q0 = p.node((xq, yq), 'Q', &["launch", "k1", "par", "isRegL"], &["fd0", "fl0"], move |v| {
            let s = v[1] ^ v[2] ^ v[3] ^ pol.get();
            vec![v[0] && !s, v[0] && s]
        });
        qs.push(q0);
    }
    let mut ds: Vec<i64> = vec![256];
    for &(_, d, _) in &fwd {
        ds.push(d);
    }
    for (k, &d) in ds.iter().enumerate() {
        let delay = (d > 8).then(|| {
            let dl = Delay::sized(xq + 3, yq, 40, d as i32, false);
            reserve(&mut p, dl.x0, dl.y0, dl.w, dl.r);
            dl
        });
        let h = delay.map_or(2, |dl| dl.r + 1);
        yq += h;
        let (din, dlin) = (format!("fd{k}"), format!("fl{k}"));
        let dlout = if delay.is_some() { format!("fe{k}") } else { dlin.clone() };
        if let Some(dl) = delay {
            p.sink(&dlin, dl.entry(), W);
            p.drive(&dlout, dl.exit(), W);
        }
        let node = if k + 1 < ds.len() {
            let (sel, _, when) = fwd[k];
            let (nd, nl) = (format!("fd{}", k + 1), format!("fl{}", k + 1));
            p.node((xq, yq), 'Q', &[&din, &dlout, sel], &[&nd, &nl], move |v| {
                let x = v[0] || v[1];
                let s = v[2] == when;
                vec![x && !s, x && s]
            })
        } else {
            p.node((xq, yq), 'Q', &[&din, &dlout], &["tset", "trst", "tg"], |v| {
                let x = v[0] || v[1];
                vec![x, x, x]
            })
        };
        qs.push(node);
        stages.push(Stage {
            name: if k == 0 { "k1^par".into() } else { fwd[k - 1].0.into() },
            d,
            delay,
        });
    }
    let _q_last = *qs.last().unwrap();
    // REQ: set/reset latch, reset 146 ticks after set.
    let sr = p.node((xq - 6, yq + 2), 'S', &["tset", "trst2", "req"], &["req"], |v| {
        vec![v[0] || (v[2] && !v[1])]
    });
    p.timed("req", End::Node(sr), 1);
    let rdl = Delay::sized(xq + 3, yq + 2, 40, REQ_LEN as i32, false);
    reserve(&mut p, rdl.x0, rdl.y0, rdl.w, rdl.r);
    p.sink("trst", rdl.entry(), W);
    p.drive("trst2", rdl.exit(), W);
    // Trunk pins.
    p.sink("req", (x0 - 2, ytop), N);
    p.drive("din", dc.out().0, dc.out().1);
    p.sink("din", (x0 - 3, ytop), N);
    p.sink("tg", g_pos(dc), E);

    // ---- Marker chain (upward from the trunk top): c (24), h_i (48 << i).
    let mstages: Vec<(&str, i64)> = vec![
        ("c", 24),
        ("h0", 48),
        ("h1", 96),
        ("h2", 192),
        ("h3", 384),
        ("h4", 768),
        ("h5", 1536),
    ];
    // Pads absorbing the difference between the marker and DOUT paths.
    let xm = 56;
    let mut ym = ytop - 4;
    let mpad = Delay { x0: xm + 3, y0: ym - 9, w: 40, r: 10, up: true };
    reserve(&mut p, mpad.x0, mpad.y0, mpad.w, mpad.r);
    p.drive("mk", (x0 - 5, ytop), N);
    p.sink("mk", mpad.entry(), W);
    p.drive("mk2", mpad.exit(), W);
    ym -= 11;
    let mut ps: Vec<NodeId> = Vec::new();
    let mut mdel: Vec<Delay> = Vec::new();
    {
        let n = p.node((xm, ym), 'M', &["mk2", "c"], &["md0", "ml0"], |v| {
            vec![v[0] && !v[1], v[0] && v[1]]
        });
        ps.push(n);
    }
    for (k, &(_, d)) in mstages.iter().enumerate() {
        let mut r = 2;
        while 40 * r < d as i32 + 2 * r + 24 {
            r += 2;
        }
        let dl = Delay { x0: xm + 3, y0: ym - r, w: 40, r, up: true };
        reserve(&mut p, dl.x0, dl.y0, dl.w, dl.r);
        mdel.push(dl);
        ym -= r + 1;
        let (din, dlin, dlout) = (format!("md{k}"), format!("ml{k}"), format!("me{k}"));
        p.sink(&dlin, dl.entry(), W);
        p.drive(&dlout, dl.exit(), W);
        let n = if k + 1 < mstages.len() {
            let sel = mstages[k + 1].0;
            let (nd, nl) = (format!("md{}", k + 1), format!("ml{}", k + 1));
            p.node((xm, ym), 'M', &[&din, &dlout, sel], &[&nd, &nl], |v| {
                let x = v[0] || v[1];
                vec![x && !v[2], x && v[2]]
            })
        } else {
            p.node((xm, ym), 'M', &[&din, &dlout], &["ma", "mb"], |v| {
                let x = v[0] || v[1];
                vec![x, x]
            })
        };
        ps.push(n);
    }
    let ed = p.node((xm + 4, ym - 2), 'e', &["ma", "mb"], &["FD", "Fdone"], |v| {
        vec![v[0] && !v[1], v[0] && !v[1]]
    });
    let dpad = Delay { x0: 112, y0: 200, w: 30, r: 10, up: false };
    reserve(&mut p, dpad.x0, dpad.y0, dpad.w, dpad.r);
    p.drive("dout", (x0 - 4, ytop), N);
    p.sink("dout", dpad.entry(), W);
    p.drive("dout2", dpad.exit(), W);
    if let End::Pin(c, d) = hc.data_in() {
        p.sink("dout2", c, d);
    }
    if let End::Pin(c, d) = hc.f_in() {
        p.sink("FD", c, d);
    }
    if let End::Pin(c, d) = hc.g_in() {
        p.sink("gH", c, d);
    }
    p.drive("hy", hc.out().0, hc.out().1);
    p.sink("hy", hy_pin.1, hy_pin.2);
    // Decoder literals: r_i, !r_i, b0, !b0.
    for i in 0..6 {
        p.sink(&format!("r{i}"), (lit_x(x0, 2 * i), ytop), N);
        p.sink(&format!("nr{i}"), (lit_x(x0, 2 * i + 1), ytop), N);
    }
    p.sink("b0", (lit_x(x0, 12), ytop), N);
    p.sink("nb0", (lit_x(x0, 13), ytop), N);
    // Converter pins.
    for (net, c) in [("res", ad), ("ramD", dc)] {
        if let End::Pin(q, d) = c.data_in() {
            p.sink(net, q, d);
        }
    }
    if let End::Pin(q, d) = txd.data_in() {
        p.sink("ramD", q, d);
    }
    for (net, c) in [("FA", ad), ("FB", dc), ("FT", txd)] {
        if let End::Pin(q, d) = c.f_in() {
            p.sink(net, q, d);
        }
    }

    // ================= Timing =================
    let a_t0 = cpu.ram_a.2;
    let w_inj = p.timed_auto("mpulse", End::Pin(ch.inject, N), 4) as i64;
    let origin = 3 + w_inj;
    let offset = cpu.origin - origin;
    let mut tp = Tapper {
        used: HashSet::new(),
        min_slack: 8,
    };
    // Address capture.
    let w_res = p.timed_auto("res", ad.data_in(), 2) as i64;
    let t_fa = a_t0 + w_res + ad.nd as i64 - 2;
    let w_fa = p.timed_auto("FA", ad.f_in(), 2) as i64;
    let capture_a = t_fa;
    tp.tap(&mut p, &ch, "tokA", &[(End::Node(ga), t_fa - w_fa - 1)], offset);
    // B capture: the B loop repeats every 128 ticks; take bit 0 after 200.
    let b0t = (cpu.ram_d.2 + cpu.reg_t0 + 4).rem_euclid(128);
    let mut tb = b0t;
    while tb < 200 {
        tb += 128;
    }
    let w_b = p.timed_auto("ramD", dc.data_in(), 2) as i64;
    let t_fb = tb + w_b + dc.nd as i64 - 2;
    let w_fb = p.timed_auto("FB", dc.f_in(), 2) as i64;
    let w_ft = p.timed_auto("FT", txd.f_in(), 2) as i64;
    let gb_out = t_fb - w_fb;
    // TXD: bit 0 must enter T_0 at gb_out + w_ft - 6.
    let t_d0t = gb_out + w_ft - (txd.nd as i64 - 2);
    crate::cpu::timed_mod(&mut p, "ramD", txd.data_in(), t_d0t - b0t, 2);
    tp.tap(&mut p, &ch, "tokB", &[(End::Node(gb), gb_out - 1)], offset);

    // Forward chain wire counts.
    let w_l0 = p.timed_auto("launch", End::Node(qs[0]), 2) as i64;
    let mut base = 1 + w_l0; // G_L output .. Q_0 read, from G_L's read
    let mut stage_d = Vec::new();
    for (k, st) in stages.iter().enumerate() {
        let next = End::Node(qs[k + 1]);
        let (din, dlin) = (format!("fd{k}"), format!("fl{k}"));
        let mut w_dir = p.timed_auto(&din, next, 2) as i64;
        match st.delay {
            Some(dl) => {
                let dlout = format!("fe{k}");
                let w_in = p.timed_auto(&dlin, End::Pin(dl.entry(), W), 0) as i64;
                let w_out = p.timed_auto(&dlout, next, 0) as i64;
                let mut len = st.d + w_dir - w_in - w_out;
                while len < dl.r as i64 {
                    w_dir += 2;
                    len += 2;
                }
                p.timed(&din, next, w_dir as u32);
                dl.lay(&mut p.g, len as i32);
            }
            None => {
                p.timed(&dlin, next, (w_dir + st.d) as u32);
            }
        }
        base += 1 + w_dir;
        stage_d.push((st.name.clone(), st.d));
    }
    // base: from G_L's read to Q_last's read; Q_last outputs one tick later.
    let o_last = base + 1;
    let w_set = p.timed_auto("tset", End::Node(sr), 2) as i64;
    {
        let w1 = p.timed_auto("trst", End::Pin(rdl.entry(), W), 0) as i64;
        let w2 = p.timed_auto("trst2", End::Node(sr), 0) as i64;
        let len = w_set + REQ_LEN - w1 - w2;
        rdl.lay(&mut p.g, len as i32);
    }
    let mut w_req = p.timed_auto("req", End::Pin((x0 - 2, ytop), N), 2) as i64;
    let w_g = p.timed_auto("tg", End::Pin(g_pos(dc), E), 2) as i64;
    let mut w_din = p.timed_auto("din", End::Pin((x0 - 3, ytop), N), 2) as i64;
    // w_g + w_din + 2 == w_set + w_req
    let lhs = w_g + w_din + 2;
    let rhs = w_set + w_req;
    assert_eq!((lhs - rhs).rem_euclid(2), 0, "DIN/REQ parity");
    if lhs < rhs {
        w_din += rhs - lhs;
    } else {
        w_req += lhs - rhs;
    }
    p.timed("din", End::Pin((x0 - 3, ytop), N), w_din as u32);
    p.timed("req", End::Pin((x0 - 2, ytop), N), w_req as u32);
    // REQ start at bus b (gate output), from G_L's read, chain unselected:
    // Q_last out o_last, SR reads +w_set, REQ leaves SR +1, top +w_req,
    // bus row +(y - ytop), gate +2.
    let base_req = o_last + w_set + 1 + w_req + 2 - ytop as i64;
    // Launch tick: the reference word (RAM row 0, all fields 0, read) must
    // meet the phase rule; the chain then covers every word.
    let reference = Loc { b0: 0, c: 0, k: 0, h: 0, row: 0 };
    let unsel: i64 = stages
        .iter()
        .zip(std::iter::once(true).chain(fwd.iter().map(|f| f.2)))
        .skip(1)
        .filter(|(_, when)| !*when)
        .map(|(s, _)| s.d)
        .sum();
    let req_ref = |tl: i64| cpu.origin + tl + base_req + unsel + bus_y(yr, reference.bus()) as i64;
    let t_min = (capture_a + 2 * 22 + 60).max(t_fb + 80);
    let mut t_l = t_min;
    while reference.phase_error(req_ref(t_l), false) != 0 {
        t_l += 1;
    }
    tp.tap(&mut p, &ch, "tokL", &[(End::Node(gl), t_l)], offset);
    // par: toggled half a period away from Q_0's read.
    let t_q0 = t_l + 1 + w_l0;
    let w_ptok = 0;
    let _ = w_ptok;
    let w_par = p.timed_auto("par", End::Node(qs[0]), 2) as i64;
    let t_par = t_q0 + 640;
    let (jp, wp) = tp.tap(&mut p, &ch, "tokP", &[(End::Node(parn), t_par - w_par - 1)], offset);
    // First toggle seen by Q_0 (absolute): the token reaches tap jp at
    // origin + jp, the par node at + wp, its output at + 1, Q_0 at + w_par.
    let par_first = origin + jp as i64 + wp as i64 + 1 + w_par;
    // Q_0 in period n reads par = number of toggles so far, mod 2. Choose
    // pol so that k1 ^ par ^ pol == k1 ^ (n mod 2).
    let toggles = |n: i64| -> i64 {
        let t = cpu.origin + PERIOD * n + t_q0;
        if t < par_first { 0 } else { (t - par_first) / PERIOD + 1 }
    };
    let pv = (toggles(3) + 3).rem_euclid(2) == 1;
    for n in 1..8 {
        assert_eq!((toggles(n) + n).rem_euclid(2) == 1, pv, "par pattern");
    }
    pol.set(pv);

    // Marker and DOUT paths: marker base == dout path + 85.
    let w_m0 = p.timed_auto("mk", End::Pin(mpad.entry(), W), 0) as i64;
    let w_m0b = p.timed_auto("mk2", End::Node(ps[0]), 2) as i64;
    let mut mbase = w_m0 + w_m0b + 1;
    for (k, &(_, d)) in mstages.iter().enumerate() {
        let next = End::Node(if k + 1 < mstages.len() { ps[k + 1] } else { ps[k + 1] });
        let dl = mdel[k];
        let mut w_dir = p.timed_auto(&format!("md{k}"), next, 2) as i64;
        let w_in = p.timed_auto(&format!("ml{k}"), End::Pin(dl.entry(), W), 0) as i64;
        let w_out = p.timed_auto(&format!("me{k}"), next, 0) as i64;
        let mut len = d + w_dir - w_in - w_out;
        while len < dl.r as i64 {
            w_dir += 2;
            len += 2;
        }
        p.timed(&format!("md{k}"), next, w_dir as u32);
        dl.lay(&mut p.g, len as i32);
        mbase += w_dir + 1;
    }
    let w_ma = p.timed_auto("ma", End::Node(ed), 2) as i64;
    p.timed("mb", End::Node(ed), (w_ma + 2) as u32);
    let w_fd = p.timed_auto("FD", hc.f_in(), 2) as i64;
    mbase += w_ma + 1 + w_fd;
    let w_d0 = p.timed_auto("dout", End::Pin(dpad.entry(), W), 0) as i64;
    let w_d1 = p.timed_auto("dout2", hc.data_in(), 2) as i64;
    // marker: mbase + mpad_len ; dout: w_d0 + dpad_len + w_d1 (+85)
    let need = w_d0 + w_d1 + 85 - mbase; // = mpad_len - dpad_len
    let (mlen, dlen) = if need >= mpad.r as i64 + dpad.r as i64 {
        (need + dpad.r as i64, dpad.r as i64)
    } else {
        let dl = (mpad.r as i64 - need).max(dpad.r as i64);
        (need + dl, dl)
    };
    assert!(mlen % 2 == 0 && dlen % 2 == 0, "pad parity {mlen} {dlen}");
    mpad.lay(&mut p.g, mlen as i32);
    dpad.lay(&mut p.g, dlen as i32);
    // hostY: bit 0 leaves the pin at host_y0.
    let w_hy = p.timed_auto("hy", End::Pin(hy_pin.1, hy_pin.2), 2) as i64;
    let w_gh = p.timed_auto("gH", hc.g_in(), 2) as i64;
    let t_gh = cpu.host_y0 - 2 - w_hy;
    tp.tap(&mut p, &ch, "tokH", &[(End::Node(gh), md(t_gh - w_gh - 1))], offset);
    // rv: reaches the pin exactly at the period start.
    let w_rv = p.timed_auto("rv", End::Pin(rv_pin.1, rv_pin.2), 2) as i64;
    let t_r = md(-1 - w_rv);
    tp.tap(&mut p, &ch, "tokR", &[(End::Node(rn), t_r)], offset);
    tp.tap(&mut p, &ch, "rtok", &[(End::Node(pend), md(t_r + 640))], offset);
    // done: a TX completion must not be cleared by its own launch.
    let w_dr = p.timed_auto("dres", End::Node(done), 2) as i64;
    let w_tx = p.timed_auto("txs", End::Node(done), 2) as i64;
    if w_tx < w_dr {
        p.timed("txs", End::Node(done), w_dr as u32);
    }
    for n in [
        "isReq", "wrS", "isRegS", "flt", "wrL", "isRegL", "isTX", "Fdone", "dres", "pend", "par",
        "launch",
    ] {
        p.bound(n, 400);
    }

    if let Ok(f) = std::env::var("MEM_PLACE_ONLY") {
        std::fs::write(f, p.debug_view()).unwrap();
        std::process::exit(0);
    }
    p.verbose = true;
    let cache = std::env::var("MEM_ROUTE_CACHE").unwrap_or_else(|_| {
        concat!(env!("CARGO_MANIFEST_DIR"), "/../target/mem_routes.txt").to_string()
    });
    p.route_cached(&cache);
    p.compile();
    let cells_ctl = p.g.cells.len();

    // ---- Trunk, decoder and arrays.
    let mut big = Grid::new();
    let nbus = 2 + 2 * ROWS as i32;
    let codes: Vec<(u32, u32)> = (0..nbus)
        .map(|b| if b < 2 { (63, b as u32) } else { (((b - 2) / 2) as u32, (b % 2) as u32) })
        .collect();
    lay_trunk(&mut big, x0, ytop, yr, &codes);
    let cells_trunk = big.cells.len();
    let regs = SerialArray::new(2, 1).unwrap();
    let ram = SerialArray::new(COLS, ROWS).unwrap();
    put_array(&mut big, &regs, x0, yr);
    put_array(&mut big, &ram, x0, y0);
    let cells_array = big.cells.len() - cells_trunk;

    Mem {
        p,
        chain: ch,
        origin,
        x0,
        ytop,
        yr,
        y0,
        big,
        tx_out,
        t_launch: t_l,
        stage_d,
        cells_ctl,
        cells_trunk,
        cells_array,
        base_req,
        pol: pv,
        par_first,
        t_par,
        t_q0,
        t_r,
        capture_b: t_fb,
        capture_a,
        w_rv,
    }
}

fn g_pos(c: Conv) -> P {
    (c.x0 + c.ns - 1, c.y0 + 4)
}

/// Decoder literal column l (0..14) west of the trunk.
pub fn lit_x(x0: i32, l: i32) -> i32 {
    x0 - 19 + l
}

/// The transmitter strip of `uart_tx` at (xs, ys).
fn lay_tx(g: &mut Grid, xs: i32, ys: i32) {
    let src = crate::uart_tx::grid();
    for (&(x, y), c) in &src.cells {
        g.cells.insert((xs + x, ys + y), c.clone());
    }
}

/// Fixed cells of a SerialArray at (x0, y0).
pub(crate) fn put_array(g: &mut Grid, m: &SerialArray, x0: i32, y0: i32) {
    for y in 0..m.height() {
        for x in 0..m.width() {
            let lut = m.lut(x, y);
            if lut != 0 {
                let mut c = Cell {
                    tag: 'm',
                    ..Default::default()
                };
                for i in 0..16 {
                    c.table[i] = (lut >> (4 * i) & 15) as u8;
                    c.outs |= c.table[i];
                }
                for d in DIRS {
                    let i = d.trailing_zeros() as usize;
                    if (0..16).any(|a| c.table[a] != c.table[a ^ (1 << i)]) {
                        c.ins |= d;
                    }
                }
                let at = (x0 + x as i32, y0 + y as i32);
                assert!(!g.used(at), "array cell {at:?} taken");
                g.cells.insert(at, c);
            }
        }
    }
}

/// Trunk west of the arrays (columns x0-5..x0-1: marker up, DOUT up, DIN
/// down, REQ down, gates) and the decoder (constant column x0-20, literal
/// columns x0-19..x0-6). Bus b sits at yr + 14b; codes[b] = (row code, b0).
fn lay_trunk(g: &mut Grid, x0: i32, ytop: i32, yr: i32, codes: &[(u32, u32)]) {
    let nb = codes.len() as i32;
    let buses: Vec<i32> = (0..nb).map(|b| bus_y(yr, b)).collect();
    let ylast = *buses.last().unwrap();
    let is = |set: &[i32], y: i32| set.contains(&y);
    let mrow: Vec<i32> = buses.iter().map(|y| y - 1).collect();
    let drow: Vec<i32> = buses.iter().map(|y| y + 1).collect();
    let erow: Vec<i32> = buses.iter().map(|y| y + 2).collect();
    let (xg, xr, xi, xd, xm) = (x0 - 1, x0 - 2, x0 - 3, x0 - 4, x0 - 5);
    for y in ytop..=ylast + 2 {
        // REQ line.
        if y <= ylast {
            if y < ylast {
                g.route((xr, y), N, S);
            }
            if is(&buses, y) {
                g.route((xr, y), N, E);
                g.route((xr, y), E, W);
            }
            if is(&mrow, y) {
                g.route((xr, y), E, W);
            }
        }
        if is(&drow, y) || is(&erow, y) {
            g.route((xr, y), W, E);
        }
        // DIN line.
        if y <= ylast + 1 {
            if y < ylast + 1 {
                g.route((xi, y), N, S);
            }
            if is(&drow, y) {
                g.route((xi, y), N, E);
            }
            if is(&buses, y) || is(&mrow, y) {
                g.route((xi, y), E, W);
            }
        }
        if is(&erow, y) {
            g.route((xi, y), W, E);
        }
        // DOUT line (up).
        if y <= ylast {
            if is(&buses, y) {
                if y < ylast {
                    g.put((xd, y), N, S | E, 'D', |v: In| v.s() || v.e());
                } else {
                    g.route((xd, y), E, N);
                }
            } else {
                g.route((xd, y), S, N);
            }
            if is(&mrow, y) {
                g.route((xd, y), E, W);
            }
        }
        if is(&erow, y) {
            g.route((xd, y), W, E);
        }
        // Marker line (up).
        if y <= ylast - 1 {
            if is(&mrow, y) {
                if y < ylast - 1 {
                    g.put((xm, y), N, S | E, 'M', |v: In| v.s() || v.e());
                } else {
                    g.route((xm, y), E, N);
                }
            } else {
                g.route((xm, y), S, N);
            }
        }
        if is(&erow, y) {
            g.route((xm, y), W, E);
        }
        // Gates.
        if is(&buses, y) {
            g.put((xg, y), E, W | S | E, 'G', |v: In| v.w() && v.s());
            g.put((xg, y), N, W | S | E, 'G', |v: In| v.w() && v.s());
            g.route((xg, y), E, W);
        }
        if is(&mrow, y) {
            g.route((xg, y), S, W);
        }
        if is(&drow, y) {
            g.put((xg, y), E, W | S, 'G', |v: In| v.w() && v.s());
            g.route((xg, y), S, N);
        }
        if is(&erow, y) {
            g.route((xg, y), W, N);
        }
        // Decoder.
        let bi = erow.iter().position(|&e| e == y);
        if let Some(b) = bi {
            g.put((x0 - 20, y), E, 0, '1', |_: In| true);
            let (row, b0) = codes[b];
            for l in 0..14 {
                let x = lit_x(x0, l);
                let used = if l < 12 {
                    let bit = row >> (l / 2) & 1;
                    (l % 2 == 0) == (bit == 1)
                } else {
                    (l == 12) == (b0 == 1)
                };
                if used {
                    g.put((x, y), E, W | N, '&', |v: In| v.w() && v.n());
                } else {
                    g.route((x, y), W, E);
                }
            }
        }
        for l in 0..14 {
            if y < ylast + 2 {
                g.route((lit_x(x0, l), y), N, S);
            }
        }
    }
}
