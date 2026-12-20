//! The micro-ROM and the sequencer.
//!
//! Address p (0..SLOTS): side = p & 1, variant = (p >> 1) & 3, row address
//! a = p >> 3, held in physical row ROWS - 1 - a.
//!
//! The ROM array has ROWS = SLOTS / 8 rows and 4 columns per word bit (one per variant,
//! interleaved). A cell holds four bits: the south-flowing bitline ORs the
//! down bit of the side-0 word (wordline from the west) and of the side-1 word
//! (wordline from the east); the north-flowing bitline does the same for the
//! up bits (next address and next type). Wordlines are levels latched in the
//! decoder columns: DL west of the array for side 0, DR east for side 1.
//!
//! A decoder cell latches wl = (fire & sweep & side_ok) | (echo & !sweep),
//! the echo coming back from the first array cell of the row. The fire pulse
//! runs down the decoder column, delayed by 2a in the delay line; the sweep
//! runs up from the bottom and meets it in row ROWS - 1 - a, clearing every other
//! row on its way.
//!
//! Five mux rows under the array pick the variant for each down bit, five
//! above it for each up bit; the variant is latched one-hot, separately for
//! the up bits, which must show the old word until its decode is over.

use crate::grid::{E, In, N, S, W};
use crate::pnr::{End, NodeId, Pnr};
use crate::word::{BITS, DOWN_BITS, Image, SLOTS};

pub const ROWS: i32 = (SLOTS / 8) as i32;
pub const UP_BITS: u32 = BITS - DOWN_BITS;
/// Columns per variant: one per down bit (the up bits share the first ones).
pub const BITCOLS: i32 = DOWN_BITS as i32;
pub const COLS: i32 = 4 * BITCOLS;

pub struct Ctl {
    pub xr: i32,
    pub yr: i32,
    /// First stage of the fire delay line.
    pub s0: NodeId,
    pub vlatch: Vec<NodeId>,
    pub tlatch: Vec<NodeId>,
    pub addr_nodes: Vec<NodeId>,
}

/// Physical row of a row address.
pub fn row_of(a: usize) -> i32 {
    ROWS - 1 - a as i32
}

fn word_at(img: &Image, row: i32, var: i32, side: i32) -> u64 {
    let a = (ROWS - 1 - row) as usize;
    let p = a * 8 + (var as usize) * 2 + side as usize;
    if p < SLOTS { img.words[p] } else { 0 }
}

/// Cell column of variant `v` of bit column `b`.
pub fn col(b: i32, v: i32) -> i32 {
    4 * b + v
}

/// Lay the array, the mux rows and the decoder columns.
fn array(p: &mut Pnr, img: &Image, xr: i32, yr: i32) {
    let g = &mut p.g;
    for r in 0..ROWS {
        for c in 0..COLS {
            let (b, v) = (c / 4, c % 4);
            let w0 = word_at(img, r, v, 0);
            let w1 = word_at(img, r, v, 1);
            let down = |w: u64| (w >> b) & 1 == 1;
            let up = |w: u64| (b as u32) < UP_BITS && (w >> (DOWN_BITS + b as u32)) & 1 == 1;
            let (b1, b2, b3, b4) = (down(w0), down(w1), up(w0), up(w1));
            let at = (xr + c, yr + r);
            let all = N | E | S | W;
            g.put(at, S, all, 'r', move |i: In| {
                i.n() || (i.w() && b1) || (i.e() && b2)
            });
            g.put(at, N, all, 'r', move |i: In| {
                i.s() || (i.w() && b3) || (i.e() && b4)
            });
            if c == COLS - 1 {
                g.put(at, E, all, 'r', |i: In| i.e());
            } else {
                g.put(at, E, all, 'r', |i: In| i.w());
            }
            if c == 0 {
                g.put(at, W, all, 'r', |i: In| i.w());
            } else {
                g.put(at, W, all, 'r', |i: In| i.e());
            }
        }
        // Decoders.
        let dl = (xr - 1, yr + r);
        g.route(dl, N, S);
        g.route(dl, S, N);
        g.put(dl, E, N | S | E | W, 'D', |i: In| {
            (i.n() && i.s() && !i.w()) || (i.e() && !i.s())
        });
        let dr = (xr + COLS, yr + r);
        g.route(dr, N, S);
        g.route(dr, S, N);
        g.put(dr, W, N | S | E | W, 'D', |i: In| {
            (i.n() && i.s() && i.e()) || (i.w() && !i.s())
        });
        // Side lanes.
        let sl = (xr - 2, yr + r);
        let sr = (xr + COLS + 1, yr + r);
        if r < ROWS - 1 {
            g.route(sl, N, S);
            g.route(sr, N, S);
        }
        g.route(sl, N, E);
        g.route(sr, N, W);
    }
    // Mux rows: below (dir = 1) for the down bits, above (dir = -1) for the
    // up bits. "in" is the side facing the array.
    for (dir, y1) in [(1, yr + ROWS), (-1, yr - 1)] {
        let (to_array, away) = if dir == 1 { (N, S) } else { (S, N) };
        let nb = if dir == 1 { BITCOLS } else { UP_BITS as i32 };
        for c in 0..4 * nb {
            let v = c % 4;
            // Chain row: v < 3 continues east, v = 3 leaves away from the array.
            let at = (xr + c, y1);
            let ins = to_array | away | if v > 0 { W } else { 0 };
            let f = move |i: In| (v > 0 && i.w()) || (i.get(to_array) && i.get(away));
            if v < 3 {
                g_put(&mut p.g, at, E, ins, 'm', f);
            } else {
                g_put(&mut p.g, at, away, ins, 'm', f);
            }
            for k in 0..4 {
                let at = (xr + c, y1 + dir * (1 + k));
                if c < 4 * nb - 1 {
                    p.g.route(at, W, E);
                }
                if v == k {
                    p.g.route(at, W, to_array);
                } else if v > k {
                    p.g.route(at, away, to_array);
                }
                if v == 3 {
                    p.g.route(at, to_array, away);
                }
            }
        }
    }
}

fn g_put(
    g: &mut crate::grid::Grid,
    at: (i32, i32),
    out: u8,
    ins: u8,
    tag: char,
    f: impl Fn(In) -> bool,
) {
    g.put(at, out, ins, tag, f);
}

/// Build the ROM and the sequencer with the array's top-left cell at (xr, yr).
///
/// Nets left to the caller: inputs Z, C, Nf, rv, idx0..4 (opcode index),
/// f30..2 (funct3) as levels; fs0 (fire start pulse into the delay line),
/// swL, swR (sweeps into the decoder bottoms), vcap (variant capture), tcap
/// (copy of the variant to the up-bit mux, after the collision). The
/// down bits leave the bottom mux rows southward at (xr + col(b, 3), yr + ROWS + 4).
pub fn build(p: &mut Pnr, img: &Image, xr: i32, yr: i32) -> Ctl {
    array(p, img, xr, yr);
    let ytop = yr - 5; // top mux row M5', up bits leave north from here
    for k in 0..UP_BITS as i32 {
        p.drive(&format!("u{k}"), (xr + col(k, 3), ytop), N);
    }
    // Pins of the array.
    p.sink("fire", (xr - 1, yr), N);
    p.sink("fire", (xr + COLS, yr), N);
    p.sink("swL", (xr - 1, yr + ROWS - 1), S);
    p.sink("swR", (xr + COLS, yr + ROWS - 1), S);
    p.sink("side", (xr - 2, yr), N);
    p.sink("side", (xr + COLS + 1, yr), N);
    for k in 0..4 {
        p.sink(&format!("vs{k}"), (xr, yr + ROWS + 1 + k), W);
        p.sink(&format!("tvs{k}"), (xr, yr - 2 - k), W);
    }
    // Address logic, above the up-bit outputs.
    let ya = ytop - 4;
    let x0 = xr + 2;
    let mut addr_nodes = Vec::new();
    let mut nd =
        |p: &mut Pnr, at, tag, ins: &[&str], outs: &[&str], f: fn(&[bool]) -> Vec<bool>| {
            let id = p.node(at, tag, ins, outs, f);
            addr_nodes.push(id);
            id
        };
    // u0..u8 next, u9 dispatch op, u10 dispatch f3, u11 Z, u12 rv, u13 C, u14 lt.
    nd(
        p,
        (x0 + 40, ya),
        'c',
        &["u11", "Z", "u12", "rv"],
        &["cq1"],
        |v| vec![(v[0] && v[1]) || (v[2] && v[3])],
    );
    nd(
        p,
        (x0 + 46, ya),
        'c',
        &["u13", "C", "u14", "Nf"],
        &["cq2"],
        |v| vec![(v[0] && v[1]) || (v[2] && (v[1] ^ v[3]))],
    );
    nd(
        p,
        (x0 + 34, ya),
        'd',
        &["u9", "idx0", "u10", "f30"],
        &["dq0"],
        |v| vec![(v[0] && v[1]) || (v[2] && v[3])],
    );
    nd(
        p,
        (x0 + 38, ya - 3),
        's',
        &["u0", "dq0", "cq1", "cq2"],
        &["side"],
        |v| vec![v.iter().any(|&b| b)],
    );
    nd(
        p,
        (x0 + 22, ya),
        'e',
        &["u9", "idx1", "u10", "f31"],
        &["eq1"],
        |v| vec![(v[0] && v[1]) || (v[2] && v[3])],
    );
    nd(
        p,
        (x0 + 28, ya),
        'e',
        &["u9", "idx2", "u10", "f32"],
        &["eq2"],
        |v| vec![(v[0] && v[1]) || (v[2] && v[3])],
    );
    nd(p, (x0 + 22, ya - 3), 'a', &["u1", "eq1"], &["va1"], |v| {
        vec![v[0] || v[1]]
    });
    nd(p, (x0 + 28, ya - 3), 'a', &["u2", "eq2"], &["va2"], |v| {
        vec![v[0] || v[1]]
    });
    nd(
        p,
        (x0 + 12, ya),
        'a',
        &["u3", "u9", "idx3"],
        &["ra3"],
        |v| vec![v[0] || (v[1] && v[2])],
    );
    nd(
        p,
        (x0 + 16, ya),
        'a',
        &["u4", "u9", "idx4"],
        &["ra4"],
        |v| vec![v[0] || (v[1] && v[2])],
    );
    // Variant latches.
    let mut vlatch = Vec::new();
    let mut tlatch = Vec::new();
    for k in 0..4i32 {
        let sel = format!("vs{k}");
        let id = p.node(
            (x0 + 2 + 3 * k, ya - 6),
            'V',
            &["vcap", "va1", "va2", &sel],
            &[&sel],
            move |v| {
                let var = i32::from(v[1]) | i32::from(v[2]) << 1;
                vec![if v[0] { var == k } else { v[3] }]
            },
        );
        p.timed(&sel, End::Node(id), 1);
        vlatch.push(id);
        // The up bits keep the old variant until the decode is over.
        let tsel = format!("tvs{k}");
        let tid = p.node(
            (x0 + 2 + 3 * k, ya - 3),
            'T',
            &["tcap", &sel, &tsel],
            &[&tsel],
            |v| vec![if v[0] { v[1] } else { v[2] }],
        );
        p.timed(&tsel, End::Node(tid), 1);
        tlatch.push(tid);
    }
    // Fire delay line: stage i delays by 2^(i+1) when its row bit is set.
    let sel_of = ["ra3", "ra4", "u5", "u6", "u7", "u8"];
    let yl = ya - 10;
    let mut a_in = "fs0".to_string();
    let mut s0 = 0;
    for (i, sel) in sel_of.iter().enumerate() {
        let x = x0 + 4 * i as i32;
        let dir = format!("fdir{i}");
        let det = format!("fdet{i}");
        let nxt = if i == 5 {
            "fire".to_string()
        } else {
            format!("fq{}", i + 1)
        };
        let s = p.node((x, yl), 'S', &[&a_in], &[&dir, &det], |v| vec![v[0], v[0]]);
        if i == 0 {
            s0 = s;
        } else {
            p.timed(&a_in, End::Node(s), 1);
        }
        let m = p.node((x + 2, yl), 'M', &[&dir, &det, sel], &[&nxt], |v| {
            vec![if v[2] { v[1] } else { v[0] }]
        });
        p.timed(&dir, End::Node(m), 1);
        p.timed(&det, End::Node(m), 1 + (2 << i));
        a_in = nxt;
    }
    Ctl {
        xr,
        yr,
        s0,
        vlatch,
        tlatch,
        addr_nodes,
    }
}
