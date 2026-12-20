//! The bit-serial datapath: register bank, delay-only shifter, ALU, flags and
//! the SH latch.
//!
//! Streams carry bit k of a 64-bit word at two consecutive ticks, 2k and
//! 2k+1, after the word's frame start. One micro-operation reads X and Y for
//! a frame, computes in the ALU frame and writes the destination register in
//! the following register frame.
//!
//! The shifter only delays: the input gate passes X during one 128-tick
//! frame, so the rotated output in the ALU frame takes its low d bits from
//! the frame before. Left shifts feed X in the current frame and zero in the
//! frame before; right shifts feed X in the frame before and zero (SRL) or
//! the sign held in H (SRA) in the current frame.

use crate::blocks::{Writer, band};
use crate::grid::{E, N, S, W};
use crate::pnr::{End, NodeId, Pnr};

/// Node handles and pins needed to drive and time the datapath.
pub struct Dp {
    pub hx: i32,
    pub y0: i32,
    pub a: NodeId,
    pub b: NodeId,
    pub xg: NodeId,
    pub gpc: NodeId,
    pub gs: NodeId,
    pub h1: NodeId,
    pub h2: NodeId,
    pub yg: NodeId,
    pub z1: NodeId,
    pub c1: NodeId,
    pub n1: NodeId,
    pub cf: NodeId,
    pub fw: NodeId,
    pub wg: NodeId,
    pub wn: Vec<NodeId>,
    pub q: Vec<NodeId>,
    pub gpc_n: NodeId,
    pub n63: NodeId,
    pub sh: Vec<NodeId>,
    pub shp: Vec<NodeId>,
    pub tok_gate: NodeId,
    /// Shifter stage merges, stage i delays by 2^(i+1) ticks.
    pub merge: Vec<NodeId>,
}

pub const BAND_OF: [usize; 7] = [0, 1, 2, 3, 4, 5, 6];

/// Build the datapath with the bank's band 0 head at (hx, y0).
pub fn build(p: &mut Pnr, hx: i32, y0: i32) -> Dp {
    for b in 0..7 {
        band(&mut p.g, hx, y0 + 2 * b, true, true, Writer::Result);
    }
    let bot = y0 + 13;
    let bb = y0 + 14; // first row below the bank

    // Result back to the bus at the top of the bank.
    p.drive("res_top", (hx - 3, y0), N);
    p.sink("res_top", (hx - 1, y0), N);

    // One-hot register selects come straight from the micro-word.
    for b in 0..7i32 {
        let y = y0 + 2 * b;
        p.sink(&format!("ys{b}"), (hx - 3, y), W);
        p.sink(&format!("xs{b}"), (hx - 3, y + 1), W);
    }

    // Destination decoders and the write window chain, east of the loops.
    let ex = hx + 65;
    let mut wn = Vec::new();
    let wg = p.node((ex, y0 - 1), 'w', &["winR", "d3"], &["win0"], |v| {
        vec![v[0] && !v[1]]
    });
    for b in 0..7i32 {
        let code = b as u64 + 1;
        let y = y0 + 2 * b + 1;
        let wi = format!("win{b}");
        let wo = format!("win{}", b + 1);
        let wr = format!("wr{b}");
        let outs: Vec<&str> = if b < 6 { vec![&wr, &wo] } else { vec![&wr] };
        let id = p.node((ex, y), 'W', &[&wi, "d0", "d1", "d2"], &outs, move |v| {
            let c = u64::from(v[1]) | u64::from(v[2]) << 1 | u64::from(v[3]) << 2;
            vec![v[0] && c == code, v[0]]
        });
        p.sink(&wr, (hx + 64, y), E);
        p.timed(&wr, End::Pin((hx + 64, y), E), 0);
        p.timed(&wi, End::Node(id), 1);
        wn.push(id);
    }

    // Shifter column (hx-2): gate, then six split/merge stages.
    let c9 = hx - 2;
    p.drive("X", (c9, bot), S);
    let xg = p.node((c9, bb + 1), 'G', &["X", "H", "gpc", "gs"], &["xin"], |v| {
        vec![(v[0] && v[2]) || (v[1] && v[3])]
    });
    let mut merge = Vec::new();
    let mut q = Vec::new();
    let mut a_in = "xin".to_string();
    for i in 0..6 {
        let r = bb + 3 + 2 * i;
        let dir = format!("dir{i}");
        let det = format!("det{i}");
        let nxt = format!("q{}", i + 1);
        let s = p.node((c9, r), 's', &[&a_in], &[&dir, &det], |v| vec![v[0], v[0]]);
        if i == 0 {
            // xin travels one wire cell from the gate to the first split.
            p.timed("xin", End::Node(s), 1);
        } else {
            p.timed(&a_in, End::Node(s), 0);
        }
        let d = format!("dd{i}");
        let m = p.node((c9, r + 1), 'm', &[&dir, &det, &d], &[&nxt], |v| {
            vec![if v[2] { v[1] } else { v[0] }]
        });
        p.timed(&dir, End::Node(m), 0);
        p.timed(&det, End::Node(m), 1 << (i + 1));
        let shi = format!("sh{i}");
        let kk = format!("K{i}");
        let qn = p.node((c9 + 2, r + 1), 'Q', &[&shi, "useSh", &kk], &[&d], |v| {
            vec![v[2] || (v[1] && v[0])]
        });
        merge.push(m);
        q.push(qn);
        a_in = nxt;
    }
    // ALU: A sums or takes the majority, B keeps the carry.
    let ar = bb + 15;
    let a = p.node(
        (c9, ar),
        'A',
        &["q6", "yv", "c", "sel"],
        &["res", "maj"],
        |v| {
            let (x, y, c) = (v[0], v[1], v[2]);
            let maj = (x && y) || (x && c) || (y && c);
            vec![if v[3] { x ^ y ^ c } else { maj }, maj]
        },
    );
    p.timed("q6", End::Node(a), 0);
    let b = p.node(
        (c9, ar + 1),
        'B',
        &["maj", "fs", "prop", "cin"],
        &["c", "cn", "cB"],
        |v| {
            let (maj, fs, prop, cin) = (v[0], v[1], v[2], v[3]);
            vec![
                if fs || !prop { cin } else { maj },
                if prop { maj } else { cin },
                if fs || !prop { cin } else { maj },
            ]
        },
    );
    p.timed("maj", End::Node(b), 0);
    p.timed("c", End::Node(a), 0);
    let yi = p.node((c9 - 2, ar), 'i', &["yg", "yinv"], &["yv"], |v| {
        vec![v[0] ^ v[1]]
    });
    p.timed("yv", End::Node(a), 1);
    let yg = p.node((c9 - 3, ar), 'g', &["Y", "src"], &["yg"], |v| {
        vec![v[0] || v[1]]
    });
    p.timed("yg", End::Node(yi), 0);
    p.drive("Y", (hx - 3, bot), S);
    p.sink("res", (hx - 3, bot), S);

    // Input gate windows: Wp is the frame before the ALU frame, Wc the ALU
    // frame (both counted at the gate). L = left shift (mode 0 or 3).
    let gpc = p.node(
        (c9 + 3, bb + 1),
        'p',
        &["Wp", "Wc", "left"],
        &["gpc"],
        |v| vec![(v[0] && !v[2]) || (v[1] && v[2])],
    );
    let gs = p.node((c9 + 3, bb + 3), 'q', &["Wcs", "sra"], &["gs"], |v| {
        vec![v[0] && v[1]]
    });
    // H holds the sign bit sampled at bit 63.
    let h1 = p.node((c9 - 2, bb + 1), 'h', &["X", "cap", "hl"], &["hn"], |v| {
        vec![if v[1] { v[0] } else { v[2] }]
    });
    let h2 = p.node((c9 - 1, bb + 1), 'h', &["hn"], &["hl", "H"], |v| {
        vec![v[0], v[0]]
    });
    p.timed("hn", End::Node(h2), 0);
    p.timed("H", End::Node(xg), 0);
    p.timed("X", End::Node(h1), 3);
    p.timed("hl", End::Node(h1), 0);

    // SH latch: result flows east, the capture token west. Latch j holds
    // bit 5 - j in a two-tick loop through one wire cell.
    let sx = c9 + 8;
    let sy = bb + 2;
    let mut sh = Vec::new();
    let tok_gate = p.node((sx + 6, sy), 't', &["tokR", "d3"], &["t5"], |v| {
        vec![v[0] && v[1]]
    });
    for j in 0..6i32 {
        let rin = if j == 0 {
            "res".to_string()
        } else {
            format!("r{j}")
        };
        let rout = format!("r{}", j + 1);
        let tin = format!("t{j}");
        let tout = format!("t{}", j - 1);
        let nj = format!("sh{}", 5 - j);
        let mut outs: Vec<String> = vec![nj.clone()];
        if j < 5 {
            outs.push(rout.clone());
        }
        if j > 0 {
            outs.push(tout.clone());
        }
        let outs_ref: Vec<&str> = outs.iter().map(|s| s.as_str()).collect();
        let id = p.node((sx + j, sy), 'L', &[&rin, &tin, &nj], &outs_ref, move |v| {
            let mut o = vec![if v[1] { v[0] } else { v[2] }];
            if j < 5 {
                o.push(v[0]);
            }
            if j > 0 {
                o.push(v[1]);
            }
            o
        });
        sh.push(id);
        p.timed(&nj, End::Node(id), 1);
        if j > 0 {
            p.timed(&rin, End::Node(id), 0);
        }
        if j < 5 {
            p.timed(&tin, End::Node(id), 0);
        }
    }
    p.timed("t5", End::Node(sh[5]), 0);
    let shp = Vec::new();

    // Flags.
    let fw = p.node((c9 + 7, ar + 3), 'f', &["fwinR", "flags"], &["fwin"], |v| {
        vec![v[0] && v[1]]
    });
    let cf = p.node((c9 + 7, ar + 6), 'f', &["c63R", "flags"], &["c63"], |v| {
        vec![v[0] && v[1]]
    });
    let n63 = p.node((c9 - 6, ar + 4), 'f', &["n63R", "flags"], &["n63"], |v| {
        vec![v[0] && v[1]]
    });
    // Z accumulates "all bits zero so far"; fsz starts a new word.
    let z1 = p.node(
        (c9 + 5, ar + 3),
        'z',
        &["res", "fwin", "fsz", "zl"],
        &["zn"],
        |v| {
            let (r, win, fs, l) = (v[0], v[1], v[2], v[3]);
            vec![if win { !r && (fs || l) } else { l }]
        },
    );
    p.node((c9 + 5, ar + 4), 'z', &["zn"], &["zl", "Zf"], |v| {
        vec![v[0], v[0]]
    });
    let z2 = p.nodes.len() - 1;
    p.timed("zn", End::Node(z2), 0);
    p.timed("zl", End::Node(z1), 0);
    let c1 = p.node(
        (c9 + 3, ar + 5),
        'c',
        &["cn", "c63", "cl"],
        &["cnew"],
        |v| vec![if v[1] { v[0] } else { v[2] }],
    );
    p.node((c9 + 3, ar + 6), 'c', &["cnew"], &["cl", "Cf"], |v| {
        vec![v[0], v[0]]
    });
    let c2 = p.nodes.len() - 1;
    p.timed("cnew", End::Node(c2), 0);
    p.timed("cl", End::Node(c1), 0);
    let n1 = p.node(
        (c9 - 3, ar + 4),
        'n',
        &["res", "cB", "n63", "nl"],
        &["nnew"],
        |v| vec![if v[2] { v[0] ^ v[1] } else { v[3] }],
    );
    p.node((c9 - 3, ar + 5), 'n', &["nnew"], &["nl", "Nf"], |v| {
        vec![v[0], v[0]]
    });
    let n2 = p.nodes.len() - 1;
    p.timed("nnew", End::Node(n2), 0);
    p.timed("nl", End::Node(n1), 0);

    Dp {
        hx,
        y0,
        a,
        b,
        xg,
        gpc,
        gs,
        h1,
        h2,
        yg,
        z1,
        c1,
        n1,
        cf,
        fw,
        wg,
        wn,
        q,
        gpc_n: gpc,
        n63,
        sh,
        shp,
        tok_gate,
        merge,
    }
}
