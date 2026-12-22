//! The whole CPU: micro-ROM and sequencer, datapath, timing chains, the word
//! table (constants and boot ROM), the I capture for dispatch, the UART
//! receiver, and pins for the host: the RAM port and the UART line.
//!
//! Time is counted in micro-operation periods of PERIOD ticks starting at
//! `origin`, the tick at which the token first leaves the T chain's cell 0.
//! Every timed control signal is a tap of the T chain (a two-tick token per
//! period), routed with an exact wire count so that it reaches its consumer
//! at the planned tick. A 128-tick window is a set/reset latch beside its
//! consumer, set and reset by two taps.

use crate::chain::{self, Chain};
use crate::ctl::{self, Ctl};
use crate::dp::{self, Dp};
use crate::grid::{E, In, N, S, W, opposite};
use crate::pnr::{End, NodeId, P, Pnr};
use crate::uart;
use crate::word::*;
use std::collections::HashSet;

/// Ten 128-tick frames: the datapath, the levels' trip around the ROM, the
/// decode and the fields' trip back must all fit, in series.
pub const PERIOD: i64 = 1280;

/// Down-bit net names, by bit.
pub fn down_name(b: u32) -> String {
    match b {
        0..=6 => format!("xs{b}"),
        7..=13 => format!("ys{}", b - 7),
        TAB_C => "tabC".into(),
        TAB_R => "tabR".into(),
        16..=19 => format!("ki{}", b - KI),
        USTAT => "uS".into(),
        UDATA => "uD".into(),
        NC0 => "nc0".into(),
        C63 => "c63s".into(),
        RDATA => "rdS".into(),
        LEFT => "left".into(),
        SRA => "sra".into(),
        USE_SH => "useSh".into(),
        28..=33 => format!("K{}", b - K),
        SEL => "sel".into(),
        PROP => "prop".into(),
        CIN => "cin".into(),
        YINV => "yinv".into(),
        FLAGS => "flags".into(),
        39..=42 => format!("d{}", b - DEST),
        43..=45 => format!("sd{}", b - SIDE),
        _ => panic!("bit {b}"),
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    Token,
    Window,
}

pub struct Cpu {
    pub p: Pnr,
    pub dp: Dp,
    pub ctl: Ctl,
    pub tchain: Chain,
    /// Tick at which period 0 starts.
    pub origin: i64,
    pub g0: i64,
    pub a0: i64,
    /// Host pins: (net, pin cell, direction into the area).
    pub host: Vec<(String, P, u8)>,
    /// hostY: tick (relative to the period) at which bit 0 must leave the pin.
    pub host_y0: i64,
    /// The UART line `urx`: the receiver samples the pin's value at this tick
    /// (relative to the period) and the next.
    pub rx_off: i64,
    /// RAM address tap: output link and tick of bit 0 (relative to the
    /// period). RAM data tap: output link and its delay after the register
    /// read-out link (hx+1, y0+2) east.
    pub ram_a: (P, u8, i64),
    pub ram_d: (P, u8, i64),
    /// SIDE field bits 0..2: cells on the right edge driving them east.
    pub side: [(P, u8); 3],
    /// Register band b loop tap for the host: cell whose east output carries
    /// bit 0 of band 0 at `reg_t0` + 2b (relative to the period).
    pub reg_tap: (i32, i32),
    pub reg_t0: i64,
    pub taps: Vec<(String, usize, u32)>,
    pub uart: uart::Cells,
}

pub(crate) struct Tapper {
    pub(crate) used: HashSet<(P, u8)>,
    /// Fewest spare wires a tap must leave over the shortest path.
    pub(crate) min_slack: i64,
}

impl Tapper {
    /// Choose a tap whose pattern reaches every sink at its tick (relative to
    /// the chain position) and route it with exact wire counts.
    pub(crate) fn tap(
        &mut self,
        p: &mut Pnr,
        ch: &Chain,
        net: &str,
        sinks: &[(End, i64)],
        offset: i64,
    ) -> (usize, u32) {
        let period = ch.period as i64;
        let (end0, tau0) = sinks[0];
        let q = p.end_pos(end0);
        let target = (tau0 + offset).rem_euclid(period);
        let targets: Vec<P> = sinks.iter().map(|&(e, _)| p.wire_target(e)).collect();
        let steps: Vec<std::collections::HashMap<P, u32>> = targets
            .iter()
            .map(|&t| p.steps_to(t))
            .collect();
        let need = |k: usize, c: P| -> i64 {
            Pnr::wire_need(c, sinks[k].0, targets[k], &steps[k]).unwrap_or(i64::MAX / 4)
        };
        let mut best: Option<(i64, usize)> = None;
        for j in 0..ch.period {
            let Some((c, d)) = ch.tap(j) else { continue };
            if self.used.contains(&(c, d)) {
                continue;
            }
            let w = (target - j as i64).rem_euclid(period);
            let dmin = need(0, c);
            let slack = w - dmin;
            // Every sink must be reachable from this tap.
            let ok = sinks.iter().enumerate().all(|(k, &(_, t))| {
                let wk = (t + offset - j as i64).rem_euclid(period);
                wk - need(k, c) >= self.min_slack
            });
            if slack < self.min_slack || !ok {
                continue;
            }
            if best.is_none_or(|b| slack < b.0) {
                best = Some((slack, j));
            }
        }
        let (bs, j) = best.unwrap_or_else(|| panic!("no tap for {net}"));
        let (c, d) = ch.tap(j).unwrap();
        assert!(
            bs % 2 == 0,
            "{net}: tap {j} has the wrong parity for {q:?} (slack {bs})"
        );
        self.used.insert((c, d));
        let lane_in = if d == S { W } else { E };
        p.g.put(c, d, lane_in, 't', move |i: In| i.get(lane_in));
        p.drive(net, c, d);
        let mut w0 = 0;
        for (k, &(e, t)) in sinks.iter().enumerate() {
            let w = (t + offset - j as i64).rem_euclid(period) as u32;
            if k == 0 {
                w0 = w;
            }
            p.timed(net, e, w);
        }
        (j, w0)
    }
}

/// Time a sink of a loop-derived net: wire count congruent to `res` modulo
/// 128, at least the shortest path plus `slack`.
pub(crate) fn timed_mod(p: &mut Pnr, net: &str, end: End, res: i64, slack: i64) -> u32 {
    let a = p.src_pos(net);
    let target = p.wire_target(end);
    let restore = p.keepout.remove(&a);
    let steps = p.steps_to(target);
    if restore {
        p.keepout.insert(a);
    }
    let need = Pnr::wire_need(a, end, target, &steps)
        .unwrap_or_else(|| panic!("{net}: {a:?} cannot reach {end:?}"))
        + slack;
    let mut w = res.rem_euclid(128);
    while w < need {
        w += 128;
    }
    assert!(
        (w - need) % 2 == 0,
        "{net}: residue {res} has the wrong parity for {end:?}"
    );
    p.timed(net, end, w as u32);
    w as u32
}

/// Fix the parity of a tick for a consumer cell: the tick at which cell q
/// reads a chain-derived signal has the parity of q's coordinates plus k.
pub(crate) fn par(t: i64, q: P, k: i64) -> i64 {
    if (t - q.0 as i64 - q.1 as i64 - k).rem_euclid(2) == 0 {
        t
    } else {
        t + 1
    }
}

/// Branch the cell at `from` eastward and wire the copy to `to` through
/// free cells. The cell keeps its original outputs; the new east output has
/// the same function as its south (down-bit) output.
/// Tap a net on its routed tree and lay a copy through free input/output
/// directions to the boundary cell `to`, which drives east.
fn expose_net(p: &mut Pnr, name: &str, to: P, targets: &[P]) -> bool {
    let (x0, y0, x1, y1) = p.area;
    let ok = |c: P| {
        c.0 >= x0
            && c.0 <= x1
            && c.1 >= y0
            && c.1 <= y1
            && !targets.contains(&c)
    };
    for &(cell, dir) in &p.tree_links(name) {
        let Some(block) = p.g.cells.get(&cell).cloned() else {
            continue;
        };
        for branch in [E, N, S, W] {
            if block.outs & branch != 0 || p.g.outs(to) & E != 0 {
                continue;
            }
            let Some(path) = p.g.find_path(cell, branch, to, W, &ok, 4000) else {
                continue;
            };
            let f = move |i: In| block.table[i.0 as usize] & dir != 0;
            p.g.put(cell, branch, block.ins, block.tag, f);
            p.g.wire(&path, opposite(branch), opposite(W));
            p.g.route(to, W, E);
            return true;
        }
    }
    false
}

pub fn build(img: &Image, rom: &[u64; crate::iss::ROM_WORDS]) -> Cpu {
    // Everything under the ROM moves up with it as its row count changes.
    let dy = ctl::ROWS - 42;
    let area = (13, 9, 225, 136 + dy);
    let mut p = Pnr::new(area);
    // ---- Sequencer and ROM.
    let (xr, yr) = (28, 34);
    let ctl = ctl::build(&mut p, img, xr, yr);
    let ybits = yr + ctl::ROWS + 4;
    for b in 0..DOWN_BITS {
        p.drive(&down_name(b), (xr + ctl::col(b as i32, 3), ybits), S);
    }
    // ---- Datapath.
    let (hx, y0) = (52, 88 + dy);
    let dp = dp::build(&mut p, hx, y0);
    let c9 = hx - 2;
    let bb = y0 + 14;
    let ar = bb + 15;
    // ---- Y sources: OR into yg, next to it.
    let yor = p.node(
        (c9 - 4, ar),
        'o',
        &["tab", "nc", "c63y", "hy"],
        &["src"],
        |v| vec![v.iter().any(|&b| b)],
    );
    p.timed("src", End::Node(dp.yg), 0);
    let ncn = p.node(
        (c9 - 8, ar + 2),
        'n',
        &["ncTok", "C", "nc0"],
        &["nc"],
        |v| vec![v[0] && !v[1] && v[2]],
    );
    let c63n = p.node(
        (c9 - 8, ar - 2),
        'n',
        &["c63Tok", "C", "c63s"],
        &["c63y"],
        |v| vec![v[0] && v[1] && v[2]],
    );
    // ---- I capture: latch j holds result bit 14 - j.
    let (ix, iy) = (18, 108 + dy);
    let mut il = Vec::new();
    let igate = p.node(
        (ix + 15, iy),
        't',
        &["tokIR", "d0", "d1", "d2"],
        &["it14"],
        |v| vec![v[0] && !v[1] && v[2] && v[3]],
    );
    for j in 0..15i32 {
        let rin = if j == 0 {
            "res".to_string()
        } else {
            format!("ir{j}")
        };
        let rout = format!("ir{}", j + 1);
        let tin = format!("it{j}");
        let tout = format!("it{}", j - 1);
        let nj = match 14 - j {
            b @ 12..=14 => format!("f3{}", b - 12),
            b => format!("ib{b}"),
        };
        let mut outs: Vec<String> = vec![nj.clone()];
        if j < 14 {
            outs.push(rout.clone());
        }
        if j > 0 {
            outs.push(tout.clone());
        }
        let outs_ref: Vec<&str> = outs.iter().map(|s| s.as_str()).collect();
        let id = p.node((ix + j, iy), 'I', &[&rin, &tin, &nj], &outs_ref, move |v| {
            let mut o = vec![if v[1] { v[0] } else { v[2] }];
            if j < 14 {
                o.push(v[0]);
            }
            if j > 0 {
                o.push(v[1]);
            }
            o
        });
        p.timed(&nj, End::Node(id), 1);
        if j > 0 {
            p.timed(&rin, End::Node(id), 0);
        }
        if j < 14 {
            p.timed(&tin, End::Node(id), 0);
        }
        il.push(id);
    }
    p.timed("it14", End::Node(il[14]), 0);
    // Opcode index: opcode[6:2], or 31 when opcode[1:0] != 3.
    p.node((ix + 2, iy + 3), 'v', &["ib0", "ib1"], &["nv"], |v| {
        vec![!(v[0] && v[1])]
    });
    for k in 0..5 {
        let ob = format!("ib{}", k + 2);
        p.node(
            (ix + 5 + 2 * k, iy + 3),
            'x',
            &[&ob, "nv"],
            &[&format!("idx{k}")],
            |v| vec![v[0] || v[1]],
        );
    }
    // ---- Word table: 8 rows of 64 cells; rows 0..3 constants, 4..7 boot ROM.
    let (xt, yt) = (130, 122 + dy);
    let consts = &img.consts;
    for rho in 0..8i32 {
        let y = yt + rho;
        // Gate cell: token passes south, enters the row when selected.
        p.g.route((xt - 2, y), N, S);
        p.g.put((xt - 2, y), E, N | W, 'g', |i: In| i.n() && i.w());
        // Row head: token into the row, row data into the chain.
        p.g.route((xt - 1, y), W, E);
        p.g.put((xt - 1, y), S, N | E, 'h', |i: In| i.n() || i.e());
        for j in 0..64i32 {
            let word = |a: bool, b: bool| -> u64 {
                let k = (4 * (rho % 4) + i32::from(a) + 2 * i32::from(b)) as usize;
                if rho < 4 {
                    consts.get(k).copied().unwrap_or(0)
                } else {
                    rom[k]
                }
            };
            let bits: [bool; 4] = [
                word(false, false) >> j & 1 == 1,
                word(true, false) >> j & 1 == 1,
                word(false, true) >> j & 1 == 1,
                word(true, true) >> j & 1 == 1,
            ];
            let at = (xt + j, y);
            p.g.put(at, W, N | E | S | W, 'T', move |i: In| {
                i.e() || (i.w() && bits[usize::from(i.n()) + 2 * usize::from(i.s())])
            });
            if j < 63 {
                p.g.route(at, W, E);
            }
            p.g.route(at, N, S);
            p.g.route(at, S, N);
        }
    }
    for j in 0..64i32 {
        // Index lanes: a from the row above, b from the row below.
        let (top, bot) = ((xt + j, yt - 1), (xt + j, yt + 8));
        if j < 63 {
            p.g.route(top, W, E);
            p.g.route(bot, W, E);
        }
        p.g.route(top, W, S);
        p.g.route(bot, W, N);
    }
    p.sink("tabA", (xt, yt - 1), W);
    p.sink("tabB", (xt, yt + 8), W);
    p.drive("tab", (xt - 1, yt + 7), S);
    // Index lanes: a = tabC&ki0 | tabR&sh0, b likewise with bit 1.
    p.node((xt - 10, yt - 4), 'a', &["tabC", "ki0"], &["tabA0"], |v| {
        vec![v[0] && v[1]]
    });
    p.node(
        (xt - 6, yt - 3),
        'a',
        &["tabA0", "tabR", "sh0"],
        &["tabA"],
        |v| vec![v[0] || (v[1] && v[2])],
    );
    p.node((xt - 10, yt + 11), 'b', &["tabC", "ki1"], &["tabB0"], |v| {
        vec![v[0] && v[1]]
    });
    p.node(
        (xt - 6, yt + 10),
        'b',
        &["tabB0", "tabR", "sh1"],
        &["tabB"],
        |v| vec![v[0] || (v[1] && v[2])],
    );
    for rho in 0..8i32 {
        let name = format!("rs{rho}");
        let (en, lo, hi) = if rho < 4 {
            ("tabC", "ki2", "ki3")
        } else {
            ("tabR", "sh2", "sh3")
        };
        let r = rho % 4;
        let x = if rho % 2 == 0 { xt - 8 } else { xt - 5 };
        p.node((x, yt + rho), 'r', &[en, lo, hi], &[&name], move |v| {
            vec![v[0] && (i32::from(v[1]) + 2 * i32::from(v[2])) == r]
        });
        p.sink(&name, (xt - 2, yt + rho), W);
    }
    p.sink("tabTok", (xt - 2, yt), N);
    // ---- Starter and timing chains.
    let tchain = chain::lay(&mut p.g, 134, 88 + dy, 7, PERIOD as usize);
    let (sx, sy) = (126, 84 + dy);
    // Starter, fixed cells: K constant; A emits one & !lat; B latches the
    // pulse through a U-turn below it. The pulse is high at ticks 2 and 3.
    p.g.put((sx, sy), E, 0, 'K', |_: In| true);
    p.g.put((sx + 1, sy), E, W | E, 'A', |i: In| i.w() && !i.e());
    p.g.put((sx + 1, sy), N, W | E, 'A', |i: In| i.w() && !i.e());
    p.g.put((sx + 2, sy), W, W | S, 'B', |i: In| i.w() || i.s());
    p.g.put((sx + 2, sy), S, W | S, 'B', |i: In| i.w() || i.s());
    p.g.put((sx + 2, sy + 1), N, N, 'u', |i: In| i.n());
    p.drive("pulse", (sx + 1, sy), N);
    p.sink("pulse", tchain.inject, N);
    let w_inj = p.timed_auto("pulse", End::Pin(tchain.inject, N), 4) as i64;
    let origin = 3 + w_inj;
    // ---- UART receiver, in the free corner below the chains' east end,
    // where the SIDE field leaves the ROM; only its Y stream crosses to the
    // datapath.
    let uc = uart::place(&mut p, 196, 121 + dy, (38, 120 + dy));
    // ---- Host pins.
    let mut host = Vec::new();
    let rx_pin = (area.2 + 1, 127 + dy);
    p.drive("urx", rx_pin, W);
    host.push(("urx".to_string(), (area.2, 127 + dy), E));
    p.drive("rv", (60, area.1 - 1), S);
    host.push(("rv".to_string(), (60, area.1), N));
    p.drive("hostY", (area.0 - 1, ar), E);
    host.push(("hostY".to_string(), (area.0, ar), W));
    // RAM address (result) and data (band 1) to the bottom edge.
    let ram_a_pin = (20, area.3 + 1);
    p.sink("res", ram_a_pin, N);
    let ram_d_src = (hx + 40, y0 + 2);
    p.g.put(ram_d_src, S, W, 't', |i: In| i.w());
    p.drive("ramD", ram_d_src, S);
    let ram_d_pin = (24, area.3 + 1);
    p.sink("ramD", ram_d_pin, N);
    // The SIDE field (levels) for the memory controller leaves the right
    // edge next to the ROM columns that drive them. These are tapped from
    // the routed trees after compiling, so they do not disturb the CPU's
    // routing problem.
    let side_at = [(area.2, 78), (area.2, 82), (area.2, 86)];

    // ---- Fixed wire counts inside the datapath and sequencer.
    let w_x: i64 = 9;
    p.timed("X", End::Node(dp.xg), w_x as u32);
    let w_up = 79 - w_x;
    p.timed("res", End::Pin((hx - 3, y0 + 13), S), w_up as u32);
    p.timed("Y", End::Node(dp.yg), (10 + w_x) as u32);
    // The N flag reads the result and the carry together; both wire counts
    // may grow by the same amount, which moves its bit-63 token.
    let w_rn = p.timed_auto("res", End::Node(dp.n1), 4) as i64;
    p.timed("cB", End::Node(dp.n1), (w_rn + 1) as u32);
    let w_xh = 5;
    p.timed("X", End::Node(dp.h1), w_xh as u32);
    let w_gpc = p.timed_auto("gpc", End::Node(dp.xg), 2) as i64;
    let w_gs = p.timed_auto("gs", End::Node(dp.xg), 2) as i64;
    let w_rz = p.timed_auto("res", End::Node(dp.z1), 4) as i64;
    let w_fw = p.timed_auto("fwin", End::Node(dp.z1), 4) as i64;
    let w_cn = p.timed_auto("cn", End::Node(dp.c1), 2) as i64;
    let w_c63 = p.timed_auto("c63", End::Node(dp.c1), 2) as i64;
    let w_n63 = p.timed_auto("n63", End::Node(dp.n1), 2) as i64;
    let w_rl = p.timed_auto("res", End::Node(dp.sh[0]), 4) as i64;
    let w_ri = p.timed_auto("res", End::Node(il[0]), 4) as i64;
    let w_tab = p.timed_auto("tab", End::Node(yor), 6) as i64;
    let w_nc = p.timed_auto("nc", End::Node(yor), 2) as i64;
    let w_c63y = p.timed_auto("c63y", End::Node(yor), 2) as i64;
    let w_ra = p.timed_auto("res", End::Pin(ram_a_pin, N), 6) as i64;
    let w_rd = p.timed_auto("ramD", End::Pin(ram_d_pin, N), 6) as i64;
    let dl_top = End::Pin((xr - 1, yr), N);
    let dr_top = End::Pin((xr + ctl::COLS, yr), N);
    let w_fl = p.timed_auto("fire", dl_top, 4) as i64;
    let w_fr = p.timed_auto("fire", dr_top, 4) as i64;

    // ---- Anchors. A chain-derived signal read by cell q at tick t (relative
    // to the period) has t - x_q - y_q of fixed parity.
    let k = (tchain.path[1].0.0 + tchain.path[1].0.1) as i64;
    let xg = p.end_pos(End::Node(dp.xg));
    // X reaches the gate at g0: X derives from data written by chain-timed
    // writes, so the same parity rule holds.
    let g0 = par(192, xg, k);
    let a0 = g0 + 14;
    let at = |p: &Pnr, n: NodeId| p.end_pos(End::Node(n));
    let s0n = ctl.s0;
    let t0 = par(560, at(&p, s0n), k);
    let tau_yor = a0 - 4;
    let mut tp = Tapper {
        used: HashSet::new(),
        min_slack: 8,
    };
    let mut taps = Vec::new();
    let mut nwin = 0;
    let mut tap = |p: &mut Pnr, tp: &mut Tapper, kind: Kind, net: &str, sinks: &[(End, i64)]| {
        match kind {
            Kind::Token => {
                let (j, w) = tp.tap(p, &tchain, net, sinks, 0);
                taps.push((net.to_string(), j, w));
            }
            Kind::Window => {
                // A set/reset latch beside the consumer holds the window: set
                // at its start, reset 128 ticks later.
                assert_eq!(sinks.len(), 1, "one consumer per window");
                let (end, tau) = sinks[0];
                // Datapath windows: in a row east of the datapath, clear of
                // its wiring; others beside their consumer.
                let c = p.end_pos(end);
                let q = if c.0 < 120 {
                    nwin += 1;
                    (136 + 4 * nwin, 101 + dy)
                } else {
                    p.free_near(c)
                };
                let (set, rst) = (format!("{net}_s"), format!("{net}_r"));
                let sr = p.node(q, 'v', &[&set, &rst, net], &[net], |v| {
                    vec![v[0] || (v[2] && !v[1])]
                });
                p.timed(net, End::Node(sr), 1);
                let w = p.timed_auto(net, end, 2) as i64;
                for (n, t) in [(set, tau - w - 1), (rst, tau + 127 - w)] {
                    let (j, w) = tp.tap(p, &tchain, &n, &[(End::Node(sr), t)], 0);
                    taps.push((n, j, w));
                }
            }
        }
    };
    let gpc = dp.gpc_n;
    tap(
        &mut p,
        &mut tp,
        Kind::Window,
        "Wp",
        &[(End::Node(gpc), g0 - 129 - w_gpc)],
    );
    tap(
        &mut p,
        &mut tp,
        Kind::Window,
        "Wc",
        &[(End::Node(gpc), g0 - 1 - w_gpc)],
    );
    tap(
        &mut p,
        &mut tp,
        Kind::Window,
        "Wcs",
        &[(End::Node(dp.gs), g0 - 1 - w_gs)],
    );
    tap(
        &mut p,
        &mut tp,
        Kind::Token,
        "cap",
        &[(End::Node(dp.h1), g0 - w_x - 2 + w_xh)],
    );
    tap(
        &mut p,
        &mut tp,
        Kind::Token,
        "fs",
        &[(End::Node(dp.b), a0 - 1)],
    );
    tap(
        &mut p,
        &mut tp,
        Kind::Token,
        "fsz",
        &[(End::Node(dp.z1), a0 + 1 + w_rz)],
    );
    tap(
        &mut p,
        &mut tp,
        Kind::Window,
        "fwinR",
        &[(End::Node(dp.fw), a0 + w_rz - w_fw)],
    );
    tap(
        &mut p,
        &mut tp,
        Kind::Token,
        "c63R",
        &[(End::Node(dp.cf), a0 + 127 + w_cn - w_c63)],
    );
    tap(
        &mut p,
        &mut tp,
        Kind::Token,
        "n63R",
        &[(End::Node(dp.n63), a0 + 134 + (w_rn - 8) - w_n63)],
    );
    tap(
        &mut p,
        &mut tp,
        Kind::Token,
        "tokR",
        &[(End::Node(dp.tok_gate), a0 + 5 + w_rl)],
    );
    tap(
        &mut p,
        &mut tp,
        Kind::Window,
        "winR",
        &[(End::Node(dp.wg), a0 + w_up - 49)],
    );
    tap(
        &mut p,
        &mut tp,
        Kind::Token,
        "tokIR",
        &[(End::Node(igate), a0 + 1 + w_ri + 13)],
    );
    tap(
        &mut p,
        &mut tp,
        Kind::Token,
        "tabTok",
        &[(End::Pin((xt - 2, yt), N), tau_yor - 11 - w_tab)],
    );
    tap(
        &mut p,
        &mut tp,
        Kind::Token,
        "ncTok",
        &[(End::Node(ncn), tau_yor - 1 - w_nc)],
    );
    tap(
        &mut p,
        &mut tp,
        Kind::Token,
        "c63Tok",
        &[(End::Node(c63n), tau_yor + 125 - w_c63y)],
    );
    // The sequencer's taps run around the ROM: leave room to stand off it.
    tp.min_slack = 24;
    tap(&mut p, &mut tp, Kind::Token, "fs0", &[(End::Node(s0n), t0)]);
    tap(
        &mut p,
        &mut tp,
        Kind::Token,
        "swL",
        &[(
            End::Pin((xr - 1, yr + ctl::ROWS - 1), S),
            t0 + 23 + w_fl + ctl::ROWS as i64 - 1,
        )],
    );
    tap(
        &mut p,
        &mut tp,
        Kind::Token,
        "swR",
        &[(
            End::Pin((xr + ctl::COLS, yr + ctl::ROWS - 1), S),
            t0 + 23 + w_fr + ctl::ROWS as i64 - 1,
        )],
    );
    let vc: Vec<(End, i64)> = ctl
        .vlatch
        .iter()
        .map(|&n| (End::Node(n), par(t0 + 20, at(&p, n), k)))
        .collect();
    tap(&mut p, &mut tp, Kind::Token, "vcap", &vc);
    let tc: Vec<(End, i64)> = ctl
        .tlatch
        .iter()
        .map(|&n| (End::Node(n), par(t0 + 470, at(&p, n), k)))
        .collect();
    tap(&mut p, &mut tp, Kind::Token, "tcap", &tc);
    tp.min_slack = 8;
    // ---- UART timing. The line is sampled at sigma; the counters and the
    // event latches load at sigma + 60, reading the old counter state.
    let sigma = par(400, at(&p, uc.rb), k);
    tap(
        &mut p,
        &mut tp,
        Kind::Token,
        "usmp",
        &[(End::Node(uc.rb), sigma)],
    );
    let s2: Vec<(End, i64)> = [uc.g, uc.rot_l, uc.bg, uc.comp_l, uc.fr_l]
        .iter()
        .map(|&n| (End::Node(n), par(sigma + 60, at(&p, n), k)))
        .collect();
    tap(&mut p, &mut tp, Kind::Token, "usmp2", &s2);
    let su: Vec<(End, i64)> = [uc.r, uc.e, uc.pub_l]
        .iter()
        .map(|&n| (End::Node(n), par(700, at(&p, n), k)))
        .collect();
    tap(&mut p, &mut tp, Kind::Token, "utok", &su);
    // Collect loop: 128 ticks around H; A taps it two ticks short.
    let w_ah = p.timed_auto("ua", End::Node(uc.h), 2) as i64;
    p.timed("ucl", End::Node(uc.a), (124 - w_ah) as u32);
    p.timed("ucl", End::Node(uc.h), 127);
    let w_cw = p.timed_auto("ucl", End::Node(uc.hw), 2) as i64;
    let w_rwh = p.timed_auto("urw", End::Node(uc.h), 2) as i64;
    let win_c = par(560 - 2 - w_rwh, at(&p, uc.rw), k);
    // The rotate window as H outputs it; it defines the collect loop's bit 0.
    let wo = win_c + 2 + w_rwh;
    tap(
        &mut p,
        &mut tp,
        Kind::Window,
        "uwC",
        &[(End::Node(uc.rw), win_c)],
    );
    tap(
        &mut p,
        &mut tp,
        Kind::Token,
        "utI",
        &[(End::Node(uc.a), wo + 124 - w_ah)],
    );
    // Word loop and its publish window.
    p.timed("uwl", End::Node(uc.hw), 127);
    let w_rwp = p.timed_auto("urwp", End::Node(uc.hw), 2) as i64;
    let win_p = par(820 - 2 - w_rwp, at(&p, uc.rwp), k);
    tap(
        &mut p,
        &mut tp,
        Kind::Window,
        "uwP",
        &[(End::Node(uc.rwp), win_p)],
    );
    // Y read: hy reaches the OR at tau_yor + 2j.
    let w_hy = p.timed_auto("hy", End::Node(yor), 2) as i64;
    let w_uy = p.timed_auto("uy", End::Node(uc.ho), 8) as i64;
    let t_y = tau_yor - w_hy - 2 - w_uy;
    let w_st = p.timed_auto("ust", End::Node(uc.uy), 2) as i64;
    tap(
        &mut p,
        &mut tp,
        Kind::Token,
        "utS",
        &[(End::Node(uc.st), t_y - w_st - 1)],
    );
    tap(
        &mut p,
        &mut tp,
        Kind::Token,
        "utE",
        &[(End::Node(uc.st), t_y - w_st + 1)],
    );
    // The word's bit 0 leaves HW at wo + 1 + w_cw (mod 128).
    timed_mod(&mut p, "uwl", End::Node(uc.uy), t_y - (wo + 1 + w_cw), 4);
    for n in [
        "urx", "urb", "uq0", "uq1", "uq2", "uq3", "uq4", "uc0", "uc1", "uc2", "uc3", "uri", "urot",
        "usr", "ufs", "ucs", "ucomp", "ufr", "upc", "ux", "urdy", "uerr", "upub", "ua5", "ugo",
    ] {
        p.bound(n, 40);
    }

    // Host data into the Y OR: bit j must leave the pin at host_y0 + 2j.
    let w_host = p.timed_auto("hostY", End::Node(uc.ho), 4) as i64;
    let host_y0 = tau_yor - w_hy - 1 - w_host;

    // Fields and levels are untimed but must arrive within the period's
    // budget (see PERIOD).
    for b in 0..DOWN_BITS {
        p.bound(&down_name(b), 250);
    }
    for n in [
        "Z", "C", "Nf", "idx0", "idx1", "idx2", "idx3", "idx4", "f30", "f31", "f32",
    ] {
        p.bound(n, 200);
    }
    if let Ok(f) = std::env::var("CPU_PLACE_ONLY") {
        std::fs::write(f, p.debug_view()).unwrap();
        std::process::exit(0);
    }
    p.verbose = true;
    let cache = std::env::var("CPU_ROUTE_CACHE").unwrap_or_else(|_| {
        concat!(env!("CARGO_MANIFEST_DIR"), "/../target/cpu_routes.txt").to_string()
    });
    p.route_cached(&cache);
    p.compile();
    for (b, &to) in side_at.iter().enumerate() {
        assert!(
            expose_net(&mut p, &format!("sd{b}"), to, &side_at),
            "no free side route for sd{b}"
        );
    }
    // Register phase: X bit 0 of the gate frame leaves the bottom of the bank
    // at g0 - w_x; band 0's head reads bit 0 at that tick minus 16.
    let reg_t0 = g0 - w_x - 16;
    let _ = (w_ra, w_rd);
    let rx_off = sigma - p.wires_to("urx", End::Node(uc.rb)) as i64;
    Cpu {
        dp,
        ctl,
        tchain,
        origin,
        g0,
        a0,
        host,
        host_y0,
        rx_off,
        ram_a: ((ram_a_pin.0, ram_a_pin.1 - 1), S, a0 + 1 + w_ra),
        // The tap at the east-lane cell hx+40 copies the stream leaving
        // hx+1 39 ticks later.
        ram_d: ((ram_d_pin.0, ram_d_pin.1 - 1), S, 39 + w_rd),
        reg_tap: (hx, y0),
        side: side_at.map(|(x, y)| ((x, y), E)),
        reg_t0,
        taps,
        uart: uc,
        p,
    }
}
