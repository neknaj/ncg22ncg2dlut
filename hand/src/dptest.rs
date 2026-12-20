//! Standalone datapath harness: external pins for every control, routed and
//! timed, for unit tests against the micro-word semantics.

use crate::dp::{self, Dp};
use crate::grid::{E, N, S, W};
use crate::pnr::{End, Pnr};

pub const STATIC_IN: [&str; 33] = [
    "xs0", "xs1", "xs2", "xs3", "xs4", "xs5", "xs6", "ys0", "ys1", "ys2", "ys3", "ys4", "ys5",
    "ys6", "left", "sra", "useSh", "K0", "K1", "K2", "K3", "K4", "K5", "sel", "prop", "cin",
    "yinv", "flags", "d0", "d1", "d2", "d3", "src",
];
pub const TIMED_IN: [&str; 12] = [
    "winR", "Wp", "Wc", "Wcs", "cap", "fsz", "fwinR", "c63R", "n63R", "tokR", "fs", "srcT",
];
pub const OUTS: [&str; 10] = [
    "Zf", "Cf", "Nf", "sh0", "sh1", "sh2", "sh3", "sh4", "sh5", "res",
];

pub struct Harness {
    pub p: Pnr,
    pub dp: Dp,
    /// Input pin cell (the cell outside the area) and direction per net.
    pub ins: Vec<(String, (i32, i32), u8)>,
    pub outs: Vec<(String, (i32, i32), u8)>,
}

pub fn build(w_x: u32) -> Harness {
    let hx = 44;
    let y0 = 8;
    let area = (hx - 42, y0 - 6, hx + 72, y0 + 14 + 30);
    let mut p = Pnr::new(area);
    let dp = dp::build(&mut p, hx, y0);
    let mut ins = Vec::new();
    // Static inputs enter along the top edge, timed ones along the left edge.
    for (k, name) in STATIC_IN.iter().enumerate() {
        if *name == "src" {
            continue;
        }
        let at = (area.0 + 2 + 3 * k as i32, area.1 - 1);
        p.drive(name, at, S);
        ins.push((name.to_string(), at, S));
    }
    for (k, name) in TIMED_IN.iter().enumerate() {
        let name = if *name == "srcT" { "src" } else { name };
        let at = (area.0 - 1, area.1 + 4 + 3 * k as i32);
        p.drive(name, at, E);
        ins.push((name.to_string(), at, E));
    }
    let mut outs = Vec::new();
    for (k, name) in OUTS.iter().enumerate() {
        let at = (area.0 + 10 + 4 * k as i32, area.3 + 1);
        p.sink(name, at, N);
        outs.push((name.to_string(), at, N));
    }
    p.timed("X", End::Node(dp.xg), w_x);
    p.timed("res_top", End::Pin((hx - 1, y0), N), 3);
    // Write-back loop: X wires + result wires + top turn == 82 (mod 128).
    let w_up = 82 - 3 - w_x;
    p.timed("res", End::Pin((hx - 3, y0 + 13), S), w_up);
    // Y must meet X at the ALU: Y wires == 11 + w_x (mod 128).
    p.timed("Y", End::Node(dp.yg), 10 + w_x);
    p.timed("res", End::Node(dp.n1), 8);
    p.timed("cB", End::Node(dp.n1), 9);
    p.verbose = true;
    p.route_all();
    p.compile();
    let _ = (N, S, E, W);
    Harness { p, dp, ins, outs }
}

/// One micro-operation's datapath fields.
#[derive(Clone, Copy, Debug, Default)]
pub struct Uop {
    pub xs: u8,
    pub ys: u8,
    pub left: bool,
    pub sra: bool,
    pub use_sh: bool,
    pub k: u32,
    pub sel: bool,
    pub prop: bool,
    pub cin: bool,
    pub yinv: bool,
    pub flags: bool,
    /// 0 none, 1..=7 register, 8 SH.
    pub dest: u8,
    pub src: u64,
}

/// Reference state of the datapath.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct State {
    pub regs: [u64; 7],
    pub sh: u32,
    pub z: bool,
    pub c: bool,
    pub n: bool,
}

/// The datapath semantics of one micro-operation (as word::Machine).
pub fn reference(s: &mut State, u: &Uop) {
    use crate::micro::{Shift, shift};
    let sel_regs = |bits: u8| {
        (0..7)
            .filter(|&i| bits >> i & 1 == 1)
            .fold(0, |a, i| a | s.regs[i])
    };
    let x = sel_regs(u.xs);
    let d = u.k | if u.use_sh { s.sh } else { 0 };
    let mode = if u.left {
        Shift::Sll
    } else if u.sra {
        Shift::Sra
    } else {
        Shift::Srl
    };
    let xs = shift(x, mode, d);
    let y = sel_regs(u.ys) | u.src;
    let yv = if u.yinv { !y } else { y };
    let mut res = 0u64;
    let mut c = u.cin;
    let mut c63 = false;
    for k in 0..64 {
        let (xb, yb) = (xs >> k & 1 == 1, yv >> k & 1 == 1);
        let maj = (xb && yb) || (xb && c) || (yb && c);
        if k == 63 {
            c63 = c;
        }
        res |= u64::from(if u.sel { xb ^ yb ^ c } else { maj }) << k;
        c = if u.prop { maj } else { u.cin };
    }
    if u.flags {
        s.z = res == 0;
        s.c = c;
        s.n = (res >> 63 == 1) ^ c63;
    }
    match u.dest {
        0 => {}
        8 => s.sh = (res & 63) as u32,
        r => s.regs[r as usize - 1] = res,
    }
}

/// Micro-operation period in ticks.
pub const PERIOD: i64 = 512;

impl Harness {
    fn w(&self, net: &str, node: crate::pnr::NodeId) -> i64 {
        self.p.wires_to(net, End::Node(node)) as i64
    }

    /// Run micro-operations through the cells; returns the state read back.
    pub fn run(&self, uops: &[Uop]) -> State {
        use crate::grid::Sim;
        let dp = &self.dp;
        let (x0, y0, x1, y1) = self.p.area;
        let mut sim = Sim::new(
            &self.p.g,
            x0,
            y0,
            (x1 - x0 + 1) as usize,
            (y1 - y0 + 1) as usize,
        );
        let w_x = self.w("X", dp.xg);
        let s0: i64 = 256;
        // Frame starts of micro-operation m, at the gate and the ALU.
        let g0 = |m: i64| s0 + PERIOD * m + 192;
        let a0 = |m: i64| g0(m) + 14;
        let phi = (g0(0) - 16 - w_x).rem_euclid(128);
        let _ = phi;
        let w_gpc = self.w("gpc", dp.xg);
        let w_gs = self.w("gs", dp.xg);
        let w_xh = self.w("X", dp.h1);
        let w_rz = self.w("res", dp.z1);
        let w_fw = self.w("fwin", dp.z1);
        let w_cn = self.w("cn", dp.c1);
        let w_c63 = self.w("c63", dp.c1);
        let w_n63 = self.w("n63", dp.n1);
        let w_rl = self.w("res", dp.sh[0]);
        let w_up = self
            .p
            .wires_to("res", End::Pin((dp.hx - 3, dp.y0 + 13), crate::grid::S))
            as i64;
        assert_eq!((w_x + w_up) % 128, 79, "write-back loop");
        // H, captured at bit 63 of the frame before, must reach the gate in time.
        assert!(w_xh <= w_x, "H capture too late: {w_xh} > {w_x}");
        let in_win = |t: i64, a: i64, len: i64| t >= a && t < a + len;
        // Value seen at the consumer at tick t, per timed input.
        let timed = |name: &str, m: i64, t: i64, u: &Uop| -> bool {
            let g = g0(m);
            let a = a0(m);
            match name {
                "Wp" => in_win(t, g - 128 - 1 - w_gpc, 128),
                "Wc" => in_win(t, g - 1 - w_gpc, 128),
                "Wcs" => in_win(t, g - 1 - w_gs, 128),
                "cap" => in_win(t, g - w_x - 2 + w_xh, 2),
                "fs" => in_win(t, a - 1, 2),
                "src" => {
                    let k = t - (a - 3);
                    (0..128).contains(&k) && (u.src >> (k / 2)) & 1 == 1
                }
                "fsz" => in_win(t, a + 1 + w_rz, 2),
                "fwinR" => in_win(t, a + 1 + w_rz - 1 - w_fw, 128),
                "c63R" => in_win(t, a + 128 + w_cn - 1 - w_c63, 2),
                "n63R" => in_win(t, a + 135 - 1 - w_n63, 2),
                "tokR" => in_win(t, a + 1 + w_rl + 4, 2),
                "winR" => in_win(t, a + w_up - 49, 128),
                other => panic!("unknown timed input {other}"),
            }
        };
        let consumer = |name: &str| -> crate::pnr::NodeId {
            match name {
                "Wp" | "Wc" => dp.gpc_n,
                "Wcs" => dp.gs,
                "cap" => dp.h1,
                "fs" => dp.b,
                "src" => dp.yg,
                "fsz" => dp.z1,
                "fwinR" => dp.fw,
                "c63R" => dp.cf,
                "n63R" => dp.n63,
                "tokR" => dp.tok_gate,
                "winR" => dp.wg,
                other => panic!("{other}"),
            }
        };
        let field = |name: &str, u: &Uop| -> bool {
            let bit = |v: u64, i: usize| v >> i & 1 == 1;
            let num = |s: &str| s[s.len() - 1..].parse::<usize>().unwrap();
            match name {
                n if n.starts_with("xs") => bit(u64::from(u.xs), num(n)),
                n if n.starts_with("ys") => bit(u64::from(u.ys), num(n)),
                n if n.starts_with('K') => bit(u64::from(u.k), num(n)),
                n if n.starts_with('d') => bit(u64::from(u.dest), num(n)),
                "left" => u.left,
                "sra" => u.sra,
                "useSh" => u.use_sh,
                "sel" => u.sel,
                "prop" => u.prop,
                "cin" => u.cin,
                "yinv" => u.yinv,
                "flags" => u.flags,
                other => panic!("unknown field {other}"),
            }
        };
        // Pin delays.
        let pins: Vec<(String, (i32, i32), u8, i64, bool)> = self
            .ins
            .iter()
            .map(|(name, at, dir)| {
                let is_timed = TIMED_IN.contains(&name.as_str()) || name == "src";
                let w = if is_timed {
                    self.w(name, consumer(name))
                } else {
                    self.p.min_wires(name) as i64
                };
                let (dx, dy) = crate::grid::step_of(*dir);
                (
                    name.clone(),
                    (at.0 + dx, at.1 + dy),
                    crate::grid::opposite(*dir),
                    w,
                    is_timed,
                )
            })
            .collect();
        // Read-back micro-operations: one per register, then idle.
        let mut all: Vec<Uop> = uops.to_vec();
        let n_run = all.len() as i64;
        for b in 0..7 {
            all.push(Uop {
                xs: 1 << b,
                left: true,
                ..Uop::default()
            });
        }
        let total = s0 + PERIOD * (all.len() as i64 + 1);
        let uop_at = |t: i64| -> Option<(i64, &Uop)> {
            let m = (t - s0).div_euclid(PERIOD);
            if m < 0 || m >= all.len() as i64 {
                None
            } else {
                Some((m, &all[m as usize]))
            }
        };
        let mut regs = [0u64; 7];
        let mut flags_seen = (false, false, false, 0u32);
        let xb = (dp.hx - 2, dp.y0 + 13);
        let out_at = |name: &str| {
            let (_, at, _) = self.outs.iter().find(|o| o.0 == name).unwrap();
            (at.0, at.1 - 1)
        };
        for t in 0..total {
            for (name, cell, from, w, is_timed) in &pins {
                let tc = t + w;
                let v = if *is_timed {
                    // A timed window belongs to the micro-operation whose
                    // period contains its gate frame; try the neighbours.
                    let m = (tc - s0).div_euclid(PERIOD);
                    (m - 1..=m + 1).any(|m| {
                        m >= 0 && (m as usize) < all.len() && timed(name, m, tc, &all[m as usize])
                    })
                } else {
                    uop_at(tc).is_some_and(|(_, u)| field(name, u))
                };
                sim.set_input(*cell, *from, v);
            }
            // Read back: X at the bottom in the frame before the gate frame.
            if let Some((m, _)) = uop_at(t) {
                if m >= n_run {
                    let b = (m - n_run) as usize;
                    let k = t - (g0(m) - w_x - 128);
                    if (0..128).contains(&k) && k % 2 == 0 && sim.out(xb, crate::grid::S) {
                        regs[b] |= 1 << (k / 2);
                    }
                }
                if m == n_run && t == s0 + PERIOD * m {
                    let get = |n: &str| sim.out(out_at(n), crate::grid::S);
                    let mut shv = 0;
                    for i in 0..6 {
                        if get(&format!("sh{i}")) {
                            shv |= 1 << i;
                        }
                    }
                    flags_seen = (get("Zf"), get("Cf"), get("Nf"), shv);
                }
            }
            sim.step();
        }
        State {
            regs,
            sh: flags_seen.3,
            z: flags_seen.0,
            c: flags_seen.1,
            n: flags_seen.2,
        }
    }
}
