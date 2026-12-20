//! Route the whole CPU and write a board dump in the format of
//! scripts/board_view.py (board.json + board.cells):
//!
//!     cargo run --release -p ncg2dlut-hand --example board_dump -- DIR
//!     python3 scripts/board_view.py DIR target/bench/hand-board.html
use ncg2dlut_hand::asm::uart_boot;
use ncg2dlut_hand::micro::{assemble, microcode};
use ncg2dlut_hand::word::encode;

fn main() {
    let dir = std::env::args()
        .nth(1)
        .unwrap_or_else(|| "target/bench/hand-board".into());
    let img = encode(&assemble(&microcode()));
    let cpu = ncg2dlut_hand::cpu::build(&img, &uart_boot());
    let g = &cpu.p.g;
    let (x0, y0, x1, y1) = cpu.p.area;
    let (w, h) = ((x1 - x0 + 1) as usize, (y1 - y0 + 1) as usize);
    // Tiles: the hand-placed blocks, [name, x, y, w, h, period, inputs, outputs].
    let (xr, yr) = (cpu.ctl.xr, cpu.ctl.yr);
    let (hx, dy) = (cpu.dp.hx, cpu.dp.y0);
    let bbox = |pts: &mut dyn Iterator<Item = (i32, i32)>| {
        let mut b = (i32::MAX, i32::MAX, i32::MIN, i32::MIN);
        for (x, y) in pts {
            b = (b.0.min(x), b.1.min(y), b.2.max(x), b.3.max(y));
        }
        (b.0, b.1, b.2 - b.0 + 1, b.3 - b.1 + 1)
    };
    let tc = bbox(&mut cpu.tchain.path.iter().map(|p| p.0));
    let wc = bbox(&mut cpu.wchain.path.iter().map(|p| p.0));
    let rom_w = ncg2dlut_hand::ctl::COLS as i32 + 4;
    let rom_h = ncg2dlut_hand::ctl::ROWS as i32 + 10;
    let tiles: Vec<(&str, (i32, i32, i32, i32))> = vec![
        ("ROM", (xr - 2, yr - 5, rom_w, rom_h)),
        ("SEQ", (xr, yr - 20, 52, 13)),
        ("DP", (hx - 12, dy, 78, 36)),
        ("TCHAIN", tc),
        ("WCHAIN", wc),
        ("TABLE", (120, 118, 75, 15)),
        ("ICAP", (18, 108, 16, 4)),
        ("START", (126, 84, 3, 2)),
    ];
    let inside = |x: i32, y: i32| {
        tiles
            .iter()
            .any(|(_, t)| x >= t.0 && x < t.0 + t.2 && y >= t.1 && y < t.1 + t.3)
    };
    let mut cells = vec![0u8; w * h];
    for (&(x, y), c) in &g.cells {
        if x < x0 || x > x1 || y < y0 || y > y1 {
            continue;
        }
        let v = c.outs.count_ones() as u8;
        cells[(y - y0) as usize * w + (x - x0) as usize] = v;
    }
    for y in 0..h {
        for x in 0..w {
            if inside(x as i32 + x0, y as i32 + y0) && cells[y * w + x] != 0 {
                cells[y * w + x] += 8;
            }
        }
    }
    let edges: u32 = g.cells.values().map(|c| c.outs.count_ones()).sum();
    let tj: Vec<String> = tiles
        .iter()
        .map(|(n, t)| {
            format!(
                "[\"{n}\",{},{},{},{},{},0,0]",
                t.0 - x0,
                t.1 - y0,
                t.2,
                t.3,
                ncg2dlut_hand::cpu::PERIOD
            )
        })
        .collect();
    std::fs::create_dir_all(&dir).unwrap();
    std::fs::write(
        format!("{dir}/board.json"),
        format!(
            "{{\"width\":{w},\"height\":{h},\"period\":{},\"edges\":{edges},\"tiles\":[{}]}}",
            ncg2dlut_hand::cpu::PERIOD,
            tj.join(",")
        ),
    )
    .unwrap();
    std::fs::write(format!("{dir}/board.cells"), cells).unwrap();
    // Per cell: entropy of the output nibble over the 16 equally likely input
    // nibbles (0..4 bits), stored as 1 + round(60 H), 0 when empty; and
    // the input and output direction masks (ins << 4 | outs).
    let mut ent = vec![0u8; w * h];
    let mut io = vec![0u8; w * h];
    for (&(x, y), c) in &g.cells {
        if x < x0 || x > x1 || y < y0 || y > y1 {
            continue;
        }
        let mut hist = [0u32; 16];
        for i in 0..16 {
            hist[(c.table[i] & c.outs) as usize] += 1;
        }
        let hbits: f64 = hist
            .iter()
            .filter(|&&k| k > 0)
            .map(|&k| {
                let p = k as f64 / 16.0;
                -p * p.log2()
            })
            .sum();
        let k = (y - y0) as usize * w + (x - x0) as usize;
        ent[k] = 1 + (hbits * 60.0).round() as u8;
        io[k] = c.ins << 4 | c.outs;
    }
    std::fs::write(format!("{dir}/board.entropy"), ent).unwrap();
    std::fs::write(format!("{dir}/board.io"), io).unwrap();
    println!("wrote {dir}: board {w}x{h}");
}
