//! Route the whole CPU and write a board dump in the format of
//! scripts/board_view.py (board.json + board.cells):
//!
//!     cargo run --release -p ncg2dlut-hand --example board_dump -- DIR
//!     python3 scripts/board_view.py DIR target/bench/hand-board.html
use ncg22ncg2dlut_core::memory::SerialArray;
use ncg2dlut_hand::asm::uart_boot;
use ncg2dlut_hand::micro::{Flow, assemble, microcode};
use ncg2dlut_hand::pnr::End;
use ncg2dlut_hand::word::encode;

fn main() {
    let dir = std::env::args()
        .nth(1)
        .unwrap_or_else(|| "target/bench/hand-board".into());
    let prog = assemble(&microcode());
    let img = encode(&prog);
    let cpu = ncg2dlut_hand::cpu::build(&img, &uart_boot());
    let mem = ncg2dlut_hand::mem::build(&cpu);
    let grids = [&cpu.p.g, &mem.p.g, &mem.big];
    let mut bx0 = i32::MAX;
    let mut by0 = i32::MAX;
    let mut bx1 = i32::MIN;
    let mut by1 = i32::MIN;
    for g in grids {
        for &(x, y) in g.cells.keys() {
            bx0 = bx0.min(x);
            by0 = by0.min(y);
            bx1 = bx1.max(x);
            by1 = by1.max(y);
        }
    }
    let (w, h) = ((bx1 - bx0 + 1) as usize, (by1 - by0 + 1) as usize);
    // Tiles: the hand-placed CPU blocks and the cell memory, [name, x, y, w, h,
    // period, inputs, outputs]. Coordinates are absolute until written out.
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
    let rom_w = ncg2dlut_hand::ctl::COLS as i32 + 4;
    let rom_h = ncg2dlut_hand::ctl::ROWS as i32 + 10;
    // Blocks under the ROM move with its row count (see cpu::build).
    let sh = ncg2dlut_hand::ctl::ROWS - 42;
    let (tx_x, tx_y) = (mem.tx_out.0.0 - 65, mem.tx_out.0.1);
    let ctl = bbox(&mut mem
        .p
        .g
        .cells
        .keys()
        .filter(|&&(x, y)| {
            y > cpu.p.area.3 && !(x >= tx_x && x < tx_x + 73 && y == tx_y)
        })
        .map(|&(x, y)| (x, y)));
    let regs = SerialArray::new(2, 1).unwrap();
    let ram = SerialArray::new(ncg2dlut_hand::mem::COLS, ncg2dlut_hand::mem::ROWS).unwrap();
    let trunk_y1 = mem.yr + 14 * (2 + 2 * ncg2dlut_hand::mem::ROWS as i32 - 1) + 2;
    let tiles: Vec<(&str, (i32, i32, i32, i32))> = vec![
        ("ROM", (xr - 2, yr - 5, rom_w, rom_h)),
        ("SEQ", (xr, yr - 20, 52, 13)),
        ("DP", (hx - 12, dy, 78, 36)),
        ("TCHAIN", tc),
        ("TABLE", (120, 118 + sh, 75, 15)),
        ("ICAP", (18, 108 + sh, 16, 4)),
        ("START", (126, 84 + sh, 3, 2)),
        ("MEM CTL", ctl),
        ("UART TX", (tx_x, tx_y, 73, 1)),
        ("TRUNK", (mem.x0 - 20, mem.ytop, 20, trunk_y1 - mem.ytop + 1)),
        ("REGS", (mem.x0, mem.yr, regs.width() as i32, regs.height() as i32)),
        ("RAM", (mem.x0, mem.y0, ram.width() as i32, ram.height() as i32)),
    ];
    let inside = |x: i32, y: i32| {
        tiles
            .iter()
            .any(|(_, t)| x >= t.0 && x < t.0 + t.2 && y >= t.1 && y < t.1 + t.3)
    };
    let mut cells = vec![0u8; w * h];
    for g in grids {
        for (&(x, y), c) in &g.cells {
            let v = c.outs.count_ones() as u8;
            cells[(y - by0) as usize * w + (x - bx0) as usize] = v;
        }
    }
    for y in 0..h {
        for x in 0..w {
            if inside(x as i32 + bx0, y as i32 + by0) && cells[y * w + x] != 0 {
                cells[y * w + x] += 8;
            }
        }
    }
    let edges: u32 = grids
        .iter()
        .flat_map(|g| g.cells.values())
        .map(|c| c.outs.count_ones())
        .sum();
    let tj: Vec<String> = tiles
        .iter()
        .map(|(n, t)| {
            format!(
                "[\"{n}\",{},{},{},{},{},0,0]",
                t.0 - bx0,
                t.1 - by0,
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
    for g in grids {
        for (&(x, y), c) in &g.cells {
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
            let k = (y - by0) as usize * w + (x - bx0) as usize;
            ent[k] = 1 + (hbits * 60.0).round() as u8;
            io[k] = c.ins << 4 | c.outs;
        }
    }
    std::fs::write(format!("{dir}/board.entropy"), ent).unwrap();
    std::fs::write(format!("{dir}/board.io"), io).unwrap();
    regions(&dir, &cpu, &prog, bx0, by0, w, h);
    println!("wrote {dir}: board {w}x{h}");
}

/// Functional regions for hand/scripts/region_view.py: `regions.cells` gives
/// one byte per cell (255 empty, 0 routing outside every block, else 1 + the
/// index in `regions.json`), and `regions.json` names each region. ROM cells
/// take the micro-routine whose word they hold.
fn regions(
    dir: &str,
    cpu: &ncg2dlut_hand::cpu::Cpu,
    prog: &ncg2dlut_hand::micro::Program,
    bx0: i32,
    by0: i32,
    w: usize,
    h: usize,
) {
    use ncg2dlut_hand::ctl::{COLS, ROWS};
    type R = (&'static str, &'static str, &'static str);
    // ROM routine groups first, then the blocks.
    let groups: [(R, &[&str]); 10] = [
        (
            (
                "命令フェッチ",
                "PC の命令語を ROM/RAM から取り込む",
                "#4e79a7",
            ),
            &[
                "fetch", "f_rom", "f_rom2", "f_ram", "f_ram3", "f_half", "f_hi", "f_lo", "f_ram2",
                "f_wait",
            ],
        ),
        (
            (
                "レジスタ読み出し",
                "rs1/rs2 を RAM 上の x0–x31 から読む",
                "#76b7b2",
            ),
            &["regs", "r1_got", "r2_got", "r1_wait", "r2_wait"],
        ),
        (
            ("書き戻し・PC 更新", "rd への書き込みと PC+4", "#9c755f"),
            &["wb", "wb2", "next4", "wbj", "wbj2", "mv_a", "link"],
        ),
        (
            (
                "整数演算",
                "ADDI・ADD・SUB・論理・シフト・LUI・AUIPC",
                "#edc948",
            ),
            &[
                "opimm",
                "addi",
                "slli",
                "slli2",
                "sltiu",
                "xori",
                "ori",
                "andi",
                "srxi",
                "srli",
                "srli2",
                "srai",
                "srai2",
                "op",
                "op0",
                "add",
                "sltu",
                "sltiu_set",
                "xor",
                "or",
                "and",
                "srl",
                "op20",
                "op20_f3",
                "sub",
                "op1",
                "op1_f3",
                "opimm32",
                "opimm32_f3",
                "addiw",
                "lui",
                "auipc",
                "op_n0",
                "op_n20",
                "srxi2",
            ],
        ),
        (
            ("乗算", "MUL・MULHU のシフト加算ループ", "#499894"),
            &[
                "mul", "mloop", "madd", "mshift", "mdone", "mdone_f3", "mulhi",
            ],
        ),
        (
            ("分岐・ジャンプ", "Bxx・JAL・JALR", "#f28e2b"),
            &[
                "jump", "jal", "jalr", "jalr_f3", "jalr0", "branch", "taken", "beq", "blt", "bltu",
            ],
        ),
        (
            ("ロード", "LD・LW・LH・LB とアドレス検査", "#e15759"),
            &[
                "load", "lalign2", "lalign8", "lchk", "lchk2", "lread", "l_got", "ldw", "lb",
                "lbu", "lh", "lhu", "l_wait",
            ],
        ),
        (
            ("ストア", "SD・SW・SH・SB と書き込み許可", "#ff9da7"),
            &[
                "store", "salign2", "salign4", "salign8", "schk", "schk2", "swrite", "sdw", "sb",
                "sb_got", "sb_wait", "sh_got", "sh_wait", "sw", "sw_got", "sw_wait",
            ],
        ),
        (
            ("UART・MMIO", "状態・データ読み出しと受信応答", "#a0cbe8"),
            &[
                "lmmio", "lmmio_f3", "ldstat", "lddata", "smmio", "smmio_f3", "sack2", "lduart2",
            ],
        ),
        (
            (
                "停止・未対応命令",
                "表の空きエントリ（未対応の opcode/funct3）と停止",
                "#79706e",
            ),
            &["halt"],
        ),
    ];
    let blocks: [R; 12] = [
        ("ROM の空きスロット", "使われていないマイクロ語", "#3a3f47"),
        (
            "ROM 出力選択",
            "4 つの語から 1 つを選ぶ行（上: 次アドレス、下: 制御フィールド）",
            "#8a8fa0",
        ),
        ("ROM 行選択", "左右の行デコーダ", "#b6bccb"),
        ("シーケンサ", "次アドレス計算・条件分岐・遅延線", "#2f6fd6"),
        (
            "一時レジスタ 7 本",
            "A・B・R・T・PC・I・D、各 64 ビットの循環ループ",
            "#d37295",
        ),
        ("シフタ", "0–63 ビットの遅延シフト", "#b07aa1"),
        (
            "ALU・Y 入力",
            "1 ビットずつの加算・論理、Y 側の OR",
            "#ff4f6d",
        ),
        ("フラグ・シフト量", "Z・C・N と SH ラッチ", "#fabfd2"),
        (
            "命令捕獲・ディスパッチ",
            "命令語の下位 15 ビットと opcode/funct3",
            "#8cd17d",
        ),
        (
            "定数・ブート ROM 表",
            "16 個の定数と 16 語のブートプログラム",
            "#bcbd22",
        ),
        (
            "タイミング",
            "1 周期を刻むトークンと 128 tick 窓の 2 本のループ",
            "#59a14f",
        ),
        ("起動", "電源投入時に 1 回だけパルスを出す", "#ff6f59"),
    ];
    // Micro-routine of each slot: real labels, with the assembler's fresh
    // fallthrough labels traced back to the routine they continue.
    let src = microcode();
    let mut owner: std::collections::HashMap<String, String> = Default::default();
    let mut fresh = 0;
    let mut cur = String::new();
    let mut labels: Vec<Option<String>> = src.ops.iter().map(|o| o.0.clone()).collect();
    for k in 0..src.ops.len() {
        if let Some(l) = &labels[k] {
            if !l.starts_with('.') {
                cur = l.clone();
            }
        }
        if matches!(src.ops[k].1.flow, Flow::Next)
            && k + 1 < src.ops.len()
            && labels[k + 1].is_none()
        {
            fresh += 1;
            let l = format!(".{fresh}");
            owner.insert(l.clone(), cur.clone());
            labels[k + 1] = Some(l);
        }
    }
    let group_of_slot = |p: usize| -> Option<usize> {
        let placed = prog.rom.get(p)?.as_ref()?;
        let l = placed.label.clone().unwrap_or_default();
        // Trampolines are named "->target".
        let l = l.strip_prefix("->").map(str::to_string).unwrap_or(l);
        let r = owner.get(&l).cloned().unwrap_or(l);
        Some(
            groups
                .iter()
                .position(|(_, ns)| ns.contains(&r.as_str()))
                .unwrap_or(9),
        )
    };
    let ng = groups.len();
    let id_block = |k: usize| (1 + ng + k) as u8;
    let mut reg = vec![255u8; w * h];
    for (&(x, y), _) in &cpu.p.g.cells {
        let ix = x - bx0;
        let iy = y - by0;
        if ix >= 0 && iy >= 0 && (ix as usize) < w && (iy as usize) < h {
            reg[iy as usize * w + ix as usize] = 0;
        }
    }
    let mut paint = |x: i32, y: i32, id: u8| {
        let ix = x - bx0;
        let iy = y - by0;
        if ix < 0 || iy < 0 || (ix as usize) >= w || (iy as usize) >= h {
            return;
        }
        let k = iy as usize * w + ix as usize;
        if reg[k] == 0 {
            reg[k] = id;
        }
    };
    let rect = |paint: &mut dyn FnMut(i32, i32, u8), x: i32, y: i32, rw: i32, rh: i32, id: u8| {
        for yy in y..y + rh {
            for xx in x..x + rw {
                paint(xx, yy, id);
            }
        }
    };
    let (xr, yr) = (cpu.ctl.xr, cpu.ctl.yr);
    let (rows, cols) = (ROWS as i32, COLS as i32);
    // ROM array: row r holds addresses a*8 .. a*8+7, a = ROWS-1-r; column
    // 4b+v holds variant v (two sides).
    for r in 0..rows {
        let a = (rows - 1 - r) as usize;
        for c in 0..cols {
            let v = (c % 4) as usize;
            let g = group_of_slot(a * 8 + 2 * v).or_else(|| group_of_slot(a * 8 + 2 * v + 1));
            let id = g.map_or(id_block(0), |g| (1 + g) as u8);
            paint(xr + c, yr + r, id);
        }
    }
    rect(&mut paint, xr, yr - 5, cols, 5, id_block(1));
    rect(&mut paint, xr, yr + rows, cols, 5, id_block(1));
    rect(&mut paint, xr - 2, yr, 2, rows, id_block(2));
    rect(&mut paint, xr + cols, yr, 2, rows, id_block(2));
    rect(&mut paint, xr - 2, yr - 22, 60, 17, id_block(3));
    let dp = &cpu.dp;
    let (hx, dy) = (dp.hx, dp.y0);
    let at = |n| cpu.p.end_pos(End::Node(n));
    rect(&mut paint, hx - 3, dy, 69, 14, id_block(4));
    let a = at(dp.a);
    rect(&mut paint, a.0 - 8, a.1 - 3, 10, 6, id_block(6));
    let z = at(dp.z1);
    rect(&mut paint, a.0 - 9, a.1 + 3, 20, 6, id_block(7));
    let _ = z;
    for &n in &dp.sh {
        let q = at(n);
        rect(&mut paint, q.0 - 1, q.1 - 1, 3, 3, id_block(7));
    }
    let tg = at(dp.tok_gate);
    rect(&mut paint, tg.0 - 1, tg.1 - 1, 3, 3, id_block(7));
    let xg = at(dp.xg);
    rect(
        &mut paint,
        xg.0 - 3,
        xg.1 - 1,
        7,
        a.1 - xg.1 - 2,
        id_block(5),
    );
    let sh = ncg2dlut_hand::ctl::ROWS - 42;
    rect(&mut paint, 16, 105 + sh, 20, 8, id_block(8));
    rect(&mut paint, 118, 116 + sh, 78, 19, id_block(9));
    let bb = |path: &[((i32, i32), u8, u8)]| {
        let xs = path.iter().map(|p| p.0.0);
        let ys = path.iter().map(|p| p.0.1);
        (
            xs.clone().min().unwrap(),
            ys.clone().min().unwrap(),
            xs.max().unwrap(),
            ys.max().unwrap(),
        )
    };
    for ch in [&cpu.tchain] {
        let b = bb(&ch.path);
        rect(
            &mut paint,
            b.0,
            b.1,
            b.2 - b.0 + 1,
            b.3 - b.1 + 1,
            id_block(10),
        );
    }
    rect(&mut paint, 125, 83 + sh, 5, 3, id_block(11));
    let mut json = String::from("[");
    for (k, ((n, d, c), _)) in groups.iter().enumerate() {
        json += &format!(
            "{}[\"{n}\",\"{d}\",\"{c}\",\"rom\"]",
            if k == 0 { "" } else { "," }
        );
    }
    for (n, d, c) in blocks.iter() {
        json += &format!(",[\"{n}\",\"{d}\",\"{c}\",\"block\"]");
    }
    json += "]";
    std::fs::write(format!("{dir}/regions.json"), json).unwrap();
    std::fs::write(format!("{dir}/regions.cells"), reg).unwrap();
}
