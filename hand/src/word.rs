//! Binary micro-word format read by the hardware, and a machine that runs the
//! encoded words with exactly the semantics the cells implement.
//!
//! Field layout (bit offset, width):
//! * x (0, 3): 0 none, 1..=7 register `Reg as usize + 1`.
//! * y (3, 5): 0 zero, 1..=7 register, 8 boot ROM word SH[3:0], 9 UART status,
//!   10 UART data, 11 not-carry at bit 0, 12 carry at bit 63, 13 RAM response,
//!   16..=31 constant table entry y - 16.
//! * mode (8, 2): 0 SLL by K, 1 SRL, 2 SRA, 3 SLL by SH. SRL and SRA use SH
//!   when K is 0. The rotate amount is d = K | (by_sh ? SH : 0).
//! * k (10, 6).
//! * alu (16, 3): 0 add, 1 sub (y inverted, carry in), 2 xor, 3 and, 4 or,
//!   5 and with y inverted.
//! * flags (19, 1).
//! * dest (20, 4): 0 none, 1..=7 register, 8 SH.
//! * side (24, 3): 0 none, 1 read memory, 2 write memory, 3 read register,
//!   4 write register, 5 UART acknowledge, 6 commit, 7 halt.
//! * next type (27, 3): 0 goto, 1 opcode dispatch, 2 funct3 dispatch,
//!   4 branch on Z, 5 on RAM response, 6 on C, 7 on C xor N.
//! * next (30, 9): target address, or the aligned table or pair base.

use crate::micro::{Amt, Cond, Dest, Event, Next, Op, Port, Program, Ram, Reg, Shift, Y, shift};

pub const BITS: u32 = 39;
pub const SLOTS: usize = 336;

pub const X: u32 = 0;
pub const YF: u32 = 3;
pub const MODE: u32 = 8;
pub const K: u32 = 10;
pub const ALU: u32 = 16;
pub const FLAGS: u32 = 19;
pub const DEST: u32 = 20;
pub const SIDE: u32 = 24;
pub const NTYPE: u32 = 27;
pub const NEXT: u32 = 30;

pub fn field(w: u64, at: u32, width: u32) -> u64 {
    (w >> at) & ((1 << width) - 1)
}

pub struct Image {
    pub words: Vec<u64>,
    pub consts: Vec<u64>,
    pub entry: u16,
}

fn reg_code(r: Reg) -> u64 {
    r as u64 + 1
}

/// Encode an assembled program. Panics on micro-operations the hardware
/// cannot express.
pub fn encode(prog: &Program) -> Image {
    let mut consts: Vec<u64> = Vec::new();
    let mut words = vec![0u64; SLOTS];
    for (slot, placed) in prog.rom.iter().enumerate() {
        let Some(p) = placed else { continue };
        assert!(slot < SLOTS, "micro address {slot} beyond the ROM");
        let op = &p.op;
        let mut w = 0u64;
        let mut put = |at: u32, width: u32, v: u64| {
            assert!(v < (1 << width), "field at {at} overflows: {v}");
            w |= v << at;
        };
        put(X, 3, op.x.map_or(0, reg_code));
        let y = match op.y {
            Y::Zero => 0,
            Y::Reg(r) => reg_code(r),
            Y::Rom => 8,
            Y::UartStatus => 9,
            Y::UartData => 10,
            Y::NotCarry0 => 11,
            Y::Carry63 => 12,
            Y::Rdata => 13,
            Y::Const(c) => {
                let i = consts.iter().position(|&k| k == c).unwrap_or_else(|| {
                    consts.push(c);
                    consts.len() - 1
                });
                assert!(i < 16, "more than 16 constants");
                16 + i as u64
            }
        };
        put(YF, 5, y);
        let (mode, k) = match (op.shift, op.amt) {
            (Shift::Rot, Amt::K(0)) => (0, 0),
            (Shift::Rot, a) => panic!("rotate by {a:?} at {slot}"),
            (Shift::Sll, Amt::K(k)) => (0, k),
            (Shift::Sll, Amt::Sh) => (3, 0),
            (Shift::Srl, Amt::K(k)) => {
                assert_ne!(k, 0);
                (1, k)
            }
            (Shift::Sra, Amt::K(k)) => {
                assert_ne!(k, 0);
                (2, k)
            }
            (Shift::Srl, Amt::Sh) => (1, 0),
            (Shift::Sra, Amt::Sh) => (2, 0),
        };
        put(MODE, 2, mode);
        put(K, 6, u64::from(k));
        let alu = match (op.op, op.yinv, op.cin) {
            (Op::Add, false, false) => 0,
            (Op::Add, true, true) => 1,
            (Op::Xor, false, false) => 2,
            (Op::And, false, false) => 3,
            (Op::Or, false, false) => 4,
            (Op::And, true, false) => 5,
            other => panic!("ALU mode {other:?} at {slot}"),
        };
        put(ALU, 3, alu);
        put(FLAGS, 1, u64::from(op.flags));
        put(
            DEST,
            4,
            match op.dest {
                Dest::None => 0,
                Dest::Reg(r) => reg_code(r),
                Dest::Sh => 8,
            },
        );
        let halt = matches!(p.next, Next::Goto(a) if a as usize == slot)
            && p.label.as_deref() == Some("halt");
        let side = match (op.ram, op.ack, op.commit, halt) {
            (Ram::None, false, false, false) => 0,
            (Ram::ReadMem, false, false, false) => 1,
            (Ram::WriteMem, false, false, false) => 2,
            (Ram::ReadReg, false, false, false) => 3,
            (Ram::WriteReg, false, false, false) => 4,
            (Ram::None, true, false, false) => 5,
            (Ram::None, false, true, false) => 6,
            (Ram::None, false, false, true) => 7,
            other => panic!("side effects {other:?} at {slot}"),
        };
        put(SIDE, 3, side);
        if op.ram != Ram::None {
            assert_ne!(
                op.dest,
                Dest::Reg(Reg::B),
                "RAM request writing B at {slot}"
            );
        }
        let (ntype, next) = match p.next {
            Next::Goto(a) => (0, a),
            Next::DispatchOp(b) => (1, b),
            Next::DispatchF3(b) => (2, b),
            Next::Branch(c, b) => (
                match c {
                    Cond::Z => 4,
                    Cond::Rvalid => 5,
                    Cond::C => 6,
                    Cond::Lt => 7,
                },
                b,
            ),
        };
        assert!((next as usize) < SLOTS);
        put(NTYPE, 3, ntype);
        put(NEXT, 9, u64::from(next));
        words[slot] = w;
    }
    Image {
        words,
        consts,
        entry: prog.entry,
    }
}

/// The encoded machine: micro-word semantics as implemented in cells.
pub struct Machine<'i> {
    pub img: &'i Image,
    pub upc: u16,
    pub regs: [u64; 7],
    pub sh: u32,
    pub opcode: u32,
    pub f3: u32,
    pub z: bool,
    pub c: bool,
    pub n: bool,
    pub rv: bool,
    pub rom: [u64; crate::iss::ROM_WORDS],
    pub stopped: bool,
    pub steps: u64,
}

pub fn reg_of(code: u64) -> Reg {
    crate::micro::REGS[code as usize - 1]
}

impl<'i> Machine<'i> {
    pub fn new(img: &'i Image, rom: [u64; crate::iss::ROM_WORDS]) -> Self {
        Self {
            img,
            upc: img.entry,
            regs: [0; 7],
            sh: 0,
            opcode: 0,
            f3: 0,
            z: false,
            c: false,
            n: false,
            rv: false,
            rom,
            stopped: false,
            steps: 0,
        }
    }

    pub fn reg(&self, r: Reg) -> u64 {
        self.regs[r as usize]
    }

    /// Opcode dispatch index: opcode[6:2], or 31 when opcode[1:0] != 3.
    pub fn op_index(&self) -> u32 {
        if self.opcode & 3 == 3 {
            (self.opcode >> 2) & 31
        } else {
            31
        }
    }

    /// The rotate amount and effective shift mode of a word.
    pub fn amount(&self, w: u64) -> (u32, Shift) {
        let mode = field(w, MODE, 2);
        let k = field(w, K, 6) as u32;
        let by_sh = mode == 3 || (mode != 0 && k == 0);
        let d = k | if by_sh { self.sh } else { 0 };
        let m = match mode {
            0 | 3 => Shift::Sll,
            1 => Shift::Srl,
            _ => Shift::Sra,
        };
        (d, m)
    }

    pub fn step(
        &mut self,
        port: &mut impl Port,
        uart: &mut impl crate::iss::Uart,
    ) -> Option<Event> {
        let w = self.img.words[self.upc as usize];
        self.steps += 1;
        let response = port.poll();
        self.rv = response.is_some();
        let (d, mode) = self.amount(w);
        let xc = field(w, X, 3);
        let x = if xc == 0 { 0 } else { self.reg(reg_of(xc)) };
        let xs = shift(x, mode, d);
        let yc = field(w, YF, 5);
        let y = match yc {
            0 => 0,
            1..=7 => self.reg(reg_of(yc)),
            8 => self.rom[(self.sh & 15) as usize],
            9 => uart.status(),
            10 => uart.data(),
            11 => u64::from(!self.c),
            12 => u64::from(self.c) << 63,
            13 => response.unwrap_or(0),
            16..=31 => self.img.consts.get(yc as usize - 16).copied().unwrap_or(0),
            _ => 0,
        };
        let alu = field(w, ALU, 3);
        let yv = if alu == 1 || alu == 5 { !y } else { y };
        let (res, carry) = match alu {
            0 | 1 => {
                let (s1, c1) = xs.overflowing_add(yv);
                let (s2, c2) = s1.overflowing_add(u64::from(alu == 1));
                (s2, c1 || c2)
            }
            2 => (xs ^ yv, false),
            3 | 5 => (xs & yv, false),
            4 => (xs | yv, true),
            _ => panic!("bad ALU code"),
        };
        if field(w, FLAGS, 1) == 1 {
            self.z = res == 0;
            self.c = carry;
            self.n = ((xs ^ yv) >> 63) & 1 == 1;
        }
        let side = field(w, SIDE, 3);
        let b_before = self.reg(Reg::B);
        let event = match side {
            6 => Some(Event::Commit {
                pc: self.reg(Reg::Pc),
            }),
            _ => None,
        };
        match field(w, DEST, 4) {
            0 => {}
            8 => self.sh = (res & 63) as u32,
            r @ 1..=7 => {
                self.regs[r as usize - 1] = res;
                if reg_of(r) == Reg::I {
                    self.opcode = (res & 0x7f) as u32;
                    self.f3 = ((res >> 12) & 7) as u32;
                }
            }
            other => panic!("bad dest {other}"),
        }
        match side {
            1 => port.request(Ram::ReadMem, res, b_before),
            2 => port.request(Ram::WriteMem, res, b_before),
            3 => port.request(Ram::ReadReg, res, b_before),
            4 => port.request(Ram::WriteReg, res, b_before),
            5 => uart.ack(),
            7 => {
                self.stopped = true;
                return Some(Event::Halt);
            }
            _ => {}
        }
        let base = field(w, NEXT, 9) as u16;
        let cond = |m: &Self, t: u64| match t {
            4 => m.z,
            5 => m.rv,
            6 => m.c,
            _ => m.c ^ m.n,
        };
        self.upc = base
            | match field(w, NTYPE, 3) {
                0 => 0,
                1 => self.op_index() as u16,
                2 => self.f3 as u16,
                t @ 4..=7 => u16::from(cond(self, t)),
                t => panic!("bad next type {t}"),
            };
        event
    }
}
