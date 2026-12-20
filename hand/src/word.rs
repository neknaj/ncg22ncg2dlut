//! Binary micro-word format read by the hardware, and a machine that runs the
//! encoded words with exactly the semantics the cells implement.
//!
//! Field layout (bit offset, width). The word is horizontal: most bits drive
//! the datapath directly.
//! * xs (0, 7): one-hot X register select, bit `Reg as usize`.
//! * ys (7, 7): one-hot Y register select.
//! * Y sources (one-hot, 14..25): tab_c (14) constant table entry ki, tab_r
//!   (15) boot ROM word SH[3:0], ki (16, 4), uart_status (20), uart_data (21),
//!   not-carry at bit 0 (22), carry at bit 63 (23), RAM response (24).
//! * left (25, 1): left shift (X gated in the ALU frame).
//! * sra (26, 1): right shifts fill with the sign.
//! * use_sh (27, 1): the rotate amount is d = K | (use_sh ? SH : 0).
//! * k (28, 6).
//! * sel (34, 1): result is x ^ y ^ c, else the majority.
//! * prop (35, 1): carry propagates (c = majority of the bit before), else c
//!   is cin at every bit.
//! * cin (36, 1), yinv (37, 1).
//! * flags (38, 1).
//! * dest (39, 4): 0 none, 1..=7 register, 8 SH.
//! * side (43, 3): 0 none, 1 read memory, 2 write memory, 3 read register,
//!   4 write register, 5 UART acknowledge, 6 commit, 7 halt.
//!
//! The bits above DOWN_BITS go up to the sequencer:
//! * next (46, 9): target address, or the aligned table or pair base, ORed
//!   with the opcode index (dispatch_op, 55), funct3 (dispatch_f3, 56) or the
//!   condition in bit 0: Z (57), RAM response (58), C (59), C xor N (60).

use crate::micro::{Amt, Cond, Dest, Event, Next, Op, Port, Program, Ram, Reg, Shift, Y, shift};

pub const BITS: u32 = 61;
pub const DOWN_BITS: u32 = 46;
pub const SLOTS: usize = 304;

pub const XS: u32 = 0;
pub const YS: u32 = 7;
pub const TAB_C: u32 = 14;
pub const TAB_R: u32 = 15;
pub const KI: u32 = 16;
pub const USTAT: u32 = 20;
pub const UDATA: u32 = 21;
pub const NC0: u32 = 22;
pub const C63: u32 = 23;
pub const RDATA: u32 = 24;
pub const LEFT: u32 = 25;
pub const SRA: u32 = 26;
pub const USE_SH: u32 = 27;
pub const K: u32 = 28;
pub const SEL: u32 = 34;
pub const PROP: u32 = 35;
pub const CIN: u32 = 36;
pub const YINV: u32 = 37;
pub const FLAGS: u32 = 38;
pub const DEST: u32 = 39;
pub const SIDE: u32 = 43;
pub const NEXT: u32 = 46;
pub const DOP: u32 = 55;
pub const DF3: u32 = 56;
pub const BZ: u32 = 57;
pub const BRV: u32 = 58;
pub const BC: u32 = 59;
pub const BLT: u32 = 60;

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
        put(XS, 7, op.x.map_or(0, |r| 1 << (r as u32)));
        put(
            YS,
            7,
            if let Y::Reg(r) = op.y {
                1 << (r as u32)
            } else {
                0
            },
        );
        match op.y {
            Y::Zero | Y::Reg(_) => {}
            Y::Rom => put(TAB_R, 1, 1),
            Y::UartStatus => put(USTAT, 1, 1),
            Y::UartData => put(UDATA, 1, 1),
            Y::NotCarry0 => put(NC0, 1, 1),
            Y::Carry63 => put(C63, 1, 1),
            Y::Rdata => put(RDATA, 1, 1),
            Y::Const(c) => {
                let i = consts.iter().position(|&k| k == c).unwrap_or_else(|| {
                    consts.push(c);
                    consts.len() - 1
                });
                assert!(i < 16, "more than 16 constants");
                put(TAB_C, 1, 1);
                put(KI, 4, i as u64);
            }
        }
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
        put(LEFT, 1, u64::from(mode == 0 || mode == 3));
        put(SRA, 1, u64::from(mode == 2));
        put(USE_SH, 1, u64::from(mode == 3 || (mode != 0 && k == 0)));
        put(K, 6, u64::from(k));
        // (sel, prop, cin, yinv)
        let alu = match (op.op, op.yinv, op.cin) {
            (Op::Add, false, false) => (1, 1, 0, 0),
            (Op::Add, true, true) => (1, 1, 1, 1),
            (Op::Xor, false, false) => (1, 0, 0, 0),
            (Op::And, false, false) => (0, 0, 0, 0),
            (Op::Or, false, false) => (0, 0, 1, 0),
            (Op::And, true, false) => (0, 0, 0, 1),
            other => panic!("ALU mode {other:?} at {slot}"),
        };
        put(SEL, 1, alu.0);
        put(PROP, 1, alu.1);
        put(CIN, 1, alu.2);
        put(YINV, 1, alu.3);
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
            Next::Goto(a) => (None, a),
            Next::DispatchOp(b) => (Some(DOP), b),
            Next::DispatchF3(b) => (Some(DF3), b),
            Next::Branch(c, b) => (
                Some(match c {
                    Cond::Z => BZ,
                    Cond::Rvalid => BRV,
                    Cond::C => BC,
                    Cond::Lt => BLT,
                }),
                b,
            ),
        };
        assert!((next as usize) < SLOTS);
        if let Some(t) = ntype {
            put(t, 1, 1);
        }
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
        let k = field(w, K, 6) as u32;
        let d = k | if field(w, USE_SH, 1) == 1 { self.sh } else { 0 };
        let m = match (field(w, LEFT, 1), field(w, SRA, 1)) {
            (1, _) => Shift::Sll,
            (_, 0) => Shift::Srl,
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
        let sel_regs = |m: &Self, bits: u64| {
            (0..7)
                .filter(|&i| bits >> i & 1 == 1)
                .fold(0, |a, i| a | m.regs[i])
        };
        let x = sel_regs(self, field(w, XS, 7));
        let xs = shift(x, mode, d);
        let bit = |f: u32| field(w, f, 1) == 1;
        let mut y = sel_regs(self, field(w, YS, 7));
        if bit(TAB_R) {
            y |= self.rom[(self.sh & 15) as usize];
        }
        if bit(TAB_C) {
            y |= self
                .img
                .consts
                .get(field(w, KI, 4) as usize)
                .copied()
                .unwrap_or(0);
        }
        if bit(USTAT) {
            y |= uart.status();
        }
        if bit(UDATA) {
            y |= uart.data();
        }
        if bit(NC0) {
            y |= u64::from(!self.c);
        }
        if bit(C63) {
            y |= u64::from(self.c) << 63;
        }
        if bit(RDATA) {
            y |= response.unwrap_or(0);
        }
        let yv = if bit(YINV) { !y } else { y };
        // Bit-serial ALU exactly as the cells compute it.
        let (sel, prop, cin) = (bit(SEL), bit(PROP), bit(CIN));
        let mut res = 0u64;
        let mut c = cin;
        let mut c63 = false;
        let mut cout = false;
        for k in 0..64 {
            let (xb, yb) = (xs >> k & 1 == 1, yv >> k & 1 == 1);
            let maj = (xb && yb) || (xb && c) || (yb && c);
            if k == 63 {
                c63 = c;
            }
            let r = if sel { xb ^ yb ^ c } else { maj };
            res |= u64::from(r) << k;
            c = if prop { maj } else { cin };
            cout = c;
        }
        let carry = cout;
        if bit(FLAGS) {
            self.z = res == 0;
            self.c = carry;
            self.n = (res >> 63 == 1) ^ c63;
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
        let mut idx = 0;
        if bit(DOP) {
            idx |= self.op_index() as u16;
        }
        if bit(DF3) {
            idx |= self.f3 as u16;
        }
        let cond = (bit(BZ) && self.z)
            || (bit(BRV) && self.rv)
            || (bit(BC) && self.c)
            || (bit(BLT) && (self.c ^ self.n));
        self.upc = base | idx | u16::from(cond);
        event
    }
}
