//! Reference instruction-set model of the UART CPU in run_baremetal_rust_ncg2_cpu
//! (a765a24, `uart-boot.toml`). It follows verification/src/firmware_dispatch.smt2
//! with the UART profile and the fetch rules of uart-boot-fetch and
//! uart-app-fetch-address. Unsupported encodings, misaligned or unmapped
//! accesses, misaligned jump targets and unfetchable PCs stop the CPU before any
//! architectural update.

use std::collections::HashMap;

pub const ROM_WORDS: usize = 16;
pub const UART_STATUS: u64 = 0x20_0000;
pub const UART_DATA: u64 = 0x20_0008;
pub const UART_TX: u64 = 0x20_0018;
pub const UART_ACK: u64 = 0x20_0010;

/// Word-addressed RAM shared by fetch and data, zero when never written.
#[derive(Default, Clone, Debug)]
pub struct Ram {
    words: HashMap<u64, u64>,
}

impl Ram {
    pub fn read(&self, address: u64) -> u64 {
        self.words.get(&(address >> 3)).copied().unwrap_or(0)
    }
    pub fn write(&mut self, address: u64, value: u64) {
        self.words.insert(address >> 3, value);
    }
    pub fn words(&self) -> impl Iterator<Item = (u64, u64)> + '_ {
        self.words.iter().map(|(&k, &v)| (k << 3, v))
    }
}

/// The receive-side registers of the UART word buffer as the CPU sees them.
pub trait Uart {
    fn status(&mut self) -> u64;
    fn data(&mut self) -> u64;
    fn ack(&mut self);
}

/// A UART whose words are all available at once, for instruction-level tests.
#[derive(Default, Debug, Clone)]
pub struct QueueUart {
    pub words: std::collections::VecDeque<u64>,
    pub last: u64,
    pub error: bool,
}

impl Uart for QueueUart {
    fn status(&mut self) -> u64 {
        u64::from(!self.words.is_empty()) | (u64::from(self.error) << 1)
    }
    fn data(&mut self) -> u64 {
        if let Some(&w) = self.words.front() {
            self.last = w;
        }
        self.last
    }
    fn ack(&mut self) {
        if let Some(w) = self.words.pop_front() {
            self.last = w;
        }
    }
}

pub fn in_range(at: u64, first: u64, end: u64) -> bool {
    at >= first && at < end
}

pub fn ram_mapped(at: u64) -> bool {
    in_range(at, 0x1_0000, 0x5_2000) || in_range(at, 0xf_ff00, 0x10_4000)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Retire {
    pub pc: u64,
    pub instruction: u32,
    /// Destination index and value; index 0 is reported but has no effect.
    pub register: Option<(u8, u64)>,
    pub memory: Option<(u64, u64)>,
    pub ack: bool,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Step {
    Retired(Retire),
    Stopped { pc: u64 },
}

#[derive(Clone, Debug)]
pub struct Iss {
    pub pc: u64,
    pub x: [u64; 32],
    pub ram: Ram,
    pub rom: [u64; ROM_WORDS],
    pub stopped: bool,
}

fn sext(value: u64, bits: u32) -> u64 {
    let shift = 64 - bits;
    (((value << shift) as i64) >> shift) as u64
}

pub fn fetch(pc: u64, rom: &[u64; ROM_WORDS], ram: &Ram) -> Option<u32> {
    if pc & 3 != 0 {
        return None;
    }
    let word = if pc < 0x80 {
        rom[(pc >> 3) as usize & 15]
    } else if in_range(pc, 0x1_0000, 0x5_2000) {
        ram.read(pc)
    } else {
        return None;
    };
    Some((word >> (32 * ((pc >> 2) & 1))) as u32)
}

impl Iss {
    pub fn new(rom: [u64; ROM_WORDS]) -> Self {
        Self {
            pc: 0,
            x: [0; 32],
            ram: Ram::default(),
            rom,
            stopped: false,
        }
    }

    pub fn step(&mut self, uart: &mut impl Uart) -> Step {
        if self.stopped {
            return Step::Stopped { pc: self.pc };
        }
        match self.execute(uart) {
            Some(r) => {
                if let Some((rd, v)) = r.register
                    && rd != 0
                {
                    self.x[rd as usize] = v;
                }
                if let Some((a, v)) = r.memory
                    && ram_mapped(a)
                {
                    self.ram.write(a, v);
                }
                if r.ack {
                    uart.ack();
                }
                Step::Retired(r)
            }
            None => {
                self.stopped = true;
                Step::Stopped { pc: self.pc }
            }
        }
    }

    /// Decides the effects of one instruction without applying them, except
    /// the side-effect-free UART reads.
    fn execute(&mut self, uart: &mut impl Uart) -> Option<Retire> {
        let pc = self.pc;
        let inst = fetch(pc, &self.rom, &self.ram)?;
        let i = u64::from(inst);
        let op = inst & 0x7f;
        let f3 = (inst >> 12) & 7;
        let f7 = inst >> 25;
        let rd = ((inst >> 7) & 31) as u8;
        let rs1 = self.x[((inst >> 15) & 31) as usize];
        let rs2 = self.x[((inst >> 20) & 31) as usize];
        let imm_i = sext(i >> 20, 12);
        let imm_s = sext(((i >> 25) << 5) | ((i >> 7) & 31), 12);
        let imm_b = sext(
            ((i >> 31) << 12)
                | (((i >> 7) & 1) << 11)
                | (((i >> 25) & 63) << 5)
                | (((i >> 8) & 15) << 1),
            13,
        );
        let imm_u = sext(i & 0xffff_f000, 32);
        let imm_j = sext(
            ((i >> 31) << 20)
                | (((i >> 12) & 255) << 12)
                | (((i >> 20) & 1) << 11)
                | (((i >> 21) & 1023) << 1),
            21,
        );
        let shamt = (i >> 20) & 63;
        let top6 = inst >> 26;
        let mut r = Retire {
            pc,
            instruction: inst,
            register: None,
            memory: None,
            ack: false,
        };
        let mut next = pc.wrapping_add(4);
        let write = |v: u64| Some((rd, v));
        match op {
            0x13 => {
                r.register = write(match f3 {
                    0 => rs1.wrapping_add(imm_i),
                    1 if top6 == 0 => rs1 << shamt,
                    3 => u64::from(rs1 < imm_i),
                    4 => rs1 ^ imm_i,
                    5 if top6 == 0 => rs1 >> shamt,
                    5 if top6 == 0b010000 => ((rs1 as i64) >> shamt) as u64,
                    6 => rs1 | imm_i,
                    7 => rs1 & imm_i,
                    _ => return None,
                })
            }
            0x33 => {
                r.register = write(match (f7, f3) {
                    (0, 0) => rs1.wrapping_add(rs2),
                    (0, 3) => u64::from(rs1 < rs2),
                    (0, 4) => rs1 ^ rs2,
                    (0, 5) => rs1 >> (rs2 & 63),
                    (0, 6) => rs1 | rs2,
                    (0, 7) => rs1 & rs2,
                    (0x20, 0) => rs1.wrapping_sub(rs2),
                    (1, 0) => rs1.wrapping_mul(rs2),
                    (1, 3) => ((u128::from(rs1) * u128::from(rs2)) >> 64) as u64,
                    _ => return None,
                })
            }
            0x1b if f3 == 0 => r.register = write(sext(rs1.wrapping_add(imm_i), 32)),
            0x37 => r.register = write(imm_u),
            0x17 => r.register = write(pc.wrapping_add(imm_u)),
            0x6f => {
                next = pc.wrapping_add(imm_j);
                r.register = write(pc.wrapping_add(4));
            }
            0x67 if f3 == 0 => {
                next = rs1.wrapping_add(imm_i) & !1;
                r.register = write(pc.wrapping_add(4));
            }
            0x63 => {
                let taken = match f3 {
                    0 => rs1 == rs2,
                    1 => rs1 != rs2,
                    4 => (rs1 as i64) < (rs2 as i64),
                    5 => (rs1 as i64) >= (rs2 as i64),
                    6 => rs1 < rs2,
                    7 => rs1 >= rs2,
                    _ => return None,
                };
                if taken {
                    next = pc.wrapping_add(imm_b);
                }
            }
            0x03 => {
                let a = rs1.wrapping_add(imm_i);
                let value = match f3 {
                    3 if a & 7 == 0 && ram_mapped(a) => self.ram.read(a),
                    3 if a == UART_STATUS => uart.status(),
                    3 if a == UART_DATA => uart.data(),
                    0 | 4 if ram_mapped(a) => {
                        let b = (self.ram.read(a) >> (8 * (a & 7))) & 0xff;
                        if f3 == 0 { sext(b, 8) } else { b }
                    }
                    1 | 5 if a & 1 == 0 && ram_mapped(a) => {
                        let h = (self.ram.read(a) >> (8 * (a & 7))) & 0xffff;
                        if f3 == 1 { sext(h, 16) } else { h }
                    }
                    _ => return None,
                };
                r.register = write(value);
            }
            0x23 => {
                let a = rs1.wrapping_add(imm_s);
                match f3 {
                    3 if a & 7 == 0 && ram_mapped(a) => r.memory = Some((a, rs2)),
                    3 if a == UART_TX => r.memory = Some((a, rs2)),
                    3 if a == UART_ACK => r.ack = true,
                    0..=2 if a & ((1 << f3) - 1) == 0 && ram_mapped(a) => {
                        let bits = 8u32 << f3;
                        let low = if bits == 64 { !0 } else { (1u64 << bits) - 1 };
                        let shift = 8 * (a & 7);
                        let mask = low << shift;
                        let old = self.ram.read(a);
                        r.memory = Some((a & !7, (old & !mask) | ((rs2 & low) << shift)));
                    }
                    _ => return None,
                }
            }
            _ => return None,
        }
        if next & 3 != 0 {
            return None;
        }
        self.pc = next;
        Some(r)
    }
}
