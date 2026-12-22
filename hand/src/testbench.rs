//! Shared helpers for driving the engine and comparing with the ISS.

use crate::asm::*;
use crate::iss::{self, Iss, QueueUart, Ram as IssRam, Step};
use crate::micro::{self, Event, Port, Ram};
use crate::word::{Image, Machine};
use std::collections::VecDeque;

/// Word RAM plus register file behind one request port. Every request,
/// read or write, is answered after a fixed latency (in micro-operations):
/// a read with the old word, a write with zero as its acknowledgement.
/// RAM addresses are offsets (see `ram_address`).
pub struct RamPort {
    pub mem: IssRam,
    pub regs: [u64; 32],
    pub latency: u32,
    pending: VecDeque<(u32, u64)>,
    pub log: Vec<(Ram, u64, u64)>,
}

impl RamPort {
    pub fn tx_bytes(&self) -> impl Iterator<Item = u8> + '_ {
        self.log.iter().filter_map(|&(kind, addr, data)| {
            matches!((kind, addr), (Ram::WriteMem, iss::UART_TX)).then_some(data as u8)
        })
    }

    pub fn new(latency: u32) -> Self {
        Self {
            mem: IssRam::default(),
            regs: [0; 32],
            latency,
            pending: VecDeque::new(),
            log: Vec::new(),
        }
    }
}

impl Port for RamPort {
    fn request(&mut self, kind: Ram, address: u64, data: u64) {
        self.log.push((kind, address, data));
        let r = (address & 31) as usize;
        let value = match kind {
            Ram::ReadMem => self.mem.read(address),
            Ram::ReadReg => self.regs[r],
            Ram::WriteMem if address == iss::UART_TX => 0,
            Ram::WriteMem => {
                self.mem.write(address, data);
                0
            }
            Ram::WriteReg => {
                assert_ne!(r, 0, "x0 write reached the register file");
                self.regs[r] = data;
                0
            }
            Ram::None => return,
        };
        self.pending.push_back((self.latency, value));
    }
    fn poll(&mut self) -> Option<u64> {
        let front = self.pending.front_mut()?;
        if front.0 == 0 {
            return self.pending.pop_front().map(|p| p.1);
        }
        front.0 -= 1;
        None
    }
}

/// The architectural address of a memory offset: the microcode addresses
/// the two RAM ranges as one contiguous memory.
pub fn ram_address(offset: u64) -> u64 {
    if offset < micro::C_RAM0_LEN {
        offset + micro::C_RAM0
    } else {
        offset - micro::C_RAM0_LEN + micro::C_RAM1
    }
}

pub struct Rng(pub u64);
impl Rng {
    pub fn next(&mut self) -> u64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        self.0
    }
    pub fn below(&mut self, n: u64) -> u64 {
        self.next() % n
    }
    pub fn chance(&mut self, num: u64, den: u64) -> bool {
        self.below(den) < num
    }
}

/// UART stream for the boot ROM: word count then the payload.
pub fn boot_words(program: &[u64]) -> VecDeque<u64> {
    std::iter::once(program.len() as u64)
        .chain(program.iter().copied())
        .collect()
}

/// A random straight-line-ish program at 0x10000 that ends in an illegal
/// instruction. Branches and jumps go forward only, so it terminates.
pub fn random_program(rng: &mut Rng, len: usize) -> Vec<u32> {
    let data = 0x2_0000i64;
    let mut code: Vec<u32> = Vec::new();
    // Seed registers.
    code.push(lui(1, (data >> 12) as u32)); // x1: data base
    for r in 2..32u8 {
        if rng.chance(1, 3) {
            continue;
        }
        code.push(lui(r, rng.next() as u32 & 0xfffff));
        code.push(addi(r, r, (rng.below(4096) as i32) - 2048));
        if rng.chance(1, 2) {
            code.push(slli(r, r, rng.below(64) as u32));
            code.push(xori(r, r, (rng.below(4096) as i32) - 2048));
        }
    }
    let reg = |rng: &mut Rng| -> u8 {
        if rng.chance(1, 8) {
            0
        } else {
            2 + rng.below(30) as u8
        }
    };
    let start = code.len();
    let total = start + len;
    while code.len() < total {
        let here = code.len();
        let remaining = (total - here) as i32;
        let (rd, a, b) = (reg(rng), reg(rng), reg(rng));
        let imm = (rng.below(4096) as i32) - 2048;
        let fwd = 4 * (1 + rng.below(remaining.min(6) as u64) as i32);
        let off = || -> i32 { 8 * ((rng_offset(imm) & 0xff) as i32) - 1024 };
        let w = match rng.below(36) {
            0 => addi(rd, a, imm),
            1 => slli(rd, a, rng.below(64) as u32),
            2 => sltiu(rd, a, imm),
            3 => xori(rd, a, imm),
            4 => srli(rd, a, rng.below(64) as u32),
            5 => srai(rd, a, rng.below(64) as u32),
            6 => ori(rd, a, imm),
            7 => andi(rd, a, imm),
            8 => add(rd, a, b),
            9 => sub(rd, a, b),
            10 => sltu(rd, a, b),
            11 => xor(rd, a, b),
            12 => srl(rd, a, b),
            13 => or(rd, a, b),
            14 => and(rd, a, b),
            15 if rng.chance(1, 3) => mul(rd, a, b),
            16 if rng.chance(1, 3) => mulhu(rd, a, b),
            17 => addiw(rd, a, imm),
            18 => lui(rd, rng.next() as u32),
            19 => auipc(rd, rng.next() as u32 & 0xff),
            20 => branch([0, 1, 4, 5, 6, 7][rng.below(6) as usize], a, b, fwd),
            21 => jal(rd, fwd),
            22 => {
                // auipc rd, 0; jalr rd2, rd, fwd+4
                code.push(auipc(5, 0));
                jalr(rd, 5, fwd + 4 + if rng.chance(1, 20) { 2 } else { 0 })
            }
            23..=26 => {
                let f3 = [0, 1, 3, 4, 5][rng.below(5) as usize];
                let size = [1, 2, 0, 8, 1, 2][f3 as usize].max(1);
                let o = off() + if rng.chance(1, 10) { 1 } else { 0 } * (size as i32 / 2).max(1);
                load(f3, rd, 1, o)
            }
            27..=30 => {
                let f3 = rng.below(4) as u32;
                store(f3, b, 1, off() + if rng.chance(1, 10) { 1 } else { 0 })
            }
            31 => {
                // UART status/data reads and illegal MMIO.
                code.push(lui(6, 0x200));
                match rng.below(4) {
                    0 => ld(rd, 6, 0),
                    1 => ld(rd, 6, 8),
                    2 => load(0, rd, 6, 0),
                    _ => sd(b, 6, 24),
                }
            }
            32 if rng.chance(1, 4) => rng.next() as u32, // random encoding
            _ => addi(rd, a, imm),
        };
        code.push(w);
    }
    code.push(0);
    code
}

fn rng_offset(x: i32) -> u32 {
    (x as u32).wrapping_mul(2654435761) >> 24
}

pub struct Run {
    pub commits: Vec<u64>,
    pub halted: bool,
    pub steps: u64,
}

/// Boot `program` through the UART on both the engine and the ISS and
/// compare every retirement and the final state.
pub fn differential(img: &Image, program: &[u32], latency: u32, max_steps: u64) -> Run {
    differential_with_input(img, program, latency, max_steps, &[])
}

pub fn differential_with_input(
    img: &Image,
    program: &[u32],
    latency: u32,
    max_steps: u64,
    input: &[u8],
) -> Run {
    let words = crate::asm::words(program);
    let rom = crate::asm::uart_boot();
    let mut iss = Iss::new(rom);
    let mut iss_uart = QueueUart {
        words: boot_words(&words)
            .into_iter()
            .chain(input.iter().copied().map(u64::from))
            .collect(),
        ..Default::default()
    };
    let mut tx = Vec::new();
    let mut eng = Machine::new(img, rom);
    let mut uart = iss_uart.clone();
    let mut port = RamPort::new(latency);
    let mut run = Run {
        commits: Vec::new(),
        halted: false,
        steps: 0,
    };
    while eng.steps < max_steps {
        match eng.step(&mut port, &mut uart) {
            Some(Event::Commit { pc }) => {
                let s = iss.step(&mut iss_uart);
                match s {
                    Step::Retired(r) => {
                        if let Some((iss::UART_TX, data)) = r.memory {
                            tx.push(data as u8);
                        }
                        assert_eq!(
                            pc,
                            r.pc,
                            "retired PC differs after {:?}",
                            run.commits.last()
                        )
                    }
                    Step::Stopped { pc: p } => {
                        panic!("ISS stopped at {p:#x}, engine retired {pc:#x}")
                    }
                }
                run.commits.push(pc);
            }
            Some(Event::Halt) => {
                let s = iss.step(&mut iss_uart);
                assert!(
                    matches!(s, Step::Stopped { .. }),
                    "engine halted but ISS executed {s:?}"
                );
                run.halted = true;
                break;
            }
            None => {}
        }
    }
    run.steps = eng.steps;
    if run.halted {
        assert_eq!(eng.reg(micro::Reg::Pc), iss.pc, "halt PC");
        for r in 1..32 {
            assert_eq!(port.regs[r], iss.x[r], "x{r}");
        }
        let mut a: Vec<_> = port
            .mem
            .words()
            .filter(|w| w.1 != 0)
            .map(|(o, v)| (ram_address(o), v))
            .collect();
        let mut b: Vec<_> = iss.ram.words().filter(|w| w.1 != 0).collect();
        a.sort();
        b.sort();
        assert_eq!(a, b, "RAM contents");
        assert_eq!(tx, port.tx_bytes().collect::<Vec<_>>(), "UART TX writes");
    }
    run
}
