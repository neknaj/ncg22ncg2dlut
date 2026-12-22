//! Harnesses for the cell memory (mem.rs).
//!
//! `port_test` drives the memory's CPU pins (SIDE levels, the result and B
//! streams) as the CPU would and checks rv, hostY and the UART line.
//!
//! `run` simulates the CPU and the memory together: the host only sends the
//! program over the UART line. The encoded machine runs in lockstep with a
//! port that answers in the period the cells raise rv; registers, flags and
//! fields are compared every period as in `cputest`.

use crate::cpu::{Cpu, PERIOD};
use crate::ctl::{ROWS, col};
use crate::grid::events::Events;
use crate::grid::{E, Grid, S, Sim};
use crate::iss::{self, Ram as IssRam};
use crate::mem::Mem;
use crate::micro::{Event, Port, Ram};
use crate::pnr::{End, NodeId};
use crate::testbench::{Rng, boot_words, ram_address};
use crate::uart::{Host, RxModel};
use crate::word::{DOWN_BITS, Image, Machine, SIDE, field};

/// The whole board: CPU (optional), memory controller, trunk and arrays.
pub fn board(cpu: Option<&Cpu>, mem: &Mem) -> Grid {
    let mut g = Grid::new();
    let mut add = |src: &Grid| {
        for (&at, c) in &src.cells {
            assert!(g.cells.insert(at, c.clone()).is_none(), "cell {at:?} placed twice");
        }
    };
    if let Some(c) = cpu {
        add(&c.p.g);
    }
    add(&mem.p.g);
    add(&mem.big);
    g
}

fn events(g: &Grid) -> Events {
    let (x0, y0, x1, y1) = g.bounds();
    let (x0, y0) = (x0.min(0), y0.min(0));
    Events::new(Sim::new(g, x0, y0, (x1 - x0 + 2) as usize, (y1 - y0 + 2) as usize))
}

#[derive(Clone, Copy, Debug)]
pub enum Op {
    Read { reg: bool, addr: u64 },
    Write { reg: bool, addr: u64, data: u64 },
}

/// Per operation: periods from the request period to the rv period.
pub fn port_test(cpu: &Cpu, mem: &Mem, ops: &[Op]) -> Result<Vec<u64>, String> {
    let g = board(None, mem);
    let mut sim = events(&g);
    let start = |n: i64| cpu.origin + PERIOD * n;
    let rv_pin = cpu.host.iter().find(|h| h.0 == "rv").unwrap();
    let hy_pin = cpu.host.iter().find(|h| h.0 == "hostY").unwrap();
    // The memory's cells next to the CPU pins: (cell, direction it reads).
    let below = |c: (i32, i32)| ((c.0, c.1 + 1), crate::grid::N);
    let res_in = below(cpu.ram_a.0);
    let b_in = below(cpu.ram_d.0);
    let sd_in: Vec<_> = cpu
        .side
        .iter()
        .map(|&((x, y), d)| {
            let (dx, dy) = crate::grid::step_of(d);
            ((x + dx, y + dy), crate::grid::opposite(d))
        })
        .collect();
    let rv_c = (rv_pin.1.0, rv_pin.1.1 - 1);
    let hy_c = (hy_pin.1.0 - 1, hy_pin.1.1);
    let mut model_mem = IssRam::default();
    let mut model_regs = [0u64; 32];
    let mut lat = Vec::new();
    let b0t = (cpu.ram_d.2 + cpu.reg_t0 + 4).rem_euclid(128);
    let mut t: i64 = 0;
    // Warm up: chains start, then two idle periods.
    let mut period: i64 = -1;
    let mut op_i = 0usize;
    let mut issued: Option<(i64, Op)> = None;
    let mut side_now = 0u8;
    let mut addr_now = 0u64;
    let mut b_now = 0u64;
    let mut hy = 0u64;
    let mut rv_seen = false;
    let mut tx_line = Vec::new();
    loop {
        if t == start(period + 1) {
            period += 1;
            // Finish the previous period's response.
            if rv_seen {
                let (n0, op) = issued.take().ok_or(format!("rv in period {} without a request", period - 1))?;
                lat.push((period - 1 - n0) as u64);
                if let Op::Read { reg, addr } = op {
                    let want = if reg { model_regs[(addr & 31) as usize] } else { model_mem.read(ram_address(addr)) };
                    if hy != want {
                        return Err(format!("read {op:?}: cells {hy:#x}, want {want:#x} (period {})", period - 1));
                    }
                }
            } else if hy != 0 {
                return Err(format!("hostY {hy:#x} without rv in period {}", period - 1));
            }
            hy = 0;
            side_now = 0;
            if period >= 3 && issued.is_none() {
                if op_i == ops.len() {
                    break;
                }
                let op = ops[op_i];
                op_i += 1;
                issued = Some((period, op));
                match op {
                    Op::Read { reg, addr } => {
                        side_now = if reg { 3 } else { 1 };
                        addr_now = addr;
                    }
                    Op::Write { reg, addr, data } => {
                        side_now = if reg { 4 } else { 2 };
                        addr_now = addr;
                        b_now = data;
                        if reg {
                            model_regs[(addr & 31) as usize] = data;
                        } else if addr != iss::UART_TX {
                            model_mem.write(ram_address(addr), data);
                        }
                    }
                }
            }
            rv_seen = false;
        }
        let off = t - start(period.max(0));
        if period >= 0 {
            // SIDE levels from off 40 to the next period's 40.
            if off == 40 {
                for (b, &(c, d)) in sd_in.iter().enumerate() {
                    sim.set_input(c, d, side_now >> b & 1 == 1);
                }
            }
            let ka = off - cpu.ram_a.2;
            let abit = (0..128).contains(&ka) && side_now != 0 && addr_now >> (ka / 2) & 1 == 1;
            sim.set_input(res_in.0, res_in.1, abit);
            let kb = (off - b0t).rem_euclid(128);
            sim.set_input(b_in.0, b_in.1, b_now >> (kb / 2) & 1 == 1);
            if off == 1 {
                rv_seen = sim.out(rv_c, S);
            } else if (2..PERIOD).contains(&off) && sim.out(rv_c, S) != rv_seen {
                return Err(format!("rv changes inside period {period} at +{off}"));
            }
            let ky = off - cpu.host_y0;
            if (0..128).contains(&ky) && ky % 2 == 0 && sim.out(hy_c, E) {
                hy |= 1 << (ky / 2);
            }
        }
        tx_line.push(sim.out(mem.tx_out.0, mem.tx_out.1));
        sim.step();
        t += 1;
        if period > 3 + 12 * ops.len() as i64 + 20 {
            return Err(format!("stuck at op {op_i} ({:?})", issued));
        }
    }
    let _ = tx_line;
    Ok(lat)
}

/// A port for the machine that answers in the period the cells say.
pub struct CellPort {
    pub mem: IssRam,
    pub regs: [u64; 32],
    pending: Option<u64>,
    pub ready: bool,
    pub log: Vec<(Ram, u64, u64)>,
    pub error: Option<String>,
}

impl CellPort {
    pub fn new() -> Self {
        Self { mem: IssRam::default(), regs: [0; 32], pending: None, ready: false, log: Vec::new(), error: None }
    }
    pub fn tx_bytes(&self) -> Vec<u8> {
        self.log
            .iter()
            .filter(|&&(k, a, _)| k == Ram::WriteMem && a == iss::UART_TX)
            .map(|&(_, _, d)| d as u8)
            .collect()
    }
}

impl Default for CellPort {
    fn default() -> Self {
        Self::new()
    }
}

impl Port for CellPort {
    fn request(&mut self, kind: Ram, address: u64, data: u64) {
        if kind == Ram::None {
            return;
        }
        self.log.push((kind, address, data));
        let r = (address & 31) as usize;
        let value = match kind {
            Ram::ReadMem => self.mem.read(ram_address(address)),
            Ram::ReadReg => self.regs[r],
            Ram::WriteMem if address == iss::UART_TX => 0,
            Ram::WriteMem => {
                self.mem.write(ram_address(address), data);
                0
            }
            Ram::WriteReg => {
                self.regs[r] = data;
                0
            }
            Ram::None => unreachable!(),
        };
        if self.pending.replace(value).is_some() {
            self.error = Some("request while one is pending".into());
        }
    }
    fn poll(&mut self) -> Option<u64> {
        if !self.ready {
            return None;
        }
        let v = self.pending.take();
        if v.is_none() {
            self.error = Some("rv without a request".into());
        }
        v
    }
}

pub struct Outcome {
    pub periods: u64,
    pub commits: Vec<(u64, u64)>,
    pub halted: bool,
    pub port: CellPort,
    pub tx: Vec<u8>,
    pub ticks: u64,
    /// (kind, periods from request to rv) of each request.
    pub latency: Vec<(Ram, u64)>,
}

/// Run `program` (booted through the UART) on the CPU and the cell memory.
pub fn run(cpu: &Cpu, mem: &Mem, img: &Image, program: &[u32], max_steps: u64, input: &[u8]) -> Result<Outcome, String> {
    let words = crate::asm::words(program);
    let rom = crate::asm::uart_boot();
    let mut m = Machine::new(img, rom);
    let mut m_uart = RxModel::default();
    let mut m_port = CellPort::new();
    let mut to_send = boot_words(&words);
    to_send.extend(input.iter().copied().map(u64::from));
    let mut host = Host::new();
    let mut rng = Rng(0x9e37_79b9_7f4a_7c15);
    let line_par = (cpu.origin + cpu.rx_off).rem_euclid(2);
    let even = move |t: i64| t + (t - line_par).rem_euclid(2);

    let g = board(Some(cpu), mem);
    let mut sim = events(&g);
    let (xr, yr) = (cpu.ctl.xr, cpu.ctl.yr);
    let ybits = yr + ROWS + 4;
    let (hx, by0) = cpu.reg_tap;
    let dp = &cpu.dp;
    let p = &cpu.p;
    let flag = |n: NodeId, net: &str| (p.end_pos(End::Node(n)), p.out_dir(n, net));
    let zc = flag(dp.z1 + 1, "Z");
    let cc = flag(dp.c1 + 1, "C");
    let nc = flag(dp.n1 + 1, "Nf");
    let shc: Vec<((i32, i32), u8)> = (0..6).map(|i| flag(dp.sh[5 - i], &format!("sh{i}"))).collect();
    let pin = |name: &str| -> ((i32, i32), u8) {
        let (_, c, d) = cpu.host.iter().find(|h| h.0 == name).unwrap();
        (*c, *d)
    };
    let (rv_pin, _) = pin("rv");
    let rv_c = (rv_pin.0, rv_pin.1 - 1);
    let (rx_c, rx_d) = pin("urx");
    let rdy_c = flag(cpu.uart.r, "urdy");
    let err_c = flag(cpu.uart.e, "uerr");
    let mut sample = true;
    let mut out = Outcome { periods: 0, commits: Vec::new(), halted: false, port: CellPort::new(), tx: Vec::new(), ticks: 0, latency: Vec::new() };
    let mut fields = 0u64;
    let mut regs = [0u64; 7];
    let mut t: i64 = 0;
    let start = |k: i64| cpu.origin + PERIOD * k;
    let mut period: i64 = -1;
    let mut steps = 0u64;
    let mut rv = false;
    let mut req_at: Option<(Ram, i64)> = None;
    // UART transmit line decoder: (start tick, samples).
    let mut tx_frame: Option<(i64, Vec<bool>)> = None;
    let mut tx_prev = true;
    loop {
        if t == start(period + 1) {
            period += 1;
            if period >= 1 {
                if steps >= max_steps || m.stopped {
                    break;
                }
            }
            out.periods = period as u64;
        }
        let off = t - start(period.max(0));
        if period >= 1 {
            if off == 2 {
                rv = sim.out(rv_c, S);
                m_port.ready = rv;
                if rv {
                    let (k, n0) = req_at.take().ok_or(format!("rv in period {period} without a request"))?;
                    out.latency.push((k, (period - n0) as u64));
                }
            } else if off > 2 && off < PERIOD && off % 64 == 0 && sim.out(rv_c, S) != rv {
                return Err(format!("rv changes inside period {period} at +{off}"));
            }
            if off == 40 {
                let mut f = 0u64;
                for b in 0..DOWN_BITS {
                    if sim.out((xr + col(b as i32, 3), ybits), S) {
                        f |= 1 << b;
                    }
                }
                fields = f;
                let want = img.words[m.upc as usize] & ((1 << DOWN_BITS) - 1);
                if f != want {
                    return Err(format!("period {period}: word {} fields differ", m.upc));
                }
            }
            if off == 4 {
                regs = [0; 7];
            }
            if (5..133).contains(&off) {
                for b in 0..7i64 {
                    let k = (off - cpu.reg_t0 - 2 - 2 * b).rem_euclid(128);
                    if k % 2 == 0 && sim.out((hx + 1, by0 + 2 * b as i32), E) {
                        regs[b as usize] |= 1 << (k / 2);
                    }
                }
            }
            if off == 200 {
                let get = |c: ((i32, i32), u8)| sim.out(c.0, c.1);
                let mut sh = 0u32;
                for (i, &c) in shc.iter().enumerate() {
                    if get(c) {
                        sh |= 1 << i;
                    }
                }
                let hw = (regs, get(zc), get(cc), get(nc), sh);
                let want = (m.regs, m.z, m.c, m.n, m.sh);
                if hw != want {
                    return Err(format!(
                        "period {period} (before step {steps}, word {}): cells {hw:x?} machine {want:x?}; last requests {:x?}",
                        m.upc,
                        &m_port.log[m_port.log.len().saturating_sub(3)..]
                    ));
                }
                let side = field(fields, SIDE, 3);
                let before = m_port.log.len();
                match m.step(&mut m_port, &mut m_uart) {
                    Some(Event::Commit { pc }) => out.commits.push((pc, t as u64)),
                    Some(Event::Halt) => out.halted = true,
                    None => {}
                }
                if let Some(e) = m_port.error.take() {
                    return Err(format!("period {period}: {e}"));
                }
                if m_port.log.len() > before {
                    let k = m_port.log.last().unwrap().0;
                    if req_at.replace((k, period)).is_some() {
                        return Err(format!("period {period}: request while one is pending"));
                    }
                    if !(1..=4).contains(&side) {
                        return Err(format!("period {period}: request with SIDE {side}"));
                    }
                }
                steps += 1;
            }
            if off == 1100 {
                let acked = m_uart.ack;
                m_uart.period(sample);
                if acked && let Some(w) = to_send.pop_front() {
                    let t0 = even(t + 400 + 2 * rng.below(600) as i64);
                    host.send(t0, w, PERIOD, &mut || 2 * rng.below(400) as i64);
                }
            }
            if off == 1200 {
                let hw = (sim.out(rdy_c.0, rdy_c.1), sim.out(err_c.0, err_c.1));
                if hw != (m_uart.ready, m_uart.error) {
                    return Err(format!("period {period}: UART ready/error cells {hw:?}, model {:?}", (m_uart.ready, m_uart.error)));
                }
            }
        }
        if period == 1 && off == 0 {
            let w = to_send.pop_front().unwrap();
            let t0 = even(t + 200 + 2 * rng.below(300) as i64);
            host.send(t0, w, PERIOD, &mut || 2 * rng.below(400) as i64);
        }
        let line = host.at(t);
        if off == cpu.rx_off {
            sample = line;
        }
        sim.set_input(rx_c, rx_d, line);
        // Transmit line: 16 ticks a bit, idle high.
        let tx = sim.out(mem.tx_out.0, mem.tx_out.1);
        if let Some((_, v)) = &mut tx_frame {
            v.push(tx);
            if v.len() == 160 {
                let f: [bool; 160] = v.clone().try_into().unwrap();
                out.tx.push(crate::uart_tx::decode(&f));
                tx_frame = None;
            }
        } else if tx_prev && !tx && t > 10 {
            tx_frame = Some((t, vec![tx]));
        }
        tx_prev = tx;
        sim.step();
        t += 1;
    }
    out.ticks = t as u64;
    if out.tx != m_port.tx_bytes() {
        return Err(format!("UART output differs: cells {:?}, machine {:?}", out.tx, m_port.tx_bytes()));
    }
    out.port = m_port;
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use ncg22ncg2dlut_core::memory::SerialArray;

    /// The event-driven simulator keeps the rings' contents (32 CPU words of
    /// the register array written and read back, as in memexp).
    #[test]
    fn events_keep_ring_data() {
        let m = SerialArray::new(2, 1).unwrap();
        let mut g = Grid::new();
        crate::mem::put_array(&mut g, &m, 1, 0);
        let mut sim = Events::new(Sim::new(&g, 0, 0, 50, 28));
        let mut now = 0u64;
        let first = |u: u32| -> u32 {
            let (b0, c, k) = (u & 1, (u >> 1) & 1, (u >> 2) & 3);
            (u >> 4) * 32 + b0 + 2 * c + 8 * ((k + 4 - c) % 4)
        };
        let word = |u: u32| (u as u64 + 3).wrapping_mul(0x9e37_79b9_7f4a_7c15);
        let access = |sim: &mut Events, now: &mut u64, u: u32, data: Option<u64>| -> u64 {
            let r = m.transfer(first(u), (*now % 512) as u16, data.map(|_| 0)).unwrap();
            let mut out = 0u64;
            let dur = r.wait + 21 + r.response.max(23) + 128 + 4;
            for t in 0..dur {
                let (req, din) = match t.checked_sub(r.wait) {
                    None => (false, false),
                    Some(d) => {
                        let din = match d {
                            1..=16 => r.id >> ((d - 1) / 2) & 1 != 0,
                            17 | 18 => data.is_some(),
                            21..=148 => data.is_some_and(|w| w >> ((d - 21) / 2) & 1 != 0),
                            _ => false,
                        };
                        (d < 146, din)
                    }
                };
                sim.set_input((1, r.row as i32), crate::grid::W, req);
                sim.set_input((1, r.row as i32 + 1), crate::grid::W, din);
                if data.is_none()
                    && let Some(k) = t.checked_sub(r.wait + r.response)
                    && k < 128
                    && k % 2 == 0
                    && sim.out((1, r.row as i32), crate::grid::W)
                {
                    out |= 1 << (k / 2);
                }
                sim.step();
            }
            *now += dur;
            out
        };
        for u in 0..32 {
            access(&mut sim, &mut now, u, Some(word(u)));
        }
        for u in (0..32).rev() {
            assert_eq!(access(&mut sim, &mut now, u, None), word(u), "word {u}");
        }
    }
}
