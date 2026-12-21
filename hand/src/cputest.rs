//! Whole-CPU harness: the cells run the microprogram in lockstep with the
//! encoded machine. The host serves the RAM port through pins and sends the
//! program over the UART line; the machine's UART is the receiver's reference
//! model, stepped with the same line samples. Every period the registers,
//! flags, SH and the receiver's ready/error flags read from the cells are
//! compared with the reference.

use crate::cpu::{Cpu, PERIOD, down_name};
use crate::ctl::{ROWS, col};
use crate::grid::{E, S, Sim};
use crate::micro::{Event, Port, Ram, Reg};
use crate::pnr::{End, NodeId};
use crate::testbench::{RamPort, Rng, boot_words};
use crate::uart::{Host, RxModel};
use crate::word::{DOWN_BITS, Image, Machine, SIDE, field};

pub struct Outcome {
    pub periods: u64,
    pub commits: Vec<u64>,
    pub halted: bool,
    pub ram: RamPort,
    /// Start tick and samples of each 8N1 transmission.
    pub frames: Vec<(i64, [bool; 160])>,
    pub ticks: u64,
}

/// Run `program` (booted through the UART) for at most `max_steps` micro-
/// operations. Returns an error describing the first difference.
pub fn run(
    cpu: &Cpu,
    img: &Image,
    program: &[u32],
    latency: u32,
    max_steps: u64,
) -> Result<Outcome, String> {
    run_with_input(cpu, img, program, latency, max_steps, &[])
}

/// Append one UART word per input byte after the boot image.
pub fn run_with_input(
    cpu: &Cpu,
    img: &Image,
    program: &[u32],
    latency: u32,
    max_steps: u64,
    input: &[u8],
) -> Result<Outcome, String> {
    let words = crate::asm::words(program);
    let rom = crate::asm::uart_boot();
    let mut m = Machine::new(img, rom);
    let mut m_uart = RxModel::default();
    let mut m_port = RamPort::new(latency);
    let mut hw_port = RamPort::new(latency);
    // The host sends a word once the previous one is acknowledged, frames
    // after random idle gaps, changing the line on ticks of the sampled
    // parity.
    let mut to_send = boot_words(&words);
    to_send.extend(input.iter().copied().map(u64::from));
    let mut host = Host::new();
    let mut rng = Rng(0x9e37_79b9_7f4a_7c15 ^ u64::from(latency));
    let line_par = (cpu.origin + cpu.rx_off).rem_euclid(2);
    let even = move |t: i64| t + (t - line_par).rem_euclid(2);

    let (x0, y0, x1, y1) = cpu.p.area;
    let sim = Sim::new(
        &cpu.p.g,
        x0,
        y0,
        (x1 - x0 + 1) as usize,
        (y1 - y0 + 1) as usize,
    );
    let mut sim = crate::grid::events::Events::new(sim);
    let (xr, yr) = (cpu.ctl.xr, cpu.ctl.yr);
    let ybits = yr + ROWS + 4;
    let (hx, by0) = cpu.reg_tap;
    let dp = &cpu.dp;
    let p = &cpu.p;
    let zc = (
        p.end_pos(crate::pnr::End::Node(dp.z1 + 1)),
        p.out_dir(dp.z1 + 1, "Z"),
    );
    let cc = (
        p.end_pos(crate::pnr::End::Node(dp.c1 + 1)),
        p.out_dir(dp.c1 + 1, "C"),
    );
    let nc = (
        p.end_pos(crate::pnr::End::Node(dp.n1 + 1)),
        p.out_dir(dp.n1 + 1, "Nf"),
    );
    let shc: Vec<((i32, i32), u8)> = (0..6)
        .map(|i| {
            let node = dp.sh[5 - i];
            (
                p.end_pos(crate::pnr::End::Node(node)),
                p.out_dir(node, &format!("sh{i}")),
            )
        })
        .collect();
    let pin = |name: &str| -> ((i32, i32), u8) {
        let (_, c, d) = cpu.host.iter().find(|h| h.0 == name).unwrap();
        (*c, *d)
    };
    let (rv_c, rv_d) = pin("rv");
    let (hy_c, hy_d) = pin("hostY");
    let (rx_c, rx_d) = pin("urx");
    let flag = |n: NodeId, net: &str| (p.end_pos(End::Node(n)), p.out_dir(n, net));
    let rdy_c = flag(cpu.uart.r, "urdy");
    let err_c = flag(cpu.uart.e, "uerr");
    let mut sample = true;

    let mut tx = crate::uart_tx::transmitter();
    let mut out = Outcome {
        frames: Vec::new(),
        ticks: 0,
        periods: 0,
        commits: Vec::new(),
        halted: false,
        ram: RamPort::new(latency),
    };
    // Per-period host state.
    let mut rv = false;
    let mut rdata = 0u64;
    let mut host_y = 0u64;
    let mut fields = 0u64;
    let mut addr = 0u64;
    let mut data = 0u64;
    let mut regs = [0u64; 7];
    let mut t: i64 = 0;
    // Debug: CPU_WATCH=net,net logs every change at each sink of those nets.
    let watch: Vec<(String, End, (crate::pnr::P, u8))> = std::env::var("CPU_WATCH")
        .map(|v| {
            v.split(',')
                .flat_map(|n| {
                    p.sink_links(n)
                        .into_iter()
                        .map(move |(e, l, _)| (n.to_string(), e, l))
                })
                .collect()
        })
        .unwrap_or_default();
    let mut watched: Vec<bool> = vec![false; watch.len()];
    // Debug: CPU_WATCH_DOWN=1 logs changes of the ROM's down-bit outputs.
    let watch_down = std::env::var("CPU_WATCH_DOWN").is_ok();
    let mut down_seen = 0u64;
    let start = |k: i64| cpu.origin + PERIOD * k;
    // Run up to period 0, which is idle.
    let mut period: i64 = -1;
    let mut steps = 0u64;
    loop {
        // Period boundary: hand over to the next period.
        if t == start(period + 1) {
            period += 1;
            // Side effects of the period that just ended, then this period's
            // RAM response.
            if period >= 2 {
                let side = field(fields, SIDE, 3);
                match side {
                    1 => hw_port.request(Ram::ReadMem, addr, data),
                    2 => {
                        if addr == crate::iss::UART_TX {
                            // The bus adapter holds the byte on the peripheral pins.
                            // TX has no feedback to the CPU and is idle between writes.
                            if let Some((last, _)) = out.frames.last()
                                && t + 2 - *last < 162
                            {
                                return Err("overlapping UART frames".into());
                            }
                            out.frames
                                .push((t + 2, crate::uart_tx::frame(&mut tx, data as u8)));
                        }
                        hw_port.request(Ram::WriteMem, addr, data)
                    }
                    3 => hw_port.request(Ram::ReadReg, addr, data),
                    4 => hw_port.request(Ram::WriteReg, addr, data),
                    _ => {}
                }
            }
            if period == 1 {
                let w = to_send.pop_front().unwrap();
                let t0 = even(t + 200 + 2 * rng.below(300) as i64);
                host.send(t0, w, PERIOD, &mut || 2 * rng.below(400) as i64);
            }
            if period >= 1 {
                if steps >= max_steps || m.stopped {
                    break;
                }
                let resp = hw_port.poll();
                rv = resp.is_some();
                rdata = resp.unwrap_or(0);
            }
            out.periods = period as u64;
        }
        let off = t - start(period.max(0));
        if period >= 1 {
            // Fields of this period's word, read once they settle.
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
                    let diff: Vec<String> = (0..DOWN_BITS)
                        .filter(|b| (f ^ want) >> b & 1 == 1)
                        .map(down_name)
                        .collect();
                    return Err(format!(
                        "period {period}: word {} fields differ in {diff:?}",
                        m.upc
                    ));
                }
                let bit = |b: u32| f >> b & 1 == 1;
                host_y = 0;
                if bit(crate::word::RDATA) {
                    host_y |= rdata;
                }
                addr = 0;
                data = 0;
            }
            // Registers before this period's write: band b bit j leaves the
            // east-lane cell hx+1 at reg_t0 + 2b + 2j + 2 (mod 128).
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
                        "period {period} (before step {steps}, word {}): cells {hw:x?} machine {want:x?}",
                        m.upc
                    ));
                }
                // The machine executes this period's step.
                match m.step(&mut m_port, &mut m_uart) {
                    Some(Event::Commit { pc }) => out.commits.push(pc),
                    Some(Event::Halt) => out.halted = true,
                    None => {}
                }
                steps += 1;
            }
            // The receiver's period: the sample taken at rx_off, then the
            // update with this step's ack. Its flags must match the cells'
            // once the update has settled.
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
                    return Err(format!(
                        "period {period}: UART ready/error cells {hw:?}, model {:?}",
                        (m_uart.ready, m_uart.error)
                    ));
                }
            }
            // Address (result) and data (B) streams.
            let ka = off - cpu.ram_a.2;
            if (0..128).contains(&ka) && ka % 2 == 0 && sim.out(cpu.ram_a.0, cpu.ram_a.1) {
                addr |= 1 << (ka / 2);
            }
            let dl = cpu.ram_d.2;
            if (5 + dl..133 + dl).contains(&off) {
                let k = (off - dl - cpu.reg_t0 - 4).rem_euclid(128);
                if k % 2 == 0 && sim.out(cpu.ram_d.0, cpu.ram_d.1) {
                    data |= 1 << (k / 2);
                }
            }
            if off == 133 + dl && data != regs[1] {
                return Err(format!(
                    "period {period}: RAM data pin {data:#x}, register B {:#x}",
                    regs[1]
                ));
            }
        }
        // Host inputs.
        let line = host.at(t);
        if off == cpu.rx_off {
            sample = line;
        }
        sim.set_input(rx_c, rx_d, line);
        sim.set_input(rv_c, rv_d, period >= 1 && rv);
        let ky = off - cpu.host_y0;
        sim.set_input(
            hy_c,
            hy_d,
            period >= 1 && (0..128).contains(&ky) && host_y >> (ky / 2) & 1 == 1,
        );
        sim.step();
        t += 1;
        if watch_down {
            let mut f = 0u64;
            for b in 0..DOWN_BITS {
                if sim.out((xr + col(b as i32, 3), ybits), S) {
                    f |= 1 << b;
                }
            }
            if f != down_seen {
                let names: Vec<String> = (0..DOWN_BITS)
                    .filter(|b| (f ^ down_seen) >> b & 1 == 1)
                    .map(down_name)
                    .collect();
                eprintln!(
                    "down {names:?} at period {period} +{}",
                    t - start(period.max(0))
                );
                down_seen = f;
            }
        }
        for (k, (n, e, l)) in watch.iter().enumerate() {
            let v = sim.out(l.0, l.1);
            if v != watched[k] {
                watched[k] = v;
                eprintln!(
                    "watch {n} {e:?}: {} at period {period} +{}",
                    v as u8,
                    t - start(period.max(0))
                );
            }
        }
    }
    let _ = Reg::A;
    let _ = m_port.regs;
    out.ticks = t as u64;
    if !out
        .frames
        .iter()
        .map(|(_, f)| crate::uart_tx::decode(f))
        .eq(m_port.tx_bytes())
    {
        return Err("UART output differs".into());
    }
    out.ram = hw_port;
    if out.halted {
        let sorted = |r: &RamPort| {
            let mut v: Vec<(u64, u64)> = r.mem.words().collect();
            v.sort();
            v
        };
        if sorted(&out.ram) != sorted(&m_port) {
            return Err("RAM contents differ".into());
        }
        if out.ram.regs != m_port.regs {
            return Err("register file differs".into());
        }
    }
    Ok(out)
}
