//! Place settled blocks or clock each NOR for synchronous reference runs.
use crate::source::{Kind, Machine};
use ncg22ncg2dlut_core::{Wire, feed::planar::board::Tile};
use ncg22ncg2dlut_core::{
    binary, reduce,
    split::{Split, latch_cell},
};
use std::{fs, io::Write, path::Path};
// Preserve NOR timing on small cones that feed storage or external IO.
// Larger cones are experimental: holding their inputs until settle is
// valid only if the consumer observes them after their source delay.
fn boundary(
    m: &Machine,
    net: &mut ncg22ncg2dlut_core::Netlist,
    limit: usize,
) -> Vec<(Wire, Wire, Wire)> {
    let mut keep = vec![false; net.gates.len()];
    for &root in &net.outputs {
        let mut cone = std::collections::BTreeSet::new();
        let mut work = vec![root];
        while let Some(w) = work.pop() {
            if let Wire::Gate(i) = w
                && cone.insert(i)
            {
                if cone.len() > limit {
                    break;
                }
                let g = net.gates[i];
                work.extend([g.left, g.right]);
            }
        }
        if cone.len() <= limit {
            for i in cone {
                keep[i] = true;
            }
        }
    }
    let mut todo: Vec<_> = m
        .storage
        .iter()
        .filter(|s| matches!(s.kind, Kind::Latch))
        .map(|s| net.outputs[s.drive.end - 1])
        .collect();
    if limit > 0 {
        while let Some(w) = todo.pop() {
            if let Wire::Gate(i) = w
                && !keep[i]
            {
                keep[i] = true;
                let g = net.gates[i];
                todo.extend([g.left, g.right]);
            }
        }
    }
    // A one-bit control can combine a short pulse and a wide datapath.
    // Preserve the final levels even if the entire fan-in exceeds the budget.
    if limit > 0 {
        let mut work = Vec::new();
        for s in &m.storage {
            if matches!(s.kind, Kind::Latch) && s.read.len() == 1 {
                work.push((net.outputs[s.drive.start], limit.ilog2().max(1)));
            }
        }
        let mut visited = vec![0; keep.len()];
        while let Some((w, d)) = work.pop() {
            if let Wire::Gate(i) = w
                && d > visited[i]
            {
                visited[i] = d;
                keep[i] = true;
                let g = net.gates[i];
                work.extend([(g.left, d - 1), (g.right, d - 1)]);
            }
        }
    }
    let base = net.inputs;
    let map = |w| match w {
        Wire::Gate(i) if keep[i] => Wire::Input(base + i),
        _ => w,
    };
    let mut control = Vec::new();
    for (i, g) in net.gates.iter_mut().enumerate() {
        g.left = map(g.left);
        g.right = map(g.right);
        if keep[i] {
            control.push((g.left, g.right, map(Wire::Gate(i))));
        }
    }
    for w in &mut net.outputs {
        *w = map(*w);
    }
    // The combinational region also drives the inputs of timed NORs.
    for &(a, b, _) in &control {
        net.outputs
            .extend([a, b].into_iter().filter(|w| matches!(w, Wire::Gate(_))));
    }
    net.inputs += keep.len();
    control
}

// Always-enabled latch bits whose state is read by exactly one other
// such bit form shift registers. Each run becomes (data, state, stages)
// for one tile of at most `LIMIT` stages; the second result lists the
// states that these tiles replace.
fn chains(
    m: &Machine,
    net: &ncg22ncg2dlut_core::Netlist,
    tiles: &[Tile],
) -> (Vec<(Wire, Wire, usize)>, std::collections::BTreeSet<Wire>) {
    use std::collections::{BTreeMap, BTreeSet};
    const LIMIT: usize = 120;
    let mut uses = BTreeMap::new();
    for &w in tiles
        .iter()
        .flat_map(|t| t.inputs.iter().map(|(_, w)| w))
        .chain(&net.outputs)
    {
        *uses.entry(w).or_insert(0usize) += 1;
    }
    // State wire to data wire of every always-enabled bit.
    let mut data = BTreeMap::new();
    for s in &m.storage {
        if matches!(s.kind, Kind::Latch)
            && let Some((&Wire::Constant(true), bits)) = net.outputs[s.drive.clone()].split_last()
        {
            data.extend(s.read.clone().map(Wire::Input).zip(bits.iter().copied()));
        }
    }
    let linked = |q: &Wire| uses.get(q) == Some(&1);
    let next: BTreeMap<Wire, Wire> = data
        .iter()
        .filter(|&(_, d)| data.contains_key(d) && linked(d))
        .map(|(&q, &d)| (d, q))
        .collect();
    let mut out = Vec::new();
    let mut fused = BTreeSet::new();
    for (&q, &d) in &data {
        if data.contains_key(&d) && linked(&d) {
            continue;
        }
        let mut run = vec![q];
        while let Some(&n) = next.get(run.last().unwrap()) {
            run.push(n);
        }
        if run.len() < 2 {
            continue;
        }
        let parts = run.len().div_ceil(LIMIT);
        let mut source = d;
        for k in 0..parts {
            let end = (k + 1) * run.len() / parts;
            let state = run[end - 1];
            out.push((source, state, end - k * run.len() / parts));
            source = state;
        }
        fused.extend(run);
    }
    (out, fused)
}

pub fn run(
    m: &Machine,
    limit: Option<usize>,
    dir: Option<&Path>,
    join: Option<usize>,
    system: bool,
    fold: bool,
    max_control: Option<usize>,
) -> Result<(), String> {
    let mut tiles = Vec::new();
    let (mut net, origins) = reduce::reduce_with_origins(&m.net).map_err(|e| format!("{e:?}"))?;
    let control = max_control.map_or_else(Vec::new, |max| boundary(m, &mut net, max));
    let split = match limit {
        Some(n) => Split::new(&net, n).ok_or("invalid block size or graph")?,
        None => Split {
            blocks: vec![],
            feedback: vec![],
        },
    };
    let mut arrival = vec![0u64; net.gates.len()];
    let mut feedback = vec![false; net.gates.len()];
    for &w in &split.feedback {
        if let ncg22ncg2dlut_core::Wire::Gate(i) = w {
            feedback[i] = true;
        }
    }
    let mut total = 0u64;
    let mut logic = 0;
    let mut missing = 0;
    let mut pins = 0;
    let mut meta = format!(
        "settled blocks only\ninputs {} outputs {}\nfeedback {:?}\noutputs {:?}\n",
        m.external_inputs, m.external_outputs, split.feedback, net.outputs
    );
    let write = |name: String, w, h, lut: &dyn Fn(u32, u32) -> u64| -> Result<(), String> {
        if let Some(d) = dir {
            let mut f = std::io::BufWriter::new(
                fs::File::create_new(d.join(name)).map_err(|e| e.to_string())?,
            );
            binary::write_with(w, h, lut, |chunk| f.write_all(chunk))
                .map_err(|e| format!("{e:?}"))?;
            f.flush().map_err(|e| e.to_string())?;
        }
        Ok(())
    };
    if let Some(d) = dir {
        fs::create_dir(d).map_err(|e| e.to_string())?;
    }
    let layouts = crate::cache::place_all(&split.blocks);
    for (i, (b, placed)) in split.blocks.iter().zip(layouts).enumerate() {
        let Some(p) = placed else {
            missing += 1;
            continue;
        };
        if !verify(&b.logic, &p) {
            return Err(format!("block {i} failed LUT check"));
        }
        let start = b
            .inputs
            .iter()
            .map(|&w| match w {
                ncg22ncg2dlut_core::Wire::Gate(j) if !feedback[j] => arrival[j],
                _ => 0,
            })
            .max()
            .unwrap_or(0);
        for &w in &b.outputs {
            if let ncg22ncg2dlut_core::Wire::Gate(j) = w {
                arrival[j] = start + p.ticks;
            }
        }
        total += u64::from(p.width) * u64::from(p.height);
        logic += p.logic.len();
        pins += p.inputs.len();
        if dir.is_some() {
            meta += &format!(
                "block {i} ticks {} in {:?} {:?} out {:?} {:?}\n",
                p.ticks, b.inputs, p.inputs, b.outputs, p.outputs
            );
            write(format!("block-{i}.ncg2dlut"), p.width, p.height, &|x, y| {
                p.luts[(y * p.width + x) as usize]
            })?;
        }
        if join.is_some() {
            tiles.push(Tile::logic(p, &b.inputs, &b.outputs));
        }
    }
    let logic_ticks = arrival.iter().copied().max().unwrap_or(0);
    let ready = |wires: &[ncg22ncg2dlut_core::Wire]| {
        wires
            .iter()
            .map(|&w| match w {
                ncg22ncg2dlut_core::Wire::Gate(j) if !feedback[j] => arrival[j],
                _ => 0,
            })
            .max()
            .unwrap_or(0)
    };
    let mut bits = 0;
    let mut ram = 0;
    let mut ram_cells = 0u64;
    let mut ram_ticks = 0;
    let mut transfer_ticks = 0;
    let mut unmapped = 0;
    for (i, s) in m.storage.iter().enumerate() {
        meta += &format!(
            "storage {i} {:?} read {:?} drive {:?}\n",
            s.kind, s.read, s.drive
        );
        match s.kind {
            Kind::Latch => {
                bits += s.read.len();
                write(
                    format!("latch-{i}.ncg2dlut"),
                    s.read.len() as u32,
                    2,
                    &|_, y| latch_cell(y as usize),
                )?;
            }
            Kind::Ram { address_bits } => {
                let (addr, write_pins) = net.outputs[s.drive.clone()].split_at(address_bits);
                let at = ready(addr);
                let delay = ready(write_pins).saturating_sub(at);
                let Some(a) = ncg22ncg2dlut_core::memory::SerialArray::timed(
                    address_bits,
                    s.read.len(),
                    logic_ticks.saturating_sub(at),
                    delay,
                ) else {
                    unmapped += 1;
                    meta += &format!("ram {i} unmapped\n");
                    continue;
                };
                let (w, h) = (a.width(), a.height());
                let bound = at + a.finish_bound(delay);
                transfer_ticks = transfer_ticks.max(a.finish_bound(0));
                ram += 1;
                ram_cells += u64::from(w) * u64::from(h);
                ram_ticks = ram_ticks.max(bound);
                let info = format!(
                    "ram {i} words={} bits={} grid={w}x{h} period={} addr={at} write_delay={delay} finish={bound} protocol=SerialArray::staged_cycle",
                    1u64 << address_bits,
                    s.read.len(),
                    a.period()
                );
                println!("{info}");
                meta += &format!("{info}\n");
                write(format!("ram-{i}.ncg2dlut"), w, h, &|x, y| a.lut(x, y))?;
            }
        }
    }
    if limit.is_some() {
        println!(
            "settled depth={} ticks (zero inter-block delay)",
            arrival.iter().max().unwrap_or(&0)
        );
        println!(
            "settled blocks={} missing={missing} feedback={} logic={logic} cells={total} input_pins={pins} latch_cells={} ram_devices={ram} (excludes interconnect, timing and RAM)",
            split.blocks.len(),
            split.feedback.len(),
            bits * 2
        );
        let subtotal = total + bits as u64 * 2 + ram_cells;
        println!(
            "ram_cells={ram_cells} unmapped_ram={unmapped} parallel_ram_bound={ram_ticks} subtotal={subtotal} (excludes interconnect and controllers)"
        );
    } else {
        println!(
            "clocked gates={} latch_bits={bits} ram_devices={ram}",
            net.gates.len()
        );
    }
    if let Some(columns) = join
        && missing == 0
        && unmapped == 0
    {
        let logic = tiles.len();
        let mut input: Vec<_> = (0..m.external_inputs).map(Wire::Input).collect();
        let mut output = net.outputs[..m.external_outputs].to_vec();
        let clocks = [Wire::Input(net.inputs), Wire::Input(net.inputs + 1)];
        if limit.is_none() {
            meta = meta.replace("settled blocks only", "clocked NOR");
            if fold {
                let cones = ncg22ncg2dlut_core::feed::planar::board::fold::cover(&net);
                println!(
                    "gates={} cones={} registers={} fused={}",
                    net.gates.len(),
                    cones.len(),
                    cones.iter().map(|c| c.depth).sum::<usize>(),
                    cones.iter().filter(|c| c.depth > 1).count()
                );
                for c in cones {
                    let t = c.tile(&net, clocks);
                    meta += &format!(
                        "cone {} {} {} {} {} {:?}\n",
                        c.root,
                        c.depth,
                        t.width,
                        t.luts.len() / t.width,
                        c.gates,
                        c.data
                    );
                    tiles.push(t);
                }
            }
            for (i, g) in net.gates.iter().enumerate() {
                if !fold {
                    tiles.push(Tile::clocked_nor(g.left, g.right, Wire::Gate(i), clocks));
                }
                meta += &format!("nor {i} {:?} {:?}\n", g.left, g.right);
            }
        }
        if max_control.is_some() {
            println!(
                "boundary experiment: {} timed gates, {} combinational NORs",
                control.len(),
                net.gates.len() - control.len()
            );
            meta += &format!("boundary {} {}\n", m.net.inputs, control.len());
            for (a, b, out) in control {
                meta += &format!("timed {out:?} {a:?} {b:?}\n");
                tiles.push(Tile::clocked_nor(a, b, out, clocks));
            }
        }
        for (k, &w) in split.feedback.iter().enumerate() {
            let old = Wire::Input(net.inputs + 2 + k);
            for tile in &mut tiles[..logic] {
                for (_, pin) in &mut tile.inputs {
                    if *pin == w {
                        *pin = old;
                    }
                }
            }
            tiles.push(Tile::register(&[w], &[old], Wire::Constant(true), clocks));
        }
        let (chains, fused) = chains(m, &net, &tiles);
        let stages: usize = chains.iter().map(|c| c.2).sum();
        if !chains.is_empty() {
            let summary = format!(
                "chains tiles={} stages={stages} longest={}",
                chains.len(),
                chains.iter().map(|c| c.2).max().unwrap_or(0)
            );
            println!("{summary}");
            meta += &format!("{summary}\n");
        }
        for (data, q, stages) in chains {
            let t = Tile::chain(data, q, stages, clocks);
            meta += &format!(
                "chain {stages} {} {} {data:?} {q:?}\n",
                t.width,
                t.luts.len() / t.width
            );
            tiles.push(t);
        }
        if !fused.is_empty() {
            meta += &format!("fused {fused:?}\n");
        }
        for s in &m.storage {
            let drive = &net.outputs[s.drive.clone()];
            let q: Vec<_> = s.read.clone().map(Wire::Input).collect();
            match s.kind {
                Kind::Latch => {
                    let (&enable, data) = drive.split_last().unwrap();
                    let (data, q): (Vec<_>, Vec<_>) = data
                        .iter()
                        .zip(&q)
                        .filter(|(_, q)| !fused.contains(q))
                        .unzip();
                    for (bits, outs) in data.chunks(8).zip(q.chunks(8)) {
                        tiles.push(Tile::register(bits, outs, enable, clocks));
                    }
                }
                Kind::Ram { .. } => {
                    input.extend(q);
                    output.extend_from_slice(drive);
                }
            }
        }
        if logic < tiles.len() {
            input.extend(clocks);
        }
        eprintln!(
            "routing tiles={} inputs={} outputs={} columns={columns}",
            tiles.len(),
            input.len(),
            output.len()
        );
        use ncg22ncg2dlut_core::feed::planar::board;
        use ncg22ncg2dlut_core::feed::planar::board::system::{Ram, System, circulating, close};
        let devices: Vec<_> = m
            .storage
            .iter()
            .filter_map(|s| match s.kind {
                Kind::Ram { address_bits } => Some(Ram {
                    address: address_bits,
                    bits: s.read.len(),
                }),
                _ => None,
            })
            .collect();
        let paired = system
            && (limit.is_none() || max_control.is_some())
            && std::env::var_os("NCG_PAIRED").is_some();
        let mut reads = Vec::new();
        if paired {
            let mut pin = m.external_outputs;
            for r in &devices {
                pin += r.address;
                for (j, wire) in input
                    .drain(m.external_inputs..m.external_inputs + r.bits)
                    .enumerate()
                {
                    reads.push((wire, pin + j));
                }
                pin += r.bits + 1;
            }
        }
        let compact = std::env::var("NCG_BOARD_GAP")
            .ok()
            .and_then(|v| v.parse().ok())
            .filter(|_| !paired)
            .and_then(|gap| {
                let rounds = std::env::var("NCG_BOARD_ROUNDS")
                    .ok()
                    .and_then(|v| v.parse().ok())
                    .unwrap_or(8);
                let candidate = board::assemble(&tiles, logic, &input, &output, gap, rounds);
                eprintln!(
                    "local routing gap={gap} result={:?}",
                    candidate.as_ref().map(|b| (b.width, b.height))
                );
                candidate
            });
        let trunk = if paired {
            board::system::connect_ram(
                &tiles,
                logic,
                &input,
                &output,
                columns,
                &reads,
                m.external_outputs,
                &devices,
                4096,
            )
        } else {
            board::trunk::connect(&tiles, logic, &input, &output, columns)
        };
        let b = trunk
            .into_iter()
            .chain(compact)
            .min_by_key(|b| (b.luts.len(), b.period, b.edges))
            .ok_or("board routing or physical wire check failed")?;
        // All RAM address and write pins are stable at sample. Stage the
        // responses in parallel and apply them together at the next boundary.
        let period = b.period.max(b.sample + transfer_ticks);
        let summary = format!(
            "board {}x{} edges={} sample={} commit={} period={period} board_period={} ram_transfer_bound={transfer_ticks} registered_tiles={} external_ram={ram}",
            b.width,
            b.height,
            b.edges,
            b.sample,
            b.commit,
            b.period,
            tiles.len() - logic
        );
        println!("{summary}");
        if let Some(d) = crate::dump::target() {
            crate::dump::board(&d, &b, &tiles, logic)?;
            crate::dump::sources(&d, &origins, &split.blocks, &tiles, logic)?;
        }
        // Optimization-05: count a direction when some LUT row drives it HIGH.
        let degree = crate::dump::degree;
        let mut outside = [0usize; 5];
        let mut inside = [0usize; 5];
        let mut transit = 0;
        for &lut in &b.luts {
            outside[degree(lut)] += 1;
        }
        for (tile, &(x, y)) in tiles.iter().zip(&b.origins) {
            for (i, &original) in tile.luts.iter().enumerate() {
                let d = degree(b.luts[(y + i / tile.width) * b.width + x + i % tile.width]);
                outside[d] -= 1;
                inside[d] += 1;
                transit += usize::from(original == 0 && d != 0);
            }
        }
        let active = (1..=4).map(|i| i * (inside[i] + outside[i])).sum::<usize>();
        let area = b.luts.len();
        let usage = format!(
            "usage inside={inside:?} outside={outside:?} transit={transit} cells={}/{} ports={active}/{}",
            area - inside[0] - outside[0],
            area,
            4 * area
        );
        if paired {
            meta += &format!("south_reads {reads:?}\n");
        }
        println!("{usage}");
        meta += &format!("{usage}\n");
        meta += &format!(
            "{summary}\nnorth {input:?}\nsouth {output:?}\nnorth_x {:?}\nsouth_x {:?}\norigins {:?}\n",
            b.north, b.south, b.origins
        );
        write(
            "board.ncg2dlut".into(),
            b.width as u32,
            b.height as u32,
            &|x, y| b.luts[y as usize * b.width + x as usize],
        )?;
        if system {
            let s = if paired {
                board::system::paired(&b, m.external_inputs, m.external_outputs, &devices, 4096)
            } else if limit.is_none() || max_control.is_some() {
                circulating(&b, m.external_inputs, m.external_outputs, &devices, 4096)
            } else {
                close(&b, m.external_inputs, m.external_outputs, &devices, 2731)
            }
            .ok_or("expected RAM and two clock pins")?;
            let summary = format!(
                "system {}x{} period={} observe={} clock_rows={} board_y={} ram_y={} left={}",
                s.width,
                s.height,
                s.period,
                s.observe,
                s.clock_rows,
                s.board_y,
                s.ram_y,
                System::LEFT
            );
            println!("{summary}");
            meta += &format!("{summary}\n");
            if limit.is_none() || max_control.is_some() {
                meta += "memory circulating 3 2\n";
            }
            for bank in &s.banks {
                meta += &format!(
                    "bank {} {} {} {} {}\n",
                    bank.device, bank.base, bank.words, bank.x, bank.width
                );
            }
            write(
                "system.ncg2dlut".into(),
                s.width.try_into().map_err(|_| "system width")?,
                s.height.try_into().map_err(|_| "system height")?,
                &|x, y| s.luts[y as usize * s.width + x as usize],
            )?;
        }
    }
    if let Some(d) = dir {
        fs::write(d.join("ports.txt"), meta).map_err(|e| e.to_string())?;
    }
    if missing > 0 || unmapped > 0 {
        return Err("incomplete placement".into());
    }
    Ok(())
}

// Exercise physical LUTs with successive held inputs, retaining prior state.
fn verify(n: &ncg22ncg2dlut_core::Netlist, p: &ncg22ncg2dlut_core::feed::planar::Planar) -> bool {
    use ncg22ncg2dlut_core::Wire::*;
    let (w, h) = (p.width as usize, p.height as usize);
    let stride = w + 2;
    let mut state = vec![0u8; stride * (h + 2)];
    let mut next = state.clone();
    let mut seed = 0x987654321u64;
    for case in 0..16 {
        let mut input = Vec::new();
        for pin in &p.inputs {
            seed ^= seed << 13;
            seed ^= seed >> 7;
            seed ^= seed << 17;
            let v = match case {
                0 => false,
                1 => true,
                _ => seed & 1 != 0,
            };
            input.push(v);
            let i = pin.cell(w, h).unwrap();
            let j = (i / w + 1) * stride + i % w + 1;
            let neighbor = [j - stride, j + 1, j + stride, j - 1][pin.side as usize];
            let mask = [4, 8, 1, 2][pin.side as usize];
            for s in [&mut state, &mut next] {
                s[neighbor] = if v { mask } else { 0 };
            }
        }
        let read = |w, g: &[bool]| match w {
            Input(i) => input[i],
            Gate(i) => g[i],
            Constant(x) => x,
        };
        let mut values = Vec::new();
        for g in &n.gates {
            values.push(!(read(g.left, &values) || read(g.right, &values)));
        }
        for _ in 0..p.ticks {
            for y in 0..h {
                for x in 0..w {
                    let j = (y + 1) * stride + x + 1;
                    let a = ((state[j - stride] & 4) >> 2)
                        | ((state[j + 1] & 8) >> 2)
                        | ((state[j + stride] & 1) << 2)
                        | ((state[j - 1] & 2) << 2);
                    next[j] = ((p.luts[y * w + x] >> (4 * a)) & 15) as u8;
                }
            }
            std::mem::swap(&mut state, &mut next);
        }
        for (&wire, pin) in n.outputs.iter().zip(&p.outputs) {
            let i = pin.cell(w, h).unwrap();
            if (state[(i / w + 1) * stride + i % w + 1] & pin.mask() != 0) != read(wire, &values) {
                return false;
            }
        }
    }
    true
}
