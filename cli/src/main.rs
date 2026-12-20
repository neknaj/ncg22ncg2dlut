#![forbid(unsafe_code)]
mod cache;
mod dump;
mod history;
mod source;
mod split;
use ncg22ncg2dlut_core::{binary, compact};
use std::{
    env, fs,
    io::{BufWriter, Write},
    path::Path,
    process::ExitCode,
};

fn run() -> Result<(), String> {
    let mut args: Vec<_> = env::args_os().skip(1).collect();
    let mut name = None;
    while let Some(i) = args.iter().position(|s| s == "--profile") {
        if name.is_some() {
            return Err("duplicate --profile".into());
        }
        let value = args
            .get(i + 1)
            .and_then(|s| s.to_str())
            .filter(|s| !s.trim().is_empty() && !s.starts_with('-'))
            .ok_or("missing profile name")?;
        name = Some(value.to_owned());
        args.drain(i..=i + 1);
    }
    let profile = name.as_deref();
    if args.first().is_some_and(|s| s == "--history") {
        if args.len() != 2 {
            return Err("usage: --history PROJECT.toml".into());
        }
        let (_, m) = source::read_profile(Path::new(&args[1]), profile)?;
        let net = ncg22ncg2dlut_core::reduce::reduce(&m.net).map_err(|e| format!("{e:?}"))?;
        print!("{}", history::report(&m, &net));
        return Ok(());
    }
    let fold = args.first().is_some_and(|s| s == "--fold");
    if fold || args.first().is_some_and(|s| s == "--clocked") {
        if args.len() != 4 {
            return Err("usage: --clocked COLUMNS PROJECT.toml NEW_DIR".into());
        }
        let columns = args[1]
            .to_str()
            .and_then(|v| v.parse::<usize>().ok())
            .filter(|v| (1..=256).contains(v))
            .ok_or("invalid columns")?;
        let (_, m) = source::read_profile(Path::new(&args[2]), profile)?;
        return split::run(
            &m,
            None,
            Some(Path::new(&args[3])),
            Some(columns),
            true,
            fold,
            None,
        );
    }
    let boundary = if args.first().is_some_and(|s| s == "--boundary") {
        let n = args
            .get(1)
            .and_then(|s| s.to_str())
            .and_then(|s| s.parse::<usize>().ok())
            .ok_or("expected --boundary MAX_CONTROL_GATES --join COLUMNS --split MAX_GATES")?;
        args.drain(..2);
        Some(n)
    } else {
        None
    };
    let system = args.first().is_some_and(|s| s == "--system");
    if system {
        args.remove(0);
    }
    let join = if args.first().is_some_and(|s| s == "--join") {
        let columns = args
            .get(1)
            .and_then(|a| a.to_str())
            .and_then(|s| s.parse::<usize>().ok())
            .filter(|&v| (2..=256).contains(&v))
            .ok_or("expected --join COLUMNS (2..256) --split MAX_GATES")?;
        args.drain(..2);
        Some(columns)
    } else {
        None
    };
    if (system || boundary.is_some()) && join.is_none() {
        return Err("--system requires --join COLUMNS --split MAX_GATES".into());
    }
    if args.first().is_some_and(|s| s == "--split") {
        if !(3..=4).contains(&args.len()) {
            return Err("usage: --split MAX_GATES PROJECT.toml [NEW_DIR]".into());
        }
        let limit = args[1]
            .to_str()
            .and_then(|s| s.parse().ok())
            .ok_or("invalid block size")?;
        let (_, m) = source::read_profile(Path::new(&args[2]), profile)?;
        return split::run(
            &m,
            Some(limit),
            args.get(3).map(Path::new),
            join,
            system || boundary.is_some(),
            false,
            boundary,
        );
    }
    if join.is_some() {
        return Err("--join requires --split".into());
    }
    use ncg22ncg2dlut_core::feed::Objective;
    let planar = if args.first().is_some_and(|a| a == "--planar") && args.len() >= 3 {
        args.remove(0);
        Some(
            args.remove(0)
                .to_str()
                .and_then(|v| {
                    let (w, h) = v.split_once('x')?;
                    Some((w.parse::<usize>().ok()?, h.parse::<usize>().ok()?))
                })
                .ok_or("expected WIDTHxHEIGHT")?,
        )
    } else {
        None
    };
    let rounds = if planar.is_some() && args.first().is_some_and(|a| a == "--refine") {
        args.remove(0);
        if args.is_empty() {
            return Err("missing iteration count".into());
        }
        args.remove(0)
            .to_str()
            .and_then(|v| v.parse::<usize>().ok())
            .ok_or("invalid --refine")?
    } else {
        0
    };
    let bus_only = planar.is_some() && args.first().is_some_and(|a| a == "--bus-only");
    if bus_only {
        args.remove(0);
    }
    let mut scopes = Vec::new();
    while planar.is_some()
        && args.first().is_some_and(|a| {
            a == "--channels"
                || a == "--encoded-channels"
                || a == "--bus-channels"
                || a == "--return-channels"
                || a == "--hybrid-channels"
        })
    {
        let mode = args[0].to_string_lossy().into_owned();
        args.remove(0);
        let limits = args
            .first()
            .and_then(|s| s.to_str())
            .ok_or("missing --channels limits")?;
        for token in limits.split(',') {
            let n = token
                .parse::<usize>()
                .map_err(|_| "invalid --channels limit")?;
            if !scopes.contains(&(mode.clone(), n)) {
                scopes.push((mode.clone(), n));
            }
        }
        args.remove(0);
    }
    if bus_only
        && (rounds != 0
            || scopes.is_empty()
            || scopes.iter().any(|(m, _)| {
                m != "--bus-channels" && m != "--return-channels" && m != "--hybrid-channels"
            }))
    {
        return Err("--bus-only requires --bus-channels, --return-channels or --hybrid-channels and excludes other layouts and refinement".into());
    }
    let objective = if args.first().is_some_and(|a| a == "--ticks-first") {
        args.remove(0);
        Objective::Ticks
    } else {
        Objective::Area
    };
    let m = if args.first().is_some_and(|a| a == "--block") && args.len() >= 3 {
        args.remove(0);
        args.remove(0)
            .to_str()
            .and_then(|v| v.parse::<u8>().ok())
            .filter(|&v| v > 0)
            .ok_or("invalid --block")?
    } else {
        1
    };
    if !(1..=2).contains(&args.len()) {
        return Err(
            "usage: ncg22ncg2dlut [--profile NAME] [--planar WIDTHxHEIGHT [--refine N | --bus-only] [--channels LIMIT,...] [--encoded-channels LIMIT,...] [--bus-channels LIMIT,...] [--return-channels LIMIT,...] [--hybrid-channels LIMIT,...]] [--ticks-first] [--block M] PROJECT.toml [OUTPUT.ncg2dlut]"
                .into(),
        );
    }
    let (entry, machine) = source::read_profile(Path::new(&args[0]), profile)?;
    let h = &machine.hierarchy;
    println!(
        "reachable modules={} functions={} calls={} direct_nors={} depth={}",
        h.modules, h.functions, h.calls, h.direct_nors, h.max_depth
    );
    if let Some((width, height)) = planar {
        if !machine.combinational || m != 1 {
            return Err("planar placement requires a function".into());
        }
        let mut f = if bus_only {
            None
        } else {
            ncg22ncg2dlut_core::feed::planar::Search::new(
                &machine.net,
                &machine.regions,
                width,
                height,
            )
            .map(|mut search| {
                for _ in 0..rounds {
                    let accepted = search.step();
                    let best = search.best();
                    eprintln!(
                        "round={} moves={} accepted={accepted} best={}x{} ticks={} edges={}",
                        search.rounds(),
                        search.moves(),
                        best.width,
                        best.height,
                        best.ticks,
                        best.edges
                    );
                }
                search.finish()
            })
        };
        for (mode, limit) in scopes {
            use ncg22ncg2dlut_core::feed::planar::Planar;
            let generator = if mode == "--hybrid-channels" {
                Planar::hybrid_channels
            } else if mode == "--return-channels" {
                Planar::return_channels
            } else if mode == "--bus-channels" {
                Planar::bus_channels
            } else if mode == "--encoded-channels" {
                Planar::encoded_channels
            } else {
                Planar::channels
            };
            let Some(candidate) = generator(&machine.net, &machine.regions, width, height, limit)
            else {
                eprintln!("{mode} {limit} unrouted");
                continue;
            };
            let score = |p: &Planar| {
                (
                    p.width as u128 * p.height as u128 * p.ticks as u128,
                    p.edges,
                )
            };
            let accepted = f.as_ref().is_none_or(|old| score(&candidate) < score(old));
            eprintln!(
                "{mode} {limit} accepted={accepted} grid={}x{} ticks={} edges={} logic={}",
                candidate.width,
                candidate.height,
                candidate.ticks,
                candidate.edges,
                candidate.logic.len()
            );
            if accepted {
                f = Some(candidate);
            }
        }
        let f = f.ok_or("no legal routing at these dimensions")?;
        let pins = |list: &[ncg22ncg2dlut_core::feed::planar::Port]| {
            list.iter()
                .map(|p| [p.side as usize, p.offset])
                .collect::<Vec<_>>()
        };
        println!("ports={:?}", [pins(&f.inputs), pins(&f.outputs)]);
        let (width, height) = (f.width as usize, f.height as usize);
        println!(
            "grid={width}x{height} ticks={} logic={} edges={} regions={} inputs={} outputs={}",
            f.ticks,
            f.logic.len(),
            f.edges,
            f.regions.len(),
            machine.net.inputs,
            machine.net.outputs.len()
        );
        if let Some(output) = args.get(1) {
            let file = fs::File::create_new(output).map_err(|e| e.to_string())?;
            let mut writer = BufWriter::new(file);
            binary::write_with(
                f.width,
                f.height,
                |x, y| f.luts[y as usize * width + x as usize],
                |chunk| writer.write_all(chunk),
            )
            .map_err(|e| format!("{e:?}"))?;
            writer.flush().map_err(|e| e.to_string())?;
        }
        return Ok(());
    }
    let reduced;
    let net = if machine.combinational {
        &machine.net
    } else {
        reduced =
            ncg22ncg2dlut_core::reduce::for_layout(&machine.net).map_err(|e| format!("{e:?}"))?;
        println!(
            "original_gates={} reduced_gates={}",
            machine.net.gates.len(),
            reduced.gates.len()
        );
        &reduced
    };
    let mut latch_bits = 0;
    let mut ram_bits = 0u64;
    for storage in &machine.storage {
        match storage.kind {
            source::Kind::Latch => latch_bits += storage.read.len(),
            source::Kind::Ram { address_bits } => {
                ram_bits += (storage.read.len() as u64) << address_bits
            }
        }
    }
    println!(
        "external_inputs={} external_outputs={} storage={} latch_bits={latch_bits} ram_bits={ram_bits} storage_drive_bits={}",
        machine.external_inputs,
        machine.external_outputs,
        machine.storage.len(),
        machine.storage.iter().map(|s| s.drive.len()).sum::<usize>()
    );
    let layout = net.layout().map_err(|e| format!("{e:?}"))?;
    let tile = if !machine.storage.is_empty() {
        None
    } else if machine.combinational {
        if m != 1 {
            return Err("--block applies only to modules".into());
        }
        compact::function(net)
    } else {
        compact::clocked(net, m)
    };
    if m != 1 && tile.is_none() {
        return Err("block does not fit a compact tile".into());
    }
    let shift = if machine.combinational && tile.is_none() {
        ncg22ncg2dlut_core::shift::Shift::recognize(net)
    } else {
        None
    };
    let slices = if machine.combinational && tile.is_none() && shift.is_none() {
        ncg22ncg2dlut_core::slices::function(net)
    } else {
        None
    };
    let candidate =
        if machine.combinational && tile.is_none() && slices.is_none() && shift.is_none() {
            ncg22ncg2dlut_core::reduce::function(net)
        } else {
            None
        };
    let (net, layout, periods) = if let Some((smaller, depth)) = &candidate {
        let alt = smaller.layout().map_err(|e| format!("{e:?}"))?;
        if u64::from(alt.width()) * u64::from(alt.height())
            <= u64::from(layout.width()) * u64::from(layout.height())
        {
            println!(
                "original_gates={} reduced_gates={} depth={}",
                net.gates.len(),
                smaller.gates.len(),
                depth
            );
            (smaller, alt, *depth)
        } else {
            (net, layout, *depth)
        }
    } else {
        (net, layout, net.gates.len().max(1))
    };
    let mut feed = if candidate.is_some() {
        ncg22ncg2dlut_core::feed::Feed::new(net)
    } else {
        None
    };
    if let Some(base) = &feed
        && let Some((alt, trials)) =
            ncg22ncg2dlut_core::feed::Feed::hierarchy(&machine.net, &machine.regions, objective)
    {
        let win = alt.score(objective) < base.score(objective);
        println!(
            "regions={} trials={} flat={}x{}@{} hierarchy={}x{}@{} selected={}",
            machine.regions.len(),
            trials,
            base.width(),
            base.height(),
            base.ticks,
            alt.width(),
            alt.height(),
            alt.ticks,
            if win { "hierarchy" } else { "flat" }
        );
        if win {
            feed = Some(alt);
        }
    }
    let (w, h) = if let Some(s) = &shift {
        (s.width(), s.height())
    } else if let Some(f) = &feed {
        (f.width(), f.height())
    } else if let Some(s) = &slices {
        (1, s.rows.len() as u32)
    } else {
        tile.as_ref()
            .map_or((layout.width(), layout.height()), |t| (t.width, t.height))
    };
    let bytes = 64 + 8 * u64::from(w) * u64::from(h);
    println!(
        "{entry}: inputs={} gates={} outputs={} grid={w}x{h} bytes={bytes} {}",
        net.inputs,
        net.gates.len(),
        net.outputs.len(),
        match &tile {
            Some(t) if t.ripple => format!(
                "m=1 n={} ripple A=west-odd B=west-even Cin=north Sum=west-odd Cout=south output_order={}",
                t.n,
                if t.carry_first {
                    "Cout,Sum"
                } else if net.outputs.len() == net.inputs / 2 {
                    "Sum"
                } else {
                    "Sum,Cout"
                }
            ),
            Some(t) => format!("m={} n={} logic=({},1) ports=N,E,S,W", t.m, t.n, t.width),
            None if shift.is_some() => {
                let s = shift.as_ref().unwrap();
                format!(
                    "m=1 n={} shift-left data=west result=west amount=south:{:?}",
                    s.ticks(),
                    (0..s.controls()).map(|j| 1 << j).collect::<Vec<u32>>()
                )
            }
            None if slices.is_some() => {
                let s = slices.as_ref().unwrap();
                format!(
                    "m=1 n={} (row0,mask) inputs={:?} outputs={:?}",
                    s.ticks, s.inputs, s.outputs
                )
            }
            None if feed.is_some() => {
                let f = feed.as_ref().unwrap();
                format!(
                    "m=1 n={} feed inputs=west:1 outputs=west:{}",
                    f.ticks,
                    f.output_start + 1
                )
            }
            None if machine.combinational => format!(
                "hold input across {} clock periods of {:?}",
                periods,
                layout.timing()
            ),
            None => format!("{:?}", layout.timing()),
        }
    );
    if let Some(output) = args.get(1) {
        if !machine.storage.is_empty() {
            return Err("storage requires a host adapter; standalone output disabled".into());
        }
        if bytes > 1 << 30 {
            return Err("output exceeds CLI limit of 1 GiB".into());
        }
        let file = fs::File::create_new(output).map_err(|e| e.to_string())?;
        let mut writer = BufWriter::new(file);
        binary::write_with(
            w,
            h,
            |x, y| {
                if let Some(s) = &shift {
                    return s.lut(x, y);
                }
                if let Some(f) = &feed {
                    return f.lut(x, y);
                }
                if let Some(s) = &slices {
                    return s.rows[y as usize];
                }
                tile.as_ref()
                    .map_or_else(|| layout.lut(x, y), |t| t.lut(x, y))
            },
            |chunk| writer.write_all(chunk),
        )
        .map_err(|e| format!("{e:?}"))?;
        writer.flush().map_err(|e| e.to_string())?;
    }
    Ok(())
}
fn main() -> ExitCode {
    match run() {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("{e}");
            ExitCode::FAILURE
        }
    }
}
