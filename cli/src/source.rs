use circuitgame2_core::{
    netlist::{NorNetlist, Wire as Signal},
    project::{
        ClockedModuleVmLimits, ModuleBodyPosition, NameKey, SourceSnapshot, analyze_definitions,
        check_use_aliases, parse_circuit_project,
    },
    syntax::circuit::Head,
};
use ncg22ncg2dlut_core::{Netlist, NorGate, Wire};

const WIDTH: u64 = 65_536;
const BITS: usize = 1_048_576;
const GATES: usize = 1_048_576;

fn wire(w: Signal) -> Wire {
    match w {
        Signal::Input(i) => Wire::Input(i),
        Signal::Gate(i) => Wire::Gate(i),
        Signal::Constant(b) => Wire::Constant(b),
    }
}

fn convert(net: &NorNetlist) -> Netlist {
    Netlist {
        inputs: net.input_count,
        gates: net
            .gates
            .iter()
            .map(|g| NorGate {
                left: wire(g.left),
                right: wire(g.right),
            })
            .collect(),
        outputs: net.outputs.iter().copied().map(wire).collect(),
    }
}

#[derive(Debug)]
pub enum Kind {
    Latch,
    Ram { address_bits: usize },
}
#[derive(Debug)]
pub struct Storage {
    pub kind: Kind,
    /// Input range in the augmented NOR graph (previous storage outputs).
    pub read: std::ops::Range<usize>,
    /// Output range: optional address, data, then enable.
    pub drive: std::ops::Range<usize>,
}
#[derive(Debug)]
pub struct Machine {
    pub hierarchy: Hierarchy,
    pub regions: Vec<(usize, usize)>,
    pub combinational: bool,
    pub net: Netlist,
    pub external_inputs: usize,
    pub external_outputs: usize,
    pub storage: Vec<Storage>,
}
pub fn lower_vm(sources: &[&str], entry: &str) -> Result<Machine, String> {
    let paths: Vec<_> = (0..sources.len()).map(|i| format!("{i}.ncg2")).collect();
    let snapshots: Vec<_> = paths
        .iter()
        .zip(sources)
        .map(|(path, text)| SourceSnapshot {
            path,
            revision: 1,
            text,
        })
        .collect();
    let project = parse_circuit_project(&snapshots).map_err(|e| format!("parse: {e:?}"))?;
    let analysis = analyze_definitions(&project).map_err(|e| format!("analysis: {e:?}"))?;
    let targets = &analysis.aliases.targets;
    let aliases = check_use_aliases(targets).map_err(|e| format!("aliases: {e:?}"))?;
    let qualified = entry.strip_prefix("::").unwrap_or(entry);
    let (parent, name) = qualified
        .rsplit_once("::")
        .map_or((None, qualified), |(prefix, n)| (Some(prefix), n));
    let (source, form) = targets
        .exports()
        .declarations()
        .declaration(NameKey { parent, name })
        .ok_or_else(|| format!("unknown declaration: {entry}"))?;
    let file = project
        .sources()
        .iter()
        .position(|s| s.id.same_file(&source.id))
        .ok_or("missing source")?;
    let index = project.circuits()[file]
        .syntax
        .entries
        .iter()
        .position(|e| e.form == form.form)
        .ok_or("missing entry")?;
    // Build the graph from resolved declarations: aliases and duplicate local names
    // cannot accidentally collapse nodes in different files or namespaces.
    let mut parts = std::collections::HashMap::new();
    for binding in targets
        .collect_module_parts()
        .map_err(|e| format!("module part: {e:?}"))?
    {
        parts.insert(
            (binding.part_position.file, binding.part.form),
            (binding.module_position.file, binding.module.form),
        );
    }
    let slots: Vec<Vec<usize>> = project
        .circuits()
        .iter()
        .map(|p| {
            let mut v = vec![0; p.definitions.len()];
            for range in &p.entry_ranges {
                let mut slot = 0;
                for j in range.definitions.clone() {
                    v[j] = slot;
                    slot += circuitgame2_core::syntax::circuit::definition_target_atoms(
                        &p.syntax.forms,
                        &p.definitions[j],
                    )
                    .len();
                }
            }
            v
        })
        .collect();
    let mut call_sites =
        std::collections::HashMap::<(usize, usize, usize), Vec<(usize, usize)>>::new();
    let mut graph = std::collections::HashMap::<Node, Body>::new();
    for reference in &analysis.definitions {
        use circuitgame2_core::project::DefinitionBinding;
        let pos = &reference.position;
        let site = (
            pos.file,
            project.circuits()[pos.file].syntax.entries[pos.entry].form,
        );
        let body = graph.entry(*parts.get(&site).unwrap_or(&site)).or_default();
        match &reference.resolved.binding {
            DefinitionBinding::Nor => body.nors += 1,
            DefinitionBinding::Declaration { source, form }
                if matches!(form.head, Head::Func | Head::Module) =>
            {
                let file = project
                    .sources()
                    .iter()
                    .position(|s| s.id.same_file(&source.id))
                    .ok_or("missing declaration source")?;
                if form.head == Head::Func {
                    let parsed = &project.circuits()[pos.file];
                    let range = &parsed.entry_ranges[pos.entry];
                    let slot = slots[pos.file][range.definitions.start + pos.definition];
                    if let Some(child) = project.circuits()[file]
                        .syntax
                        .entries
                        .iter()
                        .position(|e| e.form == form.form)
                    {
                        call_sites
                            .entry((pos.file, pos.entry, slot))
                            .or_default()
                            .push((file, child));
                    }
                }
                body.callees
                    .push(((file, form.form), form.head == Head::Func));
            }
            _ => {}
        }
    }
    let hierarchy = hierarchy(&graph, (file, form.form), form.head == Head::Func)?;
    match form.head {
        Head::Func => {
            let func = aliases
                .expand_reachable_function((file, index), WIDTH, BITS, GATES)
                .map_err(|e| format!("expand: {e:?}"))?
                .ok_or("missing func")?;

            let net = convert(func.netlist());
            // A definition with multiple results is indexed by its first slot.
            // Descend only when the expanded template accounts for the entire run.
            let mut regions = Vec::new();
            if !net.gates.is_empty()
                && hierarchy.max_depth <= 128
                && hierarchy.functions > 1
                && let Ok(table) = aliases.expand_functions(WIDTH, BITS, GATES)
            {
                let mut pending = vec![(file, index, 0usize)];
                while let Some((f, e, base)) = pending.pop() {
                    let Some(template) = table.get(f, e) else {
                        continue;
                    };
                    let origins = template.gate_definitions();

                    let mut offset = 0;
                    for group in origins.chunk_by(|a, b| a == b) {
                        if let Some(&[(cf, ce)]) =
                            call_sites.get(&(f, e, group[0])).map(Vec::as_slice)
                            && let Some(child) = table.get(cf, ce)
                            && child.gate_definitions().len() == group.len()
                            && group.len() > 1
                        {
                            let start = base + offset;
                            regions.push((start, start + group.len()));
                            pending.push((cf, ce, start));
                        }
                        offset += group.len();
                    }
                }
            }
            regions.sort_by_key(|&(a, b)| (a, std::cmp::Reverse(b)));
            regions.dedup();

            Ok(Machine {
                hierarchy,
                regions,
                combinational: true,
                external_inputs: net.inputs,
                external_outputs: net.outputs.len(),
                net,
                storage: Vec::new(),
            })
        }
        Head::Module => {
            let module = aliases
                .lower_clocked_vm(
                    ModuleBodyPosition { file, entry: index },
                    ClockedModuleVmLimits {
                        width: WIDTH,
                        wiring_bits: BITS,
                        gates: GATES,
                        state_bits: 1 << 24,
                    },
                )
                .map_err(|e| format!("clocked VM: {e:?}"))?
                .ok_or("missing module")?;
            let vm = module.vm;
            let mut net = convert(vm.netlist());
            let external_outputs = net.outputs.len();
            let mut storage = Vec::with_capacity(vm.storage_count());
            for i in 0..vm.storage_count() {
                let (pins, read) = vm.storage_wiring(i).ok_or("missing storage")?;
                let start = net.outputs.len();
                let kind = if let Some(address) = &pins.address {
                    net.outputs.extend(address.iter().copied().map(wire));
                    Kind::Ram {
                        address_bits: address.len(),
                    }
                } else {
                    Kind::Latch
                };
                net.outputs.extend(pins.data.iter().copied().map(wire));
                net.outputs.push(wire(pins.enable));
                storage.push(Storage {
                    kind,
                    read,
                    drive: start..net.outputs.len(),
                });
            }
            Ok(Machine {
                hierarchy,
                net,
                regions: Vec::new(),
                combinational: false,
                external_inputs: vm.external_input_count(),
                external_outputs,
                storage,
            })
        }
        _ => Err(format!("{entry} must be a func or module")),
    }
}

/// Counts each reachable declaration once, regardless of the number of instances.
#[derive(Debug, Default)]
pub struct Hierarchy {
    pub modules: usize,
    pub functions: usize,
    /// Call sites targeting a module or function, including repeated calls.
    pub calls: usize,
    /// Primitive NOR sites before expansion.
    pub direct_nors: usize,
    /// Longest path in declarations, including the root.
    pub max_depth: usize,
}
type Node = (usize, usize);
#[derive(Default)]
struct Body {
    nors: usize,
    callees: Vec<(Node, bool)>,
}
fn hierarchy(
    graph: &std::collections::HashMap<Node, Body>,
    root: Node,
    is_func: bool,
) -> Result<Hierarchy, String> {
    let mut result = Hierarchy::default();
    let mut depth = std::collections::HashMap::<Node, usize>::new();
    let mut stack = vec![(root, is_func, false)];
    let empty = Body::default();
    while let Some((node, function, finish)) = stack.pop() {
        let body = graph.get(&node).unwrap_or(&empty);
        if finish {
            let height = 1 + body
                .callees
                .iter()
                .map(|(child, _)| depth[child])
                .max()
                .unwrap_or(0);
            depth.insert(node, height);
        } else if let Some(&height) = depth.get(&node) {
            if height == 0 {
                return Err("recursive declaration".into());
            }
        } else {
            depth.insert(node, 0);
            if function {
                result.functions += 1;
            } else {
                result.modules += 1;
            }
            result.calls += body.callees.len();
            result.direct_nors += body.nors;
            stack.push((node, function, true));
            stack.extend(body.callees.iter().map(|&(n, f)| (n, f, false)));
        }
    }
    result.max_depth = depth[&root];
    Ok(result)
}

#[allow(dead_code)]
pub fn read_project(path: &std::path::Path) -> Result<(String, Machine), String> {
    read_profile(path, None)
}
pub fn read_profile(
    path: &std::path::Path,
    profile: Option<&str>,
) -> Result<(String, Machine), String> {
    use std::fs;
    let root = path.parent().ok_or("invalid project path")?;
    #[derive(serde::Deserialize)]
    struct Project {
        sources: Vec<String>,
        entry: Option<String>,
        #[serde(default)]
        profile: std::collections::BTreeMap<String, Profile>,
    }
    #[derive(serde::Deserialize)]
    struct Profile {
        entry: String,
    }
    let text = fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))?;
    let config: Project = toml::from_str(&text).map_err(|e| format!("{}: {e}", path.display()))?;
    let entry = match profile {
        Some(name) => config
            .profile
            .get(name)
            .ok_or_else(|| format!("unknown profile: {name}"))?
            .entry
            .as_str(),
        None => config.entry.as_deref().unwrap_or("::main"),
    };
    let sources = config
        .sources
        .iter()
        .map(|v| {
            let p = root.join(v);
            fs::read_to_string(&p).map_err(|e| format!("{}: {e}", p.display()))
        })
        .collect::<Result<Vec<_>, _>>()?;
    let mut m = lower_vm(
        &sources.iter().map(String::as_str).collect::<Vec<_>>(),
        entry,
    )?;
    if !m.storage.is_empty() {
        prune_storage(&mut m);
    }
    Ok((entry.to_owned(), m))
}

// A storage device is live iff a read bit reaches an observed output
// directly or through the drive pins of another live device.
fn prune_storage(m: &mut Machine) {
    let mut owner = vec![None; m.net.inputs];
    for (i, s) in m.storage.iter().enumerate() {
        owner[s.read.clone()].fill(Some(i));
    }
    let mut live = vec![false; m.storage.len()];
    let mut gates = vec![false; m.net.gates.len()];
    let mut queue = m.net.outputs[..m.external_outputs].to_vec();
    while let Some(w) = queue.pop() {
        match w {
            Wire::Gate(i) if !gates[i] => {
                gates[i] = true;
                let g = m.net.gates[i];
                queue.extend([g.left, g.right]);
            }
            Wire::Input(i) => {
                if let Some(k) = owner[i]
                    && !live[k]
                {
                    live[k] = true;
                    queue.extend_from_slice(&m.net.outputs[m.storage[k].drive.clone()]);
                }
            }
            _ => (),
        }
    }
    if live.iter().all(|&v| v) {
        return;
    }
    let mut map: Vec<_> = (0..m.net.inputs).map(Wire::Input).collect();
    let mut inputs = m.external_inputs;
    let mut outputs = m.net.outputs[..m.external_outputs].to_vec();
    for (s, keep) in m.storage.iter_mut().zip(&live) {
        if !keep {
            map[s.read.clone()].fill(Wire::Constant(false));
            continue;
        }
        let start = inputs;
        for pin in &mut map[s.read.clone()] {
            *pin = Wire::Input(inputs);
            inputs += 1;
        }
        s.read = start..inputs;
        let start = outputs.len();
        outputs.extend_from_slice(&m.net.outputs[s.drive.clone()]);
        s.drive = start..outputs.len();
    }
    let mut keep = live.into_iter();
    m.storage.retain(|_| keep.next().unwrap());
    m.net.inputs = inputs;
    m.net.outputs = outputs;
    for pin in m.net.outputs.iter_mut().chain(
        m.net
            .gates
            .iter_mut()
            .flat_map(|g| [&mut g.left, &mut g.right]),
    ) {
        if let Wire::Input(i) = *pin {
            *pin = map[i];
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn nor() {
        let n = lower_vm(
            &["(using nor) (func f (in a b) (out y) (def y (nor a b)))"],
            "::f",
        )
        .unwrap()
        .net;
        assert_eq!(n.inputs, 2);
        assert_eq!(n.gates[0].left, Wire::Input(0));
        assert_eq!(n.gates[0].right, Wire::Input(1));
        assert_eq!(n.outputs, [Wire::Gate(0)]);
    }
    #[test]
    fn feedback() {
        let n = lower_vm(
            &["(using nor) (module branch (in hold) (out q) (def q (nor hold q)))"],
            "::branch",
        )
        .unwrap()
        .net;
        assert_eq!(n.gates[0].right, Wire::Gate(0));
        assert_eq!(n.outputs, [Wire::Gate(0)]);
    }
    #[test]
    fn latch_ports() {
        let m=lower_vm(&["(using nor) (latch cell (width 1)) (module store (in d en) (out q) (def q (cell d en)))"],"::store").unwrap();
        assert_eq!((m.external_inputs, m.external_outputs), (2, 1));
        assert_eq!(m.storage.len(), 1);
        assert_eq!(m.storage[0].read, 2..3);
        assert_eq!(m.storage[0].drive, 1..3);
        assert_eq!(
            m.net.outputs,
            [Wire::Input(2), Wire::Input(0), Wire::Input(1)]
        );
    }
    #[test]
    fn ram_ports() {
        let m=lower_vm(&["(using nor) (memory cell (address 1) (data (bits 1))) (module store (in a d en) (out q) (def q (cell a d en)))"],"::store").unwrap();
        assert!(matches!(m.storage[0].kind, Kind::Ram { address_bits: 1 }));
        assert_eq!(m.storage[0].read, 3..4);
        assert_eq!(m.storage[0].drive, 1..4);
        assert_eq!(
            m.net.outputs,
            [
                Wire::Input(3),
                Wire::Input(0),
                Wire::Input(1),
                Wire::Input(2)
            ]
        );
    }

    #[test]
    fn nested_multi_result_calls_can_fuse() {
        let m = lower_vm(
            &["(using nor)
        (func pair (in a b) (out p q) (def p (nor a b)) (def q (nor a a)))
        (func join (in a b) (out z) (def (p q) (pair a b)) (def z (nor p q)))
        (func top (in a b c d) (out z) (def x (join a b)) (def y (join c d)) (def z (nor x y)))"],
            "::top",
        )
        .unwrap();
        assert_eq!(m.regions, [(0, 3), (0, 2), (3, 6), (3, 5)]);
        let t = ncg22ncg2dlut_core::compact::function(&m.net).unwrap();
        assert_eq!((t.width, t.height, t.n), (1, 1, 1));
    }

    #[test]
    fn shared_definition() {
        let m=lower_vm(&["(using nor) (func inv (in a) (out y) (def y (nor a a))) (module twice (in x) (out y) (def t (inv x)) (def y (inv t)))"],"::twice").unwrap();
        let h = m.hierarchy;
        assert_eq!(
            (h.functions, h.modules, h.calls, h.direct_nors, h.max_depth),
            (1, 1, 2, 1, 2)
        );
        assert_eq!(m.net.gates.len(), 2);
    }

    #[test]
    fn unused_storage_does_not_survive_an_output_cut() {
        let mut m=lower_vm(&["(using nor) (latch cell (width 1)) (module store (in d en) (out q) (def unused (cell d en)) (def tmp (cell d en)) (def q (cell tmp en)))"],"::store").unwrap();
        prune_storage(&mut m);
        assert_eq!(m.storage.len(), 2);
        assert_eq!(m.net.inputs, 4);
        assert_eq!(m.net.outputs.len(), 5);
        assert_eq!(m.storage[1].drive, 3..5);
        assert_eq!(m.net.outputs[0], Wire::Input(3));
        assert_eq!(m.net.outputs[3], Wire::Input(2));
    }
}

#[test]
fn profile_selects_the_observable_interface() {
    use std::fs;
    let dir = std::env::temp_dir().join(format!("ncg-profile-{}", std::process::id()));
    fs::create_dir_all(&dir).unwrap();
    let config = dir.join("project.toml");
    fs::write(
        &config,
        r#"sources = ["source.ncg2"]
entry = "::full"
[profile.release]
entry = "::small"
"#,
    )
    .unwrap();
    fs::write(
        dir.join("source.ncg2"),
        "(using nor)
(module full (in a b) (out y) (def y (nor a b)))
(module small (in a) (out y) (def y (nor a a)))",
    )
    .unwrap();
    assert_eq!(read_profile(&config, None).unwrap().1.external_inputs, 2);
    assert_eq!(
        read_profile(&config, Some("release"))
            .unwrap()
            .1
            .external_inputs,
        1
    );
    assert!(read_profile(&config, Some("missing")).is_err());
    fs::remove_file(config).unwrap();
    fs::remove_file(dir.join("source.ncg2")).unwrap();
    fs::remove_dir(dir).unwrap();
}
