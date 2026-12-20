//! Structural classification of temporal dependencies after NOR reduction.
use crate::source::{Kind, Machine};
use ncg22ncg2dlut_core::{Netlist, Wire};
use std::fmt::Write;

// Iterative Kosaraju traversal. RAM ports are explicit cut points.
fn cyclic(edges: &[Vec<usize>]) -> Vec<bool> {
    let mut back = vec![vec![]; edges.len()];
    let mut seen = vec![false; edges.len()];
    let mut order = Vec::new();
    for (i, adj) in edges.iter().enumerate() {
        for &j in adj {
            back[j].push(i);
        }
        let mut todo = vec![(i, false)];
        while let Some((v, exit)) = todo.pop() {
            if exit {
                order.push(v);
            } else if !seen[v] {
                seen[v] = true;
                todo.push((v, true));
                todo.extend(edges[v].iter().map(|&u| (u, false)));
            }
        }
    }
    let mut result = vec![false; edges.len()];
    for &i in order.iter().rev() {
        if !seen[i] {
            continue;
        }
        let mut comp = Vec::new();
        let mut todo = vec![i];
        while let Some(v) = todo.pop() {
            if seen[v] {
                seen[v] = false;
                comp.push(v);
                todo.extend_from_slice(&back[v]);
            }
        }
        if comp.len() > 1 || edges[i].contains(&i) {
            for v in comp {
                result[v] = true;
            }
        }
    }
    result
}
pub fn report(m: &Machine, net: &Netlist) -> String {
    let mut graph = vec![vec![]; net.inputs + net.gates.len()];
    let mut delay = vec![None; net.inputs];
    let mut hold = 0;
    let mut add = |i: usize, w| match w {
        Wire::Gate(k) => graph[i].push(net.inputs + k),
        Wire::Input(k) => graph[i].push(k),
        Wire::Constant(_) => (),
    };
    for (i, g) in net.gates.iter().enumerate() {
        add(net.inputs + i, g.left);
        add(net.inputs + i, g.right);
    }
    for s in &m.storage {
        if !matches!(s.kind, Kind::Latch) {
            continue;
        }
        let (en, data) = net.outputs[s.drive.clone()].split_last().unwrap();
        for (i, &w) in s.read.clone().zip(data) {
            add(i, w);
            add(i, *en);
            if *en == Wire::Constant(true) {
                delay[i] = Some(w);
            } else {
                hold += 1;
            }
        }
    }
    let feedback = cyclic(&graph);
    let mut count = [0; 4];
    let mut longest = (0, 0);
    let mut list = String::new();
    for i in 0..net.inputs {
        if delay[i].is_none() {
            continue;
        }
        let mut w = Wire::Input(i);
        let mut depth = 0;
        while let Wire::Input(k) = w {
            let Some(src) = delay[k] else { break };
            depth += 1;
            w = src;
            if depth > net.inputs {
                break;
            }
        }
        let class = if depth > net.inputs {
            3
        } else if matches!(w, Wire::Constant(_)) {
            0
        } else if feedback[i] {
            2
        } else {
            1
        };
        count[class] += 1;
        if class != 3 && depth > longest.0 {
            longest = (depth, i);
        }
        writeln!(list, "Input({i}) {class} {depth} {w:?}").unwrap();
    }
    let header = format!(
        "conditional={hold} startup={} feed_forward={} feedback={} delay_cycle={} longest={} endpoint={} cyclic_nor={}",
        count[0],
        count[1],
        count[2],
        count[3],
        longest.0,
        longest.1,
        feedback[net.inputs..].iter().filter(|&&v| v).count()
    );
    format!(
        "{header}\n# endpoint class depth source (0 constant, 1 feed-forward, 2 feedback, 3 cyclic delay ancestry)\n{list}"
    )
}
#[test]
fn separates_cycles_from_dependents() {
    assert_eq!(
        cyclic(&[vec![1], vec![2], vec![1], vec![3], vec![]]),
        [false, true, true, true, false]
    );
}
