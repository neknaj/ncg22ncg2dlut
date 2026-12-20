//! Hand placement with automatic wiring.
//!
//! Logic cells (nodes) are placed by hand at fixed coordinates; regular arrays
//! are written straight into the grid. Nets join node outputs and pins to node
//! inputs and pins through links: the directed connection from a cell to a
//! neighbour carries one signal. A wire cell passes a signal from one of its
//! incoming links to one or more outgoing links; one cell can carry several
//! nets on different links, and wires may pass through node and array cells on
//! links those leave free. A timed sink asks for an exact number of wire cells
//! between the source and the sink, which fixes its delay.
//!
//! Routing negotiates congestion (PathFinder): every net is routed through
//! links whose cost grows with sharing and with a history of sharing, and the
//! nets are routed again until no link carries two nets.

use crate::grid::{DIRS, Grid, opposite, step_of};
use std::cmp::Reverse;
use std::collections::BinaryHeap;
use std::hash::BuildHasherDefault;

/// Maps and sets with a fixed hasher, so routing is repeatable.
type HashMap<K, V> = std::collections::HashMap<K, V, BuildHasherDefault<std::hash::DefaultHasher>>;
type HashSet<K> = std::collections::HashSet<K, BuildHasherDefault<std::hash::DefaultHasher>>;

pub type P = (i32, i32);
pub type NetId = usize;
pub type NodeId = usize;
/// A link: the connection from a cell toward a direction.
pub type L = (P, u8);

type Func = Box<dyn Fn(&[bool]) -> Vec<bool>>;

pub struct Node {
    pub at: P,
    pub tag: char,
    pub ins: Vec<NetId>,
    pub outs: Vec<NetId>,
    f: Func,
    in_dir: Vec<Option<u8>>,
    out_dirs: Vec<u8>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum End {
    Node(NodeId),
    /// A cell of the grid and a direction: as a source the cell drives
    /// toward the direction, as a sink the cell reads from the direction.
    Pin(P, u8),
}

#[derive(Clone, Debug)]
pub struct Sink {
    pub end: End,
    /// Input position of the node, for node sinks.
    port: usize,
    /// Exact number of wire cells from the source, when timed.
    pub wires: Option<u32>,
    /// Wire cells used once routed.
    pub got: Option<u32>,
    last: Option<L>,
}

pub struct Net {
    pub name: String,
    pub src: Option<End>,
    pub sinks: Vec<Sink>,
    /// Links carrying the net: the link feeding the link's cell (None at the
    /// source) and the number of wire cells from the source up to the link.
    tree: HashMap<L, (Option<L>, u32)>,
}

pub struct Pnr {
    pub g: Grid,
    pub nodes: Vec<Node>,
    node_at: HashMap<P, NodeId>,
    pub nets: Vec<Net>,
    names: HashMap<String, NetId>,
    /// Cells the router must not use.
    pub keepout: HashSet<P>,
    /// Routing area (x0, y0, x1, y1), inclusive.
    pub area: (i32, i32, i32, i32),
    occ: HashMap<L, u32>,
    hist: HashMap<L, f32>,
    fixed: HashSet<L>,
    pres: f32,
    pub max_iters: usize,
    pub verbose: bool,
}

fn head(l: L) -> P {
    let (dx, dy) = step_of(l.1);
    (l.0.0 + dx, l.0.1 + dy)
}

fn dist(a: P, b: P) -> u32 {
    ((a.0 - b.0).abs() + (a.1 - b.1).abs()) as u32
}

impl Pnr {
    pub fn new(area: (i32, i32, i32, i32)) -> Self {
        Self {
            g: Grid::new(),
            nodes: Vec::new(),
            node_at: HashMap::default(),
            nets: Vec::new(),
            names: HashMap::default(),
            keepout: HashSet::default(),
            area,
            occ: HashMap::default(),
            hist: HashMap::default(),
            fixed: HashSet::default(),
            pres: 0.5,
            max_iters: 60,
            verbose: false,
        }
    }

    pub fn net(&mut self, name: &str) -> NetId {
        if let Some(&n) = self.names.get(name) {
            return n;
        }
        self.nets.push(Net {
            name: name.to_string(),
            src: None,
            sinks: Vec::new(),
            tree: HashMap::default(),
        });
        self.names.insert(name.to_string(), self.nets.len() - 1);
        self.nets.len() - 1
    }

    pub fn id(&self, name: &str) -> NetId {
        *self
            .names
            .get(name)
            .unwrap_or_else(|| panic!("no net {name}"))
    }

    fn set_src(&mut self, n: NetId, e: End) {
        assert!(
            self.nets[n].src.is_none(),
            "net {} has two drivers",
            self.nets[n].name
        );
        self.nets[n].src = Some(e);
    }

    /// Place a logic cell. `f` maps input values to output values.
    pub fn node(
        &mut self,
        at: P,
        tag: char,
        ins: &[&str],
        outs: &[&str],
        f: impl Fn(&[bool]) -> Vec<bool> + 'static,
    ) -> NodeId {
        assert!(ins.len() <= 4 && outs.len() <= 4);
        assert!(
            !self.g.used(at) && !self.node_at.contains_key(&at),
            "cell {at:?} taken"
        );
        let id = self.nodes.len();
        let ins: Vec<NetId> = ins.iter().map(|s| self.net(s)).collect();
        let outs: Vec<NetId> = outs.iter().map(|s| self.net(s)).collect();
        for &o in &outs {
            self.set_src(o, End::Node(id));
        }
        for (k, &i) in ins.iter().enumerate() {
            self.nets[i].sinks.push(Sink {
                end: End::Node(id),
                port: k,
                wires: None,
                got: None,
                last: None,
            });
        }
        self.nodes.push(Node {
            at,
            tag,
            in_dir: vec![None; ins.len()],
            out_dirs: vec![0; outs.len()],
            ins,
            outs,
            f: Box::new(f),
        });
        self.node_at.insert(at, id);
        id
    }

    /// A net driven by an existing cell toward `dir`.
    pub fn drive(&mut self, name: &str, at: P, dir: u8) -> NetId {
        let n = self.net(name);
        self.set_src(n, End::Pin(at, dir));
        n
    }

    /// A net read by an existing cell from `dir`.
    pub fn sink(&mut self, name: &str, at: P, dir: u8) -> NetId {
        let n = self.net(name);
        self.nets[n].sinks.push(Sink {
            end: End::Pin(at, dir),
            port: 0,
            wires: None,
            got: None,
            last: None,
        });
        n
    }

    /// Require an exact number of wire cells to the sink `end` of the net.
    pub fn timed(&mut self, name: &str, end: End, wires: u32) {
        let n = self.id(name);
        let s = self.nets[n]
            .sinks
            .iter_mut()
            .find(|s| s.end == end)
            .unwrap_or_else(|| panic!("net {name} has no sink {end:?}"));
        s.wires = Some(wires);
    }

    /// Wire cells from the source to a sink, once routed.
    pub fn wires_to(&self, name: &str, end: End) -> u32 {
        let n = self.id(name);
        self.nets[n]
            .sinks
            .iter()
            .find(|s| s.end == end)
            .and_then(|s| s.got)
            .unwrap_or_else(|| panic!("net {name} not routed to {end:?}"))
    }

    /// Fewest wire cells from the source to any sink.
    pub fn min_wires(&self, name: &str) -> u32 {
        let n = self.id(name);
        self.nets[n]
            .sinks
            .iter()
            .filter_map(|s| s.got)
            .min()
            .unwrap_or(0)
    }

    fn inside(&self, c: P) -> bool {
        let (x0, y0, x1, y1) = self.area;
        c.0 >= x0 && c.0 <= x1 && c.1 >= y0 && c.1 <= y1
    }

    /// Can a wire lane of a net sit in `c`?
    fn passable(&self, c: P) -> bool {
        self.inside(c) && !self.keepout.contains(&c)
    }

    fn src_cell(&self, net: NetId) -> P {
        match self.nets[net].src.expect("net without driver") {
            End::Pin(p, _) => p,
            End::Node(n) => self.nodes[n].at,
        }
    }

    fn end_cell(&self, e: End) -> P {
        match e {
            End::Pin(p, _) => p,
            End::Node(n) => self.nodes[n].at,
        }
    }

    /// Links held by arrays already in the grid: driven or read by them.
    fn compute_fixed(&mut self) {
        let mut f = HashSet::default();
        for (&c, cell) in &self.g.cells {
            for d in DIRS {
                if cell.outs & d != 0 {
                    f.insert((c, d));
                }
                if cell.ins & d != 0 {
                    let (dx, dy) = step_of(d);
                    f.insert(((c.0 + dx, c.1 + dy), opposite(d)));
                }
            }
        }
        self.fixed = f;
    }

    fn goal_link(&self, sink: &Sink) -> Option<L> {
        match sink.end {
            End::Pin(p, d) => {
                let (dx, dy) = step_of(d);
                Some(((p.0 + dx, p.1 + dy), opposite(d)))
            }
            End::Node(_) => None,
        }
    }

    fn accepts(&self, sink: &Sink, l: L) -> bool {
        match sink.end {
            End::Pin(..) => Some(l) == self.goal_link(sink),
            End::Node(n) => {
                if head(l) != self.nodes[n].at || self.fixed.contains(&l) {
                    return false;
                }
                // A net entering a node twice uses two directions; other
                // nets on the same link are a shared link.
                let d = opposite(l.1);
                let node = &self.nodes[n];
                let net = node.ins[sink.port];
                !node
                    .ins
                    .iter()
                    .zip(&node.in_dir)
                    .any(|(&i, &x)| i == net && x == Some(d))
            }
        }
    }

    fn link_cost(&self, l: L) -> f32 {
        let occ = *self.occ.get(&l).unwrap_or(&0) as f32;
        let h = *self.hist.get(&l).unwrap_or(&0.0);
        (1.0 + h) * (1.0 + self.pres * occ)
    }

    /// Can net `net` use link `l` as a wire link (its cell is a wire cell)?
    fn usable(&self, net: NetId, l: L, src: P) -> bool {
        l.0 != src
            && self.passable(l.0)
            && !self.fixed.contains(&l)
            && !self.nets[net].tree.contains_key(&l)
    }

    /// A pin goal link is held by its array but may end the path.
    fn goal_ok(&self, net: NetId, sink: &Sink, l: L) -> bool {
        Some(l) == self.goal_link(sink)
            && self.passable(l.0)
            && !self.nets[net].tree.contains_key(&l)
    }

    /// Start links: (link, parent, depth) from the source and the tree.
    fn starts(&self, net: NetId, sink: &Sink) -> Vec<(L, Option<L>, u32)> {
        let src = self.src_cell(net);
        let n = &self.nets[net];
        let mut v = Vec::new();
        match n.src.unwrap() {
            End::Pin(p, d) => {
                if !n.tree.contains_key(&(p, d)) {
                    v.push(((p, d), None, 0));
                }
            }
            End::Node(id) => {
                let at = self.nodes[id].at;
                for d in DIRS {
                    let l = (at, d);
                    let goal = Some(l) == self.goal_link(sink);
                    if !n.tree.contains_key(&l) && (!self.fixed.contains(&l) || goal) {
                        v.push((l, None, 0));
                    }
                }
            }
        }
        for (&l, &(_, depth)) in &n.tree {
            let h = head(l);
            for d in DIRS {
                let l2 = (h, d);
                if self.usable(net, l2, src) {
                    v.push((l2, Some(l), depth + 1));
                }
            }
        }
        v
    }

    /// Cheapest path to the sink; returns links (with parents) from a start.
    fn search(&self, net: NetId, sink: &Sink) -> Option<Vec<(L, Option<L>, u32)>> {
        let src = self.src_cell(net);
        let goal = self.end_cell(sink.end);
        let starts = self.starts(net, sink);
        // A tree link may already reach the sink (a pin goal on the tree).
        let mut best: HashMap<L, f32> = HashMap::default();
        let mut prev: HashMap<L, (Option<L>, u32)> = HashMap::default();
        let mut heap: BinaryHeap<(Reverse<u64>, L)> = BinaryHeap::new();
        let key = |c: f32| (c * 1024.0) as u64;
        for &(l, par, depth) in &starts {
            let c = self.link_cost(l);
            if best.get(&l).is_none_or(|&b| c < b) {
                best.insert(l, c);
                prev.insert(l, (par, depth));
                heap.push((Reverse(key(c + dist(head(l), goal) as f32)), l));
            }
        }
        while let Some((Reverse(_), l)) = heap.pop() {
            let c = best[&l];
            if self.accepts(sink, l) {
                let mut path = Vec::new();
                let mut cur = Some(l);
                while let Some(x) = cur {
                    if self.nets[net].tree.contains_key(&x) {
                        break;
                    }
                    let (par, depth) = prev[&x];
                    path.push((x, par, depth));
                    cur = par;
                }
                path.reverse();
                return Some(path);
            }
            let h = head(l);
            if !self.passable(h) || h == src {
                continue;
            }
            let depth = prev[&l].1;
            for d in DIRS {
                let l2 = (h, d);
                if !self.usable(net, l2, src) && !self.goal_ok(net, sink, l2) {
                    continue;
                }
                let c2 = c + self.link_cost(l2);
                if best.get(&l2).is_none_or(|&b| c2 < b) {
                    best.insert(l2, c2);
                    prev.insert(l2, (Some(l), depth + 1));
                    heap.push((Reverse(key(c2 + dist(head(l2), goal) as f32)), l2));
                }
            }
        }
        None
    }

    /// Cheapest path with exactly `k` wire cells.
    fn search_exact(&self, net: NetId, sink: &Sink, k: u32) -> Option<Vec<(L, Option<L>, u32)>> {
        let src = self.src_cell(net);
        let goal = self.end_cell(sink.end);
        type St = (L, u32);
        let mut best: HashMap<St, f32> = HashMap::default();
        let mut prev: HashMap<St, Option<St>> = HashMap::default();
        let mut tree_par: HashMap<St, Option<L>> = HashMap::default();
        let mut heap: BinaryHeap<(Reverse<u64>, L, u32)> = BinaryHeap::new();
        let key = |c: f32| (c * 1024.0) as u64;
        // Remaining wire cells needed from link l (depth) to the goal.
        let fits = |l: L, depth: u32| -> bool {
            let need = dist(head(l), goal);
            depth + need.saturating_sub(1) <= k
        };
        for (l, par, depth) in self.starts(net, sink) {
            if !fits(l, depth) {
                continue;
            }
            let st = (l, depth);
            let c = self.link_cost(l);
            if best.get(&st).is_none_or(|&b| c < b) {
                best.insert(st, c);
                prev.insert(st, None);
                tree_par.insert(st, par);
                heap.push((Reverse(key(c)), l, depth));
            }
        }
        let mut settled: HashSet<St> = HashSet::default();
        while let Some((Reverse(_), l, depth)) = heap.pop() {
            let st = (l, depth);
            if !settled.insert(st) {
                continue;
            }
            let c = best[&st];
            if depth == k && self.accepts(sink, l) {
                let mut path = Vec::new();
                let mut cur = Some(st);
                while let Some(s) = cur {
                    let par = match prev[&s] {
                        Some(p) => Some(p.0),
                        None => tree_par[&s],
                    };
                    path.push((s.0, par, s.1));
                    cur = prev[&s];
                }
                path.reverse();
                return Some(path);
            }
            if depth >= k {
                continue;
            }
            let h = head(l);
            if !self.passable(h) || h == src {
                continue;
            }
            for d in DIRS {
                let l2 = (h, d);
                if !(self.usable(net, l2, src) || self.goal_ok(net, sink, l2))
                    || !fits(l2, depth + 1)
                {
                    continue;
                }
                // The path must not use a link twice.
                let mut cur = Some(st);
                let mut seen = false;
                while let Some(s) = cur {
                    if s.0 == l2 {
                        seen = true;
                        break;
                    }
                    cur = prev[&s];
                }
                if seen {
                    continue;
                }
                let st2 = (l2, depth + 1);
                let c2 = c + self.link_cost(l2);
                if best.get(&st2).is_none_or(|&b| c2 < b) {
                    best.insert(st2, c2);
                    prev.insert(st2, Some(st));
                    heap.push((Reverse(key(c2)), l2, depth + 1));
                }
            }
        }
        None
    }

    fn add_occ(&mut self, l: L, by: i32) {
        if self.fixed.contains(&l) {
            return;
        }
        let e = self.occ.entry(l).or_insert(0);
        *e = (*e as i32 + by) as u32;
    }

    fn rip_up(&mut self, net: NetId) {
        let links: Vec<L> = self.nets[net].tree.keys().copied().collect();
        for l in links {
            self.add_occ(l, -1);
        }
        self.nets[net].tree.clear();
        for s in 0..self.nets[net].sinks.len() {
            let sink = &mut self.nets[net].sinks[s];
            sink.got = None;
            sink.last = None;
            if let End::Node(id) = sink.end {
                self.nodes[id].in_dir[sink.port] = None;
            }
        }
    }

    /// Route all sinks of a net; false when a sink has no path at all.
    fn route_one(&mut self, net: NetId) -> bool {
        let mut order: Vec<usize> = (0..self.nets[net].sinks.len()).collect();
        let src = self.src_cell(net);
        order.sort_by_key(|&s| {
            let sk = &self.nets[net].sinks[s];
            (
                sk.wires.is_none(),
                Reverse(sk.wires.unwrap_or(0)),
                dist(src, self.end_cell(sk.end)),
            )
        });
        let mut ok = true;
        for s in order {
            let sink = self.nets[net].sinks[s].clone();
            let path = match sink.wires {
                None => self.search(net, &sink),
                Some(k) => self.search_exact(net, &sink, k),
            };
            let Some(path) = path else {
                if self.verbose {
                    eprintln!("no path for {} -> {:?}", self.nets[net].name, sink.end);
                }
                ok = false;
                continue;
            };
            let mut last = None;
            for &(l, par, depth) in &path {
                self.nets[net].tree.insert(l, (par, depth));
                self.add_occ(l, 1);
                last = Some((l, depth));
            }
            let (l, depth) = match last {
                Some(x) => x,
                None => {
                    // Already reached through the tree (a pin goal).
                    let l = self.goal_link(&sink).unwrap();
                    (l, self.nets[net].tree[&l].1)
                }
            };
            let sk = &mut self.nets[net].sinks[s];
            sk.got = Some(depth);
            sk.last = Some(l);
            if let End::Node(id) = sk.end {
                self.nodes[id].in_dir[sk.port] = Some(opposite(l.1));
            }
        }
        ok
    }

    fn overused(&self) -> Vec<L> {
        self.occ
            .iter()
            .filter(|&(_, &c)| c > 1)
            .map(|(&l, _)| l)
            .collect()
    }

    /// Route every net, negotiating congestion; panics when it cannot.
    pub fn route_all(&mut self) {
        self.compute_fixed();
        let nets: Vec<NetId> = (0..self.nets.len())
            .filter(|&n| !self.nets[n].sinks.is_empty())
            .collect();
        // Timed nets first, then by fan-out.
        let mut order = nets.clone();
        order.sort_by_key(|&n| {
            let net = &self.nets[n];
            (
                net.sinks.iter().all(|s| s.wires.is_none()),
                Reverse(net.sinks.len()),
            )
        });
        self.pres = 0.5;
        for it in 0..self.max_iters {
            let over: HashSet<L> = self.overused().into_iter().collect();
            let mut failed = Vec::new();
            for &n in &order {
                let touches = it == 0 || self.nets[n].tree.keys().any(|l| over.contains(l));
                if !touches {
                    continue;
                }
                self.rip_up(n);
                if !self.route_one(n) {
                    failed.push(self.nets[n].name.clone());
                }
            }
            if !failed.is_empty() {
                eprintln!("{}", self.debug_view());
                panic!("no path at all for {failed:?}");
            }
            let over = self.overused();
            if self.verbose {
                eprintln!("iteration {it}: {} links shared", over.len());
            }
            if over.is_empty() {
                return;
            }
            for l in over {
                *self.hist.entry(l).or_insert(0.0) += 1.0;
            }
            self.pres *= 1.6;
        }
        let over = self.overused();
        let names: HashSet<String> = over
            .iter()
            .flat_map(|l| {
                self.nets
                    .iter()
                    .filter(|n| n.tree.contains_key(l))
                    .map(|n| n.name.clone())
                    .collect::<Vec<_>>()
            })
            .collect();
        eprintln!("{}", self.debug_view());
        for l in &over {
            let ns: Vec<&str> = self
                .nets
                .iter()
                .filter(|n| n.tree.contains_key(l))
                .map(|n| n.name.as_str())
                .collect();
            eprintln!("shared {l:?}: {ns:?}");
        }
        panic!(
            "routing did not converge: {} links shared by {names:?}",
            over.len()
        );
    }

    /// Write the routed wires and the nodes into the grid.
    pub fn compile(&mut self) {
        for net in &self.nets {
            for (&l, &(par, _)) in &net.tree {
                match par {
                    Some(p) => {
                        debug_assert_eq!(head(p), l.0);
                        self.g.route(l.0, opposite(p.1), l.1);
                    }
                    None => {
                        if let Some(End::Node(id)) = net.src {
                            let o = self.nodes[id]
                                .outs
                                .iter()
                                .position(|&x| x == self.names[&net.name])
                                .unwrap();
                            self.nodes[id].out_dirs[o] |= l.1;
                        }
                    }
                }
            }
        }
        for n in 0..self.nodes.len() {
            let node = &self.nodes[n];
            for (k, d) in node.in_dir.iter().enumerate() {
                assert!(
                    d.is_some(),
                    "input {} of node at {:?} unconnected",
                    self.nets[node.ins[k]].name,
                    node.at
                );
            }
            let dirs: Vec<u8> = node.in_dir.iter().map(|d| d.unwrap()).collect();
            let ins_mask = dirs.iter().fold(0, |a, d| a | d);
            for (o, &mask) in node.out_dirs.iter().enumerate() {
                for d in DIRS {
                    if mask & d == 0 {
                        continue;
                    }
                    let f = &node.f;
                    let mut table = [false; 16];
                    for (i, t) in table.iter_mut().enumerate() {
                        let vals: Vec<bool> = dirs.iter().map(|&dd| i as u8 & dd != 0).collect();
                        *t = f(&vals)[o];
                    }
                    self.g
                        .put(node.at, d, ins_mask, node.tag, move |i| table[i.0 as usize]);
                }
            }
        }
    }

    /// Grid view with nodes marked by their tags.
    pub fn debug_view(&self) -> String {
        let (x0, y0, x1, y1) = self.area;
        let mut s = String::new();
        for y in y0..=y1 {
            for x in x0..=x1 {
                let c = if let Some(&n) = self.node_at.get(&(x, y)) {
                    self.nodes[n].tag
                } else if let Some(c) = self.g.cells.get(&(x, y)) {
                    c.tag
                } else {
                    let k = self
                        .nets
                        .iter()
                        .filter(|n| DIRS.iter().any(|&d| n.tree.contains_key(&((x, y), d))))
                        .count();
                    match k {
                        0 => '.',
                        1 => '+',
                        _ => '#',
                    }
                };
                s.push(c);
            }
            s.push('\n');
        }
        s
    }

    pub fn net_name(&self, n: NetId) -> &str {
        &self.nets[n].name
    }
}
