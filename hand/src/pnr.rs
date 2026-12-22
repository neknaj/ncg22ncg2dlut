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
    /// Most wire cells allowed, for an untimed sink.
    pub max: Option<u32>,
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
            max_iters: 200,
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
                max: None,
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
            max: None,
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

    /// Steps from every reachable cell to `q`, around cells whose links are
    /// all held by arrays.
    pub fn steps_to(&mut self, q: P) -> std::collections::HashMap<P, u32> {
        self.compute_fixed();
        let blocked = |s: &Self, c: P| -> bool {
            let outs = DIRS.iter().filter(|&&d| s.fixed.contains(&(c, d))).count();
            outs == 4 || !s.passable(c)
        };
        let mut d: std::collections::HashMap<P, u32> = std::collections::HashMap::new();
        let mut q2 = std::collections::VecDeque::new();
        d.insert(q, 0);
        q2.push_back(q);
        while let Some(c) = q2.pop_front() {
            let k = d[&c];
            for dir in DIRS {
                let n = head((c, dir));
                if d.contains_key(&n) || (blocked(self, n) && !self.inside_pinrow(n)) {
                    continue;
                }
                d.insert(n, k + 1);
                q2.push_back(n);
            }
        }
        d
    }

    /// Pin cells just outside the area still count as reachable sources.
    fn inside_pinrow(&self, c: P) -> bool {
        let (x0, y0, x1, y1) = self.area;
        c.0 >= x0 - 1 && c.0 <= x1 + 1 && c.1 >= y0 - 1 && c.1 <= y1 + 1 && !self.inside(c)
    }

    /// The last wire cell a path uses before reaching `end`.
    pub(crate) fn wire_target(&self, end: End) -> P {
        match end {
            End::Pin(p, d) => {
                let (dx, dy) = step_of(d);
                (p.0 + dx, p.1 + dy)
            }
            End::Node(_) => self.end_cell(end),
        }
    }

    /// Fewest wire cells from cell `a` to `end`, using `steps` from
    /// `wire_target(end)`.
    pub(crate) fn wire_need(a: P, end: End, target: P, steps: &std::collections::HashMap<P, u32>) -> Option<i64> {
        let k = *steps.get(&a)? as i64;
        let d = dist(a, target) as i64;
        Some(match end {
            End::Pin(..) => k.max(d),
            End::Node(_) => k.max(d).saturating_sub(1),
        })
    }

    /// Set a timed sink to the shortest wire count its cells allow plus
    /// `slack` (even), and return it.
    pub fn timed_auto(&mut self, name: &str, end: End, slack: u32) -> u32 {
        assert!(slack % 2 == 0, "slack keeps parity");
        let n = self.id(name);
        let a = self.src_cell(n);
        let target = self.wire_target(end);
        if matches!(end, End::Pin(..)) && !self.passable(target) {
            panic!("{name}: pin target {target:?} is blocked");
        }
        let restore = self.keepout.remove(&a);
        let steps = self.steps_to(target);
        if restore {
            self.keepout.insert(a);
        }
        let need = Self::wire_need(a, end, target, &steps)
            .unwrap_or_else(|| panic!("{name}: {a:?} cannot reach {end:?}"));
        let w = need as u32 + slack;
        self.timed(name, end, w);
        w
    }

    /// The nearest free cell to `c` with at least three free neighbours.
    pub fn free_near(&self, c: P) -> P {
        let free = |q: P| {
            self.inside(q)
                && !self.keepout.contains(&q)
                && !self.g.used(q)
                && !self.node_at.contains_key(&q)
        };
        for r in 1i32..60 {
            for dx in -r..=r {
                let dy = r - dx.abs();
                for q in [(c.0 + dx, c.1 + dy), (c.0 + dx, c.1 - dy)] {
                    if free(q) && DIRS.iter().filter(|&&d| free(head((q, d)))).count() >= 3 {
                        return q;
                    }
                }
            }
        }
        panic!("no free cell near {c:?}")
    }

    /// Cell of a net's source.
    pub fn src_pos(&self, name: &str) -> P {
        self.src_cell(self.id(name))
    }

    /// Cell of an end.
    pub fn end_pos(&self, e: End) -> P {
        self.end_cell(e)
    }

    /// A direction in which node `node` drives net `net`, after compile.
    pub fn out_dir(&self, node: NodeId, net: &str) -> u8 {
        let n = self.id(net);
        let k = self.nodes[node]
            .outs
            .iter()
            .position(|&x| x == n)
            .expect("not an output");
        let m = self.nodes[node].out_dirs[k];
        assert!(m != 0, "net {net} leaves node {node} nowhere");
        m & m.wrapping_neg()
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
    pub fn compute_fixed(&mut self) {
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
            && !self.node_at.contains_key(&l.0)
            && !self.fixed.contains(&l)
            && !self.nets[net].tree.contains_key(&l)
    }

    /// A pin goal link is held by its array but may end the path.
    fn goal_ok(&self, net: NetId, sink: &Sink, l: L) -> bool {
        Some(l) == self.goal_link(sink)
            && self.passable(l.0)
            && !self.node_at.contains_key(&l.0)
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

    fn goal_map(&mut self, sink: &Sink) -> std::collections::HashMap<P, u32> {
        let target = self.wire_target(sink.end);
        self.steps_to(target)
    }

    fn goal_h(map: &std::collections::HashMap<P, u32>, c: P, target: P) -> f32 {
        map.get(&c).copied().unwrap_or_else(|| dist(c, target)) as f32
    }

    /// Cheapest path to the sink; returns links (with parents) from a start.
    fn search(
        &self,
        net: NetId,
        sink: &Sink,
        map: &std::collections::HashMap<P, u32>,
    ) -> Option<Vec<(L, Option<L>, u32)>> {
        let src = self.src_cell(net);
        let target = self.wire_target(sink.end);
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
                heap.push((Reverse(key(c + Self::goal_h(map, l.0, target))), l));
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
                    heap.push((Reverse(key(c2 + Self::goal_h(map, l2.0, target))), l2));
                }
            }
        }
        None
    }

    /// Find a simple path of exactly `k` wire cells when `k` is much longer
    /// than the shortest path: DFS with a distance-map guide.
    fn search_long(
        &self,
        net: NetId,
        sink: &Sink,
        k: u32,
        map: &std::collections::HashMap<P, u32>,
    ) -> Option<Vec<(L, Option<L>, u32)>> {
        let src = self.src_cell(net);
        let target = self.wire_target(sink.end);
        let node_at = match sink.end {
            End::Node(n) => Some(self.nodes[n].at),
            End::Pin(..) => None,
        };
        let starts = self.starts(net, sink);
        let mut path: Vec<(L, Option<L>, u32)> = Vec::new();
        let mut links: HashSet<L> = HashSet::default();
        let mut cells: HashSet<P> = HashSet::default();

        fn go(
            pnr: &Pnr,
            net: NetId,
            sink: &Sink,
            src: P,
            target: P,
            node_at: Option<P>,
            k: u32,
            map: &std::collections::HashMap<P, u32>,
            l: L,
            depth: u32,
            path: &mut Vec<(L, Option<L>, u32)>,
            links: &mut HashSet<L>,
            cells: &mut HashSet<P>,
        ) -> bool {
            if depth == k && pnr.accepts(sink, l) {
                return true;
            }
            if depth >= k {
                return false;
            }
            let h = head(l);
            if !pnr.passable(h) || h == src {
                return false;
            }
            let mut cand: Vec<(L, u32)> = Vec::new();
            for d in DIRS {
                let l2 = (h, d);
                if !(pnr.usable(net, l2, src) || pnr.goal_ok(net, sink, l2)) {
                    continue;
                }
                if links.contains(&l2) || cells.contains(&l2.0) {
                    continue;
                }
                if let Some(n) = node_at {
                    if l2.0 == n {
                        continue;
                    }
                }
                let cell = l2.0;
                let need = match sink.end {
                    End::Pin(..) => {
                        if cell == target {
                            if Some(l2) != pnr.goal_link(sink) || depth + 1 != k {
                                continue;
                            }
                            0
                        } else {
                            match map.get(&cell) {
                                Some(&d) => d as i64,
                                None => continue,
                            }
                        }
                    }
                    End::Node(_) => match map.get(&cell) {
                        Some(&d) => d.saturating_sub(1) as i64,
                        None => continue,
                    },
                };
                if (depth + 1) as i64 + need > k as i64 {
                    continue;
                }
                if ((k as i64 - (depth + 1) as i64 - need) & 1) != 0 {
                    continue;
                }
                cand.push((l2, need as u32));
            }
            // Spend spare length by moving away or sideways; once the length
            // is used up, head straight for the goal.
            cand.sort_by_key(|&(l2, need)| {
                let spare = k as i64 - (depth + 1) as i64 - need as i64;
                let dist_here = map.get(&l2.0).copied().unwrap_or(u32::MAX) as i64;
                if spare > 0 { -dist_here } else { dist_here }
            });
            for (l2, _) in cand {
                links.insert(l2);
                cells.insert(l2.0);
                path.push((l2, Some(l), depth + 1));
                if go(
                    pnr, net, sink, src, target, node_at, k, map, l2, depth + 1, path, links, cells,
                ) {
                    return true;
                }
                path.pop();
                cells.remove(&l2.0);
                links.remove(&l2);
            }
            false
        }

        for (l, par, depth) in starts {
            links.clear();
            cells.clear();
            path.clear();
            links.insert(l);
            cells.insert(l.0);
            path.push((l, par, depth));
            if go(
                self, net, sink, src, target, node_at, k, map, l, depth, &mut path, &mut links,
                &mut cells,
            ) {
                return Some(path);
            }
        }
        None
    }

    /// Cheapest path with exactly `k` wire cells.
    fn search_exact(
        &self,
        net: NetId,
        sink: &Sink,
        k: u32,
        map: &std::collections::HashMap<P, u32>,
    ) -> Option<Vec<(L, Option<L>, u32)>> {
        self.search_len(net, sink, k, true, map)
    }

    /// Cheapest path with exactly k wire cells, or at most k when not exact.
    fn search_len(
        &self,
        net: NetId,
        sink: &Sink,
        k: u32,
        exact: bool,
        map: &std::collections::HashMap<P, u32>,
    ) -> Option<Vec<(L, Option<L>, u32)>> {
        let src = self.src_cell(net);
        let goal = self.end_cell(sink.end);
        let target = self.wire_target(sink.end);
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
                heap.push((Reverse(key(c + Self::goal_h(map, l.0, target))), l, depth));
            }
        }
        let mut settled: HashSet<St> = HashSet::default();
        // Bounded search: a link already settled at no greater depth, at no
        // greater cost, dominates.
        let mut shallowest: HashMap<L, u32> = HashMap::default();
        while let Some((Reverse(_), l, depth)) = heap.pop() {
            let st = (l, depth);
            if !settled.insert(st) {
                continue;
            }
            if !exact {
                if shallowest.get(&l).is_some_and(|&d| d <= depth) {
                    continue;
                }
                shallowest.insert(l, depth);
            }
            let c = best[&st];
            if (depth == k || !exact) && self.accepts(sink, l) {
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
                    heap.push((Reverse(key(c2 + Self::goal_h(map, l2.0, target))), l2, depth + 1));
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

    /// Route all sinks of a net; false when a sink has no path at all. Sink
    /// orders are tried in turn: longest timed first, then least slack first.
    fn route_one(&mut self, net: NetId) -> bool {
        let src = self.src_cell(net);
        let n = self.nets[net].sinks.len();
        let mut a: Vec<usize> = (0..n).collect();
        a.sort_by_key(|&s| {
            let sk = &self.nets[net].sinks[s];
            (
                sk.wires.is_none(),
                Reverse(sk.wires.unwrap_or(0)),
                dist(src, self.end_cell(sk.end)),
            )
        });
        let mut b: Vec<usize> = (0..n).collect();
        b.sort_by_key(|&s| {
            let sk = &self.nets[net].sinks[s];
            let d = dist(src, self.end_cell(sk.end)) as i64;
            (sk.wires.is_none(), sk.wires.map_or(0, |k| k as i64 - d), d)
        });
        let verbose = self.verbose;
        self.verbose = false;
        let ok = self.route_order(net, &a) || {
            self.rip_up(net);
            self.route_order(net, &b)
        };
        self.verbose = verbose;
        if !ok && verbose {
            self.rip_up(net);
            self.route_order(net, &a);
        }
        ok
    }

    fn route_order(&mut self, net: NetId, order: &[usize]) -> bool {
        let order = order.to_vec();
        let mut ok = true;
        for s in order {
            let sink = self.nets[net].sinks[s].clone();
            let map = self.goal_map(&sink);
            let long = match sink.wires {
                Some(k) => {
                    let src = self.src_cell(net);
                    let base = map
                        .get(&src)
                        .or_else(|| {
                            self.starts(net, &sink)
                                .iter()
                                .find_map(|&(l, _, _)| map.get(&l.0).or_else(|| map.get(&head(l))))
                        })
                        .copied()
                        .unwrap_or(0) as i64;
                    k as i64 - base > 32
                }
                None => false,
            };
            let path = match (sink.wires, sink.max) {
                (None, None) => self.search(net, &sink, &map),
                (None, Some(m)) => self
                    .search(net, &sink, &map)
                    .filter(|p| p.last().is_none_or(|x| x.2 <= m))
                    .or_else(|| self.search_len(net, &sink, m, false, &map)),
                (Some(k), _) if long => self.search_long(net, &sink, k, &map),
                (Some(k), _) => self.search_exact(net, &sink, k, &map),
            };
            let Some(path) = path else {
                if self.verbose {
                    eprintln!(
                        "no path for {} -> {:?} ({:?} -> {:?}, wires {:?})",
                        self.nets[net].name,
                        sink.end,
                        self.src_cell(net),
                        self.end_cell(sink.end),
                        sink.wires
                    );
                    if let Some(k) = sink.wires {
                        let alt: Vec<u32> = (1..12)
                            .map(|i| k + 2 * i)
                            .filter(|&k2| self.search_exact(net, &sink, k2, &map).is_some())
                            .collect();
                        eprintln!("  longer lengths that work: {alt:?}");
                    }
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
        let iters = std::env::var("PNR_ITERS")
            .ok()
            .and_then(|v| v.parse().ok())
            .unwrap_or(self.max_iters);
        // When few links stay shared, also reroute the nets around them, in a
        // radius that grows while the count does not fall.
        let (mut best, mut stall) = (usize::MAX, 0usize);
        for it in 0..iters {
            let over: HashSet<L> = self.overused().into_iter().collect();
            let radius = if over.len() <= 12 && stall >= 4 {
                (2 + 2 * (stall / 4) as i32).min(12)
            } else {
                0
            };
            let near = |l: &L| {
                over.iter()
                    .any(|o| (o.0.0 - l.0.0).abs() + (o.0.1 - l.0.1).abs() <= radius)
            };
            let mut failed = Vec::new();
            for &n in &order {
                let touches = it == 0
                    || self.nets[n]
                        .tree
                        .keys()
                        .any(|l| over.contains(l) || (radius > 0 && near(l)));
                if !touches {
                    continue;
                }
                self.rip_up(n);
                if !self.route_one(n) {
                    failed.push(self.nets[n].name.clone());
                }
            }
            if !failed.is_empty() {
                let view = self.debug_view();
                if let Ok(f) = std::env::var("PNR_DUMP") {
                    std::fs::write(f, &view).unwrap();
                } else {
                    eprintln!("{view}");
                }
                panic!("no path at all for {failed:?} (iteration {it})");
            }
            let over = self.overused();
            if self.verbose {
                eprintln!("iteration {it}: {} links shared", over.len());
            }
            if over.is_empty() {
                return;
            }
            if over.len() < best {
                (best, stall) = (over.len(), 0);
            } else {
                stall += 1;
            }
            for l in over {
                *self.hist.entry(l).or_insert(0.0) += 1.0;
            }
            self.pres = (self.pres * 1.6).min(16.0);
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
        if let Ok(f) = std::env::var("PNR_DUMP") {
            std::fs::write(f, self.debug_view()).unwrap();
        }
        panic!(
            "routing did not converge: {} links shared by {names:?}",
            over.len()
        );
    }

    /// A hash of the routing problem: nets, ends, wire counts, nodes and the
    /// fixed cells. A saved routing applies only to the same problem.
    pub fn fingerprint(&self) -> u64 {
        use std::hash::{Hash, Hasher};
        let mut h = std::hash::DefaultHasher::new();
        self.area.hash(&mut h);
        for n in &self.nets {
            n.name.hash(&mut h);
            format!("{:?}", n.src).hash(&mut h);
            for s in &n.sinks {
                format!("{:?} {} {:?} {:?}", s.end, s.port, s.wires, s.max).hash(&mut h);
            }
        }
        for n in &self.nodes {
            (n.at, n.tag, &n.ins, &n.outs).hash(&mut h);
        }
        let mut cells: Vec<(P, u8, char)> = self
            .g
            .cells
            .iter()
            .map(|(&p, c)| (p, c.outs, c.tag))
            .collect();
        cells.sort();
        cells.hash(&mut h);
        h.finish()
    }

    /// Bound the wire count of every untimed sink of a net.
    pub fn bound(&mut self, name: &str, max: u32) {
        let n = self.id(name);
        for s in &mut self.nets[n].sinks {
            if s.wires.is_none() {
                s.max = Some(max);
            }
        }
    }

    /// Each routed sink of a net: its end, the link entering it and its wire
    /// count.
    pub fn sink_links(&self, name: &str) -> Vec<(End, L, u32)> {
        let n = self.id(name);
        self.nets[n]
            .sinks
            .iter()
            .filter_map(|s| Some((s.end, s.last?, s.got?)))
            .collect()
    }

    /// All links in a net's routed tree.
    pub fn tree_links(&self, name: &str) -> Vec<L> {
        let n = self.id(name);
        self.nets[n].tree.keys().cloned().collect()
    }

    /// Save the routed trees.
    pub fn save_routes(&self, path: &str) {
        use std::fmt::Write;
        let mut s = format!("{}\n", self.fingerprint());
        for (i, n) in self.nets.iter().enumerate() {
            for (&l, &(par, d)) in &n.tree {
                let (px, py, pd) = par.map_or((0, 0, 0), |p| (p.0.0, p.0.1, p.1));
                writeln!(
                    s,
                    "t {i} {} {} {} {} {px} {py} {pd} {d}",
                    l.0.0,
                    l.0.1,
                    l.1,
                    u8::from(par.is_some())
                )
                .unwrap();
            }
            for (k, sk) in n.sinks.iter().enumerate() {
                if let (Some(g), Some(l)) = (sk.got, sk.last) {
                    writeln!(s, "s {i} {k} {g} {} {} {}", l.0.0, l.0.1, l.1).unwrap();
                }
            }
        }
        std::fs::write(path, s).unwrap();
    }

    /// Restore saved trees if they were made for this problem.
    pub fn load_routes(&mut self, path: &str) -> bool {
        let Ok(text) = std::fs::read_to_string(path) else {
            return false;
        };
        let mut lines = text.lines();
        if lines.next().and_then(|l| l.parse::<u64>().ok()) != Some(self.fingerprint()) {
            return false;
        }
        for line in lines {
            let v: Vec<i64> = line[2..].split(' ').map(|x| x.parse().unwrap()).collect();
            let n = v[0] as usize;
            if line.starts_with('t') {
                let l = ((v[1] as i32, v[2] as i32), v[3] as u8);
                let par = (v[4] == 1).then_some(((v[5] as i32, v[6] as i32), v[7] as u8));
                self.nets[n].tree.insert(l, (par, v[8] as u32));
            } else {
                let k = v[1] as usize;
                let l = ((v[3] as i32, v[4] as i32), v[5] as u8);
                let sk = &mut self.nets[n].sinks[k];
                sk.got = Some(v[2] as u32);
                sk.last = Some(l);
                if let End::Node(id) = sk.end {
                    let port = sk.port;
                    self.nodes[id].in_dir[port] = Some(opposite(l.1));
                }
            }
        }
        true
    }

    /// Load the trees and sink endpoints from a route file, ignoring the
    /// fingerprint, for nets and sinks that still exist in this problem.
    pub fn seed_routes(&mut self, path: &str) -> bool {
        let Ok(text) = std::fs::read_to_string(path) else {
            return false;
        };
        let mut lines = text.lines();
        lines.next();
        for line in lines {
            if line.len() < 3 || !line.starts_with("t ") && !line.starts_with("s ") {
                continue;
            }
            let v: Vec<i64> = line[2..].split(' ').map(|x| x.parse().unwrap()).collect();
            let n = v[0] as usize;
            if n >= self.nets.len() {
                continue;
            }
            if line.starts_with('t') {
                let l = ((v[1] as i32, v[2] as i32), v[3] as u8);
                let par = (v[4] == 1).then_some(((v[5] as i32, v[6] as i32), v[7] as u8));
                self.nets[n].tree.insert(l, (par, v[8] as u32));
            } else {
                let k = v[1] as usize;
                if k >= self.nets[n].sinks.len() {
                    continue;
                }
                let l = ((v[3] as i32, v[4] as i32), v[5] as u8);
                let sk = &mut self.nets[n].sinks[k];
                sk.got = Some(v[2] as u32);
                sk.last = Some(l);
                if let End::Node(id) = sk.end {
                    let port = sk.port;
                    self.nodes[id].in_dir[port] = Some(opposite(l.1));
                }
            }
        }
        true
    }

    /// Seed from an older routing, route only the sinks it does not cover,
    /// then negotiate any shared links among the affected nets.
    pub fn route_seeded(&mut self, seed: &str) -> bool {
        self.compute_fixed();
        if !self.seed_routes(seed) {
            return false;
        }
        self.occ.clear();
        for n in 0..self.nets.len() {
            let links: Vec<L> = self.nets[n].tree.keys().copied().collect();
            for l in links {
                self.add_occ(l, 1);
            }
        }
        let iters = std::env::var("PNR_ITERS")
            .ok()
            .and_then(|v| v.parse().ok())
            .unwrap_or(self.max_iters);
        for n in 0..self.nets.len() {
            let missing: Vec<usize> = self.nets[n]
                .sinks
                .iter()
                .enumerate()
                .filter(|(_, s)| s.got.is_none())
                .map(|(k, _)| k)
                .collect();
            if missing.is_empty() {
                continue;
            }
            if !self.route_order(n, &missing) {
                return false;
            }
        }
        self.pres = 0.5;
        self.hist.clear();
        for it in 0..iters {
            let over = self.overused();
            if over.is_empty() {
                eprintln!("seeded routing converged at iteration {it}");
                return true;
            }
            if self.verbose {
                eprintln!("seed iteration {it}: {} links shared", over.len());
            }
            let over_set: HashSet<L> = over.iter().copied().collect();
            let cand: Vec<NetId> = (0..self.nets.len())
                .filter(|&n| {
                    !self.nets[n].sinks.is_empty()
                        && self.nets[n].tree.keys().any(|l| over_set.contains(l))
                })
                .collect();
            for l in &over {
                *self.hist.entry(*l).or_insert(0.0) += 1.0;
            }
            self.pres = (self.pres * 1.6).min(16.0);
            for n in cand {
                self.rip_up(n);
                if !self.route_one(n) {
                    return false;
                }
            }
        }
        let ok = self.overused().is_empty();
        if ok {
            eprintln!("seeded routing converged");
        }
        ok
    }

    /// Route, or reuse a routing saved at `cache` for the same problem, or
    /// seed from `PNR_SEED` when the problem grew a few new sinks.
    pub fn route_cached_seeded(&mut self, cache: &str) {
        if self.load_routes(cache) {
            return;
        }
        if let Ok(seed) = std::env::var("PNR_SEED") {
            self.verbose = true;
            if self.route_seeded(&seed) {
                self.save_routes(cache);
                return;
            }
            eprintln!("seeded routing failed; routing from scratch");
        }
        self.route_all();
        self.save_routes(cache);
    }

    /// Route, or reuse a routing saved at `cache` for the same problem.
    pub fn route_cached(&mut self, cache: &str) {
        if self.load_routes(cache) {
            return;
        }
        self.route_all();
        self.save_routes(cache);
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
