//! Byte encoding of a finished layout, for caching placements between runs.
use super::{Planar, Port, Side};
use alloc::vec::Vec;

struct Reader<'a>(&'a [u8]);
impl Reader<'_> {
    fn u64(&mut self) -> Option<u64> {
        let (head, rest) = self.0.split_first_chunk::<8>()?;
        self.0 = rest;
        Some(u64::from_le_bytes(*head))
    }
    fn usize(&mut self) -> Option<usize> {
        usize::try_from(self.u64()?).ok()
    }
    fn list<T>(&mut self, mut item: impl FnMut(&mut Self) -> Option<T>) -> Option<Vec<T>> {
        let n = self.usize()?;
        // Each item takes at least one word.
        if n > self.0.len() / 8 {
            return None;
        }
        (0..n).map(|_| item(self)).collect()
    }
    fn port(&mut self) -> Option<Port> {
        let side = match self.u64()? {
            0 => Side::North,
            1 => Side::East,
            2 => Side::South,
            3 => Side::West,
            _ => return None,
        };
        Some(Port {
            side,
            offset: self.usize()?,
        })
    }
}

impl Planar {
    /// Encode every field, including internal pin delays.
    pub fn to_bytes(&self) -> Vec<u8> {
        let mut out = Vec::new();
        let mut put = |v: u64| out.extend_from_slice(&v.to_le_bytes());
        put(self.width.into());
        put(self.height.into());
        put(self.ticks);
        for ports in [&self.inputs, &self.outputs] {
            put(ports.len() as u64);
            for p in ports {
                put(p.side as u64);
                put(p.offset as u64);
            }
        }
        put(self.luts.len() as u64);
        self.luts.iter().for_each(|&v| put(v));
        put(self.regions.len() as u64);
        self.regions.iter().flatten().for_each(|&v| put(v as u64));
        put(self.logic.len() as u64);
        self.logic.iter().for_each(|&v| put(v as u64));
        put(self.crossings.len() as u64);
        self.crossings
            .iter()
            .flatten()
            .flatten()
            .for_each(|&v| put(v as u64));
        put(self.traffic.len() as u64);
        self.traffic.iter().flatten().for_each(|&v| put(v as u64));
        self.fanout_edges.iter().for_each(|&v| put(v as u64));
        put(self.edges as u64);
        put(self.delays.len() as u64);
        self.delays.iter().for_each(|&v| put(v));
        out
    }

    /// Inverse of [`Planar::to_bytes`]. Rejects truncated or trailing data.
    pub fn from_bytes(bytes: &[u8]) -> Option<Self> {
        let mut r = Reader(bytes);
        let width = u32::try_from(r.u64()?).ok()?;
        let height = u32::try_from(r.u64()?).ok()?;
        let ticks = r.u64()?;
        let inputs = r.list(Reader::port)?;
        let outputs = r.list(Reader::port)?;
        let luts = r.list(Reader::u64)?;
        let regions =
            r.list(|r| Some([r.usize()?, r.usize()?, r.usize()?, r.usize()?, r.usize()?]))?;
        let logic = r.list(Reader::usize)?;
        let crossings = r.list(|r| {
            let mut c = [[0; 2]; 4];
            for v in c.iter_mut().flatten() {
                *v = r.usize()?;
            }
            Some(c)
        })?;
        let traffic = r.list(|r| Some([r.usize()?, r.usize()?]))?;
        let fanout_edges = [r.usize()?, r.usize()?, r.usize()?];
        let edges = r.usize()?;
        let delays = r.list(Reader::u64)?;
        if !r.0.is_empty() || luts.len() != width as usize * height as usize {
            return None;
        }
        Some(Self {
            width,
            height,
            ticks,
            inputs,
            outputs,
            luts,
            regions,
            logic,
            crossings,
            traffic,
            fanout_edges,
            edges,
            delays,
        })
    }
}
