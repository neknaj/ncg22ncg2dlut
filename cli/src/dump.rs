//! Board snapshot for `scripts/board_view.py`, enabled by `NCG_BOARD_DUMP=DIR`.
//!
//! `board.cells` holds one byte per cell, row-major: the number of directions
//! the LUT can drive HIGH (0..=4), plus 8 if the cell lies inside a tile.
//! `board.json` lists the dimensions and each tile rectangle.
//! `tiles.src` gives, per tile, the source gates (indices in the lowered
//! machine) that it computes, or for register tiles, that drive it.
use ncg22ncg2dlut_core::{
    Wire,
    feed::planar::board::{Board, Tile},
    split::Block,
};
use std::{fmt::Write as _, fs, path::PathBuf};

/// Directions that some input combination drives HIGH.
pub fn degree(lut: u64) -> usize {
    let v = lut | lut >> 32;
    let v = v | v >> 16;
    let v = v | v >> 8;
    ((v | v >> 4) & 15).count_ones() as usize
}

pub fn target() -> Option<PathBuf> {
    std::env::var_os("NCG_BOARD_DUMP")
        .filter(|v| !v.is_empty())
        .map(PathBuf::from)
}

/// Tiles before `logic` are split blocks in index order; the rest are
/// registers and clocked cells.
pub fn board(dir: &PathBuf, b: &Board, tiles: &[Tile], logic: usize) -> Result<(), String> {
    fs::create_dir_all(dir).map_err(|e| e.to_string())?;
    let mut cells: Vec<u8> = b.luts.iter().map(|&l| degree(l) as u8).collect();
    let mut json = format!(
        "{{\"width\":{},\"height\":{},\"period\":{},\"edges\":{},\"tiles\":[",
        b.width, b.height, b.period, b.edges
    );
    for (k, (t, &(x, y))) in tiles.iter().zip(&b.origins).enumerate() {
        let h = t.luts.len() / t.width;
        for row in y..y + h {
            for c in &mut cells[row * b.width + x..row * b.width + x + t.width] {
                *c |= 8;
            }
        }
        let name = if k < logic {
            format!("B{k}")
        } else {
            format!("R{}", k - logic)
        };
        let sep = if k == 0 { "" } else { "," };
        let _ = write!(
            json,
            "{sep}[\"{name}\",{x},{y},{},{h},{},{},{}]",
            t.width,
            t.ticks,
            t.inputs.len(),
            t.outputs.len()
        );
    }
    json += "]}\n";
    fs::write(dir.join("board.cells"), cells).map_err(|e| e.to_string())?;
    fs::write(dir.join("board.json"), json).map_err(|e| e.to_string())
}

/// One line per tile, in `board.json` order: source gate indices.
pub fn sources(
    dir: &std::path::Path,
    origins: &[usize],
    blocks: &[Block],
    tiles: &[Tile],
    logic: usize,
) -> Result<(), String> {
    let mut out = String::new();
    for (k, t) in tiles.iter().enumerate() {
        let gates: Vec<usize> = match blocks.get(k).filter(|_| k < logic) {
            Some(b) => b.gates.clone(),
            None => t
                .inputs
                .iter()
                .filter_map(|&(_, w)| match w {
                    Wire::Gate(i) => Some(i),
                    _ => None,
                })
                .collect(),
        };
        let line: Vec<String> = gates
            .iter()
            .filter_map(|&g| origins.get(g))
            .map(usize::to_string)
            .collect();
        out += &line.join(" ");
        out.push('\n');
    }
    fs::write(dir.join("tiles.src"), out).map_err(|e| e.to_string())
}
