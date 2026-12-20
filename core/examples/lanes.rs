//! Experiment: a row computes one residue class of a fixed-offset operation.
//! The truth table index is local + 2 * remote + 4 * control.
use ncg22ncg2dlut_core::binary;
use std::io::Write;

fn grid(lanes: u32, stages: &[(u32, u8)]) -> Vec<u64> {
    let mut cells = Vec::new();
    for &(distance, table) in stages {
        assert!((1..=lanes).contains(&distance));
        for row in 0..distance {
            for x in 0..lanes + 2 {
                let mut lut = 0u64;
                for i in 0..16u32 {
                    let up = i & 1;
                    let right = (i >> 1) & 1;
                    let left = i >> 3;
                    let out = if x == 0 {
                        // Broadcast one control across the whole stage.
                        (if row == 0 { left } else { up }) * 6
                    } else if x == lanes + 1 {
                        up * 12
                    } else if (x - 1) % distance == row {
                        let value = (u32::from(table) >> (up + 2 * right + 4 * left)) & 1;
                        left * 2 + value * 4 + up * 8
                    } else {
                        left * 2 + up * 4 + right * 8
                    };
                    lut |= u64::from(out) << (4 * i);
                }
                cells.push(lut);
            }
        }
    }
    cells
}
fn main() {
    let stages: Vec<_> = (0..6).map(|k| (1 << k, 0xca)).collect();
    let cells = grid(64, &stages);
    let mut file =
        std::fs::File::create_new(std::env::args_os().nth(1).expect("output file")).unwrap();
    binary::write_with(
        66,
        63,
        |x, y| cells[(y * 66 + x) as usize],
        |bytes| file.write_all(bytes),
    )
    .unwrap();
}
