fn main() {
    let h = ncg2dlut_hand::dptest::build(7);
    println!("{}", h.p.g.ascii());
    let (x0, y0, x1, y1) = h.p.g.bounds();
    println!(
        "cells {} bounds {}x{}",
        h.p.g.cells.len(),
        x1 - x0 + 1,
        y1 - y0 + 1
    );
}
