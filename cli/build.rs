//! Fingerprint the core sources that block placement depends on. The board
//! router (`feed/planar/board*`) is excluded so router experiments can reuse
//! cached block layouts. See `src/cache.rs`.
use std::{fs, path::Path};

fn walk(dir: &Path, out: &mut Vec<std::path::PathBuf>) {
    for e in fs::read_dir(dir).expect("read core/src").flatten() {
        let p = e.path();
        if p.is_dir() {
            walk(&p, out);
        } else {
            out.push(p);
        }
    }
}

fn main() {
    let core = Path::new(env!("CARGO_MANIFEST_DIR")).join("../core");
    let src = core.join("src");
    println!("cargo::rerun-if-changed={}", src.display());
    println!(
        "cargo::rerun-if-changed={}",
        core.join("Cargo.toml").display()
    );
    let board = src.join("feed/planar/board");
    let mut files = Vec::new();
    walk(&src, &mut files);
    files.retain(|p| !p.starts_with(&board) && *p != board.with_extension("rs"));
    files.push(core.join("Cargo.toml"));
    files.sort();
    let mut h = 0xcbf2_9ce4_8422_2325u64;
    for p in &files {
        let rel = p
            .strip_prefix(&core)
            .unwrap()
            .to_string_lossy()
            .into_owned();
        for b in rel
            .bytes()
            .chain([0])
            .chain(fs::read(p).expect("read source"))
        {
            h = (h ^ u64::from(b)).wrapping_mul(0x0000_0100_0000_01b3);
        }
    }
    println!("cargo::rustc-env=NCG_PLACE_FINGERPRINT={h:016x}");
}
