# AGENTS.md

## Build & Test Tooling

`circuitgame2-core` requires Rust `1.99.1` or newer. When the default toolchain is older, pass `+1.99.1` explicitly.

Use `cargo` and `forge` (`0xtlt/forge`, installed at `~/.forge/bin/forge` when available) selectively based on what you are running:

### 1. Type-check, dev build, and tests -> use `cargo`

Do **not** use `forge` for `check`, debug `build`, or `test` loops: `forge`'s wrapper/cache-verification overhead makes incremental `core` edits slower than plain `cargo`.

- Type-check:
  ```sh
  cargo +1.99.1 check --locked --workspace
  ```
- Debug build:
  ```sh
  cargo +1.99.1 build --locked --workspace
  ```
- Fast local test loop (recommended; uses `nextest` + `opt-level=1` in `target/fast`):
  ```sh
  scripts/check.sh
  ```
- Full workspace tests / CI-equivalent checks (`fmt`, `clippy`, cross-targets):
  ```sh
  cargo +1.99.1 fmt --all -- --check
  cargo +1.99.1 clippy --locked --workspace --all-targets -- -D warnings
  cargo +1.99.1 test --locked --workspace
  ```

### 2. Fast iteration on optimized builds (`fast-release`) -> use `FORGE_TURBO=true forge`

For the edit-build-run loop on the optimized binary, prefer the `fast-release` profile (`opt-level = 2`, `codegen-units = 256`, `incremental = true`) with `FORGE_TURBO=true`:

```sh
FORGE_TURBO=true CARGO_TARGET_DIR=target/forge forge +1.99.1 build --profile fast-release --locked --bin ncg22ncg2dlut
```

If `forge` is not installed (or when running `scripts/bench.sh` directly), fall back to `cargo`:

```sh
cargo +1.99.1 build --profile fast-release --locked --bin ncg22ncg2dlut
scripts/bench.sh
```

### 3. Full optimization (`release`) -> use `FORGE_TURBO=true forge` (or `cargo` for LLVM parity)

When full optimization speed is needed (e.g., final area/runtime benchmark):

```sh
FORGE_TURBO=true CARGO_TARGET_DIR=target/forge forge +1.99.1 build --release --locked --bin ncg22ncg2dlut
```

Or with standard Cargo/LLVM:

```sh
CARGO_PROFILE=release scripts/bench.sh
```

### Target directory & linker conventions

- **Keep `target/` separate**: Always pass `CARGO_TARGET_DIR=target/forge` when invoking `forge` so it does not invalidate standard `cargo` artifacts in `target/`.
- **Keep `mold` local**: Do not commit `-fuse-ld=mold` into `.cargo/config.toml` in this repo (`.github/workflows/check.yml` runs on `ubuntu-latest` without `mold`). Configure fast linkers in `~/.cargo/config.toml` instead.
