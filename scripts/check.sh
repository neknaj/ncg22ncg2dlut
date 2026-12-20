#!/usr/bin/env bash
# Fast local test loop: nextest runs all test binaries in parallel, and
# opt-level 1 cuts the slowest debug tests (arrays: ~20 s -> ~2 s).
# Uses its own target dir so it never invalidates the default debug build.
#   scripts/check.sh [NEXTEST ARGS...]   e.g. scripts/check.sh -E 'binary(arrays)'
set -euo pipefail
cd "$(dirname "$0")/.."
export CARGO_TARGET_DIR=${CARGO_TARGET_DIR:-target/fast} CARGO_PROFILE_DEV_OPT_LEVEL=1
if cargo nextest --version >/dev/null 2>&1; then
  cargo nextest run --locked --workspace --status-level fail --final-status-level slow "$@"
else
  cargo test --locked --workspace -q "$@"
fi
