#!/usr/bin/env bash
# One PDCA step: build, place the UART CPU, record metrics, compare.
#
#   scripts/bench.sh [-m NOTE] [--view] [-- EXTRA CLI ARGS]
#
# --view also writes target/bench/board.html (board image, tile rectangles,
# row/column use) and prints how the area splits into tiles, wires and empty,
# and target/bench/regions.{svg,html}: which CPU unit each region computes.
#
# Main metric: board area (W x H) of the CPU without RAM, empty cells
# included. Goal: 100,000. Results append to .bench/history.tsv.
# Env: CPU_DIR (default ../run_baremetal_rust_ncg2_cpu), COLUMNS_JOIN (16),
#      SPLIT (128), NCG_BOARD_GAP, NCG_PAIRED, NCG_BLOCK_CACHE
#      (default target/block-cache; set empty to disable),
#      CARGO_PROFILE (default fast-release; set release for full opt).
set -euo pipefail
cd "$(dirname "$0")/.."
note="" view=""
while [[ $# -gt 0 ]]; do
  case $1 in
    -m) note=$2; shift 2 ;;
    --view) view=1; shift ;;
    --) shift; break ;;
    *) echo "unknown arg: $1" >&2; exit 2 ;;
  esac
done
GOAL=100000
cpu=$(realpath "${CPU_DIR:-../run_baremetal_rust_ncg2_cpu}")
[[ -f $cpu/circuit/uart-system.ncg2 ]] || {
  echo "missing CPU sources at $cpu (clone run_baremetal_rust_ncg2_cpu @ a765a24)" >&2; exit 1; }
mkdir -p .bench target/bench
prof=target/bench/profiles.toml
sed -e "s#\"\(\.\./\)*circuitgame2/run_baremetal_rust_ncg2_cpu/#\"$cpu/#" \
    -e "s#\"release.ncg2\"#\"$PWD/examples/uart/release.ncg2\"#" \
    examples/uart/profiles.toml > "$prof"

profile=${CARGO_PROFILE:-fast-release}
cargo build --profile "$profile" --locked --quiet --bin ncg22ncg2dlut ${view:+--example provenance}
export NCG_BLOCK_CACHE=${NCG_BLOCK_CACHE-target/block-cache}
out=target/bench/last.out err=target/bench/last.err
if [[ -n $view ]]; then export NCG_BOARD_DUMP=target/bench/board; else unset NCG_BOARD_DUMP; fi
start=$(date +%s.%N)
if ! "./target/$profile/ncg22ncg2dlut" --profile release --system \
    --join "${COLUMNS_JOIN:-16}" --split "${SPLIT:-128}" "$@" "$prof" >"$out" 2>"$err"; then
  echo "run failed; see $err" >&2; tail -5 "$err" >&2; exit 1
fi
wall=$(echo "$(date +%s.%N) - $start" | bc)

field() { grep -oP "$1" "$out" | head -1; }
bw=$(field '^board \K\d+(?=x)') bh=$(field '^board \d+x\K\d+')
[[ -n $bw ]] || { echo "no board line in $out" >&2; exit 1; }
area=$((bw * bh))
period=$(field '^board .* period=\K\d+')
edges=$(field '^board .* edges=\K\d+')
cells=$(field '^settled blocks=.* cells=\K\d+')
latch=$(field 'latch_cells=\K\d+')
occupied=$(grep -oP '^usage .* cells=\K\d+' "$out" || true)
hits=$(grep -oP 'block cache \K\d+/\d+' "$err" || echo "-")
rev=$(git rev-parse --short HEAD)$(git diff --quiet HEAD -- core cli || echo "+dirty")

hist=.bench/history.tsv
[[ -f $hist ]] || printf 'date\trev\tboard\tarea\tperiod\tedges\tblock_cells\tlatch_cells\toccupied\twall_s\tcache\tnote\n' >"$hist"
prev=$(tail -n +2 "$hist" | tail -1 | cut -f4)
best=$(tail -n +2 "$hist" | cut -f4 | sort -n | head -1)
printf '%s\t%s\t%sx%s\t%s\t%s\t%s\t%s\t%s\t%s\t%.1f\t%s\t%s\n' \
  "$(date '+%F %T')" "$rev" "$bw" "$bh" "$area" "$period" "$edges" "$cells" "$latch" \
  "${occupied:--}" "$wall" "$hits" "$note" >>"$hist"

delta() { [[ -n $2 ]] && awk -v a="$1" -v b="$2" 'BEGIN{printf "%+.2f%%", (a-b)*100/b}' || echo "n/a"; }
printf 'board %sx%s area=%s (goal %s, x%.1f to go)  period=%s  wall=%.1fs cache=%s\n' \
  "$bw" "$bh" "$area" "$GOAL" "$(echo "$area / $GOAL" | bc -l)" "$period" "$wall" "$hits"
echo "  vs prev: $(delta "$area" "$prev")   vs best: $(delta "$area" "$best")   ($hist)"
if [[ -n $view ]]; then
  python3 scripts/board_view.py target/bench/board target/bench/board.html
  "./target/$profile/examples/provenance" "$prof" release >target/bench/board/units.tsv
  python3 scripts/region_view.py target/bench/board target/bench/regions.svg target/bench/regions.html
  echo "  open: $PWD/target/bench/board.html"
  echo "        $PWD/target/bench/regions.html"
fi
