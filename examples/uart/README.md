# UART profile experiment

The CLI reads the entry point from the selected [profile.NAME] table.
Set NCG_PAIRED=1 for the bidirectional RAM layout search with --system.
The source paths in profiles.toml refer to the sibling run_baremetal_rust_ncg2_cpu checkout.
Run from the converter workspace with a fresh output directory.

```sh
cargo run --release --bin ncg22ncg2dlut -- --profile release --join 16 --split 128 examples/uart/profiles.toml target/uart-board
```

The default and debug entries expose all probe pins. The release wrapper drives
the probe address low and exposes RX, ready, error, commit and stopped.
The commit output reports CPU status. The commit input below clocks the physical registers.

## Host interface

ports.txt lists the north inputs and south outputs with zero-based x offsets.
External ports come first. RAMs follow in storage order, with read data on
the north edge and address, write data and enable on the south edge.
When registers are present the final two north pins are sample and commit.

Hold inputs and previous RAM responses stable for the full period. Pulse each
clock high for two ticks starting at its listed offset. Observe settled outputs
at sample, before updating storage. Stage all RAM transactions in parallel at
sample using SerialArray::staged_cycle and each device's actual phase.
Buffer read responses until the next period. The timing bound assumes a host
adapter with zero conversion overhead. RAM grids and clock generation remain
external to board.ncg2dlut.

The compiler checks each combinational tile against held test vectors and
traces routed LUT projections back to their drivers. Whole-machine trace
equivalence and UART boot require separate execution tests.

## Standalone placement experiment

```sh
cargo run --release --bin ncg22ncg2dlut -- --profile release --system --join 16 --split 128 examples/uart/profiles.toml target/system-04
python examples/uart/view.py target/system-04 target/alu-view/CPU-04
cargo run --release -p ncg22ncg2dlut-cli --example events -- target/system-04/system.ncg2dlut 18 547768 3
```

The last command benchmarks three periods with RX high. The pin and period are
specific to CPU-04. Check ports.txt for each build. System coordinates use the
board's x offsets plus left. Observe after the specified number of ticks from
each period boundary. Load only locally generated files into the experimental
benchmark. It assumes 64-byte headers and at most 65536 distinct LUTs including zero.

system.ncg2dlut embeds its own sample, write and commit clock, parallel latch
banks and buffered read responses. The standalone SerialArray files belong to
the separate host-driven board experiment. The viewer shows physical blocks,
register chunks and direct signal dependencies. The block IDs refer to split
netlist regions, which may cross source function boundaries.

CPU-04 fails the startup check. In instruction-window the initial seed passes
through two NOR stages before the issue latch samples it. Settling the entire
cone per observation discards this pulse. Preserve the source tick history at
storage inputs before using this backend for firmware execution.

## Clocked NOR reference with circulating RAM (CPU-06)

```sh
cargo run --release --bin ncg22ncg2dlut -- --profile release --clocked 64 examples/uart/profiles.toml target/clocked-03
python examples/uart/view.py target/clocked-03 target/alu-view/CPU-06
```

Each retained NOR samples the previous state on a two-tick pulse and publishes
its result at commit. At period boundaries apply RX at the north pin specified
by north_x[0] plus left. Read the four south pins at observe, with the same
offset. The first observation corresponds to the initial state.

The system file includes 64 parallel bit lanes per bank. Each lane has an
Euler circuit of twice the bank word count. Two adjacent positions carry the
same bit for the two phases of the clocked datapath. A shared pulse takes a
round trip of 2^(j+1) ticks for each set low address bit j. The high bits
select the bank. All banks capture their previous word on that pulse, with
unselected responses masked to zero. Commit publishes the merged result.
The clock period is divisible by all circulation periods.

The separate ram-*.ncg2dlut files are serial alternatives for board.ncg2dlut.
The system uses the integrated parallel rings. The viewer labels clocked
NORs as N and register chunks as R. Coordinates are zero-based.

## Placement experiments

Set `NCG_BOARD_GAP=12` to try recursive bisection and directed-edge
routing before the trunk router. The gap is measured in cells. Each cut
combines the actual dimensions of its children. The router can cross empty
cells inside a child and protects its declared ports. It checks every
nonconstant connection against the emitted LUTs. The CLI allows up to eight routing
passes and compares successful candidates by area, period and edge count
in that order. Check the local routing
result on stderr before attributing an area change to this experiment.

The following links identify the optimization used at each stage.

| Stage | Application |
| --- | --- |
| [01](https://github.com/neknaj/ncg22ncg2dlut/wiki/Optimization-01) | Reduce the netlist before splitting. The trunk router shares tracks over disjoint intervals. |
| [02](https://github.com/neknaj/ncg22ncg2dlut/wiki/Optimization-02) | The board usage line reports occupied cells and active directions alongside area and timing. |
| [03](https://github.com/neknaj/ncg22ncg2dlut/wiki/Optimization-03) | Parallel circulating RAM uses address-dependent delay and a phase-aligned clock. |
| [04](https://github.com/neknaj/ncg22ncg2dlut/wiki/Optimization-04) | The integrated system uses banked parallel lanes. Serial burst arrays are separate alternatives with a different interface. |
| [05](https://github.com/neknaj/ncg22ncg2dlut/wiki/Optimization-05) | Block placement tries compact arithmetic and shared data paths. The usage histogram counts directions capable of HIGH over all 16 inputs. |
| [06](https://github.com/neknaj/ncg22ncg2dlut/wiki/Optimization-06) | Planar mapping tries fusing selection into logic before routing. |

Each histogram lists cells with 0 through 4 active directions. Inside and
outside refer to child rectangles. Transit counts previously empty cells
inside them used by the parent. These counts cover the CPU board alone.
