# NCG2DLUT 上の RV64 CPU とイベント駆動シミュレータ

`hand-cpu` ブランチの CPU は 213 × 123 セルで構成する。CPU の主記憶と汎用レジスタファイルはホストが提供する。ホストは CPU の端子からバス要求を復元し、RAM、レジスタファイル、UART 送信回路へ振り分ける。

## 前置記法の処理系を実行する

[初期コンパイラと VM](https://github.com/neknaj/run_baremetal_rust_ncg2_cpu/tree/cc6d350bee9954b3a8ab03d2aaa6d0f3d5e30248/prefix) を Rust 1.99.1 でビルドする。次の例では両リポジトリを同じ親ディレクトリに配置する。ファームウェアのビルドには rust-src と llvm-tools-preview を使用する。

```sh
# ncg22ncg2dlut のルートで実行する。
git clone https://github.com/neknaj/run_baremetal_rust_ncg2_cpu.git ../prefix-guest
git -C ../prefix-guest checkout --detach cc6d350bee9954b3a8ab03d2aaa6d0f3d5e30248
(
    cd ../prefix-guest
    host=$(rustc +1.99.1 -vV | sed -n 's/^host: //p')
    RUSTC_BOOTSTRAP=1 CARGO_TARGET_DIR=target/prefix cargo +1.99.1 build \
        --locked --release -Z build-std=core --manifest-path prefix/Cargo.toml \
        --target riscv64im-unknown-none-elf
    "$(rustc +1.99.1 --print sysroot)/lib/rustlib/$host/bin/rust-objcopy" \
        -O binary target/prefix/riscv64im-unknown-none-elf/release/prefix target/prefix.bin
)
guest=../prefix-guest
cargo run --release --locked -p ncg2dlut-hand --example prefix_uart -- \
    "$guest/target/prefix.bin" "$guest/prefix/square.prefix" 25
cargo run --release --locked -p ncg2dlut-hand --example prefix_uart -- \
    "$guest/target/prefix.bin" "$guest/prefix/stdio.prefix" 66 A target/stdio.8n1
```

初回の実行で配置配線を計算する。以降は `target/cpu_routes.txt` を再利用する。既存のキャッシュを使用する場合は `CPU_ROUTE_CACHE` にパスを指定する。

引数の順序はファームウェア、ソース、期待する整数、任意の入力文字列、任意の波形出力先である。検証器は整数の十進表記と末尾の LF を照合する。波形ファイルは1サンプルを1バイトの 0 または 1 とし、各フレームの160サンプルを順に連結する。フレーム間のアイドル時間は `Outcome.frames` の開始 tick の差から求められる。

| ソース | 標準入力 | 標準出力 | ブート開始から停止までの tick 数 |
|---|---|---|---:|
| square.prefix | 空 | `25\n` | 604,910,096 |
| stdio.prefix | `A` | `66\n` | 505,710,096 |

ブート ROM は UART 経由でファームウェアとソースを RAM へ転送する。起動後は CPU 上の処理系がソースをコンパイルし、RAM 上の命令列を実行する。標準入力は受信語の下位1バイト、標準出力は `0x200018` への SD の下位1バイトを使用する。終了状態は RAM の `0x21000` に格納する。

### UART 送信

[送信回路](src/uart_tx.rs) は独立した 73 × 1 セルのモジュールである。ホストがバス要求から8ビットのデータと2 tick 幅の開始パルスを入力する。データの各端子を8セル間隔で配置し、往復の伝搬時間差で16 tick/bit の信号を生成する。末端の8セルは2 tick 間隔のパルスを重ね、ビット幅を16 tick にする。送信開始は要求の2 tick 後。8N1 の波形を LSB から復号する。

送信回路から CPU への帰還はなく、ホストは各送信要求に対応するフレームを独立に計算できる。CPU と送信回路の間の物理配線はホストのバスアダプタが担う。マイクロ命令 ROM は同一の順序付き分岐先を共有し、296語中281語を使用する。

## イベント駆動による更新

[実装](src/grid/events.rs) は各 LUT の出力方向ごとに16通りの入力を調べる。入力をそのまま転送する出力は上流の出力と遅延の組で表す。同じセルに含まれる他の論理演算は個別に保持する。初期状態は全出力 Low とする。

- 信号が変化すると、各接続先の入力ビットを反転するイベントを、経路長に応じた tick のスロットに登録する。
- 同一 tick の反転をすべて適用し、対象の LUT を各1回評価する。出力変化は次の tick から有効となる。
- 配線上の任意の位置の出力を観測するため、最大遅延が64 tick 以下の出力には直近のビット履歴を、長い経路には変化時刻の列を保持する。
- 純粋なコピーだけで構成された閉路は初期値を維持する。制御付きの循環経路では制御 LUT が信号源となる。

## 検証

[Lean 4 の証明](proofs/Events.lean) は NCG2DLUT の回路仕様を直接 import する。`equivalent` は、前回入力と今回入力の XOR を適用し、入力に変化がないセルの評価を省く抽象機械について、任意の初期状態と有限入力列で `Module.TraceEquivalent` が成立することを示す。`delay` は初期 Low の回路で、コピー出力を d 段経由した信号が最初の d tick は Low、その後は信号源の d tick 前の値と一致することを示す。

[Verus の検証](proofs/events.rs) は [Rust と共有する式](src/grid/kernels.rs) を対象とする。64 bit 履歴の各ビットの更新、2の累乗長のリング内で異なる遅延を区別する添字、反転適用後の下位4ビットとキュー登録フラグを検証する。

経路抽出、イベントキュー全体、長い経路の履歴管理と Lean モデルの対応は差動試験で検査する。幅 1、2、63、64、65、131 の試験回路で同期実装 `Sim::step` と全セルの各出力を600 tick にわたり照合する。CPU の結合試験では命令モデル、マイクロ命令モデル、セル実行を比較する。

```sh
# リポジトリのルート。Lean 4.36.0、Verus 0.2026.10.04.426d8b0。
git clone https://github.com/neknaj/ncg2dlut_spec.git ../event-spec
git -C ../event-spec checkout --detach 5775beac9017bc58bde53ee49bc121a7581e204c
proof="$PWD/hand/proofs/Events.lean"
(cd ../event-spec && lake build NCG2DLUT.Circuit && lake env lean "$proof")
verus --no-cheating --crate-type lib hand/proofs/events.rs
cargo test --release --locked -p ncg2dlut-hand --tests
cargo test --release --locked -p ncg2dlut-hand --test cpu -- --ignored
```
