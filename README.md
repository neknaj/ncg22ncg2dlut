# ncg22ncg2dlut

Neknaj Circuit Game 2 to Neknaj Circuit Game 2D LUT

[NCG2](https://github.com/neknaj/circuitgame2) のソースを [NCG2DLUT](https://github.com/neknaj/ncg2dlut_spec) 形式 0.1.0 に変換する。core は no_std + alloc で、CLI がファイル入出力と NCG2 公式コンパイラとの接続を担当する。最終目標と検証条件は [CPU.md](CPU.md) に記した。

## 実行

Rust 1.99.1 と Git を使用する。出力先を省略すると配置とタイミングだけを表示する。既存ファイルは上書きしない。

```sh
cargo run --locked -- examples/feedback.toml
cargo run --locked -- --block 2 examples/feedback.toml feedback.ncg2dlut
cargo test --locked --workspace
cargo build --locked -p ncg22ncg2dlut-core --target thumbv6m-none-eabi
cargo build --locked --target wasm32-wasip2
```

プロジェクトの sources は TOML ファイルからの相対パス、entry は名前空間を含む関数名またはモジュール名。出力ファイルは LUT と寸法のみを持つ。CLI が表示する入出力の対応と周期も記録しておく。

## 観測契約

変換ごとに正整数 m, n と入出力変換を固定する。任意の入力列 u と k ≥ 0 について次を要求する。

```text
decode(observe_LUT(run_LUT(encode(u), k·n))) = observe_NCG2(run_NCG2(u, k·m))
```

入力変換は各ブロックの m フレームだけを使う。出力はブロック最後の入力のもとで更新を終えた値とする。初期状態は全 LOW。時刻 0 のゲート出力は LOW、直結された定数と入力は元の出力配線から復号する。初期値の取得には元のネットリストの Layout::initial_output が必要になる。比較対象は外部ポートであり、途中の信号や内部状態の一致は要求しない。m > 1 の場合、ブロック途中の出力は観測できない。既定値は m = 1。

## 配置と入出力

座標は左上から1始まり。使わない外部入力は LOW に固定する。

- 小規模な func は全入力を列挙し、最大4出力を1セルにまとめる。1評価に1 tick を使う。
- 小規模な module は到達可能状態を列挙し、各入力ブロックの最終出力と遷移先の同値類によって分割を精密化する。探索上限は NOR 8個、状態圧縮後は最大4状態。入力ブロックのビット数と出力数がそれぞれ状態ビット数と合わせて4以下なら採用する。状態が不要なら n = 1、必要なら反射セルで保持し n = 2 とする。
- 上記の論理セルは右上。入力・出力それぞれ上、右、下、左の順に割り当てる。入力は古いフレームから順に各フレームのポートを並べて n tick 保持する。例の feedback は --block 2 で上と右に連続する2入力を与え、2 tick 後に上から q を読む。
- 加算器は func の入力が A, B, 任意の Cin、出力が和のみ、和と Cout、または Cout と和の順で各語が下位ビット先頭の場合に認識する。1セルに収まらない2〜64ビット幅、NOR 4096個以下が対象。各桁の和と桁上がりを局所真理値表で照合する。8ビット以下では全入力の列挙も試す。一致した場合に [共有例](https://neknaj.github.io/ncg2dlut_web/#c=z.eJzzc3Y3cvEJDWEQYGAAYUYGCBCA0seDd7pmnYrZ4sCAHTQ0eHh4eBw54uDg4BAYGBhIbz4AqPE2cQ) の配置にする。左辺の奇数行に A、偶数行に B、上辺に Cin を与える。幅 b に対し 2b + 1 tick 後、左辺奇数行から和、下辺から Cout を読む。元の出力順は CLI の output_order で確認する。Cin が省略された場合は上辺を LOW に固定する。
- トポロジカル順の組合せ回路は、専用配置に該当しない場合に [Feed](core/src/feed.rs) を使用する。左辺の先頭 I 行に入力を与え、CLI が示す n tick 保持し、outputs=west の行から出力を順に読む。全入力を変更する場合も同じ n tick で安定する。
- Feed は共通の NOR を共有し、未使用ゲートを除去する。2本の信号から計算できる部分回路を真理値表に変換し、2信号が合流するセルで評価する。探索候補は各ゲートで最大16組とする。反転は信号の取出し時に行い、単独で使う OR を最大4項まで合成する。縦配線は最後の取出し行から次の信号が共用する。出力の安定時刻は各経路の水平・垂直伝搬時間から求める。
- 同期配置は左辺の先頭 I 行が入力、I + 2G + 1 行目以降が出力（G は NOR 数）。全周期で入力を保持し、上辺1列目は周期内の0始まりの pulse_start とその次の tick だけ HIGH にする。module は1周期で1 tick、同期配置にフォールバックした func は CLI が示す周期数だけ入力を維持する。

記憶素子を含むプロジェクトでは接続情報と規模だけを取得する。ラッチと RAM を含む回路の単独出力、1 GiB を超えるファイル出力は未対応。観測契約の検証には差動テストを使用しており、全回路を対象とする形式証明は未実施。

## License

[MIT](LICENSE) © 2026 neknaj

## 循環メモリ

[縦横積層型循環メモリ](Memory.md) に単体回路の生成手順と入出力のタイミングを記載した。
