# RV64IM CPU の照合手順

最初の目標は [起動用 Rust プログラム](https://github.com/neknaj/run_baremetal_rust_ncg2_cpu/tree/dc058cc6009d2bbdf73bc39ec3c34ef2b429db1a) の実行結果を NCG2D LUT 上で再現すること。以下は元の NCG2 で参照出力を取得する手順である。変換後の CPU の実行は未検証。

## 参照回路

Git と Rust 1.99.1 以降を用意し、新しい作業ディレクトリで次を実行する。CLI は `--ticks` に対応する版を使う。既存の checkout やインストール済みの CLI は変更しない。

```sh
git clone https://github.com/neknaj/run_baremetal_rust_ncg2_cpu.git cpu
git -C cpu checkout --detach dc058cc6009d2bbdf73bc39ec3c34ef2b429db1a
git clone https://github.com/neknaj/circuitgame2-cli.git cli-ref
git -C cli-ref checkout --detach 36eaa6b79a0ba0ebe6719c8f3b36078ea0b7159a
cargo build --manifest-path cli-ref/Cargo.toml --locked --release --bin ncg2
cd cpu
../cli-ref/target/release/ncg2 check --project firmware.toml
../cli-ref/target/release/ncg2 run --project firmware.toml --ticks 90000 > reference.txt
```

PowerShell では `Get-Content -Encoding UTF8 -Tail 1 reference.txt` で最終行を読む。Windows PowerShell 5.1 の場合は上のリダイレクトを `| Set-Content -Encoding UTF8 reference.txt` に置き換える。

`firmware.toml` に列挙された25ファイルをまとめて読み、`::rv64::firmware-demo` を展開する。入力はない。ROM は `circuit/firmware-rom.ncg2` に同梱されている。UART 転送や ELF の再生成は不要。

## 合格条件

[上流の期待値](https://github.com/neknaj/run_baremetal_rust_ncg2_cpu/blob/dc058cc6009d2bbdf73bc39ec3c34ef2b429db1a/README.md) に従い、元回路の tick 90000 で次の194ビットを確認する。各語の先頭が最下位ビットである。

| 出力位置（0始まり） | ポート | 期待値 |
|---|---|---|
| 0–63 | pc-offset | 0x64 |
| 64–127 | status | 1 |
| 128–191 | product | 0x0000_0005_0000_0003 |
| 192 | finished | 1 |
| 193 | stopped | 0 |

変換後は各出力に対応する境界位置とサンプリング時刻を記録し、リセット時から各 NCG2 tick に対応する出力列を参照出力と比較する。配線や同期のために追加した遅延は時刻の対応に含める。最終値だけが一致しても、途中のクロックや状態更新のずれは検出できない。

## UART ブートの結合試験

上流の `run_baremetal_rust_ncg2_cpu` のリビジョン `a765a2418d266c1ca26c754412ab25059faeb58c` を隣のディレクトリに置いた場合、次のコマンドで変換器の縮約後の同期 NOR 回路を実行できる。

```sh
cargo run --release --locked --example uart_boot -- ../run_baremetal_rust_ncg2_cpu/uart-boot.toml
```

`::rv64::uart-system` の入力は RX と観測アドレスの計65 bit、出力は PC、バスアドレス、読出しデータ、ready、error、commit、stopped、書込み許可の計197 bit である。試験中の観測アドレスは `0x10020` に固定する。

RX を16 tick High にした後、語数2と機械語2語を下位バイトから送信する。各バイトは 8N1、LSB first、16 NCG2 tick/bit とする。各語の送信後は ready の立上がりと立下がりを確認して次の語へ進む。

| NCG2 tick | 観測内容 |
|---:|---|
| 13,469 | 語数の ACK |
| 19,685 / 20,721 | 1語目を `0x10000` に書込み、ACK |
| 29,009 / 30,045 | 2語目を `0x10008` に書込み、ACK |
| 38,333 | アプリが `0x10020` に書込み |
| 38,475 | PC が `0x1000c`、観測値が42 |

この試験では Rust 側でラッチと RAM を同期更新する。物理配置後の検証では、NCG2 と NCG2DLUT の tick 対応に従って RX を駆動し、各観測時刻の公開出力197 bit を照合する。
