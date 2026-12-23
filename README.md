# inferno-stm32

[Inferno](https://github.com/teodly/inferno)（非公式の Dante 互換 AoIP 実装）を参考に、STM32H7 用に書き直したファームウェアです。NUCLEO-H753ZI が Dante ネットワークの端末になり、ROCK 5B と I2S でつながります。

```
Dante ネットワーク ⇔ Ethernet ⇔ NUCLEO-H753ZI ⇔ I2S (48 kHz) ⇔ ROCK 5B
```

> **状態: 実機では未確認です。** ビルドと、プロトコル部分の PC 上のテストだけが通っています。下の「最初の確認」の順に試してください。
>
> Audinate 社とは無関係で、承認も受けていません。Dante は同社の商標です。特許などの扱いは Inferno の README を読んでください。

## できること

- 送信 2ch、受信 2ch（48 kHz、24 bit、ユニキャスト）
- Dante Controller からの検出、ルーティング、チャンネル名の変更、レベル表示、クロック状態の表示
- PTPv1 のスレーブとマスター（MAC のハードウェアタイムスタンプを使用）
- I2S のクロックを PTP に合わせるので、リサンプリングなし
- チャンネル名とルーティングをフラッシュに保存

対応していないもの:

- マルチキャストフロー、48 kHz 以外、AES67 / PTPv2、Dante Controller からの機器名の変更
- 自分の送信チャンネルを自分で受信すること

## クロックマスター

起動後に他の PTPv1 マスターが見つからなければ、数秒でこの機器がマスターになります。他にもマスターになれる機器があるときは、PTPv1 の規則でどちらかが選ばれます。

- 常時動いている Dante 機器があれば、Dante Controller でそれを優先マスター（Preferred Leader）にしてください。この機器は代役になります。
- この機器を優先マスターにするには、`src/ptp.rs` の `PRIORITY_1` を 128 未満にします。
- マスターにしないときは、同じファイルの `SLAVE_ONLY` を `true` にします。

マスターのときに再起動すると時刻が 0 から始まり、他の機器の音が一度途切れます。

## 配線

STM32 が I2S のマスターです。どちらも 3.3 V なので直結できます。**先に両方の電源を切ってください。**

| 信号 | NUCLEO-H753ZI | 向き | ROCK 5B（40 ピン） |
|---|---|---|---|
| ビットクロック | PE5 (SAI1_SCK_A) | → | 12 (I2S2_SCLK_M1) |
| LRCK | PE4 (SAI1_FS_A) | → | 35 (I2S2_LRCK_M1) |
| Dante → ROCK | PE6 (SAI1_SD_A) | → | 38 (I2S2_SDI_M1) |
| ROCK → Dante | PE3 (SAI1_SD_B) | ← | 40 (I2S2_SDO_M1) |
| GND | GND | – | 34 または 39 |

Nucleo の PE3〜PE6 は Zio コネクタ CN9 にあるはずですが、ピン位置は確認できていません。基板の印字か UM2407 の表で確かめてください。ビットクロックは 3.072 MHz なので、線は 10 cm 程度までにし、GND を並走させます。

形式は標準の I2S、1 フレーム 64 クロック、32 bit スロットの上位 24 bit が有効です。

## ビルドと書き込み

PTP には [statime のフォーク](https://github.com/makoto-tsudo/statime)（`feature/ptpv1-master` ブランチ）の `statime-stm32h7` を使います。`Cargo.toml` で特定のリビジョンに固定してあり、ビルド時に自動で取得されます。

```powershell
cargo test-core
```

```powershell
cargo run --release
```

`cargo run` は probe-rs で書き込み、ログを表示します。IP アドレスは DHCP で取得し、35 秒応答がなければ 169.254.x.y になります。固定するときはビルド時に指定します。

```powershell
$env:INFERNO_IP = "192.168.1.50/24"; cargo run --release
```

LED:

| LED | 意味 |
|---|---|
| LD1 緑 | 点滅: IP アドレス待ち、点灯: 取得済み |
| LD2 黄 | PTP に同期している、または自分がマスター |
| LD3 赤 | 直前 0.5 秒に、再生に間に合わない受信パケットがあった |

## ROCK 5B の設定

`rock5b/stm32-i2s2.dts` は I2S2 をクロックスレーブにするオーバーレイです。ラベル名はメインラインの Linux で確認しました。Radxa のカーネルでは未確認です。

```sh
dtc -@ -I dts -O dtb -o stm32-i2s2.dtbo stm32-i2s2.dts
```

Radxa OS なら `rsetup` の Overlays から追加できます。再起動して `aplay -l` にカード `stm32` が出れば読み込めています。出ないときは、カーネルの `CONFIG_SND_SIMPLE_CARD` と `CONFIG_SND_SOC_SPDIF` を確認してください。

```sh
# ROCK → Dante
speaker-test -D hw:CARD=stm32,DEV=0 -c 2 -r 48000 -F S32_LE -t sine
# Dante → ROCK
arecord -D hw:CARD=stm32,DEV=1 -c 2 -r 48000 -f S32_LE test.wav
```

クロックは STM32 から来ます。STM32 が動いていないと、再生も録音も始まらずエラーになります。

## 最初の確認

1. ROCK をつながずに書き込み、ログに MAC と IP アドレスが出ること。
2. Dante Controller に `inferno-h7-xxxxxx` が出ること。
3. 他の PTPv1 マスターがある状態で、ログに `PTP locked` と `I2S synchronised with PTP` が出ること。その後ほぼ 10 秒ごとに出る `clock:` 行で、`phase` が数 µs に収まり、`PTP` と `I2S` の ppm がほぼ同じ値になること。
4. オシロスコープで PE4 が 48 kHz、PE5 が 3.072 MHz であること。
5. PE6 と PE3 を直結し、Dante で送った音が戻ってくること。
6. 他のマスターを止めると、ログに `PTP: this device is the clock master` が出ること。Dante Controller のクロック表示で、他の機器がこの機器に同期すること。
7. ROCK 5B をつなぐこと。

## 構成

| 場所 | 内容 |
|---|---|
| `dante-core/` | ハードウェアに依存しない部分: ARC、CMC、フロー制御、mDNS、情報通知、音声パケット、サーボ、保存形式 |
| `src/net.rs` | Ethernet と IP スタックの準備 |
| `src/ptp.rs` | `statime-stm32h7` による PTPv1（スレーブ、マスター）の設定と、同期状態の判定 |
| `src/audio.rs` | SAI1 と DMA、PLL3 の微調整、メディアクロック |
| `src/flows.rs` | 音声の送受信 |
| `src/control.rs` | Dante Controller などへの応答、mDNS、ルーティングの実行 |
| `src/storage.rs` | 設定の保存（フラッシュ末尾 256 KB） |

I2S の DMA バッファ（各方向 4096 フレーム）がそのままジッタバッファです。受信した音は、タイムスタンプに受信レイテンシを足した時刻の位置へ直接書き込みます。レイテンシは 10 ms（`dante-core/src/device.rs` の `LATENCY_NS`）で、送信側がそれより長い値を求めればその値になります。

embassy の PTP 対応はまだリリースされていないので、開発版の特定のリビジョンを使っています。`statime-stm32h7` と同じリビジョンでなければならないため、更新するときは `Cargo.toml` の `statime-stm32h7` とすべての embassy を一緒に変えてください。

## ライセンス

Inferno と同じ GPL-3.0-or-later または AGPL-3.0-or-later です（`LICENSE`）。`dante-core` のパケット形式は Inferno（Copyright (C) 2023-2025 Teodor Woźniak）からの移植です。
