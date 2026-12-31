# mavlink2-autonomy

[English](README.md)

ドローンのライブ映像から人を見つけ、そのうちの 1 人を追って機体を動かします。機体とのやりとりは標準の MAVLink 2 だけです。

**状態: 作り始めです。実機を動かしたことはまだありません。**

| 機体 | 操縦を試した相手 | 実機 |
|---|---|---|
| DJI Mini 4 Pro ([dji-mini4pro-mavlink2](https://github.com/yuiseki/dji-mini4pro-mavlink2) 経由) | 橋渡し側の「作り物の機体」 | 動かせるが、まだ試していない |
| PX4 1.18.0 のマルチコプター | PX4 自身のシミュレーター (SIH) | **断る** |
| ArduPilot Copter 4.7.3 | ArduPilot 自身のシミュレーター (SITL) | **断る** |
| その他 | なし | **断る** |

人の検出は、Mini 4 Pro の実際の飛行の録画で試しました。シミュレーターにはカメラがないので、そこで追う人は作り物です。

速度の指令は、どの機体でも同じ標準メッセージです。ほかは違います。

| | 操縦の始め方 | このプログラムが突然死んだとき | 高さと距離の制限 |
|---|---|---|---|
| dji-mini4pro-mavlink2 | `NAV_GUIDED_ENABLE` | 0.4 秒でホバリングし、3 秒で操縦を返す | スマホのアプリにある |
| PX4 | 速度を 1 秒送ってから Offboard モード | 約 1 秒で**自動帰還 (Return) を始めた**。初期設定で、送信機なしの場合 | ここにはない。PX4 自身のジオフェンスで |
| ArduPilot | Guided モード | その場で止まり、Guided のまま | ここにはない。ArduPilot 自身のフェンスで |

見つけ方と追い方が同じで MAVLink を使わない以前のプログラムでは、2026-12-30 に Mini 4 Pro の実機で人を追いました。

## DJI Mini 4 Pro で使うとき

| dji-mini4pro-mavlink2 | このリポジトリ |
|---|---|
| スマホのアプリ、DJI と MAVLink 2 の相互変換 | 人、関節、止まれの合図を見つける |
| 速さ、高さ、距離の上限。送信機が常に優先 | どこへ動くか、いつ止まるかを決める。速さの上限は自分でも持つ |
| 状態と映像を**伝える** | 速度を**頼む** |

DJI の SDK には触りません。

## すること

- **1 人だけを追い続けます。** 画面ごとに近い人や大きい人へ乗り換えません。どちらか迷ったら止まります。
- **その人のほうへ向きます。** `--size` を付けると距離も保ちます。
- **その人が片手を高く挙げるか、両腕を大きく横に広げると止まります。** 0.5 秒続けるのが目安です。合図はこれだけです。読み間違えても、止まる以上のことが起きないようにするためです。実際に飛ばした日の 75 分の映像では、機体に両腕を振った 1 回を、通信が途切れがちな中でも振り始めから約 1.7 秒で読み取りました。髪や帽子を触る、送信機を持つといった動きでは一度も反応しませんでした (のべ 1,250 人分)。片手を挙げた場面は、この映像にはありませんでした。

## しないこと

- **離陸も着陸もしません。** 人が送信機で行います。すでにホバリングしている機体だけを動かします。
- **障害物をよけません。** 障害物のない場所で使ってください。
- 探しません。人を見失ったら終わります。
- **高さと距離は制限しません。** 制限するのは速さだけです。dji-mini4pro-mavlink2 では、アプリが制限します。
- 位置は保ちません。「止まる」は速度 0 のことで、PX4 の軽量シミュレーターは推定がずれるため、実際には 11 秒で 4 m 流れました。ArduPilot では 2 cm でした。

次のどれかが起きると、機体をホバリングさせ、操縦を返して終わります。止まれの合図があった、人を見失った、送信機が操作された、機体の状態が 1 秒届かない、認識が失敗した、時間が来た。自分から再開することはありません。新しい映像がない間は動きません。

## 使い方

```sh
git clone https://github.com/yuiseki/mavlink2-autonomy && cd mavlink2-autonomy
uv sync
```

認識モデルを ONNX で用意します。このリポジトリには入っていません。

| | 見つけるもの | 止まる合図 |
|---|---|---|
| [YOLOX-s](https://github.com/Megvii-BaseDetection/YOLOX/releases/download/0.1.1rc0/yolox_s.onnx) (Apache-2.0) | 人 | 使えない |
| [LibreYOLO26s-pose](https://github.com/LibreYOLO/libreyolo26) (Apache-2.0) | 人と関節 | **使える** |

2 つ目は、専用の環境で一度だけ作ります。

```sh
uv run --no-project --with "libreyolo[onnx]" python -c 'from libreyolo import LibreYOLO; LibreYOLO("LibreYOLO26s-pose.pt").export(format="onnx", imgsz=640)'
```

そのあと、この順番で使います (それぞれの前に `uv run` を付けます)。

```sh
mavlink2-autonomy replay FILM.mp4 --model MODEL.onnx --out seen.mp4   # 録画で。機体は不要
mavlink2-autonomy watch --model MODEL.onnx                            # ライブ映像を見るだけ。何も送らない
mavlink2-autonomy follow --model MODEL.onnx --seconds 30              # 動かす。始める前に確認する
```

`watch` と `follow` には `--video` 付きの橋渡しが、`follow` にはさらに `--commands` が必要です。橋渡しの相手は 1 つだけなので、QGroundControl は同じポートを同時に使えません。

## PX4 と ArduPilot で試す

それぞれの公式シミュレーターを Docker で動かします。画面も GPU も要りません。初回に約 50 MB をダウンロードします。

```sh
uv run pytest            # 約 1 分。Docker は不要
uv run pytest -m sitl    # 約 4 分。離陸、追従、操縦者の介入、着陸まで。片方だけなら -k PX4 か -k ArduPilot
```

PX4 のポートは固定 (14540 と 14550) なので、先に QGroundControl を閉じてください。GitHub でも push のたびに全部を実行します。

`follow --simulator` を使うと、手でシミュレーターを動かせます。**これは「相手は実機ではない」という宣言です。断られるのを避けるために使わないでください。**

## 実機を動かす前に

まず機体に内蔵のシミュレーターで試します (橋渡し側の HOWTO を参照)。そのあと、ほかに人のいない開けた場所で、送信機を手に持ち、画面でなく機体を見る人を必ず置きます。その場所の法律に従ってください。

MIT。DJI とは無関係の独立したプロジェクトです。
