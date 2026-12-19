# PONS Web Serial 通信プロトコル仕様書

- **対象基板**: PONS v7.1 / v7.2 (RP2350B)
- **更新日**: 2026-12-19

---

## 1. 目的と基本原則

PONS 本体から SD カードを抜かずに、Web ブラウザ（Web Serial API）から USB ケーブル 1 本でログを吸い上げ、設定を変えるための行指向プロトコル。

- **USB マスストレージ（MSC）は使わず、マイコンが仲立ちする USB CDC（シリアル）にする。** 通信中にケーブルが抜かれても SD の FAT32 は壊れない。
- **Core0 は SD を触らない（SD は Core1 専用）。** PC 接続中は Core1 がログの追記（飛行 CSV・受信 CSV・生 IMU ログ・log.txt）を止めて閉じ、SD を読み出し専用にする。

## 2. 物理層・通信層

- USB Type-C（USB 2.0 Full Speed CDC。実効 約 800KB〜1MB/s。ボーレートは無関係）。UTF-8 / ASCII、改行は CRLF か LF。

---

## 3. 状態遷移

```
       [ 通常動作モード (航法・ロギング) ]
                       │ 受信: "PONS:CONNECT"
                       ▼
         [ PC接続・データ転送モード (MODE_PCCONNECT) ]
           ・液晶に「USB SERIAL LINK ACTIVE / SD Protected」
           ・開いているログを flush & close して止める・SD は読み出し専用
                       │
        ┌──────────────┼──────────────┬──────────────┐
        │ "DISCONNECT" │ USB 抜去      │ 本体 SW       │ PC がポートを
        │              │               │ 短押し・長押し │ 閉じた (DTR 3秒)
        ▼              ▼              ▼              ▼
        [ 通常動作モード (MODE_MAP) へ戻り・ログ記録を再開 ]
```

- **PC がポートを開いている間は、何も来なくても PC 接続のまま**（記録は止めたまま。吸い出しの合間に記録が再開してファイルが伸びないように）。
  見るのは USB の DTR（`Serial.dtr()`）で、ポートを閉じる（タブを閉じる・読み直す）と落ち、3 秒続けば `log.txt` に `PC PORT CLOSED (3s) -> RESUME MAP` を書いて戻る。

---

## 4. コマンド仕様

すべてのコマンドとレスポンスは `PONS:` で始まる 1 行。

### (1) 接続要求 (CONNECT)
* **PC ➔ PONS**: `PONS:CONNECT` → **PONS ➔ PC**: `PONS:READY,<board>,<fw_version>,<build_date>`（例 `PONS:READY,Version 7.1,0.999v71,20261029`）
* PC 接続の画面のまま `CONNECT` をもう一度受けても、戻り先（接続前の画面）は上書きしない。
* 過放電のロック画面の間は `PONS:LOCKED,OVERDISCHARGE,...` を返す（(11)）。

### (2) ファイル一覧要求 (LIST)
* **PC ➔ PONS**: `PONS:LIST`
* **PONS ➔ PC**: 各ファイル `PONS:FILE,<filename>,<size_bytes>,<datetime>` → `PONS:SDINFO,<空き KB>,<全体 KB>,<FAT の種類 12|16|32|64(exFAT)>`（数えられなければ `PONS:SDINFO,ERR`）→ `PONS:LIST_END`
  - 対象は `data/`・`received/`・ルートの飛行 CSV と、ルートの `log.txt`（とゴミ箱から戻した `log_r003.txt` など。(10)）。
  - 空き容量は PC 接続ごとに 1 回（とゴミ箱を空にしたあと）だけ数える（FAT32 は FAT を全部読むので、接続して最初の一覧だけ少し遅れる）。
  ```
  PONS: PONS:FILE,data/2026-07-26_0804.csv,1245020,2026-07-26 08:04:12
  PONS: PONS:FILE,received/2026-07-26_0804.csv,1180400,2026-07-26 08:04:15
  PONS: PONS:FILE,log.txt,3008531,1980-01-01 00:00:00
  PONS: PONS:LIST_END
  ```
* **全部のファイルの一覧 (`PONS:LIST,ALL`。開発用)**: ルートと、その直下のフォルダ（1 段だけ）の全部のファイルを同じ `PONS:FILE,...` で返す
  （`imuraw/*.bin`・`settings.txt`・`gnss_dbd.bin` など。隠しファイルと `.` で始まる名前は出さない）。取るのは `GET`（どのパスでも中身をそのまま送る）。パスは 63 バイトまで。

### (3) ファイル取得 (GET)
* **PC ➔ PONS**: `PONS:GET,<filename>`
* **PONS ➔ PC**: `PONS:DATA_START,<filename>,<size_bytes>` → 中身（CSV でもバイナリでもそのまま、**ちょうど `<size_bytes>` バイト**）→ `\r\n` と `PONS:DATA_END,<crc32>`
  （Re:PONS はこの大きさで切り出す。中身に `PONS:DATA_END,` と同じ並びがあっても終わりにしない）。
* **エラー**: `PONS:ERROR,FILE_NOT_FOUND`（無い・ディレクトリ）/ `BUSY`（別の転送中。**前の転送が終わってから**返す）/ `SD_NOT_READY` /
  `TX_TIMEOUT`（10 秒続けて 1 バイトも送れない）/ `INVALID_FILENAME`（パスが 63 バイト超）。SD のタスクのキューが満杯で受けられないときも `BUSY`。127 バイトを超える行は読み捨てる。
* **末尾だけ取る (`PONS:GETTAIL,<バイト数>,<filename>`)**: 大きければ末尾のそのバイト数を**最初の改行の次から**送る。開始通知は
  `PONS:DATA_START,<filename>,<送るバイト数>,<送り始めた位置>`。小さければ `GET` と同じ。バイト数を先に置くのは FAT のファイル名に `,` が使えるため。
  伸び続ける `log.txt` の最新分用（Re:PONS は 1MB を超える log.txt をふだん最新 1MB で取る）。バイト数は 9 桁まで。
* **生 IMU ログの時刻の範囲だけ取る (`PONS:GETIMU,<開始 JST 日内秒>,<終了 JST 日内秒>,<filename>`)**: 28 バイトのレコードを 224KB（約 16 秒）おきに覗き、
  GNSSVEL（id 0x10）の iTOW から日内秒を出して、範囲の前後 1〜2 区切りぶんを送る。受け付けたらすぐ `PONS:GETIMU_ACCEPTED`（時刻探しの間は何も出ないため）。
  開始通知は `GETTAIL` と同じ形。範囲に記録が無ければ `PONS:ERROR,IMU_RANGE_NOT_FOUND`。秒は 0〜86400、開始 ≥ 終了は `INVALID_FILENAME`。
* **位置と長さを決めて取る (`PONS:GETRANGE,<開始位置>,<バイト数>,<filename>`)**: そのまま送る（行の頭に合わせない。ファイルの終わりで切る）。
  受け付けたらすぐ `PONS:GETRANGE_ACCEPTED`。開始通知は `PONS:DATA_START,<filename>,<送るバイト数>,<送り始めた位置>,<ファイル全体の大きさ>`。
  開始位置が大きさより後ろなら `PONS:ERROR,INVALID_RANGE`、ちょうど終わりなら 0 バイト（`DATA_END,00000000`）。
  - **なぜ**: USB の転送の途中でバイトが抜けることがある（生 IMU ログで 0.002〜0.04%。SD のファイルは無事で、抜けの終わりは USB の 64 B の区切り。原因は未確定）。
    なので **Re:PONS はファイル全体を 1MB ずつ頼み、足りない・CRC が合わない塊だけ 5 回まで頼み直す**（`serial.js` の `startRangeDownload`）。
    塊の途中で 6 秒何も来なければ `PONS:CANCEL` で片付けてから頼み直す。後始末中の `BUSY` は 100ms 待って頼み直す（回数に数えない）。
    5 回で合わない塊は取れた分で進み、最後に知らせる。`GETIMU` で合わなかった分も同じ範囲を 1MB ずつ取り直す。試験は `tools/repons/test/run_serial_tests.py`。
  - `ACCEPTED` の印が来なければ（`GETIMU` は 12 秒、`GETRANGE` は 5 秒）、Re:PONS は知らないファームとみて `GET` で取る。`LIST,ALL` も 4 秒何も来なければ `LIST` に戻す。
* **転送の間（GET を受けてから `DATA_END` / `CANCEL_OK` まで）と一覧の間（`LIST` から `LIST_END` まで）は、本体は転送以外を 1 行も書かない**
  （PC はその間のバイトを全部中身として受けて CRC を取るため）。`READY`・`BYE`・`ERROR,BUSY`・`PONG`・一覧中の `CANCEL_OK` は終わってから出す。
  `PING` の返事は転送中は出さず、`DBD` / `TIME` は受けない。例外は `RELEASE` でないビルドのデバッグ出力。
  SD のタスクのキューの溢れ（`ERR: task queue full`）も出さず、捨てた数は送り終えたあと `log.txt` の `PC XFER: n tasks dropped` に残す（数百 MB の転送では何分も Core1 がキューを消費しない）。
* Re:PONS は中断の印（`PONS:CANCEL_OK` / `PONS:ERROR,`）を**行の頭にあるときだけ**見る（log.txt の中身の同じ文字列で止めない）。

### (4) 転送キャンセル (CANCEL)
* `PONS:CANCEL` → `PONS:CANCEL_OK`。`GET` が始まる前（本体が別の SD の仕事をしている間）に来ても効き、そのときは `DATA_START` を出さずに `CANCEL_OK` だけ返す。

### (5) 切断要求 (DISCONNECT)
* `PONS:DISCONNECT` → `PONS:BYE`。転送中なら転送をやめて行の頭に `PONS:CANCEL_OK` を出してから `BYE`。本体は通常の航法画面とロギングへ戻る。

### (6) GNSS の航法データベースの机の上の試験 (DBD)
* **PC ➔ PONS**: `PONS:DBD,SAVE` / `COLD` / `COLDONLY` / `HOT` / `STATUS` / `COLD,TIME` / `COLDONLY,TIME`（`CONNECT` は要らない。シリアルモニタから打てる）
* **PONS ➔ PC**: `PONS:DBD,OK,<コマンド>` / `PONS:DBD,ERROR,<BUSY|NO_FIX|NO_GNSS_ID|NO_TIME|REPLAY|UNKNOWN|DISABLED>` /
  `PONS:DBD,STATUS,state=...,file=...,auto=on|off,time=none|<pc|lora|self>/<kept|wait|ok|refused|noack>(入れた回数)`
* `COLD` は GNSS だけをコールドスタート（UBX-CFG-RST navBbrMask=0xFFFF）させて SD の `gnss_dbd.bin` を戻す。`COLDONLY` は戻さない比べ用、`HOT` はホットスタート、
  `SAVE` はいま吸い出して書く。結果は `log.txt` の `GNSS DBD TEST ...`。仕組みは `gnss_dbd.cpp` の冒頭と [pons_ttff_assist_plan.md](pons_ttff_assist_plan.md) §3。
* `COLD` / `COLDONLY` はリセットの前にその起動の間 ANA を切る（本物のコールドの起動と同じ条件。SPG 5.10 は ANA が有効だとコールドのあと QZSS を使わない）。
* `COLD` / `COLDONLY` / `HOT` を 1 回でも打つと、再起動まで自動の吸い出しはしない（`auto=off`。薄いデータベースで SD のファイルを上書きしないため）。`SAVE` は効く。
* リプレイ中と抜けた直後（本物の NAV-PVT が届くまで）は `STATUS` 以外を `ERROR,REPLAY`。
* `,TIME` 付きは、リセットのあと（`COLD` は DBD より先に）リセット前に覚えた時刻を (7) と同じ口・同じ精度で入れる（時刻を知らなければ `ERROR,NO_TIME`）。
  `,TIME` の無い試験の間は PC から時刻が来ても入れない（`PONS:TIME` は `ERROR,TEST`）。

### (7) PC の時刻を GNSS へ入れる (TIME)
* **PC ➔ PONS**: `PONS:TIME,<UNIX 時刻 ms>`（UTC。JavaScript の `Date.now()`）
* **PONS ➔ PC**: `PONS:TIME,OK,<SENT|LATER|NOT_NEEDED|ALREADY>` / `PONS:TIME,ERROR,<BAD_FORMAT|BAD_TIME|GAVE_UP|TEST|REPLAY|DISABLED>`
  - `SENT` 入れた / `LATER` まだ入れられない（起動直後・GNSS 未接続・間隔待ち）ので覚えておき後で入れる / `NOT_NEEDED` GNSS は時刻を知っている（ふだん）/ `ALREADY` 受け取られた
  - `BAD_TIME` ビルド日より前か 2100 年以降 / `GAVE_UP` 3 回入れて受け取られなかった（GNSS がリセットするまで入れない）
* **GNSS が時刻を知らない（BT1 が切れていた）ときだけ** UBX-MGA-INI-TIME_UTC で入れる（精度 2 秒。`GNSS_TIME_ACC_PC_MS`）。断られていた航法データベースはすぐ入れ直す。
  仕組みは `gnss_dbd.cpp` の冒頭と [pons_ttff_assist_plan.md](pons_ttff_assist_plan.md) §3.6。無線の仲間の時刻も同じ口（`gnss_dbd_give_time()`）。
* `CONNECT` は要らない。Re:PONS は `PONS:READY` を受けるたびに送る（`LIST` より前。返事は見ない）。PC 接続の画面の間も GNSS は動いていて、
  屋内で fix しなくても、入れた時刻と受け取られたデータベースは GNSS に残る（つないでいる間は BT1 も充電されるので、電源を切ってもしばらく持つ）。
* PC の時計がずれていると GNSS の性能はかえって落ちる。最初の fix で実際のずれを `log.txt` の `GNSS TIME (pc): given time was +0.08s off at 1st fix (told acc 2.0s)` に残す
  （精度より大きいと ` ** more than acc **`）。

### (8) 本体設定の確認・変更・保存 (SETTINGS_GET / SETTINGS_SET / SETTINGS_SAVE)
`settings.txt`・パイロン座標・目的地の一覧を Re:PONS から確認・変更し、SD へ保存する。`PONS:CONNECT` 接続中だけ受ける。

* **取得**: `PONS:SETTINGS_GET` → 各設定 `PONS:SETTING,<key>,<value>,<in_file>`（`1` = settings.txt にある、`0` = 本体既定）・目的地候補 `PONS:DEST,<name>` → `PONS:SETTINGS_END`
* **変更**: `PONS:SETTINGS_SET,<key>:<value>` → `PONS:SETTINGS_OK,<key>,<applied_value>` / `PONS:SETTINGS_ERR,<UNKNOWN_KEY|BAD_FORMAT>,<key>`
  - 本体の既存の setter を通し、変わったら `log.txt` に `PC SETTING <key>: <old> -> <new>`。`airspeed_weight_kg` だけは `SETTINGS_ERR,USE_SETTINGS_SAVE,airspeed_weight_kg`（保存で渡す）。
* **保存**: `PONS:SETTINGS_SAVE`（総重量を変えるときは `PONS:SETTINGS_SAVE,96.00`）→ `PONS:SETTINGS_SAVED,OK` / `PONS:SETTINGS_ERR,<SD_NOT_READY|SAVE_FAILED|BAD_VALUE,airspeed_weight_kg>`
  - 項目間の整合を見てから `settings.new` に書き切り、前の `settings.txt` を `settings.tmp` に退避して入れ替える（失敗時は戻す）。総重量は入れ替えに成功してから変え、`log.txt` に `PC SETTINGS SAVED ...`。
  - 無線（`link_mode` / `link_radio_ch` / `link_radio_prof` / `link_group` / `link_assist`）は再起動後に反映。
* **パイロン座標（`pilon.<NAME>`）**: `<NAME>` は `PLATHOME` / `N_PILON` / `S_PILON` / `PILON_1KM` / `TAKESHIMA`。settings.txt ではなく `override_pilon_coordinate.csv` を読み書きする。
  - 取得: `PONS:SETTING,pilon.<NAME>,<緯度>,<経度>,<in_file>`（**次の起動で使う座標**）と `PONS:PILON_INFO,<NAME>,<既定の緯度>,<既定の経度>,<いまの緯度>,<いまの経度>`（既定は `src/navdata.h`）。
  - 変更: `PONS:SETTINGS_SET,pilon.<NAME>:<緯度>,<経度>` → `PONS:SETTINGS_OK,pilon.<NAME>,<緯度>,<経度>`（6 桁）。範囲外・`0,0`・形の違いは `SETTINGS_ERR,BAD_VALUE,pilon.<NAME>`。
    受けておくだけで、既定と同じ座標は「上書きを消す」。
  - 保存: `SETTINGS_SAVE` で settings.txt のあとに上書きファイルを書き直す（`.tmp` から入れ替え。上書きが無ければファイルを消す。手書きの注記は消える）。
    `log.txt` に `PC PILON <NAME>: ... (next boot)`。書けなければ `SETTINGS_ERR,PILON_SAVE_FAILED`。
  - **反映は次の起動から**（いまの座標と目的地の一覧は Core0 が読み続け、`dest_id` も座標から作るため）。機体・予備機・ボートで同じにしないと無線で目的地が合わない。
  - Re:PONS の打ち間違いの見張り（本体は形と範囲しか見ない）: 既定から 3 km 以上は注意。**琵琶湖の箱から 5 km を超えて外**と、
    **北・南パイロンとプラットホームの距離が 10 km 未満か 12 km 以上**（既定は約 11 km）は【要確認】を出し、保存時に確認する。定数は `settings_editor.js` の `BIWAKO_BOX` / `PILON_PLAT_*`。
* **目的地の一覧（`destinations.csv`）**: 中身を丸ごと送り直す形（実装は `mysd.cpp` の `serial_send_destcsv()` / `serial_apply_destcsv()` / `save_destcsv_file()`、Re:PONS は `dest_editor.js`）。
  - 取得（`SETTINGS_END` の前）: 内蔵 `PONS:DEST_FLASH,<名前>,<緯度>,<経度>` / `PONS:DESTCSV_INFO,<ファイル 1|0|-1>,<目的地の上限>,<1 行の上限>,<名前の上限>`
    （-1 は SD が読めない。そのときは行も END も来ない。上限はいま 92 件・63 バイト・20 字）/ 1 行ずつ `PONS:DESTCSV_LINE,<そのままの行>`（63 バイト超は `PONS:DESTCSV_LONG,<先頭 63 バイト>`）/
    `PONS:DESTCSV_END,<行数>,<打ち切り>`（400 行を超えると打ち切り 1。Re:PONS は保存させない）。`destinations.csv` が無くて `destinations.tmp` だけあれば tmp を読む。
  - 変更（受けておくだけ。どれかで断ったら受けた分ごと捨てる）:
    1. `PONS:SETTINGS_SET,destcsv.begin:` → `PONS:SETTINGS_OK,destcsv.begin,<目的地の上限>,<1 行の上限>`
    2. 行ごとに `PONS:SETTINGS_SET,destcsv.line:<行>` → `PONS:SETTINGS_OK,destcsv.line,<何行目>,<受けた行>`（Re:PONS は送った行と比べる）。
       受ける行（63 バイトまで）: 空行・`#` で始まる行（制御文字は不可）・目的地の行（`名前,緯度,経度` ちょうど 3 列。名前は ASCII の表示できる文字 1〜20 字で、
       `,` を含まず `#` で始まらず前後に空白が無い。緯度・経度は 10 進で範囲内・`0,0` でない）。断るときは `SETTINGS_ERR,<BAD_VALUE|SAME_NAME|FULL|NOT_STARTED>,destcsv.line`
       （`SAME_NAME` は内蔵か上の行と同じ名前。大文字・小文字は区別しない）。受ける行の決まりは `src/dest_csv_rules.h` と `dest_editor.js` の二重実装。
    3. `PONS:SETTINGS_SET,destcsv.end:<行数>,<目的地の数>,<CRC32>` → `PONS:SETTINGS_OK,destcsv.end,...`。CRC32 は「各行の後ろに `\n` を付けて並べた」UTF-8 のバイト列。合わなければ `BAD_VALUE`。
    - `destcsv.discard:` で受けた分を捨てる（`SETTINGS_GET` でも捨てる）。**Re:PONS は SAVE の直前に必ず begin〜end か discard を送る**（前の失敗の残りを書かないように）。
  - 保存: `SETTINGS_SAVE` で settings.txt・パイロンのあと、`destinations.tmp` に書き切ってから入れ替える（空ならファイルを消す。`end` まで受けていなければ書かない）。
    書けなければ `SETTINGS_ERR,DEST_SAVE_FAILED`（パイロンで失敗したら目的地は書かない）。`log.txt` に `PC DESTINATIONS saved: <n> entries, <m> lines (next boot)` と `PC DEST <行> | <行> | …`。
  - **反映は次の起動から**。起動時は内蔵や上の行と同じ名前の行を足さない（`DESTINATIONS: skip …`）。

### (9) ライブ配信 (LIVE)
受信機（ボートの PONS）が受けた機体のテレメトリと画面の判断を USB へ流し、Re:PONS が機体の画面を描き直す。設計は [pons_live_stream_plan.md](pons_live_stream_plan.md)、本体は `live.cpp`。

* **受信機だけ**。`PONS:CONNECT` は使わない（PC 接続の画面に入ると `received/` の記録が止まる）。
* **PC ➔ PONS**: `PONS:LIVE,ON` / `PONS:LIVE,OFF`（何度送ってもよい。ON をもう一度送ると一覧から流し直す）。Re:PONS は ON の返事（`OK` / `ERROR` / `OFF`）が来てから
  `PONS:TIME` を 1 回送る（起動中の受信機へ先に送ると、起動画面の約 8 秒のあいだ読まれず古い時刻が入る）。流れているはずの行が 5 秒来なければ `ON` を送り直す。
* **PONS ➔ PC**（すべて 1 行。数字は 10 進、バイト列は小文字の 16 進）。**Re:PONS（`live.js`）が使う欄だけを載せる**:

  | 行 | いつ | 中身 |
  |---|---|---|
  | `PONS:LIVE,OK,ON,<形の版>,<LINK_PROTO_VER>,<sizeof(LinkTelem)>,<group>,<ch>,<sf>,<送る間隔 ms>,<BUILDVERSION>` | ON の返事 | 形の版は `live.h` の `LIVE_FMT_VER`（いまは 1）。形の版・`LINK_PROTO_VER`・大きさが合わなければ Re:PONS は描かない |
  | `PONS:LIVE,DEST,<番号>,<緯度>,<経度>,<名前>` | OK のあと | 受信機の目的地の一覧（パイロンの上書きの後） |
  | `PONS:LIVE,PILON,<PLA 緯度>,<経度>,<北>,<>,<南>,<>,<1km>,<>,<多景島>,<>` | 同じ | 受信機のコースの座標 |
  | `PONS:LIVE,MAP,<F\|X>,<番号>,<点数>,<名前>` と `PONS:LIVE,MP,<F\|X>,<番号>,<最初の点>,<緯度>,<経度>,...` | 同じ | ポリゴン地図（F＝内蔵、X＝SD の mapdata.csv）。MP は 1 行 7 点まで |
  | `PONS:LIVE,DUMP_END,<目的地の数>,<地図の数>` | 一覧の終わり | |
  | `PONS:LT,<ms>,<回転枠>,<受けた回転枠 hex>,<LinkTelem hex>` | 自分のグループのテレメトリを受けるたび | 回転枠を組み立てた後の LinkTelem（69 バイト）。版 10 の末尾 2 バイトは平均迎角（符号付き 0.01°）。Re:PONS は版 9 の記録も読める |
  | `PONS:LN,<seq>,<flags hex>,<hdr>,<strike>,<wait>,<egs>,<marker>,<last_tone_tt>,<steer>,<cwi>,<deg/s>,<deadband>,<目的地>,<ナビモード>,<Auto10km>,<truec>,<目的地まで km>,<MaxGS>,<時>,<分>,<5分の MaxGS>,<時>,<分>` | そのフレームのナビの判断と描き直しが済んだところ（**ミラー中だけ**） | 画面の判断。flags は `display_tft.h` の `LIVESCR_*`、ほかは `display_tft.cpp` の `live_collect_screen()` と `live.cpp` |
  | `PONS:LS,<flags hex>,<最後に受けてからの ms>,<直近 10 秒の RSSI>,<本数>,<受けた数>,<落ちた数>,<機体までの距離 m>,<送る間隔 ms>,<書いた行>,<捨てた行>` | 1 秒ごと | 受信機の状態。flags: 0x01 受信中 / 0x02 DUP SENDER / 0x04 リプレイ・デモ中 / 0x08 送信機の目的地が受信機に無い（`link_dest_missing()`）。距離は `received/` の `dist_m` と同じ計算（分からなければ -1） |
  | `PONS:LIVE,OFF,<CMD\|CONNECT\|MODE\|PORT>` | 止めたとき | |
  | `PONS:LIVE,ERROR,<NOT_RX\|BAD_ARG>` | ON を断ったとき | 受信モードでない（送信機・OFF）など |

* **止まる条件**: `LIVE,OFF` / `PONS:CONNECT` / 受信モードでなくなった / ポートが閉じた（DTR）。無通信のタイムアウトは無い。SD に保存しないので起動したら止まっている。
* ファイルの転送・一覧の最中の `PONS:LIVE,...` は、終わってから `PONS:ERROR,BUSY`。PC 接続の画面のまま `ON` が来たら PC 接続を抜けてから始める（`log.txt` に `PC DISCONNECTED (LIVE ON)`）。
* LIVE の行は RAM のリング（2KB）に積み、USB の送信バッファに丸ごと入るときだけ書く（入らなければ古い行から捨てて数える。60 秒ログの `LIVE on lines=… dropped=…`）。
  目的地と地図の一覧は捨てずに、リングが空いたときに 1 行ずつ書く。
* リプレイ中・デモ中は `LS` だけ。受信が切れて自機の画面に戻っている間は `LN` を出さない。`log.txt` に `LIVE ON` / `LIVE OFF (<理由>) lines=… dropped=…`。

### (10) SD の整理 (WIPE_SCAN / WIPE / TRASH_EMPTY / TRASH_RESTORE)
Re:PONS の「🧹 SD の整理」（`sd_wipe.js`）から、本体が書いたログを**ゴミ箱（`trash/`）へ移す**・**戻す**・**空にする**。`PONS:CONNECT` 接続中だけ受ける。
**どれを扱うか・番号とパスワードの照合・直前の数え直しは本体がする**（`src/sd_wipe_rules.h`・`mysd.cpp` の `serial_wipe_scan` / `serial_wipe` / `serial_trash_empty` / `serial_trash_restore`）。

* **移すもの**（`<mask>` のビット。**本体が書いた名前の形のファイルだけ**。大文字・小文字は区別しない。Mac の `._<名前>` も一緒に）:

  | ビット | 種類 | 名前の形 |
  |---|---|---|
  | 1 | 自機の飛行ログ | `data/YYYY-MM-DD_HHMM.csv`（ルートの同じ形も） |
  | 2 | 受信ログ | `received/YYYY-MM-DD_HHMM.csv` |
  | 4 | 生 IMU ログ | `imuraw/YYYYMMDD.bin`・`imuraw/nofixNNN.bin`・`imuraw/nofix.bin` |
  | 8 | 本体の記録 | ルートの `log.txt` |

  戻したときの印 `_r<回 3 桁>`（拡張子の前。`log_r003.txt`）の付いた名前も同じ種類。設定・地図・目的地・パイロン・DBD・BT1 の推定・ジャイロのゼロ点・過放電の解除ファイル、
  名前の形が違うファイル（過去大会のデータなど）、フォルダそのものは扱わない。
* **ゴミ箱の形**: `trash/<回>/<元のパス>`（例 `trash/003_20261125-1430/data/2026-11-25_0804.csv`）。`<回>` は 3 桁の通し番号（最大 + 1。999 を超えたら `TRASH_FULL`）と
  Re:PONS が渡す PC の日時。移すのは名前の付け替えだけなので**空き容量は増えない**（増えるのは「空にする」とき）。ゴミ箱は `LIST` に出ない。
* **本体の画面の番号**: `WIPE_SCAN` のたびに本体が 4 桁の番号を PC 接続の画面に大きく出す（有効な番号があればそのまま、期限を 5 分延ばす）。
  **移す・空にするにはこの番号とパスワードが要る**（同じパスワードの機体・予備機・ボートを取り違えたまま消さないため）。番号は 1 回頼むと当たり外れにかかわらず使い切り、
  5 分で切れ、PC 接続に入り直すと捨てる。番号が違うときはパスワードを見ない。番号の下に結果や進み具合（`Moved 6 files to trash`・`Wrong password (2 left)` など）を出す。
* **一覧**: `PONS:WIPE_SCAN,<mask>`（1〜15。何も動かさない）→ 移すもの `PONS:WIPE_FILE,<種類のビット>,<バイト数>,<パス>` / 残すもの `PONS:WIPE_KEEP,<バイト数>,<パス>` /
  ゴミ箱の中身 `PONS:TRASH_FILE,<バイト数>,<パス>` / `PONS:SDINFO,...` → `PONS:WIPE_SCAN_END,<mask>,<件数>,<指紋 hex8>,<ゴミ箱の件数>,<ゴミ箱の指紋 hex8>,<パスワードの状態>,<OK|STOPPED>`
  （パスは行の最後。指紋はパスを走査の順に並べた FNV-1a で大きさは入れない＝log.txt は伸びるため。パスワードの状態は `NONE` / `0`（再起動まで受けない）/ あと何回）
* **移す**: `PONS:WIPE,<mask>,<件数>,<指紋>,<番号 4 桁>,<PC の日時 YYYYMMDD-HHMM>,<パスワード>`（件数と指紋は直前の `WIPE_SCAN_END` のまま。パスワードは行の最後で 32 バイトまで）
  → `PONS:WIPE_PROGRESS,<済んだ数>,<全部>`（0.25 秒ごと）→ `PONS:WIPE_DONE,<移した数>,<移せなかった数>,<OK|STOPPED>,<回の名前|->`。
  本体は番号 → パスワード → ログを閉じる → **数え直して件数と指紋を比べる**（合わなければ 1 つも移さない）→ 回のフォルダを作る → 移す、の順。
* **空にする**（ここだけが本当に消す）: `PONS:TRASH_EMPTY,<ゴミ箱の件数>,<ゴミ箱の指紋>,<番号 4 桁>,<パスワード>` → `WIPE_PROGRESS` → `PONS:TRASH_EMPTY_DONE,<消した数>,<消せなかった数>,<OK|STOPPED>`。空のフォルダも消す。
* **戻す**（番号・パスワードは要らない）: `PONS:TRASH_RESTORE,<回の名前>`（`003` / `003_20261125-1430` の形だけ）→ `WIPE_PROGRESS` →
  `PONS:TRASH_RESTORE_DONE,<戻した数>,<名前を変えて戻した数>,<残した数>,<OK|STOPPED>`。**上書きしない**: 同じ名前があれば `_r<回>` を付け、それも在れば戻さない。
  本体が書いた名前の形でないものも戻さない（どちらも「残した数」）。
* **エラー**（何も動かしていない）: `PONS:WIPE_ERR,<理由>` — `SD_NOT_READY` / `REPLAY` / `NO_PASSWORD` / `LOCKED`（3 回続けて違えた。再起動まで受けない）/ `NO_CODE` / `BAD_CODE` /
  `BAD_PASSWORD,<あと何回>` / `CHANGED`（数え直しが合わない）/ `TRASH_FULL` / `TRASH_FAILED` / `NOT_FOUND` / `BAD_ARG`
* 動かし方: 16 件ずつ名前を控え、フォルダを閉じてから動かす（開いているフォルダの中身を動かしながら読み進めない）。確かめた件数より多くは動かさない。`CANCEL`・`DISCONNECT`・本体のボタン・USB 抜去で次のファイルの前で止まる（`STOPPED`）。
* `log.txt`: `PC SD WIPE: mask=0x0F moved 6 of 6 files (57720 KB) to trash/003_20261125-1430, failed 0` / `PC SD TRASH EMPTY: ...` / `PC SD TRASH RESTORE ...` /
  `PC SD WIPE: wrong password (1/3)` / `wrong screen code`。**パスワードはどこにも書かない**。
* **パスワード**は `settings.h` の `PONS_SD_WIPE_PASSWORD`（公開してよい。目的は「誤って消さない」）。空にすると移す・空にするを受けない。Re:PONS は持たず照合もしない。
* 一覧と各操作の最中も、本体は 1 行も割り込ませない（(3) と同じ）。

### (11) 過放電のロックの解除 (BATT_UNLOCK)
過放電（3.0V 未満）を記録していると、USB をつないだ時点で全画面のロックになる（`run_overdischarge_warning_loop()`）。ロックの間に受けるのは次の 2 つだけ。
* `PONS:CONNECT` または `PONS:PING` →
  `PONS:LOCKED,OVERDISCHARGE,<board>,<fw_version>,<build_date>,<latch_mv>,<min_mv>,<events>,<flags>,<jst_date>,<jst_time>,<danger_mv>`
  * `latch_mv`: 3.0V を割ったと確定した電圧（FLASH の記録）。`min_mv`: そのあと電池だけで動いた間の一番低い電圧（SD の `batt_min.txt` とこの起動の値の低いほう。分からなければ `0`）。
    Re:PONS は `danger_mv`（`BATT_MIN_DANGER_MV`。いまは 2500）以下なら解除しないよう出す。
  * `events`: ラッチの回数、`flags`: bit0 = 飛行中に確定、bit1 = 日時が有効。Re:PONS は後ろから読む（`<board>` に `,` が入っても崩れない）。
  * **今の電池電圧は USB では測れない**（SW OFF の間は GPIO40 が GND に落ち、SW ON にすると充電が始まる）。USB を抜いて電源を入れ、ロック画面の `Now : BATT` で見る。
* `PONS:BATT_UNLOCK,<password>` → 合えば Core1 がラッチを解除し（`batt_unlock.txt` と同じ後始末。log.txt に `BATT OVERDISCHARGE LATCH CLEARED via Re:PONS`）、
  `PONS:BATT_UNLOCK_OK`。本体は解除の画面を 2 秒出して通常に戻る（Re:PONS は 3 秒待って `CONNECT`）。違えば `PONS:BATT_UNLOCK_ERR,PASSWORD`、無効なら `,DISABLED`、キューが一杯なら `,BUSY`。
* パスワードは `settings.h` の `BATT_UNLOCK_SERIAL_PASSWORD`（`""` で Re:PONS からは解除できない。SD の `batt_unlock.txt` は使える）。
  解除のあと USB をつないだまま SW ON なら充電が始まるので、Re:PONS は送る前に「点検済みか」を確かめる。

---

## 5. 本体側の実装

- **Core0**: `check_serial_commands()` で `Serial` を見て、`PONS:CONNECT` で `MODE_PCCONNECT` に切り替え（専用画面）、コマンドを Core1 のタスクとして積む。転送中は進み具合を表示。
- **Core1**: `LIST` / `GET` の頭（`webserial_prepare_sd()`）で開いているログを `sync()` & `close()`。生 IMU ログは `CONNECT` の次の周回から積むのを止め（`imulog_set_paused()`）、
  書き出し待ちも捨てる。`serial_stream_file()` は 512B ずつ CRC32 を取りながら送る。切断で記録を再開する。

## 6. クライアント（Re:PONS）

`tools/repons/index.html`（プロトコルの部分は `serial.js`）。機能の一覧は README の「ツール」。プロトコルに関わる約束だけ書く。

- 接続のたびに `PONS:TIME` を送る（(7)）。`PONS:CONNECT` は 2 秒ごとに 6 回まで送り直す（USB を挿した直後で本体が起動中でも、起動し終わればつながる）。
  ポートを開けない（シリアルモニタなどが掴んでいる）・`READY` が来ないときは、ダイアログに理由と直し方と「🔁 もう一度つなぐ」。
  Re:PONS がポートを掴んでいる間は Arduino IDE から書き込めないことがあるので、書き込む前に「🔌 切断」。
- 開発用のタブ「IMU 生ログ」「その他」は `LIST,ALL` で一覧を取り、「💾 保存」で中身をそのまま保存する（受信はバイトのまま、CRC も受けたバイトで。全体は (3) の GETRANGE）。
- log.txt の毎分の行の形を変えたら、`logview.js` の `logScanLine` も合わせる（読めない値はグラフから黙って消える）。
- **PING（15 秒ごと）は転送のダイアログが開いている間だけ送る。** 本体はポートが開いている間は PC 接続のまま（§3）なので、通常動作へ戻すのはダイアログの「🔌 切断」・本体のボタン・タブを閉じる、のどれか。
- ダイアログを開き直すと一覧を取り直す。本体がボタンで戻っていれば `PONS:ERROR,NOT_CONNECTED` が返り、自動で `CONNECT` し直す。
- 転送の途中で `PONS:CANCEL_OK` や `PONS:ERROR,...` が来たら、転送を終わったことにする（拾わないと次のダウンロードと PING が止まる）。
