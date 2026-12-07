# PONS Web Serial 通信プロトコル仕様書

- **文書バージョン**: 1.0
- **対象基板**: PONS v7 / v7.1 (RP2350B)
- **更新日**: 2026-12-01（(11) 過放電のロックの解除 `PONS:BATT_UNLOCK` と、ロック中の `PONS:LOCKED` を足した）

---

## 1. 目的と基本原則

本仕様は、PONS本体からSDカードを抜くことなく、PC/Mac/Android等のWebブラウザ（Web Serial API）からUSBケーブル1本で安全かつ手軽にフライトログ（CSV）を吸い上げるためのシリアル通信プロトコルを定義する。

### 最優先事項：SDカードの安全性
1. **ファイルシステムの破壊防止**:
   - PCが直接SDカードのFATテーブルを触る「USBマスストレージ（MSC）」は採用せず、PONSマイコンが介在する「USB CDC（シリアル）通信」とする。
   - 通信中にケーブルが突然抜かれても、SDカードのFAT32は1ミリも破損しない。
2. **Core0 / Core1 排他制御**:
   - PONSの基本ルール（Core0はSDを触らない、SD操作はCore1専用）を厳守する。
   - PC接続中は、Core1のフライトログ新規追記（飛行CSV・受信CSV・姿勢ログ・生IMUログ）を一時停止（flush & close）し、SDカードを「読み出し専用モード」に固定する。

---

## 2. 物理層・通信層仕様

- **インターフェース**: USB Type-C (USB 2.0 Full Speed CDC / 仮想シリアルポート)
- **通信速度**: USB CDCのネイティブ速度（ボーレート設定に依存せず、実効スループット約 800KB〜1MB/s）
- **文字コード**: UTF-8 / ASCII
- **改行コード**: `\r\n` (CRLF) または `\n` (LF)

---

## 3. 状態遷移 (State Machine)

```
       [ 通常動作モード (航法・ロギング) ]
                       │
                       │ 受信: "PONS:CONNECT"
                       ▼
         [ PC接続・データ転送モード (MODE_PCCONNECT) ]
           ・本体液晶に「USB SERIAL LINK ACTIVE / SD Protected」表示
           ・オープン中ログ（CSV, 生IMU, log.txt）を flush & close して一時停止
           ・SDカードを完全読み出し専用に固定
                       │
        ┌──────────────┼──────────────┬──────────────┐
        │ 受信:        │ USBケーブル   │ 本体SW短押し  │ PC がポートを
        │ "DISCONNECT" │ 抜去検知      │ ・長押し      │ 閉じた (DTR 3秒)
        ▼              ▼              ▼              ▼
        [ 通常動作モード (MODE_MAP) へ安全復帰・ログ記録自動再開 ]
```

* **PC がポートを開いている間は、何も来なくても PC 接続のまま**（記録は止めたまま。2026-11-25〜）。
  見るのは USB の DTR（arduino-pico の `Serial.dtr()`）で、ポートを閉じる（ブラウザのタブを閉じる・ページを読み直す）と落ち、
  3 秒続けば `log.txt` に `PC PORT CLOSED (3s) -> RESUME MAP` を書いて戻る。DTR が立っていないと本体は何も送れない
  （`Serial.write()` が書かない）ので、PC と話せている間は必ず立っている。
  それまでは 60 秒無通信で戻っていて、Re:PONS は転送のダイアログを閉じると PING を止めるため、取り込みの合間に地図へ戻って
  生 IMU ログなどを記録し、取り直すたびにファイルが伸びていた（2026-11-25、今日の生 IMU ログが 7MB）。

---

## 4. コマンド仕様

すべてのコマンドとレスポンスは `PONS:` プレフィックスで始まる行指向プロトコルとする。

### (1) 接続要求 (CONNECT)
* **PC ➔ PONS**: `PONS:CONNECT`
* **PONS ➔ PC**: `PONS:READY,<board>,<fw_version>,<build_date>`
* **例**:
  ```
  PC:   PONS:CONNECT
  PONS: PONS:READY,Version 7.1,0.999v71,20261029
  ```

* PC 接続の画面のまま `PONS:CONNECT` をもう一度受けても、戻り先（接続前の画面）は上書きしない（2026-11-10〜。ビューアのページを読み直したとき）。
* 本体が過放電のロック画面の間は、`READY` ではなく `PONS:LOCKED,OVERDISCHARGE,<board>,<fw_version>,<build_date>` を返す（(11)。2026-12-01〜）。

### (2) ファイル一覧要求 (LIST)
SDカード内の飛行CSVファイル（`data/` フォルダ、`received/` フォルダ、およびルートディレクトリ）を走査して一覧を返す。
ルートの `log.txt`（本体の記録）も、あれば最後に 1 行出す（ビューアは種別「記録」で開く。消されずに伸び続ける）。
ゴミ箱から戻したときに名前を変えた古い記録（`log_r003.txt`。(10)）も出す（2026-11-25〜）。
* **PC ➔ PONS**: `PONS:LIST`
* **PONS ➔ PC**:
  - 各ファイル: `PONS:FILE,<filename>,<size_bytes>,<datetime>`
  - SD の空き容量（2026-11-25〜。`LIST,ALL` も）: `PONS:SDINFO,<空き KB>,<全体 KB>,<FAT の種類 12|16|32|64(exFAT)>`（数えられなければ `PONS:SDINFO,ERR`）。
    **数えるのは PC 接続ごとに 1 回**（と、ゴミ箱を空にしたあと）。FAT32 は FAT を全部読む（32GB のカードで約 4MB。8 セクタずつまとめて読む）ので、
    接続して最初の一覧だけ少し遅れる。知らない古い Re:PONS は読み捨てる。
  - 完了時: `PONS:LIST_END`
* **例**:
  ```
  PC:   PONS:LIST
  PONS: PONS:FILE,data/2026-07-26_0804.csv,1245020,2026-07-26 08:04:12
  PONS: PONS:FILE,data/2026-07-25_0615.csv,450120,2026-07-25 06:15:00
  PONS: PONS:FILE,received/2026-07-26_0804.csv,1180400,2026-07-26 08:04:15
  PONS: PONS:FILE,log.txt,3008531,1980-01-01 00:00:00
  PONS: PONS:LIST_END
  ```

* **全部のファイルの一覧 (LIST,ALL)**（開発用）: `PONS:LIST,ALL`
  - ルートと、その直下のフォルダ（1 段だけ）の**全部のファイル**を同じ `PONS:FILE,...` の行で返す（`imuraw/*.bin` の生 IMU ログ・
    `settings.txt`・`gnss_dbd.bin`・`rtc_backup.txt` など。`data/`・`received/`・`log.txt` もこの中に出る）。隠しファイルと `.` で始まる名前は出さない。
  - **これを知らない古いファーム（1.07 まで）は何も返さない**（エラーも出ない）。Re:PONS は 4 秒待って 1 行も来なければ
    古いファームとして `PONS:LIST` を頼み直す。
  - 取るのは下の `GET` のまま（`GET` はもとからどのパスでも中身をそのまま送る。バイナリも同じ）。パスは 63 バイトまで。
  ```
  PC:   PONS:LIST,ALL
  PONS: PONS:FILE,settings.txt,912,2026-11-13 08:00:02
  PONS: PONS:FILE,data/2026-11-13_0804.csv,1245020,2026-11-13 08:04:12
  PONS: PONS:FILE,imuraw/20261113.bin,52428800,2026-11-13 09:10:00
  PONS: PONS:FILE,log.txt,3008531,1980-01-01 00:00:00
  PONS: PONS:LIST_END
  ```

### (3) ファイル取得 (GET)
指定したファイルの中身をシリアルへストリーミング送信する（CSV でもバイナリでも、中身はそのまま）。
**中身は `DATA_START` の `<size_bytes>` バイトちょうど**で、そのあとに `\r\n` と `PONS:DATA_END,<crc32>` の行が来る
（Re:PONS はこの大きさで中身を切り出す。バイナリの中に `PONS:DATA_END,` と同じ並びがあっても終わりにしない）。
* **PC ➔ PONS**: `PONS:GET,<filename>`
* **PONS ➔ PC**:
  - 開始通知: `PONS:DATA_START,<filename>,<size_bytes>`
  - 生データ: *(CSVデータがそのまま流れる)*
  - 終了通知: `PONS:DATA_END,<crc32>`
* **エラー応答**:
  - `PONS:ERROR,FILE_NOT_FOUND` （ファイルが存在しない、またはディレクトリ）
  - `PONS:ERROR,BUSY` （既に別のファイル転送タスクを実行中）。**前の転送が終わってから**返す（すぐ出すと前の転送の中身に混ざる）
  - `PONS:ERROR,SD_NOT_READY` （SDカード未装着または初期化エラー）
  - `PONS:ERROR,TX_TIMEOUT` （送信中に PC 側の受信停止等で 10 秒連続して 1 バイトも送れなかった場合の中断）
* **例**:
  ```
  PC:   PONS:GET,data/2026-07-26_0804.csv
  PONS: PONS:DATA_START,data/2026-07-26_0804.csv,1245020
  PONS: latitude,longitude,gs,TrueTrack,GNSS_Altitude,...
  PONS: 35.295123,136.254120,6.54,342,86.2,...
  ...
  PONS: PONS:DATA_END,A3F5B12C
  ```
* **末尾だけ取る (GETTAIL)**: `PONS:GETTAIL,<バイト数>,<filename>`
  - ファイルがそれより大きければ、末尾のそのバイト数だけを、**最初の改行の次から**（行の途中から始めないように）送る。
    そのときの開始通知は `PONS:DATA_START,<filename>,<送るバイト数>,<送り始めた位置>`（3 つめが付く）。CRC は送った部分だけ。
  - ファイルのほうが小さければ `GET` と同じ（3 つめは付かない）。
  - バイト数を先に置くのは、FAT のファイル名に `,` が使えるため（パスは行の最後まで）。
  - 伸び続ける `log.txt` を、最新の分だけ速く取るためのもの。Re:PONS は 1MB を超える `log.txt` を、
    ふだん「最新 1MB」で取る（「全部」も選べる）。
  ```
  PC:   PONS:GETTAIL,1048576,log.txt
  PONS: PONS:DATA_START,log.txt,1048530,1960001
  PONS: 2952:GROUND PITCH -79.4 deg ...
  ...
  PONS: PONS:DATA_END,5C01A2E7
  ```
* **生 IMU ログの時刻の範囲だけ取る (GETIMU)**: `PONS:GETIMU,<開始 JST 日内秒>,<終了 JST 日内秒>,<filename>`（2026-11-20〜）
  - 生 IMU ログ（28 バイトのレコード）を 224KB（約 16 秒）おきに覗き、GNSSVEL（id 0x10）の iTOW から JST の日内秒を出して、
    範囲に入る所の前後 1〜2 区切りぶんだけを送る。開始通知は `GETTAIL` と同じく 3 つめ（送り始めた位置）が付く。CRC は送った部分だけ。
  - 受け付けたらすぐ `PONS:GETIMU_ACCEPTED` を返す（時刻探しの間は何も出ないので、古いファームと見分けるため）。
    この印が 12 秒来なければ、Re:PONS は `GETIMU` を知らないファームとみて `PONS:GET` で全部を取り直す。
  - 範囲に入る記録が無ければ `PONS:ERROR,IMU_RANGE_NOT_FOUND`。秒は 0〜86400、6 桁まで。開始 ≥ 終了は `INVALID_FILENAME`。
  ```
  PC:   PONS:GETIMU,46200,49200,imuraw/20261119.bin
  PONS: PONS:GETIMU_ACCEPTED
  PONS: PONS:DATA_START,imuraw/20261119.bin,41440000,11424000
  ...
  PONS: PONS:DATA_END,1B2C3D4E
  ```
* **位置と長さを決めて取る (GETRANGE)**: `PONS:GETRANGE,<開始位置>,<バイト数>,<filename>`（2026-11-25〜）
  - `<開始位置>` から `<バイト数>`（ファイルの終わりで切る）をそのまま送る（行の頭にも合わせない）。数は 10 桁まで（uint32）、バイト数は 1 以上。
  - 受け付けたらすぐ `PONS:GETRANGE_ACCEPTED` を返す（`GETIMU` と同じ。知らない古いファームは何も返さない）。
  - 開始通知は 0 から始まる塊でも 3 つめ（送り始めた位置）を付け、**4 つめにファイル全体の大きさ**を付ける
    （`PONS:DATA_START,<filename>,<送るバイト数>,<送り始めた位置>,<ファイル全体の大きさ>`）。CRC は送った部分だけ。
  - 開始位置がファイルの大きさより後ろなら `PONS:ERROR,INVALID_RANGE`。ちょうど終わりなら 0 バイトを送る（`DATA_END,00000000`）。
  - **なぜ**: USB の転送の途中でバイトが抜けることがある（2026-11-25 の調査。生 IMU ログ 4 本とも 0.002〜0.04%、2 B〜11 KB を数か所。
    SD のファイルは無事で、抜けの終わりは USB の 64 B のパケットの区切り。Re:PONS のタブを前に出していても抜けた。Mac 側か本体側かは未確定）。
    全部を 1 回で取ると 1 か所の抜けで全部が「欠落・CRC 不一致」になるので、**Re:PONS はファイル全体を取るとき 1MB ずつ頼み、
    足りない・CRC が合わない塊だけ 5 回まで頼み直す**（`tools/repons/serial.js` の `startRangeDownload`）。塊の途中で 6 秒何も来なければ
    （終わりの印や `DATA_START` の行が抜けた）`PONS:CANCEL` で片付けてから頼み直す。前の塊の後始末の最中に頼んで `BUSY` が返ったら
    100ms 待って頼み直す（取り直しには数えない）。5 回取っても合わない塊は取れた分で先へ進み、最後にアラートで知らせる。
    `GETIMU` で取った分が合わなかったときも、その範囲（`DATA_START` の位置と大きさ）を 1MB ずつ取り直す。
    印が 5 秒来なければ古いファームとみて、ファイル全体は `PONS:GET` で 1 回で取り、`GETIMU` は 1 回目の分を警告つきで開く（今までどおり）。
    試験は `python3 tools/repons/test/run_serial_tests.py`（模擬の本体で抜けを起こす。jsc）。
  ```
  PC:   PONS:GETRANGE,1048576,1048576,imuraw/20261125.bin
  PONS: PONS:GETRANGE_ACCEPTED
  PONS: PONS:DATA_START,imuraw/20261125.bin,1048576,1048576,133923132
  ...
  PONS: PONS:DATA_END,7A1C03FE
  ```
* **ビューアの受信の終わりの見分け**: 中断の印（`PONS:CANCEL_OK` / `PONS:ERROR,`）は**行の頭にあるときだけ**見る
  （`log.txt` の中身に同じ文字列があっても、転送を止めたことにしない）。
* **転送の間（GET を受けてから `DATA_END` / `CANCEL_OK` まで）は、本体は転送以外を 1 行も書かない**。
  PC はその間のバイトを全部ファイルの中身として受けて CRC を取るため。
  - `PONS:READY`（転送中に `CONNECT` し直したとき。前の転送をやめさせてから）・`PONS:BYE`・`PONS:ERROR,BUSY` は、
    転送が終わってから出す。
  - `PONS:PING` の返事は出さない（以前から）。`PONS:DBD` / `PONS:TIME` は転送中は受けない（返事も無い）。
  - 例外: `RELEASE` でないビルドのデバッグ出力。
  - SD のタスクのキューが溢れたときの `ERR: task queue full` も、転送と一覧の間は出さない。数百 MB の生 IMU ログは送るのに何分もかかり、
    その間 Core1 はキューを消費しないので満杯になる。捨てた数は送り終えたあと `log.txt` の `PC XFER: n tasks dropped` に残す
    （その間の `log.txt` の行は失われる）。
* **一覧（`LIST` を受けてから `LIST_END` まで）の間も同じ**。`READY` / `BYE` / `BUSY` / `PONG` は
  `LIST_END` のあとに出す。一覧の最中に来た `CANCEL` の `CANCEL_OK` も `LIST_END` のあと。
* 本体の SD のタスクのキューが満杯で `LIST` / `GET` / `GETTAIL` / `GETIMU` / `GETRANGE` を受けられなかったときは `PONS:ERROR,BUSY` を返す。
  パスが 63 バイトより長いときは `PONS:ERROR,INVALID_FILENAME`。`GETTAIL` のバイト数は 9 桁まで。127 バイトより長い行は改行まで読み捨てる。

### (4) 転送キャンセル (CANCEL)
転送中のファイル読み出しを中断する。
* **PC ➔ PONS**: `PONS:CANCEL`
* **PONS ➔ PC**: `PONS:CANCEL_OK`
* `GET` がまだ始まる前（本体が別の SD の仕事をしていて待っている間）に来た `CANCEL` も効く。そのときは `DATA_START` を出さずに `CANCEL_OK` だけ返す。

### (5) 切断要求 (DISCONNECT)
* **PC ➔ PONS**: `PONS:DISCONNECT`
* **PONS ➔ PC**: `PONS:BYE`
* 転送中に切断した（`DISCONNECT`・本体のボタン）ときは、転送をやめて行の頭に `PONS:CANCEL_OK` を出してから `PONS:BYE`。
* PONSは安全に通常の航法画面（`MODE_MAP`）と各種ロギングへ復帰する。

### (6) GNSS の航法データベースの机の上の試験 (DBD)
* **PC ➔ PONS**: `PONS:DBD,SAVE` / `PONS:DBD,COLD` / `PONS:DBD,COLDONLY` / `PONS:DBD,HOT` / `PONS:DBD,STATUS` /
  `PONS:DBD,COLD,TIME` / `PONS:DBD,COLDONLY,TIME`（2026-11-10〜）
* **PONS ➔ PC**: `PONS:DBD,OK,<コマンド>` / `PONS:DBD,ERROR,<理由>`（`BUSY` / `NO_FIX` / `NO_GNSS_ID` / `NO_TIME` / `REPLAY` / `UNKNOWN` / `DISABLED`）/
  `PONS:DBD,STATUS,state=...,file=...,auto=on|off,time=none|<pc|lora|self>/<kept|wait|ok|refused|noack>(入れた回数)`
* `PONS:CONNECT` は要らない（Arduino IDE のシリアルモニタから打てる）。SD を読み出し専用にする PC 接続モードとは別物。
* `COLD` は GNSS をコールドスタートさせ（UBX-CFG-RST navBbrMask=0xFFFF、GNSS だけの再起動）、SD の `gnss_dbd.bin` を戻す。
  `COLDONLY` は戻さない比べ用、`HOT` はホットスタート、`SAVE` はいま吸い出して書く。結果（測位までの秒数など）は
  `log.txt` の `GNSS DBD TEST ...` に出る。仕組みは `gnss_dbd.cpp` の冒頭と docs/pons_ttff_assist_plan.md §3。
* `COLD` / `COLDONLY` は、リセットの前に**その起動の間 ANA を切る**（2026-11-14〜。本物のコールドの起動と同じ条件。SPG 5.10 は ANA が有効だと
  コールドスタートのあと QZSS を使わないため）。次の普通の起動で ANA は有効に戻る。
* `COLD` / `COLDONLY` / `HOT` を 1 回でも打つと、**再起動するまで自動の吸い出しはしない**（`auto=off`）。`COLDONLY` で消した
  GNSS の薄いデータベースで SD のファイルを上書きして、次の `COLD` の比べ物にならなくなるのを防ぐため。`SAVE` は効く。
* リプレイ中と、抜けた直後（本物の NAV-PVT が届くまで）は `STATUS` 以外を `ERROR,REPLAY` で断る（fix と日時が再生した CSV の値のため）。
* `COLD,TIME` / `COLDONLY,TIME` は `COLD` / `COLDONLY` と同じだが、リセットのあと（`COLD` は DBD より先に）、リセット前に本体が
  覚えた時刻を、PC や LoRa から来た時刻の代わりに入れる（下の (7) と同じ口・同じ精度）。GNSS が時刻を知っていないと `ERROR,NO_TIME`。
  時刻を入れたときに TTFF がどれだけ縮むかを、同じ場所で `COLD` と比べるためのもの。
  `,TIME` の無い試験の間は、PC から時刻が来ても入れない（`PONS:TIME` は `ERROR,TEST`。比べる素の値を汚さない）。

### (7) PC の時刻を GNSS へ入れる (TIME)
* **PC ➔ PONS**: `PONS:TIME,<UNIX 時刻 ms>`（UTC。例 `PONS:TIME,1794193200500`。JavaScript の `Date.now()`）
* **PONS ➔ PC**: `PONS:TIME,OK,<SENT|LATER|NOT_NEEDED|ALREADY>` / `PONS:TIME,ERROR,<理由>`
  （`BAD_FORMAT` / `BAD_TIME` / `GAVE_UP` / `TEST` / `REPLAY` / `DISABLED`）
  - `SENT` GNSS へ入れた / `LATER` まだ入れられない（起動直後で時計の生死が分からない・GNSS がつながっていない・入れ直しの間隔待ち）
    ので覚えておき、入れられるようになったら入れる / `NOT_NEEDED` GNSS は時刻を知っている（ふだんはこれ）/ `ALREADY` もう入れて受け取られた
  - `BAD_TIME` ビルドした日より前か 2100 年以降（PC の時計が戻っている）/ `GAVE_UP` 3 回入れて受け取られなかった（GNSS がリセットするまで入れない）
* **GNSS が時刻を知らない（時計の電池 BT1 が切れていた）ときだけ**、本体が UBX-MGA-INI-TIME_UTC で GNSS へ入れる
  （精度は 2 秒と伝える。`settings.h` の `GNSS_TIME_ACC_PC_MS`）。SD から戻した航法データベースが「時刻が無いので使えない」と
  断られずに済み、断られていた分はすぐ入れ直す。仕組みは `gnss_dbd.cpp` の冒頭と docs/pons_ttff_assist_plan.md §3.6。
* `PONS:CONNECT` は要らない（シリアルモニタからも打てる）。PC 接続の画面のあいだも GNSS は動いている。屋内では fix しないが、
  入れた時刻と受け取られたデータベースは GNSS に残り、つないでいる間は BT1 も充電されるので、電源を切ってもしばらく持つ。
* Re:PONS は `PONS:READY` を受けるたびに送る（`PONS:LIST` より前。返事は見ない）。
* **PC の時計がずれていると、GNSS の性能はかえって落ちる**（伝えた精度より外れたとき）。最初の fix で、入れた時刻が本当は
  どれだけずれていたかを `log.txt` の `GNSS TIME (pc): given time was +0.08s off at 1st fix (told acc 2.0s)` に残す
  （NAV-PVT の届く遅れのぶん少し + に出る。精度より大きいと ` ** more than acc **`）。ほかの結果も `GNSS TIME (pc): ...` の行。
* LoRa で仲間の機体・ボートからもらう時刻（計画のみ）も、本体の中では同じ口（`gnss_dbd_give_time()`）を通る。

### (8) 本体設定の確認・変更・保存 (SETTINGS_GET / SETTINGS_SET / SETTINGS_SAVE)
Re:PONS から `settings.txt` の設定を確認・変更し、SD へ保存するためのコマンド（2026-11-20〜）。`PONS:CONNECT` 接続中のみ受け付ける。

* **取得 (`SETTINGS_GET`)**:
  - **PC ➔ PONS**: `PONS:SETTINGS_GET`
  - **PONS ➔ PC**:
    - 各設定: `PONS:SETTING,<key>,<value>,<in_file>`（`in_file`: `1` = `settings.txt` に記載あり、`0` = 未記載で本体既定値）
    - 目的地候補: `PONS:DEST,<name>`（`extradestinations` の全件）
    - 終了: `PONS:SETTINGS_END`
* **変更適用 (`SETTINGS_SET`)**:
  - **PC ➔ PONS**: `PONS:SETTINGS_SET,<key>:<value>`
  - **PONS ➔ PC**: `PONS:SETTINGS_OK,<key>,<applied_value>` または `PONS:SETTINGS_ERR,<UNKNOWN_KEY|BAD_FORMAT>,<key>`
  - 総重量を除き、本体側の既存 `setter` を通して反映し、変化があれば `log.txt` に `PC SETTING <key>: <old> -> <new>` を記録する。
    `airspeed_weight_kg` に対する `SETTINGS_SET` は `PONS:SETTINGS_ERR,USE_SETTINGS_SAVE,airspeed_weight_kg` を返す。
* **SD へ保存 (`SETTINGS_SAVE`)**:
  - **PC ➔ PONS**: `PONS:SETTINGS_SAVE`。総重量を変更するときは `PONS:SETTINGS_SAVE,<kg>`（例 `PONS:SETTINGS_SAVE,96.00`）。
  - **PONS ➔ PC**: `PONS:SETTINGS_SAVED,OK` または `PONS:SETTINGS_ERR,<SD_NOT_READY|SAVE_FAILED>`。重量が無効なら `PONS:SETTINGS_ERR,BAD_VALUE,airspeed_weight_kg`。
  - 項目間の整合チェック後、`settings.new` に書き切り、前の `settings.txt` を `settings.tmp` に退避して入れ替える。失敗時は退避したファイルを復元する。
    総重量の動作値は入れ替えに成功してから変更し、`log.txt` に `PC SETTINGS SAVED ...` を残す。パイロン座標だけの保存失敗は `PILON_SAVE_FAILED`。
  - 無線関連（`link_mode` / `link_radio_ch` / `link_radio_prof` / `link_group` / `link_assist`）のハードウェア設定は、本体の再起動後に反映される。
* **パイロン座標（`pilon.<NAME>`。2026-11-23〜）**: 同じ 3 つのコマンドに、地点ごとに 1 項目として載せる。`settings.txt` ではなく
  SD の `override_pilon_coordinate.csv`（書式は README の「SD カードの構成」）を読み書きする。`<NAME>` は `PLATHOME` / `N_PILON` / `S_PILON` / `PILON_1KM` / `TAKESHIMA`。
  - 取得: `PONS:SETTING,pilon.<NAME>,<緯度>,<経度>,<in_file>`（値は**次の起動で使う座標**＝上書きファイルにあればその値、無ければ既定。`in_file` は上書きファイルにあるか）と、
    `PONS:PILON_INFO,<NAME>,<既定の緯度>,<既定の経度>,<いま使っている緯度>,<いま使っている経度>`（既定は `src/navdata.h`）。
    古い Re:PONS は `PILON_INFO` を読まずに捨てる。
  - 変更: `PONS:SETTINGS_SET,pilon.<NAME>:<緯度>,<経度>` → `PONS:SETTINGS_OK,pilon.<NAME>,<緯度>,<経度>`（6 桁）。範囲外・`0,0`・形の違いは
    `PONS:SETTINGS_ERR,BAD_VALUE,pilon.<NAME>`。**決めておくだけ**で、既定と同じ座標は「上書きを消す」とみなす。
  - 保存: `SETTINGS_SAVE` で `settings.txt` のあとに上書きファイルを書き直す（`.tmp` に書き切ってから入れ替え。上書きが 1 つも無ければファイルを消す）。
    書き直すので、手で書いた注記（`#` の行）や読めない行は消える（地点の行は残す）。
    `log.txt` に `PC PILON <NAME>: ... (next boot)`。上書きファイルだけ書けなかったときは `PONS:SETTINGS_ERR,PILON_SAVE_FAILED`。
  - **反映は次の起動から。** いまの座標と目的地の一覧は Core0 が読み続けていて、目的地の照合（`dest_id`）も座標から作るため、動いている間は変えない。
    機体・予備機・ボートで同じ座標にしないと無線で目的地が合わない（CLAUDE.md の `dest_id`）。
  - **Re:PONS の打ち間違いの見張り**（本体は形と範囲しか見ない）: 既定から 3 km 以上は差分の画面に注意だけ。
    **琵琶湖をおおまかに囲む箱から 5 km を超えて外**の座標と、**北・南パイロンとプラットホームの距離が 10 km 未満か 12 km 以上**
    （既定は約 11 km）は、差分の画面に【要確認】を出し、保存を押したときに確認のダイアログで聞く（キャンセルなら何も送らない。2026-11-23〜）。
    距離は、プラットホームかその北・南パイロンを変えたときだけ見る。1km パイロンと多景島は琵琶湖の箱だけ。定数は `tools/repons/settings_editor.js` の `BIWAKO_BOX` / `PILON_PLAT_*`。
* **目的地の一覧（`destinations.csv`）**: 同じ 3 つのコマンドに載せる。中身を丸ごと送り直す形（行の追加・削除の命令は無い）。
  実装は `mysd.cpp` の `serial_send_destcsv()` / `serial_apply_destcsv()` / `save_destcsv_file()`、Re:PONS は `tools/repons/dest_editor.js`。
  - 取得（`SETTINGS_GET` の中、`PONS:SETTINGS_END` の前）:
    - 内蔵の目的地: `PONS:DEST_FLASH,<名前>,<緯度>,<経度>`（`NUM_BUILTIN_DESTINATIONS` 件。座標はいま使っている値）
    - `PONS:DESTCSV_INFO,<ファイル>,<目的地の上限>,<1 行の上限>,<名前の上限>`。`<ファイル>` は 1 = ある・0 = 無い・-1 = SD が読めない（ファイルがあるのに開けないときも。-1 のときは行も END も来ない）。
      上限はいまは 92 件（100 − 内蔵 8）・63 バイト・20 字。
    - ファイルの 1 行ずつ: `PONS:DESTCSV_LINE,<そのままの行>`（コメント・空行も。`\r` は落とす）。63 バイトを超える行は先頭 63 バイトを `PONS:DESTCSV_LONG,<…>`。
    - 終わり: `PONS:DESTCSV_END,<行数>,<打ち切り>`（400 行を超えるファイルは打ち切り 1。Re:PONS は保存させない）。
    - 本体の `destinations.csv` が無くて `destinations.tmp` だけあれば（保存の入れ替えの途中で切れた）、tmp を読む（次の起動で本体の名前に戻る）。
  - 変更（**受けておくだけ**。書くのは SAVE）。どれかで断ったら受けた分ごと捨てる:
    1. `PONS:SETTINGS_SET,destcsv.begin:` → `PONS:SETTINGS_OK,destcsv.begin,<目的地の上限>,<1 行の上限>`
    2. 行ごとに `PONS:SETTINGS_SET,destcsv.line:<行>` → `PONS:SETTINGS_OK,destcsv.line,<何行目>,<受けた行>`（Re:PONS は送った行と比べる）。
       行は 63 バイトまで。空行・`#` で始まる行（制御文字は不可、UTF-8 は可）・目的地の行（`名前,緯度,経度` ちょうど 3 列。名前は ASCII の表示できる文字
       1〜20 字で `,` を含まず `#` で始まらず前後に空白が無い。緯度・経度は 10 進（指数・16 進は不可）で範囲内・`0,0` でない）。
       断るとき: `PONS:SETTINGS_ERR,<BAD_VALUE|SAME_NAME|FULL|NOT_STARTED>,destcsv.line`。`SAME_NAME` は内蔵か上の行と同じ名前（大文字・小文字は区別しない）。
    3. `PONS:SETTINGS_SET,destcsv.end:<行数>,<目的地の数>,<CRC32>` → `PONS:SETTINGS_OK,destcsv.end,<行数>,<目的地の数>,<CRC32>`。
       CRC32 は「各行の後ろに `\n` を付けて並べたもの」の UTF-8 のバイト列（ファイル転送と同じ CRC32・16 進 8 桁）。合わなければ `PONS:SETTINGS_ERR,BAD_VALUE,destcsv.end`。
    - `PONS:SETTINGS_SET,destcsv.discard:` → `PONS:SETTINGS_OK,destcsv.discard,` で受けた分を捨てる。`SETTINGS_GET` でも捨てる。
    - **Re:PONS は SAVE の直前に必ず「begin〜end」か「discard」を送る**（前の保存の失敗で残った中身が書かれないように）。
  - 保存: `SETTINGS_SAVE` で `settings.txt`・パイロン座標のあと、`end` まで受けた中身をそのまま `destinations.tmp` に書き切ってから `destinations.csv` と入れ替える。
    中身が空（空行だけ）ならファイルを消す。`end` まで受けていなければ目的地は書かない。
    `destinations.csv` だけ書けなかったときは `PONS:SETTINGS_ERR,DEST_SAVE_FAILED`（パイロンで失敗したときは `PILON_SAVE_FAILED` で、目的地は書かない）。
    `log.txt` に `PC DESTINATIONS saved: <n> entries, <m> lines (next boot)` と、目的地の行を ` | ` でつないだ `PC DEST <行> | <行> | …`（1 行 200 バイトほど）。
  - **反映は次の起動から**（パイロン座標と同じ理由）。起動時は、内蔵や上の行と同じ名前の行は足さない（`DESTINATIONS: skip …`・`DESTINATIONS: n added, m ignored, k same name skipped`）。
    機体・予備機・ボートで同じにしないと無線で目的地が合わない（受信機に無い目的地は「未選択」になる）。

### (9) ライブ配信 (LIVE。2026-11-23〜・実機確認済み)
受信機（ボートの PONS）が受けた機体のテレメトリと画面の判断を USB へ流し、Re:PONS のライブの窓（`tools/repons/live.html`）が
機体の画面を描き直して OBS で配信するための行。設計と決めたことは [pons_live_stream_plan.md](pons_live_stream_plan.md)、本体は `live.cpp`。

* **受信機だけ**。`PONS:CONNECT` は要らない・使わない（PC 接続の画面に入ると `received/` の記録が止まるため）。受信機は今までどおり
  ミラー表示・音・`received/` の記録を続け、地図の電波のアイコンの左に `LIVE` の印を出す（緑＝流している、赤＝PC が読まず行を捨てている）。
* **PC ➔ PONS**: `PONS:LIVE,ON` / `PONS:LIVE,OFF`（何度送ってもよい。ON をもう一度送ると一覧から流し直す）。Re:PONS は ON の返事（`OK` / `ERROR` / `OFF`）が来てから `PONS:TIME` を 1 回送る（電源を入れ直した受信機へ自動でつなぎ直すとき、先に送ると起動画面の約 8 秒のあいだ読まれず、古い時刻が GNSS へ入るため）。
  Re:PONS は流れているはずの行が 5 秒来なければ `ON` を送り直す（受信機が `OFF` の行を書けずに止まったときのため）。
* **PONS ➔ PC**（すべて 1 行。数字は 10 進、バイト列は小文字の 16 進）。**Re:PONS（`live.js`）が使う欄だけを載せる**（使わない欄は足さない。2026-11-24 に削った）:

  | 行 | いつ | 中身 |
  |---|---|---|
  | `PONS:LIVE,OK,ON,<形の版>,<LINK_PROTO_VER>,<sizeof(LinkTelem)>,<group>,<ch>,<sf>,<送る間隔 ms>,<BUILDVERSION>` | ON の返事 | 形の版は `live.h` の `LIVE_FMT_VER`（いまは 1）。Re:PONS は形の版・`LINK_PROTO_VER`・大きさが合わなければ描かない |
  | `PONS:LIVE,DEST,<番号>,<緯度>,<経度>,<名前>` | OK のあと | 受信機の目的地の一覧（パイロンの上書きの後） |
  | `PONS:LIVE,PILON,<PLA 緯度>,<経度>,<北>,<>,<南>,<>,<1km>,<>,<多景島>,<>` | 同じ | 受信機のコースの座標 |
  | `PONS:LIVE,MAP,<F\|X>,<番号>,<点数>,<名前>` と `PONS:LIVE,MP,<F\|X>,<番号>,<最初の点>,<緯度>,<経度>,...` | 同じ | ポリゴン地図（F＝内蔵、X＝SD の mapdata.csv）。MP は 1 行 7 点まで |
  | `PONS:LIVE,DUMP_END,<目的地の数>,<地図の数>` | 一覧の終わり | |
  | `PONS:LT,<ms>,<回転枠>,<受けた回転枠 hex>,<LinkTelem hex>` | 自分のグループのテレメトリを受けるたび | 回転枠を組み立てた後の LinkTelem（69 バイト）。版 10 の末尾 2 バイトは平均迎角（符号付き 0.01°）。Re:PONS は旧版 9 の記録も読める |
  | `PONS:LN,<seq>,<flags hex>,<hdr>,<strike>,<wait>,<egs>,<marker>,<last_tone_tt>,<steer>,<cwi>,<deg/s>,<deadband>,<目的地>,<ナビモード>,<Auto10km>,<truec>,<目的地まで km>,<MaxGS>,<時>,<分>,<5分の MaxGS>,<時>,<分>` | そのフレームのあと、ナビの判断と描き直しが済んだところ（**ミラー中だけ**） | 画面の判断。flags は `display_tft.h` の `LIVESCR_*`、ほかは `display_tft.cpp` の `live_collect_screen()` と `live.cpp` |
  | `PONS:LS,<flags hex>,<最後に受けてからの ms>,<直近 10 秒の RSSI>,<本数>,<受けた数>,<落ちた数>,<機体までの距離 m>,<送る間隔 ms>,<書いた行>,<捨てた行>` | 1 秒ごと | 受信機の状態。flags: 0x01 受信中 / 0x02 DUP SENDER / 0x04 リプレイ・デモ中 / 0x08 送信機の目的地が受信機に無い（`link_dest_missing()`。Re:PONS の帯に `PLANE DEST NOT IN BOAT PONS`）。距離は `received/` の `dist_m` と同じ計算（分からなければ -1） |
  | `PONS:LIVE,OFF,<CMD\|CONNECT\|MODE\|PORT>` | 止めたとき | |
  | `PONS:LIVE,ERROR,<NOT_RX\|BAD_ARG>` | ON を断ったとき | 受信モードでない（送信機・OFF）など |

* **止まる条件**: `LIVE,OFF` / `PONS:CONNECT`（ファイルの一覧・取り出しとは同時にしない）/ 受信モードでなくなった / ポートが閉じた（DTR が落ちた）。
  無通信のタイムアウトは無い（PC が読まなければ受信機は行を捨てるだけで困らない）。SD には保存しないので、起動したら止まっている。
* **転送中は受けない**: ファイルの転送・一覧の最中の `PONS:LIVE,...` は、転送が終わってから `PONS:ERROR,BUSY` を返す。
  PC 接続の画面のまま `ON` が来たら、PC 接続を抜けてから始める（`log.txt` に `PC DISCONNECTED (LIVE ON)`）。
* **本体を止めない**: LIVE の行は RAM のリング（2KB）に積み、USB の送信バッファに行がまるごと入るときだけ書く（arduino-pico の
  `Serial.write()` は PC が読まないと最大 1 秒待つため）。入らなければ古い行から捨てて数える（60 秒ログの `LIVE on lines=… dropped=…`）。
  目的地と地図の一覧は捨てずに、リングが空いたときに 1 行ずつ書く。
* **リプレイ中・デモ中**は `LS` だけ（画面が電波と無関係なので）。受信が切れて自機の画面に戻っている間は `LN` を出さない（ボートの値を機体の値として出さない）。
* `log.txt` に `LIVE ON` / `LIVE OFF (<理由>) lines=… dropped=…`。

### (10) SD の整理 (WIPE_SCAN / WIPE / TRASH_EMPTY / TRASH_RESTORE。2026-11-25〜)
Re:PONS の「🧹 SD の整理」（`tools/repons/sd_wipe.js`）から、本体が書いたログを**ゴミ箱（SD の `trash/`）へ移す**・ゴミ箱から**戻す**・
**ゴミ箱を空にする**。`PONS:CONNECT` 接続中のみ受け付ける。**どれを扱うか・番号とパスワードの照合・直前の数え直しは本体がする**
（`src/sd_wipe_rules.h`・`mysd.cpp` の `serial_wipe_scan` / `serial_wipe` / `serial_trash_empty` / `serial_trash_restore`）。

* **ゴミ箱へ移すもの**（`<mask>` のビット。**本体が書いた名前の形のファイルだけ**。大文字・小文字は区別しない。Mac の `._<名前>` も一緒に）:

  | ビット | 種類 | 名前の形 |
  |---|---|---|
  | 1 | 自機の飛行ログ | `data/YYYY-MM-DD_HHMM.csv`（0.960 までのファームがルートに書いた同じ形も） |
  | 2 | 受信ログ | `received/YYYY-MM-DD_HHMM.csv` |
  | 4 | 生 IMU ログ | `imuraw/YYYYMMDD.bin`・`imuraw/nofixNNN.bin`・`imuraw/nofix.bin` |
  | 8 | 本体の記録 | ルートの `log.txt` |

  どれも、ゴミ箱から戻したときに付けた印 `_r<回 3 桁>`（拡張子の前。`log_r003.txt`）の付いた名前も同じ種類として扱う。
  **扱わないもの**: 設定・地図・目的地・パイロンの上書き・GNSS の DBD・BT1 の推定・ジャイロのゼロ点・過放電の解除ファイル（ルートにあって形が合わない）、
  `data/` などに人が置いた**名前の形が違うファイル**（過去大会のデータ `..._fused.csv` など）、フォルダそのもの。
* **ゴミ箱の形**: `trash/<回>/<元のパス>`（例 `trash/003_20261125-1430/data/2026-11-25_0804.csv`）。`<回>` は 3 桁の通し番号（いまある回の最大 + 1。
  999 を越えたら移さない＝`TRASH_FULL`）と、Re:PONS が渡す PC の日時（本体は測位の前に時刻を知らないことがある。形が違えば番号だけ）。
  移すのは名前の付け替えだけなので**空き容量は増えない**。増えるのは「空にする」のとき。ゴミ箱は `PONS:LIST` に出ず、`LIST,ALL` も中の回までは入らない。
* **本体の画面の番号**: `WIPE_SCAN` のたびに、本体が 4 桁の番号を決めて PC 接続の画面に大きく出す（有効な番号があればそのまま、期限を 5 分先へ延ばす）。
  **移す・空にするには、この番号とパスワードが要る**（機体・予備機・ボートは同じパスワードなので、つないでいる本体を取り違えたまま消さないため）。
  番号は**1 回頼むと当たり外れにかかわらず使い切る**（打ち直しで当てられない）。5 分で切れる。PC 接続に入り直すと捨てる。
  番号が違うときはパスワードを見ない（違えた回数に数えない）。パスワードが本体に無い・ロック中は番号を出さない。
  画面の番号の下に、結果や進み具合（`Moved 6 files to trash`・`Wrong password (2 left)`・`Moving to trash 3/6` など）を次の操作まで出す。
* **一覧 (`WIPE_SCAN`)**（何も動かさない）:
  - **PC ➔ PONS**: `PONS:WIPE_SCAN,<mask>`（mask は 10 進の 1〜15）
  - **PONS ➔ PC**:
    - 移すもの: `PONS:WIPE_FILE,<種類のビット>,<バイト数>,<パス>`（パスは行の最後。`,` を含みうる）
    - 残すもの: `PONS:WIPE_KEEP,<バイト数>,<パス>`（`data/`・`received/`・`imuraw/` の中で名前の形が違うファイル。見せるだけ）
    - ゴミ箱の中身: `PONS:TRASH_FILE,<バイト数>,<パス>`（`trash/` の中の全部のファイル。`trash/<回>/<フォルダ>/<名前>` の深さまで）
    - 空き容量: `PONS:SDINFO,...`（(2) と同じ）
    - 終わり: `PONS:WIPE_SCAN_END,<mask>,<件数>,<指紋 hex8>,<ゴミ箱の件数>,<ゴミ箱の指紋 hex8>,<パスワードの状態>,<OK|STOPPED>`
      （指紋はファイルのパスを走査の順に並べた FNV-1a。大きさは入れない＝PC 接続の間も log.txt は伸びるため。
      パスワードの状態は `NONE`＝本体に設定が無い / `0`＝続けて違えたので再起動まで受けない / それ以外＝あと何回）
* **ゴミ箱へ移す (`WIPE`)**:
  - **PC ➔ PONS**: `PONS:WIPE,<mask>,<件数>,<指紋>,<番号 4 桁>,<PC の日時 YYYYMMDD-HHMM>,<パスワード>`
    （件数と指紋は直前の `WIPE_SCAN_END` の値そのまま。パスワードは行の最後で 32 バイトまで、前後の空白は使えない）
  - **PONS ➔ PC**: `PONS:WIPE_PROGRESS,<済んだ数>,<全部>`（0.25 秒ごと）→ `PONS:WIPE_DONE,<移した数>,<移せなかった数>,<OK|STOPPED>,<回の名前|->`
  - 本体は、番号 → パスワード → 開いているログを閉じる → **数え直して件数と指紋を比べる** → 回のフォルダを作る → 移す、の順。指紋が合わなければ 1 つも移さない。
* **ゴミ箱を空にする (`TRASH_EMPTY`)**（ここだけが本当に消す）:
  - **PC ➔ PONS**: `PONS:TRASH_EMPTY,<ゴミ箱の件数>,<ゴミ箱の指紋>,<番号 4 桁>,<パスワード>`
  - **PONS ➔ PC**: `PONS:WIPE_PROGRESS,...` → `PONS:TRASH_EMPTY_DONE,<消した数>,<消せなかった数>,<OK|STOPPED>`。空になったフォルダ（`trash` も）を消す。
* **ゴミ箱から戻す (`TRASH_RESTORE`)**（番号・パスワードは要らない＝何も消さない）:
  - **PC ➔ PONS**: `PONS:TRASH_RESTORE,<回の名前>`（本体が作る形 `003` / `003_20261125-1430` だけ受ける）
  - **PONS ➔ PC**: `PONS:WIPE_PROGRESS,...` → `PONS:TRASH_RESTORE_DONE,<戻した数>,<名前を変えて戻した数>,<残した数>,<OK|STOPPED>`
  - **上書きしない**。同じ名前が既にあれば（log.txt・その起動の CSV と生 IMU ログは移したあとすぐ作り直される）拡張子の前に `_r<回>` を付けて戻し、
    それも在れば戻さない。本体が書いた名前の形でないもの（人がゴミ箱に置いたもの）も戻さない（どちらも「残した数」。空にすると消える）。
* **エラー**（何も動かしていない）: `PONS:WIPE_ERR,<理由>` — `SD_NOT_READY` / `REPLAY`（移すとき。リプレイ中は再生中のファイルを開いている）/
  `NO_PASSWORD`（本体に設定が無い）/ `LOCKED`（3 回続けて違えた。**再起動するまで受けない**）/ `NO_CODE`（番号が無い・切れた・使い切った）/
  `BAD_CODE` / `BAD_PASSWORD,<あと何回>` / `CHANGED`（数え直した件数か指紋が、送られた値と違う）/ `TRASH_FULL` / `TRASH_FAILED`（回のフォルダを作れない）/
  `NOT_FOUND`（戻す回が無い）/ `BAD_ARG`（形の違い）
* 移し方・消し方・戻し方: 16 件ずつ名前を控え、フォルダを閉じてから動かす（開いているフォルダの中身を動かしながら読み進めない）。確かめた件数より多くは動かさない。
* **止める**: `PONS:CANCEL`・`PONS:DISCONNECT`・本体のボタン・USB を抜く → 次のファイルの前で止まり `..._DONE,...,STOPPED`。
* `log.txt`: `PC SD WIPE: mask=0x0F moved 6 of 6 files (57720 KB) to trash/003_20261125-1430, failed 0`（log.txt を移したときは新しい log.txt の最初の行）/
  `PC SD TRASH EMPTY: deleted 6 of 6 files (...)` / `PC SD TRASH RESTORE 003_...: restored 6 (renamed 1), left 0` / `PC SD WIPE: wrong password (1/3)` /
  `PC SD WIPE: wrong screen code`。**パスワードはどこにも書かない**。
* **パスワード**は本体のファーム（`settings.h` の `PONS_SD_WIPE_PASSWORD`。公開してよい。目的は「誤って消さない」）。空にすると移す・空にするを受けない（戻すは受ける）。
  Re:PONS はパスワードを持たず、照合もしない（照合は本体）。
* 転送・一覧と同じく、一覧と各操作の最中は本体は 1 行も割り込ませない（`READY` / `BYE` / `BUSY` / `PONG` / `CANCEL_OK` はあとで出す）。

### (11) 過放電のロックの解除 (BATT_UNLOCK。2026-12-01〜)
本体が過放電（3.0V 未満）を記録していると、USB をつないだ時点で全画面のロックになる（`GPS_TFT_map.ino` の
`run_overdischarge_warning_loop()`）。ロックの間は通常のコマンド処理を回さず、受けるのは次の 2 つだけ（ほかには返事をしない）。
* **PC ➔ PONS**: `PONS:CONNECT` または `PONS:PING`
  **PONS ➔ PC**: `PONS:LOCKED,OVERDISCHARGE,<board>,<fw_version>,<build_date>,<latch_mv>,<min_mv>,<events>,<flags>,<jst_date>,<jst_time>,<danger_mv>`
  * `latch_mv`: 3.0V を割ったと確定した電圧（FLASH の記録。ほぼ 2.95〜2.99V）
  * `min_mv`: そのあと電池だけで動いていた間の一番低い電圧（SD の `batt_min.txt` とこの起動で見た値の低いほう。5 秒の窓ごとの最大の最小）。
    分からなければ `0`（SD が無い・別の本体や前のラッチの記録）。Re:PONS は `danger_mv`（`settings.h` の `BATT_MIN_DANGER_MV`。いまは 2500）以下なら解除しないよう出す
  * `events`: ラッチの回数、`flags`: bit0 = 飛行中に確定、bit1 = 日時が有効。`jst_date` / `jst_time` は分からなければ `0`
  * **今の電池電圧は USB では測れない**（SW OFF の間は GPIO40 が GND に落ちる。SW ON にすると充電が始まる）。USB を抜いて電源を入れ、ロック画面の `Now : BATT` で見る
  * Re:PONS は後ろから読む（`<board>` に `,` が入っても崩れない）
* **PC ➔ PONS**: `PONS:BATT_UNLOCK,<password>`
  **PONS ➔ PC**: 合えば Core1 がラッチを解除し（SD の `batt_unlock.txt` と同じ後始末。log.txt に `BATT OVERDISCHARGE LATCH CLEARED via Re:PONS`）、
  ロックを抜けたところで `PONS:BATT_UNLOCK_OK`。本体は解除の画面を 2 秒出してから通常の動作に戻る（Re:PONS は 3 秒待って `PONS:CONNECT`）。
  違えば `PONS:BATT_UNLOCK_ERR,PASSWORD`（log.txt に `wrong password`）。無効にしてあれば `,DISABLED`、キューが一杯なら `,BUSY`。
* **パスワード**は本体のファーム（`settings.h` の `BATT_UNLOCK_SERIAL_PASSWORD`）。照合は本体で、Re:PONS は持たない。`""` にすると Re:PONS からは解除できない
  （SD の `batt_unlock.txt` は使える）。
* 解除のあと USB をつないだまま電源スイッチが ON なら、そのまま充電が始まる。Re:PONS は送る前に「点検済みか」を確かめる。

---

## 5. PONS本体側の実装構造（ファームウェア組み込み済み）

本プロトコルは PONS v7.1 ファームウェア（`mysd.cpp`, `GPS_TFT_map.ino`）に組み込み済みです。

1. **Core0 の役割**:
   - `check_serial_commands()`（Core0のメインループ）で `Serial.available()` を常時監視。
   - `PONS:CONNECT` を受信すると、動作モードを `MODE_PC_CONNECT` に切り替え、TFT液晶に「USB SERIAL LINK ACTIVE / SD Protected」の専用画面を表示。
   - コマンドを受信すると、Core1 へのタスク（`TASK_SERIAL_LIST`, `TASK_SERIAL_GET`）としてエンキュー。
   - 転送中は Core0 側で「TRANSFERRING... (ファイル名)」プログレスを表示。
2. **Core1 の役割**:
   - 開いているログ（飛行CSV、受信CSV、生IMUログ、log.txt）は、`LIST` / `GET` の処理の頭（`webserial_prepare_sd()`）で `sync()` & `close()` する。
     生IMUログは `PONS:CONNECT` を受けた次の周回から積むのを止め（`imulog_set_paused()`）、書き出し待ちのバッファも捨てる。
   - SDカードを「完全読み出し専用」に固定。
   - `serial_list_csv_files()`：`data/` ディレクトリおよび `received/` ディレクトリ（PONS Link 受信ログ）を自動走査し、ファイル一覧（名前・バイト数・更新日時）を出力。
   - `serial_stream_file()`：指定された CSV を 512B チャンクで安全に読み出し、CRC32 を算出しながら `Serial.write()` へストリーミング送出。ウォッチドッグタイマーを更新しながら安全に実行。
   - 切断（`PONS:DISCONNECT` またはタイムアウト・ケーブル抜去）時に安全にログ記録を再開。

---

## 6. クライアント実装（Re:PONS）

本プロトコルに対応した公式 Web クライアントとして、`tools/repons/index.html` が同梱されています（このプロトコルを話す部分は `tools/repons/serial.js`）。
Web Serial API 対応ブラウザ（Google Chrome / Microsoft Edge など）で開くだけで、インストール不要・完全ローカル動作で以下の機能を利用できます。

- **ワンクリック接続 & ログ吸い出し**: USB 接続した PONS から自機ログ（`data/`）および受信ログ（`received/`）を一覧取得・高速ダウンロード。
- **PC の時刻を本体へ**: 接続のたびに `PONS:TIME` を送る。本体の GNSS が時刻を知らないとき（BT1 が切れていた）だけ使われる（上の (7)）。
- **つながらないとき**: ポートを開けないとき（Arduino IDE のシリアルモニタ・シリアルプロッタ、別のタブの
  ビューアなどがポートを掴んでいる）と、開けたのに `PONS:READY` が来ないときは、ダイアログに理由と直し方と「🔁 もう一度つなぐ」を出す。
  `PONS:CONNECT` は 2 秒ごとに 6 回まで送り直す
  （USB を挿した直後で本体が起動中でも、起動し終わればつながる）。逆に、ビューアがポートを掴んでいる間は Arduino IDE から
  書き込めないことがあるので、書き込む前にビューアの「🔌 切断」を押す。
- **生 IMU ログなどの取り出し（開発用のタブ）**: 一覧の上のタブ「IMU 生ログ」（`imuraw/`）・「その他」（ほかの全部）を
  開くと `PONS:LIST,ALL` で一覧を取り、「💾 保存」で中身をそのまま PC に保存する（ブラウザのダウンロード。開かない）。
  最初のタブ「フライト・記録」は今までどおりで、各行にも「💾 保存」（開かずに保存）がある。
  受信は**バイトのまま**扱う。CRC も受けたバイトで計算する。ファイル全体は 1MB ずつ取り、合わない塊だけ取り直す（上の (3) の GETRANGE。
  保存の一言に「CRC OK（1MB × n 個、取り直し k 回）」と出る）。
  保存した `imuraw/*.bin` は `tools/imulog/decode_imulog.py` で読む。
- **log.txt の表示**: 一覧の `log.txt` を開くと（手元の log.txt を「CSV / log.txt を開く」やドロップで開いても）、
  起動ごとに分けて、日時・版・最初の測位・エラーと警告の数を並べ、毎分の行（`volt=` / `grf` / `imu gapmax=` / `CHG`）を
  グラフにする（電池・GNSS の C/N0 と衛星数・Fix の割合・CPU 温度・IMU の空き・BT1 の残り・充電の残量・明るさ・jamInd）。
  行は種類（起動・DBD と時刻・GNSS・PC と SD・電源・無線・IMU）と重さ（エラー・警告）で色分けし、検索と絞り込みができる。
  グラフをクリックするとその時刻の行へ飛ぶ。「💾 保存」で受け取った分をファイルに保存する。
  ★ 毎分の行の形を変えたら、ビューアの読み取り（`tools/repons/logview.js` の `logScanLine`）も合わせること（読めない値はグラフから黙って消える）。
- **SD の整理**（2026-11-25〜）: 「🧹 SD の整理」で上の (10)。SD の空き容量（帯）、① ゴミ箱へ移す（種類を選ぶと本体の一覧で件数・大きさ・
  移すファイル・残すファイル）、② ゴミ箱（回ごとの中身と「↩️ 元に戻す」、「🔥 ゴミ箱を空にする」）。移す・空にするは、本体の画面の番号と
  パスワードを入れて確認のダイアログのあとで頼む（パスワード欄は送ったら空に、番号の欄は返事が来たら空にする＝本体で使い切られる）。
  終わったら、この画面の一覧を取り直してから（新しい番号が出る）ファイルの一覧を取り直す。
  ファイルの一覧の見出しの横にも空き容量（`PONS:SDINFO`）を出す。
- **自機ログ / 受信ログ 自動判別**: CSV ヘッダーから種別を自動判定し、機体・追尾ボート双方のアイコン・航跡・テレメトリを同時に再生。
- **航法・姿勢・横滑り計器**:
  - 風の三角形（対気速度・風向風速・対地速度）
  - 人工水平儀（ロール/ピッチ＋Turn & Slip 旋回針＆スリップボール）
  - 横滑り角推定エンジン（`Est.Beta`）
  - 照度センサー・画面輝度（`lux`, `backlight` 列）の HUD 表示

### 接続の保ち方（PING）

- **PING（15 秒ごと）は転送のダイアログが開いている間だけ送る。** 本体はポートが開いている間は PING が無くても PC 接続のまま
  （2026-11-25〜。上の §3）なので、ファイルを開いてダイアログが閉じても、本体は PC 接続の画面のまま記録を止めている。
  本体を通常動作へ戻すのは、ダイアログの「🔌 切断」・本体のボタン・ブラウザのタブを閉じる、のどれか。
  （それまでは 60 秒の無通信で戻していた。リプレイを見ている間に本体を通常へ戻すための作りだったが、吸い出しの合間に記録が
  再開してファイルが伸びるので、ユーザーの判断で「PC がつないでいる間は記録しない」にした。）
- ダイアログを開き直すと一覧を取り直す。本体がボタンで戻っていれば `PONS:ERROR,NOT_CONNECTED` が返り、ビューアが自動で
  `PONS:CONNECT` し直して一覧を出す。
- ヘッダーのボタンは接続中「🔌 PONS接続中 (ファイル一覧)」で、押すとダイアログを開く。**切断はダイアログの中の「🔌 切断」**
- 転送の途中で本体が `PONS:CANCEL_OK` や `PONS:ERROR,...` を返したときも転送を終わったことにする
  （受信中は全部ファイルのデータとして溜めるので、拾わないと次のダウンロードと PING が止まったままになる）。
