# 開発の約束の理由

<!--
File    : docs/pons_dev_background.md
Project : PONS v7.1 / v7.2
Role    : CLAUDE.md の約束の「なぜ」（何が起きたか・仕組み）。CLAUDE.md と同じ見出し・同じ並び
Updated : 2026/12/19
-->

> **約束そのものは [CLAUDE.md](../CLAUDE.md) が正。** ここはその理由だけを置く。約束を足したら、理由はここへ書く。

---

## ビルド

- **SdFat 2.3.1 以上**: 2.3.0 は RP2350 で SDIO の PIO を確保し損ね、起動時の SD が `err=0x01` で落ちる（古いと `mysd.cpp` の `#error` で止まる）。
  2.3.1 は同梱の `pioasm.exe` で Arduino の登録を弾かれていて Library Manager に無い。
- **Flash 16MB（no FS）**: 音声を FLASH へ焼いた 0.982 から所要が約 3.7MB で、2MB 指定ではリンクが通らない。
- **地図の元データをスケッチの外に置く**: Arduino はビルドのたびにスケッチのフォルダを丸ごと（`.json` も）写す。`tools/` に Overpass の応答（1.4GB）を置いたら、
  ビルド 1 回ごとに 1.4GB 写されてディスクが溢れた。
- **FLASH に焼いた音声・画像**: 本体に日本語フォントが無いので、案内は文字ごと画像にしている（指示文は `tools/imu_guide/prompt.md`）。
  生成物は git に入れてあるので、原本を触らないなら生成は要らない。`VECTORMAP_HIRES` は先に `build_vectormap.py --variant hires` が要る（無ければ `#error`）。

### リリース前チェック
- `RELEASE` が無効だと `setup()` が `while(!Serial)` で待ち、実機が起動しない。`RELEASE_GNSS` は GNSS シミュレーション（`DEBUG_GNSS_SIM_*`）が全部切れているか。
  抜けたときの保険は `#warning NOT RELEASE!` だけ。`check_release.py` は `gen_wav_flash.py --check` / `gen_guide_flash.py --check`（焼いた音声・画像との一致）も回す。

### git の扱い
- 版数を記憶で書いて 1 つ古い番号を付けた事故が 2 回あったので、毎回 `BUILDVERSION` を読む。pre-commit は Re:PONS の版数の上げ忘れを止める。

## テスト

実機の `.cpp`/`.h` を最小スタブで PC でコンパイルして確かめる（`check_release.py` が全部回して `make clean` する）。

```sh
cd tools/attitude_test && make       # 姿勢 ESKF（協調旋回 / 水平化とヨー注入 / 重力観測 / IMU 断線 / GNSS 速度の遅れ / IAS* の経路角補正 / 風の気温・気圧補正）
cd tools/wire2_test && make          # PONS Link Wire2（8 回転枠往復 / 境界値 / 日跨ぎ / ビーコン）
cd tools/vario_test && make          # バリオ 3 状態 KF（上昇追従 / 加速度ガード / MS5611 復帰 reinit / 供給元）
cd tools/dbd_test && make            # GNSS DBD（256B 境界 / コールド復元・再送 / 0 件保護 / 時刻注入）
cd tools/sdwipe_test && make         # SD の整理（名前の形 / パスワード / 指紋 / 16 件ずつ / ゴミ箱の名前・番号）
cd tools/airdensity_test && make     # 風の推定の気温・気圧補正
python3 tools/imulog/test_eskf.py    # Python 版 ESKF
python3 tools/repons/test/run_serial_tests.py # Re:PONS のファイル転送（GETRANGE。check_release.py からは回らない）
python3 tools/repons/test/run_live_tests.py   # Re:PONS のライブ配信（LinkTelem・定数・丸め・文字・写しの指紋）
```

---

## 破ると静かに壊れる約束

### コアと SD・音
- **音声も Core1 専用**: 0.982 から SD は触らないが、バッファとタイマー割り込みの状態を動かすため。`ASSERT_SD_CORE1` を流用すると
  ログに「SD access from Core0」と嘘が出て、読む人を SD の方へ誤誘導する。
- **`good_sd()` を音の条件にしない**: 0.982 まで 7 か所に「SD が無ければビープで代替」があり、SD が壊れた機体では警報がぜんぶビープになって種類が区別できなかった。
  起動時の 500Hz×10 は起動音と重なって鳴る。
- **ソースに無い音声名で生成が止まる**: 実機では `ERR wav not in flash` が出るまで気づけないため。
- **`WAV_ENTRIES[]` の添字で比べる**: 同じ `"wav/track.wav"` でも別の .cpp のリテラルは別アドレスになり得る。
- **排他グループ**: pending は「割り込まれた音声の救済」だが、状態の読み上げには害になる。0.984 まで、無線モードを RECEIVER へ回す途中で通過した
  `sender_mode.wav` が pending から復帰し、**受信モードにした機体が「送信モード」と読み上げた**（操作ミスに気づく手段の反転）。
- **pending が `min_volume` を運ぶ**: 落とすと `battery_low.wav`（優先度 1・最低音量 60）が pending から戻ったときに 60 を失い、音量 0 の機体で電池切れの警告が無音になる
  （優先度 1 は最低なので、ほかの WAV とぶつかれば必ず pending を通る）。

### 表示と警報
- **リプレイ中・ミラー中は記録しない**: 再生した日付のファイルへ現在値を書いて実飛行ログを汚さないため。デモは GNSS 値とヨー精度だけを差し替え、姿勢・気圧は実センサー。
- **警報を描画関数に書かない**: その画面を出しているときしか鳴らなくなる。
- **定数と選び方を 1 か所に**: バリオのデッドバンドは音（sound.cpp）と VSI の灰色の線（display_tft.cpp）が同じ定数を見ていて、片方だけ直すと「線は出ているのに鳴らない」。
  0.983 まで定数は共有しつつ判定式が別々（`get_imu_alive()` と `get_imu_ok()`）だった。
- **ミラー中に自機の状態を混ぜない**: 受信モードは送信機の画面を再現するのが主旨。0.983 の実機で 10 か所以上見つかった
  （機体は健全なのにボートが「ESKF CALIBRATION REQUIRED」、ボートの波の上下動でバリオが鳴る、など）。
- **リプレイ中・デモ中の無線は OFF 扱い**: 0.984 まで受信枠・`NO SIGNAL`・艇アイコン・S/R 電池が再生中の画面に出ていた。デモは `stored_*` を上書きしないので CSV には残らないのに、
  `link_push_telemetry()` は accessor 経由なので**仮想機体が電波に乗る**。`link_mode_setting` に OFF を代入すると SD に残り、翌日そのまま無線が黙って飛ぶ。

### 電源
- **`usb_power_present()` だけで判定**: 2026-10-15、v7 の充電 IC が壊れて VBUS（GPIO47）を持ち上げ、「USB」と誤判定して電池低下警告まで止めていた（VSYS 2.5V）。
  電源経路の異常はミラー中・リプレイ中も出す（自機が発熱している話なので「ミラー中に自機の状態を混ぜない」の例外）。経緯は [pons_power.md](pons_power.md)。
- **`power_sw_off_on_usb()` を見る**: SW OFF のまま USB だと GPIO40 が SW4 で GND に落ち、`get_input_voltage()` が 0V になる。本物として扱うと残量 0%・電池低下の誤報・CSV の 0.00V。
  いまは電池表示・`batt_alarm_tick()`・`link_push_telemetry()`（`LINK_BATT_SW_OFF`。受信機は `s5V`）・CSV（空欄）で処理してある。
  `usb_power_present()` は VBUS が一瞬 4.3V を割っただけで外れ、その瞬間の 0V が流れるので代用できない。

### 無線（PONS Link・E220）
- **形式を見分ける仕掛けは印だけ**なので、並びの違う版とは通じない。`==` で比べると別グループの電波が「無信号」になり、SD が飛んでグループが A に戻った事故に気づけない。
- **`link_rx_slot_known()`**: 回転枠の項目は受け始めは 0 のまま。使うと受信機が目的地 0 に書き換えられ、設定画面の送信機の縮尺に 0（最も広い）と嘘が出る。
- **`dest_id`（名前と座標の CRC16）で照合**: 番号で合わせると、3 台の destinations.csv やパイロンの上書きが違うとき黙って別の場所に合う。`dest_id` の 0 は「送っていない」。
- **上りはビーコンだけ**: 大会のルールは「上りで操縦しない（ラジコン禁止）」で、上りの通信そのものは禁止されていない。機体の 1Hz の送信はタイミングも中身も変えず、
  status に `LINK_ST_TIME_WANTED` を立てるだけ。回転枠 0 の日付と時は UTC（飛行 CSV は JST）。
- **M0/M1 は e220.cpp だけ**: ほかから触ると E220 が mode 3 へ落ちて無線が黙る（v7 で IMU の初期化から触って、飛行中に無線が黙った）。
- **E220 の AUX と mode 3**（どれも一度ずつ嵌まり、症状は「黙って捨てられる。エラーも返らない」。詳細は [pons_link.md](pons_link.md) §6）:
  切替の後も AUX を待つ（遷移中のセルフチェックに書き込みがぶつかる。v7 の立ち上げで最も長く嵌まった）/ 起床は立ち下がりを見る（`e220_send()` は成功を返すのに電波が出ない。
  `s_wakeSawLow`・`E220_WAKE_SETTLE_MS`）/ `enter_config_mode()` を通さないと最初の 1 バイトが化けて「Module NO RESPONSE」/ 状態レジスタは Strict Mode（`0x09` bit6 は不揮発）。
  ver.1 互換の `C0 C1 C2 C3 00 02` は返事が無く、代わりに**電波が出る**。
- **AUX の立ち下がりで送信を確かめる**: Low が来ないまま `LINK_TX_TXSTART_MS` たったらモジュールに捨てられたので `noRf` を数える（60 秒ログ `LINK TX: ... noRf=`）。

### 初期化とピン
- `link_setup()` を起動画面より前に置くのは起動画面に E220 の結果を出すため。`link_preflight_restart()` を `setup()` の末尾に置くのは、送信前チェックの監視窓が `millis()` 基準だから
  （起動画面の約 8 秒を挟むと窓が先に過ぎ、雑音を 1 つも取れずに NOT MEASURED になる）。`link_announce_mode()` が末尾なのは起動音より先に喋らせないため。
- `setup1()` が `tft_pio_ready` を待つのは、TFT（16bit パラレル）と SD（SDIO）がどちらも PIO を使い、別々のコアで同時に確保すると片方が死ぬため（display_tft.h）。
- 古い v7 の文書は GPIO の意味が逆のものが多い（v7.1 は 41-44 が SPI1、M0/M1 は GPIO31）。

### GNSS
- **`gnss_dbd_finish_tx()`**: DBD は Core0 を待たせないよう、UART の送信 FIFO が空いた分だけ少しずつ書く。書きかけに別のコマンドを書くと両方とも GNSS に黙って捨てられる。
  吸い出しは UART を数秒埋めて NAV-PVT を遅らせるので止まっているときだけ。
- **BBR 層**: やめるときは送るのをやめるのではなく「無効」を書く（`GNSS_USE_ANA` を 0 にしても OFF を送るのはそのため）。`GNSS_ANA_OFF_ON_COLD` を 1 にすると
  BT1 が切れていた起動だけ ANA を切る（SPG 5.10 はコールドのあと ANA が有効だと QZSS を使わない。既定は 0）ので、BT1 の生死が分かってから送る。
  ほかの設定（ボーレート・出力・Airborne）は RAM だけで、`gnss_setup()` は毎回 9600 で開いて 38400 へ切り替える（BBR へ移すならここも見直す）。GNSS だけがリセットすると NMEA だけになるので、
  `gnss_ubx_watchdog()` が「バイトは来るのに UBX が来ない」を見て一式送り直す。
- **4Hz と 2Hz**: `GNSS_NAV_RATE_HZ` = 4 / `GNSS_APP_RATE_HZ` = 2。`handle_navpvt()` の頭で ESKF と生ログへ渡し、`navpvt_app_epoch()` が 0.5 秒ごとに最初の 1 回だけを下へ通す。
  頭で `ubx_*` / `stored_*` を書くと時刻だけ 4Hz・位置は 2Hz のような食い違いになる。NAV-SAT などのレートは「何回の測位に 1 回」なので固定の数字で書かない。
  NAV-PVT を見る処理を足すときは、どちらのレートで見るかを決めてから置く。`GNSS_NAV_RATE_HZ` を 2 にすれば 2Hz だけの動きに戻る。
- **GNSS 速度の遅れの補償**: 170ms（自転車で gnss_lag.py の約 190ms と eskf.py の再現で最良の 150ms の間。使う衛星が多いほど遅れて届く）。
  値は 250Hz の生ログを `tools/imulog/gnss_lag.py` に通して決め、eskf.py の `GNSS_DELAY_DEFAULT` と同じ値にそろえる
  （関わる所: attitude.cpp の `vhist_*`・gnss.cpp の `navpvt_age_us()`・`tools/attitude_test/lag_test.cpp`）。
  `vhist_shift()` / `vhist_clear()` を忘れると、次の観測が前の直しをもう一度残差として見る。

### IMU
- SCH16T は FIFO が無く、こちらから 250Hz で取りに行く。読み出しが空くとサンプルが抜け、LPF2 の最小推奨 150Hz を下回ると阻止域のノイズが折り返す。
  読み出しはタイマー割り込みでも、推定へ渡すのは `loop()` 側なので、長い処理の中で `imu_service_if_due()` を呼ぶ（地図描画のレコードごと・航跡の点ごと・面の塗りの 16 行ごと・
  E220 の AUX 待ち・ボーレート切替・起動画面の各待ち）。512ms で溢れ（`ovf=`）、1 秒受け取らないと「通信途絶」と誤判定して生きているチップをリセットしに行く
  （v7 で実際に起き、復旧に失敗してそのまま死んだ）。`imu_drv_poll()` の冒頭のガードに頼らない。`gapmax=` はふだん 4ms。
- **割り込みの優先度**: 音声の 16kHz のタイマー割り込みも Core0 で走っていて、同じか上の優先度にすると 1 回 0.3ms ずつ音声を待たせて 250Hz のうなりになる。
  スレッド側で SPI1 を使うのは `sch_init()`（起動と復旧）だけ。
- **レコード ID**: 過去ログは id だけで解釈するので、止めた ID に別の意味を割り当てると古いログが**もっともらしい値で**誤デコードされる。
  `0x03` は 0.984 で止めた MAG、`0x04〜0x06` は初代 v7（BNO085）の GAMERV / RV / LINACC。

### ログと Re:PONS
- **log.txt の形と `logview.js`**: 正規表現で拾っているので、読めなくなった値はグラフと起動のまとめから黙って消える。
- **`VIEWER_VERSION` を 1 か所に**: JS は `?v=<VIEWER_VERSION>` で読むので、上げ忘れると公開ページを前に開いたブラウザが古い JS を使い続ける。
  2026-11-22 に版数を 11 か所に書いていて一部だけ上げ忘れ、「キャッシュ不整合」が出た。
- **読む順**: 関数・変数はファイルをまたいで見えるが、読み込み中に動くコード（トップレベルの `const` の初期値など）は先に読んだファイルのものしか使えず、使うとその場で止まる。
- **ライブ配信**: `Serial.print` は、PC がポートを開いたまま読まないと arduino-pico の `write()` が最大 1 秒 Core0 を止める（IMU の受け取り・描き直し・無線の受信が遅れる）。
  写した関数の指紋は `tools/repons/test/live_fingerprints.txt`（コメントと空白を除いた SHA-1）。本体のその関数を変えると `check_release.py` が関数の名前を出して止まるので、
  写し先を同じに直してから `--update`。`--update` だけで直すと見張りが黙って外れる。`live_screen.js` の定数（`K`）は `run_live_tests.py` が settings.h と照合する。
  地図を作り直すと `build_vectormap.py --variant hires` が `tools/repons/vectormap_hires.js`（gzip を base64 にした .js）も作り直す。
  地図を fetch で読むと file:// で開いたときブラウザが止めて地図が白くなる。
  「🔌 接続」のクリックで窓を開くと、ポートを選ぶ窓がクリックの直後でなくなって開けない。仕組みは [pons_live_stream_plan.md](pons_live_stream_plan.md) §10.8・§10.9。

---

## どこに何があるか（ファイルの索引）

| | |
|---|---|
| [settings.h](../settings.h) | 全設定・定数・ピン定義・デバッグマクロ。まずここ |
| [GPS_TFT_map.ino](../GPS_TFT_map.ino) | Core0/Core1 の setup/loop、ボタン、**警報の発報** |
| [display_tft.cpp](../display_tft.cpp) / [display_pages.cpp](../display_pages.cpp) | 描画だけ。飛行中の画面 / 地上で見る詳細画面（VARIO・GNSS DETAIL） |
| [attitude.cpp](../attitude.cpp) | 姿勢 ESKF・風推定・自動ロールトリム |
| [imu.cpp](../imu.cpp) / [imu_sch16t.cpp](../imu_sch16t.cpp) / [src/imu_sensor.h](../src/imu_sensor.h) | バリオの KF（チップ非依存）/ SCH16T ドライバ（チップ依存はここだけ）/ 両者の境界（`imu_feed_*`・`imu_drv_*`） |
| [link.cpp](../link.cpp) / [e220.cpp](../e220.cpp) / [link_assist.cpp](../link_assist.cpp) | 無線のテレメトリの意味 / UART の叩き方 / GNSS の時刻の助け合い（[pons_ttff_assist_plan.md](pons_ttff_assist_plan.md) §4） |
| [lora_link/](../lora_link/) | `link_proto.h`（`LinkTelem`・CRC）・`link_wire2.h`（32 バイトのフレーム）・`link_beacon.h`（ビーコン） |
| [live.cpp](../live.cpp) | ライブ配信（受信機だけ）。[pons_live_stream_plan.md](pons_live_stream_plan.md) |
| [power.cpp](../power.cpp) / [backlight.cpp](../backlight.cpp) | USB 判定・電源異常・高温充電・過放電ロック・SW OFF 充電・充電残量の推定 / バックライトと待機中の減光・電池低下の点滅 |
| [bootwatch.cpp](../bootwatch.cpp) | 起動の見張りと水晶の立ち上がり待ち（[hardware.md](hardware.md) §2）。`isr_hardfault` も置き換えている |
| [rtc_backup.cpp](../rtc_backup.cpp) / [gnss_dbd.cpp](../gnss_dbd.cpp) | BT1 があと何時間もつかの推定 / 航法データベースの保存・復元と時刻を入れる口 |
| [ias.cpp](../ias.cpp) / [src/readiness.cpp](../src/readiness.cpp) | 大きい枠の表示の判断（[pons_tas.md](pons_tas.md)）/ 本番前チェック |
| [src/](../src/) | 普段いじらないもの（button / sound / vectormap / imulog / flashdata / navdata / readiness / imu_sensor） |
| [wav/](../wav/) / [src/flashdata/](../src/flashdata/) | 音声の原本 / FLASH に焼く生成物（手で編集しない） |
