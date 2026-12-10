# CLAUDE.md

> ## 対象は **v7.1 / v7.2 基板（SCH16T を J6 の FPC コネクタで外付け）**
>
> 初代 v7（BNO085 搭載）基板と `PONSv7` ブランチは廃止した（2026-11-22）。v7 へ直しを渡す必要はない。
>
> - **基板の版は `settings.h` の `PONS_MAINBOARD_REV`（71 / 72）で選ぶ。** 違いは v7.2 の「電源を切っていても主電池で BT1 を充電する回路」だけ
>   （ピンは同じ。変わるのは rtc_backup.cpp の BT1 の見込みと `VERSION_TEXT`）。v7.1 に 72 で焼くと見込みが長く出すぎるので、迷ったら 71。`kicad/` は v7.2。
> - **SCH16T は必ずつなぐ**（見つからない・黙ったは本番前チェックの `IMU`）。
>   `get_imu_ok()` は通信が 1 秒途絶えると false になるので、「載っていない機体」の判定には使えない。

PONS v7.1 — 人力飛行機パイロット向けの GNSS 航法装置ファームウェア。RP2350B(80QFN) 自作基板 + 2.8" TFT、Arduino（arduino-pico 4.5.1）。

**コメントとドキュメントは日本語で書く。** ここには「ソースを読んでも分からない約束」だけを置く。
**各約束の理由と経緯（いつ何が起きたか）は [docs/pons_dev_background.md](docs/pons_dev_background.md)**（同じ見出し・同じ並び）。
仕様は [README.md](README.md)（開発者向け）と Google Docs の説明書（利用者向け）。

---

## ビルド

Arduino IDE で `GPS_TFT_map.ino` を開く。ボードは **Generic RP2350** / Flash **16MB (no FS)**（2MB では `region FLASH overflowed`）。
ライブラリは `TFT_eSPI` / `SdFat`。**SdFat は 2.3.1 以上**（2.3.0 は SD が `err=0x01`。Library Manager に無いので GitHub の 2.3.1 を
`libraries/SdFat` に手で入れ、古い方を残さない）。**ボード設定とライブラリはスケッチに保存されない**ので、別の PC では入れ直しを確かめる。

```sh
"/Applications/Arduino IDE.app/Contents/Resources/app/lib/backend/resources/arduino-cli" \
  compile -b rp2040:rp2040:generic_rp2350:flash=16777216_0 --build-path /tmp/ponsbuild .
```

- **TFT_eSPI は User_Setup を書き換えないと映らない**（サンプルは [TFT_eSPI/CopySetupFile_TFT_eSPI.h](TFT_eSPI/CopySetupFile_TFT_eSPI.h)。パネル種別もここ）。
- **地図の元データ（数 GB）はスケッチのフォルダの外**（Arduino フォルダ直下の `pons_vectormap_data/`）。Arduino はビルドのたびにスケッチのフォルダを
  丸ごと写すので、**`tools/` に大きな `.json` / `.md` / ソースの拡張子のファイルを置かない**。
- **音声と案内の日本語の画像は本体 FLASH に焼いてある。** 原本（[wav/](wav/)・`tools/imu_guide/`・`tools/tas_guide/` の SVG）を差し替えたら
  `python3 tools/gen_wav_flash.py` / `python3 tools/gen_guide_flash.py --render` で `src/flashdata/*.cpp` を作り直す（**忘れると古いまま黙って焼ける**）。
  IMU/ESKF の案内の音声は `.ino` の `IMU_GUIDE_WAV[]` に画面順で並べる。

### リリース前チェック

`python3 tools/check_release.py`（設定マクロ・FLASH アセット・ホストの試験を一括で見る）。版数を上げたら README の版数も合わせる。

### git の扱い（**指示があるまで触らない**）

- **push は絶対にしない。コミットも指示されるまでしない**（まとめて 1 回でコミットする運用。勝手に区切らない）。
- コミットメッセージは `0.966 何をしたか`。**版数は毎回 `settings.h` の `BUILDVERSION` を読んでから書く**（記憶で書いて古い番号を付けた事故が 2 回）。
- **pre-commit フック**（[tools/git-hooks/pre-commit](tools/git-hooks/pre-commit)）。新しく clone したら一度だけ `git config core.hooksPath tools/git-hooks`。

## テスト

実機の `.cpp`/`.h` を PC でコンパイルして確かめる試験がある。**該当モジュールを触ったら `python3 tools/check_release.py` を走らせる**（全部回す。
Re:PONS のファイル転送の試験 `tools/repons/test/run_serial_tests.py` だけは別に回す）。

**二重実装は片方を直したら必ずもう片方も**: `attitude.cpp` ↔ `tools/imulog/eskf.py`、バリオの KF `imu.cpp` ↔ `tools/imulog/vario.py`（合わせていない点は vario.py の頭）、
destinations.csv の受けてよい行 `src/dest_csv_rules.h` ↔ Re:PONS の `dest_editor.js`（例は `tools/destcsv_test/vectors.txt` に足して両方に通す）。

---

## 破ると静かに壊れる約束

### コアと SD・音
- **Core0 から SD を直接触らない。** SD と音声は Core1 専用で、[mysd.h](mysd.h) のタスクキューだけが繋ぐ。追加は「`TaskType` → `create*Task()` →
  `loop1()` の switch」の 3 点セット。音声の見張りは `ASSERT_CORE1`（SD 用の `ASSERT_SD_CORE1` を流用しない）。
- **音の出る条件に `good_sd()` を付けない**（音声は FLASH。[src/sound.cpp](src/sound.cpp) は SdFat を include しない）。ただし
  display_tft.cpp の起動時 500Hz×10 は **SD 故障を知らせる唯一の手段**なので消さない。
- **音声の同一性は `WAV_ENTRIES[]` の添字で見る**（名前のポインタで比べない）。ソースに無い音声名は生成がビルド前に止める。
- **状態を読み上げる音声には排他グループ（`WAV_EXCL_*`）を付ける。無線モードは 3 状態とも読み上げる（OFF を無音に戻さない）。**
  [docs/pons_sound.md](docs/pons_sound.md) §3。
- **pending キューは `min_volume` も運ぶ**（落とすと音量 0 の機体で電池切れの警告が無音になる）。

### 表示と警報
- **表示の供給元は 4 つ**: 実センサー / リプレイ（`getReplayMode()`）/ 無線ミラー（`link_mirror_active()`）/ デモ（`is_demo_active()`。差し替えるのは
  GNSS 値とヨー精度だけ）。表示項目を足すときは全部考える。**リプレイ中・ミラー中は SD へ記録しない**（`flightlog_tick()`・`try_enque_savecsv()`）。
- **警報は `loop()` の `*_tick()` 群で鳴らす。描画関数に判断・発報を書かない／tick に描画を混ぜない。**
- **設定値は settings.h に一箇所だけ。** 「どちらの定数を選ぶか」も 1 か所（`vario_deadband_mps()`・`vario_vspeed_mps()` / `vario_source_ok()`）。
- **ミラー中に自機の状態を混ぜない**（基準は「その表示は、いま画面に出している数字の話か」。一覧は [docs/pons_link.md](docs/pons_link.md) §5）。
- **リプレイ中とデモ中は無線を「OFF 扱い」。判定は `link_rf_suppressed()` / `link_live_ui_ok()` だけ**（呼び出し側に条件を書き写さない）。
  **`link_mode_setting` は書き換えない**（SD に残り、翌日無線が黙って飛ぶ）。
- 方位はすべて真方位（磁方位は廃止）。

### 電源
- **USB の有無は `usb_power_present()` だけで判定する**（VBUS の ADC を直接読まない）。電源経路の異常（`power_fault_active()`）の表示と音は
  ミラー中・リプレイ中も出す。[docs/pons_power.md](docs/pons_power.md)。
- **電池電圧を表示・警告・送信・記録するときは `power_sw_off_on_usb()` を見る**（SW OFF のまま USB だと 0V になる）。`usb_power_present()` で代用しない。

### 無線（PONS Link・E220）
- **電波に載るのは 32 バイトのフレーム**（[lora_link/link_wire2.h](lora_link/link_wire2.h)。`LinkTelem` はメモリの上の形）。並びを変えたら `LINK_W2_MAGIC` も
  変え、3 台そろえる。**印は上位 6 ビット・下位 2 ビットはグループ（1.21 は `0xC8`、変えるときは 4 つ飛ばし）。必ず `link_w2_is_magic()` で比べる**
  （`==` だと別グループが「無信号」になる。`e220.cpp` の同期探しも同じ）。
- **時刻の助け合いのビーコン（印 `0x58`。[lora_link/link_beacon.h](lora_link/link_beacon.h)）も 32 バイト。** テレメトリの印とぶつけない（`static_assert`）。
  ビーコンは受信の数・seq・ミラー・NO SIGNAL・DUP SENDER・GROUP X FOUND・送信前チェック・チャンネル調査に混ぜない。
- **have ビットの無い目的地・ナビモード・縮尺は `link_rx_slot_known()` を見てから使う。目的地は番号でなく `dest_id` で照合する**（`link_sender_dest_local()`）。
  アッパーバンドは送る間隔を延ばし、SF11 は使わない（pons_link.md §2）。
- **テレメトリは下り一方向。上りはビーコンだけで、機体が変えるのは「GNSS へ時刻を 1 回入れる」ことだけ**（`gnss_dbd_give_time()`）。機体の操作・設定・
  表示・航法を上りから変えられる経路を作らない。下りに影響させない。別のグループの時刻は使わない。電波の日付と時は UTC。
- **E220 の M0/M1（GPIO31）は e220.cpp だけが駆動する。** AUX と mode 3 の扱いは触る前に [docs/pons_link.md](docs/pons_link.md) §6 を読む
  （切替は前後とも AUX を待つ・起床は立ち下がりを見る・mode 3 へは `enter_config_mode()`・状態レジスタは Strict Mode・`C0 C1 C2 C3 00 02` は使わない）。
- **送信したら AUX の立ち下がりで「本当に送ったか」を確かめる**（`LTX_TXSTART` / `LTX_TXDONE`、捨てられたら `noRf`）。`Sent` は UART へ書けた回数でしかない。

### 初期化とピン
- **`.ino` の初期化順のコメントは消さない**（`core1_separate_stack`・`mutex_init` の位置・`setup1()` の `Serial.println("")`）。`link_setup()` は起動画面より前、
  `link_preflight_restart()` と `link_announce_mode()` は `setup()` の末尾。`setup1()` は `setup_sd()` の前に `tft_pio_ready` を待つ（TFT と SD の PIO）。
- **ピンの割り当ては `settings.h` 冒頭の「基板」の節に 1 つだけ**（古い v7 の文書は GPIO の意味が逆のものが多い）。

### GNSS
- **GNSS の UART へ書く前に `gnss_dbd_finish_tx()` を呼ぶ**（書きかけの DBD と重なると両方捨てられる）。DBD の吸い出しは止まっているときだけ（`GNSS_DBD_STILL_MS`）。
- **BBR 層に書いた設定は BT1 が生きている限り残る**（いまは `CFG-ANA-USE_ANA` だけ。やめるときは「無効」を書く）。起動時の ANA は `gnss_ana_boot_tick()` で
  BT1 の生死が分かってから送る（`gnss_setup_impl()` の ⑦ で送る形に戻さない）。ほかの設定は RAM だけで、GNSS だけのリセットは `gnss_ubx_watchdog()` が
  送り直す。**設定を足すときは `gnss_setup_impl()` の `send_config` の側へ。**
- **4Hz で受けるのは姿勢 ESKF と生 IMU ログだけ。** 位置・時刻・画面・CSV・航跡・無線・警報は 2Hz（`navpvt_app_epoch()`）。**`handle_navpvt()` の頭で
  `ubx_*` / `stored_*` を書かない。** NAV-SAT などのレートは `GNSS_EPOCHS_1HZ` / `GNSS_EPOCHS_01HZ` で書く。
- **ESKF の GNSS 速度の遅れの補償（`ESKF_GNSS_VEL_DELAY_MS`）は eskf.py と同じ値に。`v_` を観測で直す所を足したら `vhist_shift()`、入れ直す所を足したら
  `vhist_clear()`。**

### IMU
- **IMU の読み出しを飢えさせない。** 読み出しは Core0 のタイマー割り込み（`SCH16T_READ_IN_IRQ`）だが、**長いブロッキング処理の中では
  `imu_service_if_due()` を呼ぶ**（512ms で溢れ、1 秒で「通信途絶」と誤判定して生きているチップをリセットしに行く）。
  見るのは 60 秒ログの `gapmax=` / `drain=` / `ovf=` と `redraw` 行。
- **IMU の割り込みの優先度は最低のまま。SPI1 をスレッド側から触るときは割り込みを止める**（音声の 16kHz を待たせてうなる。`try_recovery()` の `irq_stop()`）。
- **生ログ（`src/imulog.h`）のレコード ID を再利用しない**（`0x03`〜`0x06` は欠番。`decode_imulog.py` の `KINDS` も定義を残す）。

### ログと Re:PONS
- **log.txt の毎分の行・`BOOT PONS`・`GNSS TIME:`・`GNSS FIXED` の形を変えたら、`tools/repons/logview.js` の `logScanLine` / `LOG_CATS` も合わせる**（黙って消える）。
- **Re:PONS（`tools/repons/`）を変えたら `index.html` の `VIEWER_VERSION` を上げる。版数はそこ 1 か所だけ**（pre-commit が止める。JS に書き戻さない）。
- **Re:PONS の CSS と JS は `index.html` の一覧の順に読む。順を変えない**（読み込み中に動くコードは先に読んだファイルのものしか使えない）。新しい機能は別の .js に。
- **ライブ配信（`live.cpp`・`tools/repons/live*`）**（設計は [docs/pons_live_stream_plan.md](docs/pons_live_stream_plan.md)、行の形は pons_webserial_protocol.md §4 (9)）:
  - **LIVE 中に Core0 から USB へ書く行は `live.cpp` のリングを通す**（`Serial.print` は最大 1 秒 Core0 を止める）。
  - **`LinkTelem` の並びを変えたら `live.js` の `decodeLT()` も。行の形を変えたら `LIVE_FMT_VER` も。**
  - **地図画面の描き方を変えたら `live_screen.js` も同じに直す。判断を足したら `live_collect_screen()`（`LIVESCR_*`）と LN にも足し、Re:PONS で計算し直さない。**
    写した関数は `run_live_tests.py` が指紋で見張る。**写しを直さずに `--update` だけしない。** 写した関数を増やしたら `FP_TARGETS` にも。
    文字・アイコンを差し替えたら `gen_live_assets.py`。地図の `vectormap_hires.js` は `<script>` で読む（fetch に戻さない）。
  - **配信の窓・グラフの窓（`live_display*` / `live_graph*`）は USB を開かず、操作の窓（`live.html`）から postMessage で値をもらうだけ。**
    live.js からは try/catch 付きの `displayHook()` / `graphHook()` だけを通す。配信の窓は live.js を「配信の窓の役」で読んで同じ関数で描くので、描き方を
    書き分けない。行から分からない状態を live.js に足したら `mirrorStatus()`・`displayApplyStatus()`・`displayHook('status')` も。**「🔌 接続」のクリックで
    窓を開かない**（ポートを選ぶ窓が開けなくなる）。仕組みと罠（時計・tick・ためる上限）は §10.8・§10.9。

### そのほか
- デバッグ出力 `DEBUG_P(date, txt)` の**第 1 引数はその print を書いた日付**（`BUILDDATE` から古いものは出ない。`RELEASE` で全部消える）。
- 各ファイル冒頭の `File / Project / Role / Author / Updated` ブロックは新規ファイルにも付ける。

---

## どこに何があるか

各ファイルの役割は冒頭のヘッダーコメントにある。ここは触る前に知っておくことだけ。

| | |
|---|---|
| [display_tft.cpp](display_tft.cpp) | TFT 描画**だけ**（判断・発報は置かない） |
| [imu_sch16t.cpp](imu_sch16t.cpp) | SCH16T ドライバ。**チップ依存はここだけ**（[docs/sch16t_design.md](docs/sch16t_design.md)） |
| [bootwatch.cpp](bootwatch.cpp) | **`BOOTWATCH_XOSC_SETTLE_MS` を 0 にしない。arduino-pico を上げたら元の `runtime_init_clocks()` と見比べる**（[docs/hardware.md](docs/hardware.md) §2） |
| [src/readiness.cpp](src/readiness.cpp) | 本番前チェック。**既存の判定を読むだけで、条件を書き写さない** |
| [gnss_dbd.cpp](gnss_dbd.cpp) | **外から GNSS へ時刻を入れる口は `gnss_dbd_give_time()` だけ**（入れる条件を呼び出し側に書かない） |

- **やること: [docs/pons_todo.md](docs/pons_todo.md)**（済んだら消す。1 項目 1〜2 行、詳細は pons_todo_notes.md）
- ナビ: [docs/pons_navigation.md](docs/pons_navigation.md) — 音: [docs/pons_sound.md](docs/pons_sound.md) — 無線・電波法: [docs/pons_link.md](docs/pons_link.md)
  （立ち上げ: [pons_link_bringup.md](docs/pons_link_bringup.md)）— 電源と全基板の対応: [docs/pons_power.md](docs/pons_power.md)
- SD の雛形は [sd/](sd/)（列の意味は README の「SD カードの構成」）。PC 側ツールは README の「ツール」節
- git 管理外の生成物: `production/` と `src/flashdata/vectormap_data_hires.cpp`
- ライセンスは 2 本立て。コードは MIT、`vectormap_data.cpp` は ODbL 1.0（OpenStreetMap 由来。地図に手を入れるときは帰属表示を残す）
